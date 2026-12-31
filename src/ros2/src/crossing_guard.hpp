#pragma once

#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <mutex>
#include <span>
#include <tuple>
#include <vector>

namespace planner {

// 节点私有。地图组串行写入；控制组只读取小型轨迹快照，不等待点云处理。
class CrossingGuard {
    using size_t = std::size_t;
    using XY = Eigen::Vector2d;
    using Point = Eigen::Vector3f;
    static constexpr size_t kMaxVoxels = 4096;
    static constexpr size_t kMaxClusters = 32;
    static constexpr double kFresh = 0.20;
    static constexpr double kHorizon = 0.60;

    struct Track {
        XY center = XY::Zero();
        XY velocity = XY::Zero();
        double radius = 0;
        bool moving = false;
    };
    struct Frame {
        std::array<Track, kMaxClusters> tracks;
        size_t count = 0;
        double stamp = 0;
        double received = 0;
    };

    std::vector<Point> dynamic_, filtered_;
    std::uint64_t revision_ = 0;
    std::mutex mutex_;
    Frame last_;

    // 双向唯一门限关联。两段独立位移均须显著，且速度方向、幅值一致。
    static void associate(Frame& next, const Frame& prev, double dt, double resolution) {
        const double gate = 4.0 * dt + resolution;
        std::array<size_t, kMaxClusters> uses {};
        std::array<size_t, kMaxClusters> matches {};
        for (size_t i = 0; i < next.count; ++i) {
            size_t candidates = 0;
            for (size_t j = 0; j < prev.count; ++j) {
                if ((next.tracks[i].center - prev.tracks[j].center).squaredNorm() <= gate * gate) {
                    ++uses[j];
                    matches[i] = j;
                    ++candidates;
                }
            }
            if (candidates != 1) {
                matches[i] = kMaxClusters;
            }
        }
        for (size_t i = 0; i < next.count; ++i) {
            const size_t j = matches[i];
            if (j == kMaxClusters || uses[j] != 1) {
                continue;
            }
            auto& cur = next.tracks[i];
            const auto& old = prev.tracks[j];
            const XY delta = cur.center - old.center;
            const double distance = delta.norm();
            // 体素中心由 double 转为 float 发布，恰好移动一格时两端舍入可能使位移略小于分辨率。
            const double roundoff = std::numeric_limits<float>::epsilon() * (cur.center.norm() + old.center.norm());
            if (roundoff > 0.01 * resolution || distance + roundoff < std::max(resolution, 0.35 * dt)
                || distance > 4.0 * dt + roundoff || std::abs(cur.radius - old.radius) > resolution)
            {
                continue;
            }
            cur.velocity = delta / dt;
            cur.moving = (cur.velocity - old.velocity).norm() <= 0.5 * cur.velocity.norm();
        }
    }

public:
    // 仅地图组调用。失效时切断连续性，保留已消费的版本号。
    void reset() {
        std::lock_guard lock(mutex_);
        last_.count = 0;
    }

    // 仅在 NAVIGATION、两种采集均打开且 process_cloud 成功后，同一回调内调用。
    // stamp 为点云事件秒；received 为注入时钟秒。两者不跨域相减。
    template<class Map>
    void observe_map(const Map& map, double stamp, double received) {
        const auto robot = map.get_robot_position();
        const double res = map.get_config().grid_map_resolution;
        if (!robot || !robot->allFinite() || !std::isfinite(res) || res <= 0 || !std::isfinite(stamp)
            || !std::isfinite(received) || map.dynamic_3d_revision() == revision_)
        {
            reset();
            return;
        }
        revision_ = map.copy_dynamic_3d_cloud(dynamic_);
        if (dynamic_.empty() || dynamic_.size() > kMaxVoxels) {
            reset();
            return;
        }
        (void)map.copy_filtered_cloud(filtered_);
        if (filtered_.size() > 65536) {
            reset();
            return;
        }

        // STVL 缓存含衰减期残影。只取本帧有真实回波的确认体素，每体素最多一票。
        const auto less = [](const Point& a, const Point& b) {
            return std::tuple(a.x(), a.y(), a.z()) < std::tuple(b.x(), b.y(), b.z());
        };
        std::erase_if(dynamic_, [](const Point& p) { return !p.allFinite(); });
        std::sort(dynamic_.begin(), dynamic_.end(), less);
        std::array<bool, kMaxVoxels> hit {};
        const double inv = 1.0 / res;
        for (const auto& p: filtered_) {
            if (!p.allFinite() || (p.head<2>().cast<double>() - robot->template head<2>()).squaredNorm() > 25.0) {
                continue;
            }
            const Point center = (((p.cast<double>().array() * inv).floor() + 0.5) * res).cast<float>();
            const auto it = std::lower_bound(dynamic_.begin(), dynamic_.end(), center, less);
            if (it != dynamic_.end() && *it == center) {
                hit[it - dynamic_.begin()] = true;
            }
        }

        struct Cluster {
            Eigen::AlignedBox2d box;
            size_t count = 0;
        };
        std::array<Cluster, kMaxClusters> clusters;
        size_t n = 0;
        for (size_t i = 0; i < dynamic_.size(); ++i) {
            if (!hit[i]) {
                continue;
            }
            const XY xy = dynamic_[i].head<2>().cast<double>();
            Cluster merged;
            merged.box.extend(xy);
            merged.count = 1;
            for (size_t j = 0; j < n;) {
                if (clusters[j].box.exteriorDistance(xy) > 0.16) {
                    ++j;
                    continue;
                }
                merged.box.extend(clusters[j].box);
                merged.count += clusters[j].count;
                clusters[j] = clusters[--n];
            }
            if (n == kMaxClusters) {
                reset();
                return;
            }
            clusters[n++] = merged;
        }
        Frame next;
        next.stamp = stamp;
        next.received = received;
        for (size_t i = 0; i < n; ++i) {
            const auto& c = clusters[i];
            const double width = c.box.diagonal().norm();
            if (c.count >= 3 && width >= 0.5 * res && width <= 0.8) {
                auto& t = next.tracks[next.count++];
                t.center = c.box.center();
                t.radius = 0.5 * width + 0.71 * res;
            }
        }
        std::lock_guard lock(mutex_);
        const double dt = stamp - last_.stamp;
        const double gap = received - last_.received;
        if (last_.count && (dt <= 0 || gap <= 0)) {
            last_.count = 0;
            return;
        }
        if (last_.count && dt >= 0.02 && dt <= kFresh && gap <= kFresh) {
            associate(next, last_, dt, res);
        }
        last_ = next;
    }

    // MPC 世界系 [x,y,vx,vy]，首点为当前状态；dt 秒，clearance 米。仅 true 追加执行门禁。
    template<class Now>
    bool crosses(std::span<const Eigen::Vector4d> states, double dt, Now read_now, double clearance) {
        if (states.size() < 2 || !std::isfinite(dt) || dt <= 0 || !std::isfinite(clearance) || clearance <= 0) {
            return false;
        }
        Frame snapshot;
        double now;
        {
            std::lock_guard lock(mutex_);
            // 与观测交接串行采时，防止把锁外采时后刚发布的新帧误判为回拨。
            now = read_now();
            if (!std::isfinite(now) || now < last_.received || now - last_.received > kFresh) {
                last_.count = 0;
                return false;
            }
            snapshot = last_;
        }
        const double age = now - snapshot.received;
        for (size_t i = 0; i < snapshot.count; ++i) {
            const auto& t = snapshot.tracks[i];
            if (!t.moving) {
                continue;
            }
            const double radius = clearance + t.radius;
            for (size_t k = 1; k < states.size(); ++k) {
                const double start = age + (k - 1) * dt;
                if (start >= kHorizon) {
                    break;
                }
                // 在相对运动线段上解析求最近点，截断最后一段，避免只查离散端点漏检。
                const XY a = states[k - 1].head<2>() - t.center - start * t.velocity;
                const XY d = states[k].head<2>() - states[k - 1].head<2>() - dt * t.velocity;
                const double end = std::min(1.0, (kHorizon - start) / dt);
                const double u = d.squaredNorm() > 0 ? std::clamp(-a.dot(d) / d.squaredNorm(), 0.0, end) : 0.0;
                if ((a + u * d).squaredNorm() <= radius * radius) {
                    return true;
                }
            }
        }
        return false;
    }
};

} // namespace planner
