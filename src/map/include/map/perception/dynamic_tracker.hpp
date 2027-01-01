#pragma once

#include "map/perception/motion.hpp"
#include <Eigen/Geometry>
#include <span>
#include <tuple>
#include <vector>

namespace ma_map {

// 单写者，输入为当帧去重后的世界系确认体素中心。无效或超限整帧清历史，空帧允许短时滑行。
class DynamicTracker {
    static constexpr int limit = MotionFrame::capacity;
    static constexpr double eps = 0.16;
    using XY = Eigen::Vector2d;
    using Target = MotionFrame::Target;
    struct Filter {
        Target state;
        // XY 独立同噪声，共用一个 [位置,速度] 的对称协方差。
        double pp = 0.0025, pv = 0, vv = 4;
        int hits = 1;
        double last_rx = 0;

        void predict(double dt) {
            state.center += dt * state.velocity;
            state.missed += dt;
            const double q = 9.0 * dt * dt;
            pp += 2 * dt * pv + dt * dt * (vv + 0.25 * q);
            pv += dt * (vv + 0.5 * q);
            vv += q;
        }
        void correct(const Target& z, double rx) {
            const XY residual = z.center - state.center;
            const double s = pp + 0.0025, kp = pp / s, kv = pv / s;
            state.center += kp * residual;
            state.velocity += kv * residual;
            vv -= kv * pv;
            pv *= 1 - kp;
            pp *= 1 - kp;
            state.radius = std::max(z.radius, 0.85 * state.radius);
            state.missed = 0;
            last_rx = rx;
            const double speed = state.velocity.norm();
            state.moving = ++hits >= 3 && speed >= 0.35 && speed <= 4.0;
        }
    };
    struct Point {
        int x, y;
        XY p;
        int label = -1;
    };
    std::vector<Point> points_;
    std::vector<int> queue_, neighbors_;
    std::array<Filter, limit> tracks_;
    int n_ = 0, serial_ = 0;
    double stamp_ = -1., received_ = 0.;

    // 二维 DBSCAN，MinPts=3（含自身），每个三维体素只投一票。噪声可被核心点吸收，边界点不扩展。
    auto cluster(std::span<const Eigen::Vector3f> hits, double res, std::array<Target, limit>& detections) -> int {
        points_.clear();
        for (const auto& p: hits) {
            if (!p.allFinite() || p.cwiseAbs().maxCoeff() > 1e6) return -1;
            points_.push_back(
                {static_cast<int>(std::floor(p.x() / eps)),
                 static_cast<int>(std::floor(p.y() / eps)),
                 p.head<2>().cast<double>()}
            );
        }
        std::sort(points_.begin(), points_.end(), [](const Point& a, const Point& b) {
            return std::tie(a.x, a.y, a.p.x(), a.p.y()) < std::tie(b.x, b.y, b.p.x(), b.p.y());
        });
        auto query = [&](const Point& p) {
            neighbors_.clear();
            for (int x = p.x - 1; x <= p.x + 1; ++x) {
                const auto first = std::lower_bound(
                    points_.begin(),
                    points_.end(),
                    std::pair {x, p.y - 1},
                    [](const Point& v, auto key) { return std::pair {v.x, v.y} < key; }
                );
                for (auto it = first; it != points_.end() && it->x == x && it->y <= p.y + 1; ++it) {
                    if ((it->p - p.p).squaredNorm() <= eps * eps)
                        neighbors_.push_back(static_cast<int>(it - points_.begin()));
                }
            }
        };
        int count = 0;
        for (auto& seed: points_) {
            if (seed.label != -1) continue;
            query(seed);
            if (neighbors_.size() < 3) {
                seed.label = -2;
                continue;
            }
            Eigen::AlignedBox2d box;
            queue_.clear();
            auto expand = [&]() {
                for (int j: neighbors_) {
                    auto& v = points_[j];
                    if (v.label >= 0) continue;
                    if (v.label == -1) queue_.push_back(j);
                    box.extend(v.p);
                    v.label = count;
                }
            };
            seed.label = count;
            box.extend(seed.p);
            expand();
            for (size_t k = 0; k < queue_.size(); ++k) {
                query(points_[queue_[k]]);
                if (neighbors_.size() >= 3) expand();
            }
            const double width = box.diagonal().norm();
            if (width < 0.5 * res || width > 0.8) continue;
            if (count == limit) return -1;
            auto& z = detections[count++];
            z.center = box.center();
            z.radius = 0.5 * width + 0.71 * res;
        }
        return count;
    }

    // 矩形匈牙利最小代价匹配：每条旧轨迹可选一个独立漏测列，不强配门外目标。
    auto assign(const std::array<Target, limit>& obs, int m) const -> std::array<int, limit> {
        constexpr int cols = 2 * limit + 1;
        std::array<std::array<double, cols>, limit + 1> cost {};
        for (int i = 1; i <= n_; ++i) {
            const auto& a = tracks_[i - 1].state;
            cost[i].fill(1.0);
            for (int j = 1; j <= m; ++j) {
                const auto& b = obs[j - 1];
                const double gate = 0.10 + 4 * a.missed;
                const double d = (a.center - b.center).norm();
                const double size = std::abs(a.radius - b.radius);
                cost[i][j] = d <= gate && size <= 0.24 ? 0.8 * d / gate + 0.75 * size : 10.;
            }
        }
        std::array<double, cols> u {}, v {};
        std::array<int, cols> row {}, prev {};
        for (int i = 1; i <= n_; ++i) {
            row[0] = i;
            int j = 0;
            std::array<double, cols> slack;
            slack.fill(1e6);
            std::array<bool, cols> used {};
            do {
                used[j] = true;
                int next = 0;
                double delta = 1e6;
                for (int k = 1; k <= m + n_; ++k) {
                    if (used[k]) continue;
                    const double c = cost[row[j]][k] - u[row[j]] - v[k];
                    if (c < slack[k]) {
                        slack[k] = c;
                        prev[k] = j;
                    }
                    if (slack[k] < delta) {
                        delta = slack[k];
                        next = k;
                    }
                }
                for (int k = 0; k <= m + n_; ++k) {
                    if (used[k]) {
                        u[row[k]] += delta;
                        v[k] -= delta;
                    } else slack[k] -= delta;
                }
                j = next;
            } while (row[j]);
            do {
                const int k = prev[j];
                row[j] = row[k];
                j = k;
            } while (j);
        }
        std::array<int, limit> result;
        result.fill(-1);
        for (int j = 1; j <= m; ++j)
            if (row[j]) result[row[j] - 1] = j - 1;
        return result;
    }

public:
    void reset() {
        n_ = 0;
        stamp_ = -1.;
    }

    auto update(std::span<const Eigen::Vector3f> hits, double res, double stamp, double rx) -> MotionFrame {
        const double dt = stamp - stamp_;
        if (hits.size() > 4096 || !std::isfinite(res) || res <= 0 || !std::isfinite(stamp) || stamp <= 0
            || !std::isfinite(rx) || (stamp_ >= 0 && (dt <= 0 || rx <= received_)))
        {
            reset();
            return {};
        }
        if (dt < 0.02 || dt > MotionFrame::fresh || rx - received_ > MotionFrame::fresh) n_ = 0;
        stamp_ = stamp;
        received_ = rx;
        std::array<Target, limit> obs;
        const int m = cluster(hits, res, obs);
        if (m < 0) {
            reset();
            return {};
        }
        int active = 0;
        for (int i = 0; i < n_; ++i) {
            auto& f = tracks_[i];
            f.predict(dt);
            if (f.state.missed > MotionFrame::fresh + 1e-9 || rx - f.last_rx > MotionFrame::fresh + 1e-9) continue;
            tracks_[active++] = f;
        }
        n_ = active;
        // 两个预测中心同时落入合并簇时禁止用同一质心校正其中一车，分开后按各自预测重关联。
        std::array<bool, limit> used {};
        for (int j = 0; j < m; ++j) {
            int inside = 0;
            for (int i = 0; i < n_; ++i) {
                const auto& f = tracks_[i];
                if (f.hits >= 3 && (f.state.center - obs[j].center).norm() <= obs[j].radius) ++inside;
            }
            if (inside >= 2) {
                used[j] = true;
                obs[j].radius = 10;
            }
        }
        const auto match = assign(obs, m);
        int kept = 0;
        for (int i = 0; i < n_; ++i) {
            auto& f = tracks_[i];
            const int j = match[i];
            if (j >= 0) {
                f.correct(obs[j], rx);
                used[j] = true;
            } else if (f.hits < 3) continue;
            tracks_[kept++] = f;
        }
        for (int j = 0; j < m; ++j) {
            if (used[j]) continue;
            if (kept == limit) {
                reset();
                return {};
            }
            if (serial_ == std::numeric_limits<int>::max()) serial_ = 0;
            obs[j].id = ++serial_;
            Filter f;
            f.state = obs[j];
            f.last_rx = rx;
            tracks_[kept++] = f;
        }
        n_ = kept;
        MotionFrame out;
        out.stamp = stamp;
        out.received = rx;
        out.count = n_;
        for (int i = 0; i < n_; ++i)
            out.targets[i] = tracks_[i].state;
        return out;
    }
};

} // namespace ma_map
