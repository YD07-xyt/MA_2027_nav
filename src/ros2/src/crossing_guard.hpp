#pragma once

#include "map/perception/dynamic_tracker.hpp"
#include <mutex>

namespace planner {

// 地图组独占 tracker 和 hits；规划、控制只在锁内复制小型快照，不等待点云聚类。
class CrossingGuard {
    ma_map::DynamicTracker tracker_;
    std::vector<Eigen::Vector3f> hits_;
    std::uint64_t revision_ = 0;
    std::mutex mutex_;
    ma_map::MotionFrame last_;
    // 最近一帧的已确认命中可能不足以聚类。仅为盲侧控制保留两侧各一个点，不注入航迹。
    std::array<Eigen::Vector2d, 2> corners_;

public:
    void reset() {
        tracker_.reset();
        std::lock_guard lock(mutex_);
        last_ = {};
    }

    // 只有容量不足返回 false；重复版本仍只作废预测，不伪报容量异常。
    template<class Map>
    bool observe_map(
        const Map& map,
        double stamp,
        double received,
        const Eigen::Vector2d& pos = Eigen::Vector2d::Zero(),
        const Eigen::Vector2d& blind = Eigen::Vector2d::Zero()
    ) {
        const auto rev = map.copy_dynamic_hits(hits_);
        if (rev == revision_) {
            reset();
            return true;
        }
        revision_ = rev;
        const auto next = tracker_.update(hits_, map.get_config().grid_map_resolution, stamp, received);
        std::array<Eigen::Vector2d, 2> corners;
        corners.fill(Eigen::Vector2d::Constant(std::numeric_limits<double>::infinity()));
        if (next.stamp > 0. && blind.squaredNorm() > 1.) {
            const Eigen::Vector2d axis = blind.normalized(), side(-axis.y(), axis.x());
            for (const auto& hit: hits_) {
                const Eigen::Vector2d point = hit.head<2>().cast<double>();
                const Eigen::Vector2d delta = point - pos;
                if (delta.dot(axis) <= 0. || delta.squaredNorm() > 1.5 * 1.5) continue;
                auto& nearest = corners[delta.dot(side) > 0.];
                if (delta.squaredNorm() < (nearest - pos).squaredNorm()) nearest = point;
            }
        }
        std::lock_guard lock(mutex_);
        last_ = next;
        corners_ = corners;
        return !next.overloaded;
    }

    template<class Now>
    auto snapshot(Now read_now, std::array<Eigen::Vector2d, 2>* corners = nullptr) -> ma_map::MotionFrame {
        std::lock_guard lock(mutex_);
        const double now = read_now();
        if (!last_.valid(now)) last_.count = 0;
        if (corners) {
            if (last_.stamp > 0. && now >= last_.received && now - last_.received <= last_.fresh) *corners = corners_;
            else corners->fill(Eigen::Vector2d::Constant(std::numeric_limits<double>::infinity()));
        }
        return last_;
    }
};

} // namespace planner
