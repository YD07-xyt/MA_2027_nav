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

public:
    void reset() {
        tracker_.reset();
        std::lock_guard lock(mutex_);
        last_ = {};
    }

    // 只有容量不足返回 false；重复版本仍只作废预测，不伪报容量异常。
    template<class Map>
    bool observe_map(const Map& map, double stamp, double received) {
        const auto rev = map.copy_dynamic_hits(hits_);
        if (rev == revision_) {
            reset();
            return true;
        }
        revision_ = rev;
        const auto next = tracker_.update(hits_, map.get_config().grid_map_resolution, stamp, received);
        std::lock_guard lock(mutex_);
        last_ = next;
        return !next.overloaded;
    }

    template<class Now>
    auto snapshot(Now read_now) -> ma_map::MotionFrame {
        std::lock_guard lock(mutex_);
        const double now = read_now();
        if (!last_.valid(now)) last_.count = 0;
        return last_;
    }
};

} // namespace planner
