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
        last_.count = 0;
    }

    template<class Map>
    void observe_map(const Map& map, double stamp, double received) {
        const auto rev = map.copy_dynamic_hits(hits_);
        if (rev == revision_) {
            reset();
            return;
        }
        revision_ = rev;
        const auto next = tracker_.update(hits_, map.get_config().grid_map_resolution, stamp, received);
        std::lock_guard lock(mutex_);
        last_ = next;
    }

    template<class Now>
    auto snapshot(Now read_now) -> ma_map::MotionFrame {
        std::lock_guard lock(mutex_);
        if (!last_.valid(read_now())) last_.count = 0;
        return last_;
    }

    static auto minimum_gap(
        const ma_map::MotionFrame& motion,
        std::span<const Eigen::Vector4d> states,
        double dt,
        double now,
        double clearance
    ) -> double {
        double gap = std::numeric_limits<double>::infinity();
        if (!motion.count || !std::isfinite(dt) || dt <= 0) return gap;
        for (size_t k = 1; k < states.size() && (k - 1) * dt < motion.horizon; ++k) {
            gap = std::min(
                gap,
                motion.gap(states[k - 1].head<2>(), states[k].head<2>(), (k - 1) * dt, k * dt, now, clearance)
            );
        }
        return gap;
    }

    static auto braking_conflict(
        const ma_map::MotionFrame& motion,
        const Eigen::Vector2d& pos,
        const Eigen::Vector2d& measured,
        const Eigen::Vector2d& command,
        double step,
        double decel,
        double now,
        double clearance
    ) -> bool {
        if (!motion.valid(now)) return false;
        if (motion.gap(pos, pos + step * command, 0, step, now, clearance) <= 0) return true;
        const double speed = measured.norm();
        if (speed <= 0.1 || !(decel > 0)) return false;
        const double stop = speed / decel;
        Eigen::Vector2d prev = pos;
        for (double t = 0; t < std::min(motion.horizon, step + stop); t += 0.025) {
            const double end = std::min(t + 0.025, step + stop);
            const double braking = std::max(0., end - step);
            const Eigen::Vector2d next = pos + (end - 0.5 * braking * braking / stop) * measured;
            if (motion.gap(prev, next, t, end, now, clearance) <= 0) return true;
            prev = next;
        }
        return false;
    }
};

} // namespace planner
