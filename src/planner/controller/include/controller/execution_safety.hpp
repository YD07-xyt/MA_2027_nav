#pragma once

#include "map/core/grid_map.hpp"
#include "map/perception/motion.hpp"
#include <span>

namespace control {

// 只读借用同一地图快照。初始贴墙/轻微越界时只允许净空单调恢复，进入安全带后不得倒退。
inline bool segment_blocked(
    const grid_map::GridMap& map,
    const Eigen::Vector2d& from,
    const Eigen::Vector2d& to,
    double margin,
    double& required
) {
    const Eigen::Vector2d delta = to - from;
    const double count = std::ceil(delta.norm() / (0.5 * map.getResolution()));
    if (!std::isfinite(count) || count > 1024) return true;
    const int n = std::max(1, static_cast<int>(count));
    for (int j = 1; j <= n; ++j) {
        const Eigen::Vector2d p = from + (static_cast<double>(j) / n) * delta;
        if (required < 0 && !map.isInsideMap(p)) {
            const double d = map.getDistance(p);
            if (d < required - 1e-6) return true;
            required = std::max(required, d);
        } else {
            if (map.isCollision(p, required - 1e-6)) return true;
            if (required < margin) required = std::max(required, std::min(margin, map.getDistance(p)));
        }
    }
    return false;
}

inline bool prediction_blocked(const grid_map::GridMap& map, std::span<const Eigen::Vector4d> states, double margin) {
    if (states.size() < 2) return true;
    double required = std::min(map.getDistance(states.front().head<2>()), margin);
    for (size_t i = 1; i < states.size(); ++i) {
        if (segment_blocked(map, states[i - 1].head<2>(), states[i].head<2>(), margin, required)) return true;
    }
    return false;
}

// MPC 预测之外还要独立检查：门禁后的实发方向，以及底盘按实测速率滑行一步再制动到零的整段。
// 速度为世界系 m/s，step 为 s，decel 为已按底盘能力夹紧的 m/s²。静态检查不截断到预测时域。
inline bool braking_blocked(
    const grid_map::GridMap& map,
    const Eigen::Vector2d& pos,
    const Eigen::Vector2d& measured,
    const Eigen::Vector2d& command,
    double step,
    double decel,
    double margin
) {
    if (!(decel > 0 && step > 0) || !pos.allFinite()) return true;
    for (const auto* v: {&command, &measured}) {
        const Eigen::Vector2d end = pos + (step + 0.5 * v->norm() / decel) * *v;
        double required = std::min(map.getDistance(pos), margin);
        if (segment_blocked(map, pos, end, margin, required)) return true;
    }
    return false;
}

inline double minimum_gap(
    const ma_map::MotionFrame& motion,
    std::span<const Eigen::Vector4d> states,
    double dt,
    double now,
    double clearance
) {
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

inline bool braking_conflict(
    const ma_map::MotionFrame& motion,
    const Eigen::Vector2d& pos,
    const Eigen::Vector2d& measured,
    const Eigen::Vector2d& command,
    double step,
    double decel,
    double now,
    double clearance
) {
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

// 控制线程独占。仅累计运动请求时间；短暂换轨冻结证据，持续等待、门禁或输入中断清空证据。
class ProgressGuard {
    Eigen::Vector2d anchor_ = Eigen::Vector2d::Zero();
    Eigen::Vector2d stalled_at_ = Eigen::Vector2d::Zero();
    double elapsed_ = 0;
    double paused_ = 0;
    uint64_t task_ = 0;
    int retries_ = 0;

public:
    void pause(double dt = .2) {
        paused_ += std::clamp(dt, 0., .2);
        if (paused_ >= .2) elapsed_ = 0;
    }

    // 0 正常，1/2 请求两侧绕行，3 停车等任务截止；新任务或实际脱困后重置。
    int update(uint64_t task, const Eigen::Vector2d& pos, double speed_cmd, double dt) {
        // 原地摆动能跨过单次进展阈值。离开首次受阻区域前，不因此重新发放两次绕行机会。
        const bool reset = task != task_ || (retries_ && (pos - stalled_at_).norm() >= .3);
        if (reset || (pos - anchor_).norm() >= .08) {
            task_ = task;
            if (reset) retries_ = 0;
            anchor_ = pos;
            elapsed_ = 0;
        }
        if (retries_ >= 3) return 3;
        if (speed_cmd < 0.08) {
            pause(dt);
            return 0;
        }
        paused_ = 0;
        elapsed_ += std::clamp(dt, 0., .05);
        if (elapsed_ < 1.) return 0;
        elapsed_ = 0;
        if (!retries_) stalled_at_ = pos;
        return ++retries_;
    }
};

} // namespace control
