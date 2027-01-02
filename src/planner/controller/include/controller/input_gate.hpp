#pragma once

#include "utils/clock.hpp"

#include <cmath>
#include <cstdint>
#include <mutex>
#include <utility>

namespace control {

// 里程计输入有效性（纯 C++，无 ROS 依赖）：
// 位置/速度各分量必须有限；四元数各分量有限且范数非零（调用方消费前归一化）。
inline auto is_valid_quaternion(double x, double y, double z, double w) -> bool {
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || !std::isfinite(w)) {
        return false;
    }
    const double norm_sq = x * x + y * y + z * z + w * w;
    return std::isfinite(norm_sq) && norm_sq > 1e-12;
}

inline auto is_valid_odom_pose(double px, double py, double pz, double qx, double qy, double qz, double qw) -> bool {
    return std::isfinite(px) && std::isfinite(py) && std::isfinite(pz) && is_valid_quaternion(qx, qy, qz, qw);
}

inline auto is_valid_odom_twist(double lx, double ly, double lz, double ax, double ay, double az) -> bool {
    return std::isfinite(lx) && std::isfinite(ly) && std::isfinite(lz) && std::isfinite(ax) && std::isfinite(ay)
        && std::isfinite(az);
}

// 一次原子输入快照：新鲜度、恢复锁存、失效 epoch 与回拨补偿后的单调时钟。
struct InputSnapshot {
    bool control_odom_fresh = true;
    bool cloud_fresh = true;
    bool fresh = true;
    bool recovery_required = false;
    bool clock_rollback = false;
    uint64_t stale_epoch = 0;
    uint64_t rollback_epoch = 0;
    double now_sec = 0.0;
};

struct ClockObservation {
    double now_sec = 0.0;
    uint64_t rollback_epoch = 0;
    bool rollback = false;
};

enum class PlanCommitResult {
    Accepted,
    Rejected,
    Expired,
};

// 可选输入超时门控：内部持锁读取注入时钟，避免不同线程预取时间顺序导致误判。
// - 两项超时独立启用，单位秒，<= 0 或非有限值表示关闭（配置层已拒绝非法值）；
// - 未收到、超时、时钟倒退或回拨后尚未收到新有效输入均判为不新鲜；
// - 时钟回拨通过偏移保持有效时钟单调连续：回拨不缩短已流逝时间、不延长超时/任务截止；
// - 任一启用输入不新鲜会置位 recovery_required 并递增 stale_epoch，只有
//   commit_new_plan() 在同一临界区按预期 epoch、新鲜度和截止时间复核通过后才清除恢复锁存。
class InputGate {
public:
    InputGate() = default;
    InputGate(double control_odom_timeout_sec, double cloud_timeout_sec) {
        configure(control_odom_timeout_sec, cloud_timeout_sec);
    }

    auto set_clock(utils::Clock clock) -> void {
        std::lock_guard<std::mutex> lock(mtx_);
        clock_ = clock;
        reset_time_locked();
        reset_inputs_locked();
        recovery_required_ = false;
        stale_epoch_ = 0;
        rollback_epoch_ = 0;
    }

    auto configure(double control_odom_timeout_sec, double cloud_timeout_sec) -> void {
        std::lock_guard<std::mutex> lock(mtx_);
        odom_timeout_ = normalize_timeout(control_odom_timeout_sec);
        cloud_timeout_ = normalize_timeout(cloud_timeout_sec);
        odom_enabled_ = odom_timeout_ > 0.0;
        cloud_enabled_ = cloud_timeout_ > 0.0;
        reset_inputs_locked();
        recovery_required_ = false;
        stale_epoch_ = 0;
        rollback_epoch_ = 0;
    }

    auto on_control_odom() -> ClockObservation {
        std::lock_guard<std::mutex> lock(mtx_);
        const auto [now, rollback] = advance_time_locked();
        bool noted = false;
        if (rollback) {
            noted = mark_rollback_inputs_locked();
        }
        if (odom_enabled_ && has_odom_ && !fresh_locked(true, odom_timeout_, has_odom_, odom_recv_sec_, false, now)) {
            if (!noted) {
                note_stale_locked();
            }
        }
        has_odom_ = true;
        odom_recv_sec_ = now;
        odom_needs_refresh_ = false;
        return ClockObservation {now, rollback_epoch_, rollback};
    }

    // 超限与正常空视野不同。即使关闭超时也立即撤销旧执行权，健康帧只解除输入阻塞，仍须新规划。
    auto on_capacity_exceeded() -> void {
        std::lock_guard<std::mutex> lock(mtx_);
        if (!overloaded_) note_stale_locked();
        overloaded_ = true;
    }

    auto on_cloud() -> ClockObservation {
        std::lock_guard<std::mutex> lock(mtx_);
        const auto [now, rollback] = advance_time_locked();
        bool noted = false;
        if (rollback) {
            noted = mark_rollback_inputs_locked();
        }
        if (cloud_enabled_ && has_cloud_
            && !fresh_locked(true, cloud_timeout_, has_cloud_, cloud_recv_sec_, false, now))
        {
            if (!noted) {
                note_stale_locked();
            }
        }
        overloaded_ = false;
        has_cloud_ = true;
        cloud_recv_sec_ = now;
        cloud_needs_refresh_ = false;
        return ClockObservation {now, rollback_epoch_, rollback};
    }

    // 观测注入时钟并返回回拨代次：供地图组在回拨后隔离旧建图 odom 配对。
    auto observe_clock() -> ClockObservation {
        std::lock_guard<std::mutex> lock(mtx_);
        const auto [now, rollback] = advance_time_locked();
        if (rollback) {
            (void)mark_rollback_inputs_locked();
        }
        return ClockObservation {now, rollback_epoch_, rollback};
    }

    // 一次锁内捕获时钟、新鲜度、恢复锁存、失效 epoch 与有效时钟。
    auto snapshot() -> InputSnapshot {
        std::lock_guard<std::mutex> lock(mtx_);
        const auto [now, rollback] = advance_time_locked();
        bool noted = false;
        if (rollback) {
            noted = mark_rollback_inputs_locked();
        }
        const bool odom_fresh =
            fresh_locked(odom_enabled_, odom_timeout_, has_odom_, odom_recv_sec_, odom_needs_refresh_, now);
        const bool cloud_fresh =
            fresh_locked(cloud_enabled_, cloud_timeout_, has_cloud_, cloud_recv_sec_, cloud_needs_refresh_, now);
        const bool fresh = odom_fresh && cloud_fresh && !overloaded_;
        const bool any_enabled = odom_enabled_ || cloud_enabled_;
        if (any_enabled && !fresh && !noted) {
            note_stale_locked();
        }
        InputSnapshot out;
        out.control_odom_fresh = odom_fresh;
        out.cloud_fresh = cloud_fresh && !overloaded_;
        out.fresh = fresh;
        out.recovery_required = recovery_required_;
        out.clock_rollback = rollback && any_enabled;
        out.stale_epoch = stale_epoch_;
        out.rollback_epoch = rollback_epoch_;
        out.now_sec = now;
        return out;
    }

    // 更新并返回回拨补偿后的单调有效时钟；超时启用时同时检测回拨失效。
    auto clock_now_sec() -> double {
        std::lock_guard<std::mutex> lock(mtx_);
        const auto [now, rollback] = advance_time_locked();
        if (rollback) {
            (void)mark_rollback_inputs_locked();
        }
        return now;
    }

    auto timeouts_enabled() const -> bool {
        std::lock_guard<std::mutex> lock(mtx_);
        return odom_enabled_ || cloud_enabled_;
    }

    // 规划交接：同一临界区内复核新鲜度、预期失效 epoch 与任务截止时间，仅在 Accepted 时清除恢复锁存。
    auto commit_new_plan(uint64_t expected_epoch, double deadline_sec) -> PlanCommitResult {
        std::lock_guard<std::mutex> lock(mtx_);
        const auto [now, rollback] = advance_time_locked();
        bool noted = false;
        if (rollback) {
            noted = mark_rollback_inputs_locked();
        }
        const bool odom_fresh =
            fresh_locked(odom_enabled_, odom_timeout_, has_odom_, odom_recv_sec_, odom_needs_refresh_, now);
        const bool cloud_fresh =
            fresh_locked(cloud_enabled_, cloud_timeout_, has_cloud_, cloud_recv_sec_, cloud_needs_refresh_, now);
        if (overloaded_ || !(odom_fresh && cloud_fresh)) {
            if ((odom_enabled_ || cloud_enabled_) && !noted) {
                note_stale_locked();
            }
            return PlanCommitResult::Rejected;
        }
        if (stale_epoch_ != expected_epoch) {
            return PlanCommitResult::Rejected;
        }
        if (!(now < deadline_sec)) {
            return PlanCommitResult::Expired;
        }
        recovery_required_ = false;
        return PlanCommitResult::Accepted;
    }

private:
    auto reset_time_locked() -> void {
        time_initialized_ = false;
        last_raw_sec_ = 0.0;
        effective_offset_sec_ = 0.0;
        effective_now_sec_ = 0.0;
    }

    auto reset_inputs_locked() -> void {
        has_odom_ = false;
        odom_recv_sec_ = 0.0;
        odom_needs_refresh_ = false;
        has_cloud_ = false;
        cloud_recv_sec_ = 0.0;
        overloaded_ = false;
        cloud_needs_refresh_ = false;
    }

    auto note_stale_locked() -> void {
        recovery_required_ = true;
        ++stale_epoch_;
    }

    auto mark_rollback_inputs_locked() -> bool {
        if (!(odom_enabled_ || cloud_enabled_)) {
            return false;
        }
        if (odom_enabled_) {
            odom_needs_refresh_ = true;
        }
        if (cloud_enabled_) {
            cloud_needs_refresh_ = true;
        }
        note_stale_locked();
        return true;
    }

    // 在持锁状态下读取注入时钟：回拨时通过偏移保持有效时钟单调连续（不倒退、不跳变延长计时）。
    auto advance_time_locked() -> std::pair<double, bool> {
        const double raw = clock_.nowSec();
        if (!std::isfinite(raw)) {
            ++rollback_epoch_;
            return {effective_now_sec_, true};
        }
        if (!time_initialized_) {
            time_initialized_ = true;
            last_raw_sec_ = raw;
            effective_offset_sec_ = 0.0;
            effective_now_sec_ = raw;
            return {effective_now_sec_, false};
        }
        if (raw < last_raw_sec_) {
            effective_offset_sec_ += (last_raw_sec_ - raw);
            last_raw_sec_ = raw;
            effective_now_sec_ = raw + effective_offset_sec_;
            ++rollback_epoch_;
            return {effective_now_sec_, true};
        }
        last_raw_sec_ = raw;
        effective_now_sec_ = raw + effective_offset_sec_;
        return {effective_now_sec_, false};
    }

    static auto normalize_timeout(double timeout_sec) -> double {
        return (std::isfinite(timeout_sec) && timeout_sec > 0.0) ? timeout_sec : 0.0;
    }

    static auto
    fresh_locked(bool enabled, double timeout_sec, bool has_value, double recv_sec, bool needs_refresh, double now_sec)
        -> bool {
        if (!enabled) {
            return true;
        }
        if (!has_value || needs_refresh || !std::isfinite(now_sec) || !std::isfinite(recv_sec)) {
            return false;
        }
        const double age = now_sec - recv_sec;
        if (!std::isfinite(age) || age < 0.0) {
            return false;
        }
        return age <= timeout_sec;
    }

    mutable std::mutex mtx_;
    utils::Clock clock_ = utils::Clock::steady();
    bool time_initialized_ = false;
    double last_raw_sec_ = 0.0;
    double effective_offset_sec_ = 0.0;
    double effective_now_sec_ = 0.0;
    bool odom_enabled_ = false;
    double odom_timeout_ = 0.0;
    bool has_odom_ = false;
    double odom_recv_sec_ = 0.0;
    bool odom_needs_refresh_ = false;
    bool cloud_enabled_ = false;
    bool overloaded_ = false;
    double cloud_timeout_ = 0.0;
    bool has_cloud_ = false;
    double cloud_recv_sec_ = 0.0;
    bool cloud_needs_refresh_ = false;
    bool recovery_required_ = false;
    uint64_t stale_epoch_ = 0;
    uint64_t rollback_epoch_ = 0;
};

} // namespace control
