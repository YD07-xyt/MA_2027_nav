#include "replan/fsm_replanner.h"

#include "path_planning/detail/clear_snap_segment.hpp"
#include "path_planning/path_planning.hpp"
#include "traj_optimize/grid_map_esdf.hpp"
#include "traj_optimize/ma_spline_opt/traj_optimizer.h"
#include "utils/expected.hpp"
#include "utils/logger.hpp"
#include "utils/type_utils.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <optional>
#include <span>
#include <utility>
#include <vector>

namespace replan {

namespace {

    struct TrajProjection {
        double t = 0.0;
        double dist = 0.0;
    };

    inline auto state_xy(const utils::RobotState& s) -> Eigen::Vector2d {
        return s.p.head<2>();
    }

    inline auto is_traj_valid(const ma_spline_opt::MAsplineOutput& out) -> bool {
        return out.success && out.trajectory.isValid();
    }

    inline auto brake_pos(const ma_spline_opt::BrakeSegment& b, double t) -> Eigen::Vector2d {
        return b.p0 + b.v0 * t + 0.5 * b.acc * t * t;
    }

    // 起点本身贴墙时将刹车净空阈值降至起点净空的 0.85 倍（夹紧非负），避免刚生成即自触发重规划或误判撞墙。
    inline auto
    brake_clearance_threshold(const Eigen::Vector2d& p, const grid_map::GridMap& grid_map, double base_thr) -> double {
        return grid_map.isInsideMap(p) ? std::min(base_thr, std::max(0.0, 0.85 * grid_map.getDistance(p))) : base_thr;
    }

    // 统一执行轨迹（刹车段 + 五次样条）局部时间采样器，复用轻量级分段 Sampler 避免重复二分。
    struct ExecTrajSampler {
        const ma_spline_opt::BrakeSegment& brake;
        double start_t = 0.0;
        double spline_dur = 0.0;
        decltype(std::declval<const ma_spline_opt::MAsplineOutput&>().trajectory.makeSampler<0>()) sampler;

        explicit ExecTrajSampler(const ma_spline_opt::MAsplineOutput& out):
            brake(out.brake),
            start_t(out.trajectory.startTime()),
            spline_dur(out.trajectory.duration()),
            sampler(out.trajectory.makeSampler<0>()) {}

        [[nodiscard]] auto sample_spline(double t_local) -> Eigen::Vector2d {
            const double ts = start_t + std::clamp(t_local - brake.duration, 0.0, spline_dur);
            return sampler.evaluate(ts).head<2>();
        }

        [[nodiscard]] auto sample(double t_local) -> Eigen::Vector2d {
            const double t = std::max(0.0, t_local);
            return (t < brake.duration) ? brake_pos(brake, t) : sample_spline(t);
        }
    };

    // 查询窗口始于投影进度，末段不足一秒时按停在终点处理。轨迹采样包含已有刹车段。
    struct Encounter {
        double gap = std::numeric_limits<double>::infinity();
        double time = 0;
        Eigen::Vector2d point = Eigen::Vector2d::Zero();
        double first_conflict = std::numeric_limits<double>::infinity();
    };
    auto closest_encounter(
        const ma_spline_opt::MAsplineOutput& out,
        double from,
        const ma_map::MotionFrame& motion,
        double now,
        double clearance
    ) -> Encounter {
        Encounter result;
        ExecTrajSampler sampler(out);
        Eigen::Vector2d prev = sampler.sample(from);
        constexpr double dt = 0.025;
        for (int k = 1; (k - 1) * dt < motion.horizon; ++k) {
            const Eigen::Vector2d p = sampler.sample(from + k * dt);
            const double gap = motion.gap(prev, p, (k - 1) * dt, k * dt, now, clearance);
            if (gap <= 0) result.first_conflict = std::min(result.first_conflict, (k - 1) * dt);
            if (gap < result.gap) result = {gap, k * dt, p, result.first_conflict};
            prev = p;
        }
        return result;
    }

    // 点到线段 [a, b] 的最短距离。
    auto
    point_to_segment_dist(const Eigen::Vector2d& pos, const Eigen::Vector2d& a, const Eigen::Vector2d& b) -> double {
        const Eigen::Vector2d ab = b - a;
        const double len2 = ab.squaredNorm();
        const double t = (len2 > 1e-12) ? std::clamp((pos - a).dot(ab) / len2, 0.0, 1.0) : 0.0;
        return (pos - (a + t * ab)).norm();
    }

    // 求机器人在执行轨迹（刹车段 + 样条）上的当前局部时间游标与横向距离：
    // - 有刹车段且仍在刹车时长内：游标与控制器一致按经过时间推进，距离取到直线刹车段的最短距离；
    // - 样条段内：先在 hint_t 附近局部搜索防自交/折返误跳，若局部误差超过回退阈值再全样条段兜底。
    auto project_on_trajectory(
        const ma_spline_opt::MAsplineOutput& out,
        const Eigen::Vector2d& pos,
        double elapsed,
        double hint_t,
        double res,
        double local_fallback_dist
    ) -> TrajProjection {
        const double dur = ma_spline_opt::total_duration(out);
        const double brake_T = out.brake.duration;
        if (brake_T > 0.0 && elapsed < brake_T) {
            return {std::max(0.0, elapsed), point_to_segment_dist(pos, out.brake.p0, brake_pos(out.brake, brake_T))};
        }

        const double step = std::max(res, 1e-3);
        const double anchor = std::clamp(hint_t, brake_T, dur);
        const double t_lo = std::max(brake_T, anchor - 0.2);
        const double t_hi = std::min(dur, anchor + 1.5);

        ExecTrajSampler sampler(out);
        double best_t = anchor;
        double best_d2 = (sampler.sample_spline(anchor) - pos).squaredNorm();
        auto scan_range = [&](double lo, double hi) {
            for (double t = lo;; t = std::min(t + step, hi)) {
                const double d2 = (sampler.sample_spline(t) - pos).squaredNorm();
                if (d2 < best_d2) {
                    best_d2 = d2;
                    best_t = t;
                }
                if (t >= hi - 1e-9) {
                    break;
                }
            }
        };

        scan_range(t_lo, t_hi);
        if (best_d2 > local_fallback_dist * local_fallback_dist && (t_lo > brake_T + 1e-9 || t_hi < dur - 1e-9)) {
            scan_range(brake_T, dur);
        }
        return {best_t, std::sqrt(best_d2)};
    }

    // 比较原始目标点列是否发生变化（任一点 xy 超 goal_deviation 或长度变化）
    auto goals_sequence_changed(
        std::span<const utils::RobotState> old_goals,
        std::span<const utils::RobotState> new_goals,
        const Eigen::Vector2d& threshold
    ) -> bool {
        if (old_goals.size() != new_goals.size()) {
            return true;
        }
        for (size_t i = 0; i < old_goals.size(); ++i) {
            if (std::abs(old_goals[i].p.x() - new_goals[i].p.x()) > threshold.x()
                || std::abs(old_goals[i].p.y() - new_goals[i].p.y()) > threshold.y())
            {
                return true;
            }
        }
        return false;
    }

    // 过滤间距过小的冗余相邻中间途径点，始终严格保留最终目标点。
    auto filter_redundant_via_points(std::span<const utils::RobotState> goals, double min_spacing)
        -> std::vector<utils::RobotState> {
        if (goals.size() <= 1 || min_spacing <= 0.0) {
            return {goals.begin(), goals.end()};
        }
        std::vector<utils::RobotState> filtered;
        filtered.reserve(goals.size());
        for (size_t i = 0; i + 1 < goals.size(); ++i) {
            if (filtered.empty() || (state_xy(goals[i]) - state_xy(filtered.back())).norm() >= min_spacing) {
                filtered.push_back(goals[i]);
            }
        }
        const Eigen::Vector2d final_xy = state_xy(goals.back());
        while (!filtered.empty() && (final_xy - state_xy(filtered.back())).norm() < min_spacing) {
            filtered.pop_back();
        }
        filtered.push_back(goals.back());
        return filtered;
    }

    template<typename Fn>
    auto for_each_traj_step(ExecTrajSampler& sampler, double t_begin, double t_end, double dt, Fn&& on_seg) -> bool {
        if (t_end < t_begin - 1e-9) {
            return false;
        }
        Eigen::Vector2d prev = sampler.sample(t_begin);
        if (on_seg(prev, prev, true)) {
            return true;
        }
        for (double t = t_begin; t < t_end - 1e-9;) {
            t = std::min(t + dt, t_end);
            const Eigen::Vector2d cur = sampler.sample(t);
            if (on_seg(prev, cur, false)) {
                return true;
            }
            prev = cur;
        }
        return false;
    }

    // 估算执行轨迹自局部时刻 t_from 至末端的剩余弧长（m），用于滑动视野滚动延伸判定。
    auto remaining_arc_length(const ma_spline_opt::MAsplineOutput& out, double t_from) -> double {
        const double dur = ma_spline_opt::total_duration(out);
        const double t_start = std::clamp(t_from, 0.0, dur);
        if (t_start >= dur - 1e-6) {
            return 0.0;
        }
        ExecTrajSampler sampler(out);
        double length = 0.0;
        for_each_traj_step(
            sampler,
            t_start,
            dur,
            0.05,
            [&](const Eigen::Vector2d& a, const Eigen::Vector2d& b, bool first) {
                if (!first) {
                    length += (b - a).norm();
                }
                return false;
            }
        );
        return length;
    }

    auto path_first_dir(const std::vector<Eigen::Vector2d>& opt_path) -> Eigen::Vector2d {
        if (opt_path.size() >= 2) {
            const Eigen::Vector2d seg = opt_path[1] - opt_path[0];
            if (seg.norm() > 1e-6) {
                return seg.normalized();
            }
        }
        return Eigen::Vector2d::Zero();
    }

    // 统一入口输入校验（地图空指针、目标数量、有限值及导航模式越界/起点可恢复距离检查）。
    auto validate_plan_inputs(
        std::span<const utils::RobotState> goals,
        const Eigen::Vector2d& current_xy,
        const grid_map::GridMap* grid_map,
        const FsmReplan::ReplanParam& rp
    ) -> bool {
        if (grid_map == nullptr) {
            logger::warn(logger::fsm_replan, "grid_map snapshot is null");
            return false;
        }
        const int max_waypoints = std::max(1, rp.max_waypoints);
        if (goals.empty() || static_cast<int>(goals.size()) > max_waypoints) {
            logger::warn(
                logger::fsm_replan,
                "Reject goals sequence with invalid size {} (allowed 1..{})",
                goals.size(),
                max_waypoints
            );
            return false;
        }
        if (!current_xy.allFinite()) {
            logger::warn(logger::fsm_replan, "Reject non-finite start pose");
            return false;
        }
        const bool oob_occupied = (grid_map->outOfBoundsPolicy() == grid_map::OutOfBoundsPolicy::OCCUPIED);
        for (size_t i = 0; i < goals.size(); ++i) {
            const Eigen::Vector2d g_xy = state_xy(goals[i]);
            if (!g_xy.allFinite()) {
                logger::warn(logger::fsm_replan, "Reject non-finite goal pose at index {}", i);
                return false;
            }
            if (oob_occupied && !grid_map->isInsideMap(g_xy)) {
                logger::warn(
                    logger::fsm_replan,
                    "Reject out-of-bounds goal[{}] ({:.2f}, {:.2f}) in navigation mode",
                    i,
                    g_xy.x(),
                    g_xy.y()
                );
                return false;
            }
        }
        // 导航模式允许轻微越界的起点沿虚拟墙向内恢复（<= start_oob_recover_dist），
        // 越界过深时直接拒收，避免在定位异常期间覆盖状态与在途轨迹。
        if (oob_occupied && !grid_map->isInsideMap(current_xy)) {
            const double oob_dist = -std::min(0.0, grid_map->getDistance(current_xy));
            const double max_recover = std::max(0.0, rp.start_oob_recover_dist);
            if (oob_dist > max_recover + 1e-9) {
                logger::warn(
                    logger::fsm_replan,
                    "Reject start ({:.2f}, {:.2f}): out of navigation map by {:.3f}m > start_oob_recover_dist ({:.3f}m)",
                    current_xy.x(),
                    current_xy.y(),
                    oob_dist,
                    max_recover
                );
                return false;
            }
        }
        return true;
    }

} // namespace

class FsmReplan::Impl {
public:
    Impl() {
        path_planning.set_use_jps(planner_config_.path_planning_params.use_jps);
    }

    auto plan_goals(
        std::span<const utils::RobotState> goals,
        const utils::RobotState& current_pose,
        grid_map::GridMap::ConstPtr grid_map,
        const std::function<void()>& on_collision = {},
        const ma_map::MotionFrame* motion = nullptr
    ) -> path;
    auto set_param(const PlannerConfig& planner_config) -> void;
    auto set_clock(utils::Clock clock) -> void;
    auto request_replan(int detour = 0) -> void;
    auto reset_task() -> void;
    path_planning::PathPlanning path_planning;
    ma_spline_opt::MaSplineTrajectoryOptimizer<minco_opt::GridMapESDF> ma_opt_;

private:
    // 内部重规划状态机状态（失败进入 RETRY_PENDING，下一次调用继续尝试）
    enum class State {
        IDLE, // 初始态，尚未生成有效轨迹，收到请求必触发首次规划
        PLANNING, // 规划执行中（单次 plan() 同步执行前端搜索与后端优化时的瞬态）
        MONITORING, // 监控态，持有已提交轨迹，仅检测目标变化/碰撞/横向偏离，无异常则复用旧轨迹
        RETRY_PENDING, // 待重试态，上次规划或优化失败（保留旧轨迹），下一次 plan() 强制重新尝试
    };
    // 驱动内部状态机迁移的事件
    enum class Event {
        START, // 满足重规划条件，开始一次完整规划（IDLE/MONITORING/RETRY_PENDING -> PLANNING）
        PLAN_SUCCEEDED, // 前端搜索与样条优化均成功并提交新轨迹（PLANNING -> MONITORING）
        PLAN_FAILED, // 前端搜索或样条优化失败，保留旧轨迹（PLANNING -> RETRY_PENDING）
        GOAL_REACHED, // 当前位姿已进入 goal_reached_radius，直接结束本次规划（-> MONITORING）
        KEEP_MONITORING, // 未触发任何重规划条件，继续沿用当前已提交轨迹（-> MONITORING）
    };

    State state_ = State::IDLE;
    PlannerConfig planner_config_;
    std::vector<utils::RobotState> old_goals_; // 已提交任务的原始输入点列（用于变更检测）
    std::vector<utils::RobotState> working_goals_; // 已过滤冗余相邻中间点的工作点列（末尾必为最终点）
    size_t working_active_idx_ = 0; // 当前待通过工作点索引
    std::vector<size_t> window_via_goal_indices_; // 当前样条每个 via_anchor_times 对应的 working_goals_ 索引
    bool window_includes_final_ = true; // 当前样条末端是否已覆盖最终点
    ResultPath result_;
    utils::Clock clock_ = utils::Clock::steady();
    std::optional<double> last_trajectory_time_sec_; ///< 上一条轨迹的提交时刻（秒，跟随 clock_，刹车段按时间推进用）
    double last_monitor_t_ = 0.0; ///< 当前已提交执行轨迹上的监控进度游标（秒）
    int detour_ = 0;
    double retry_after_ = 0;
    std::optional<Eigen::Vector2d> blocked_goal_;
    int blocked_retries_ = 0;
    bool yielding_ = false; // 临时侧让停车轨迹，解除占用后必须切回原目标
    std::optional<double> retreat_since_;
    struct Pass {
        Eigen::Vector2d point, axis, origin, last_center;
        int id;
        double seen;
    };
    std::optional<Pass> passing_point_;

    auto transition(Event event) -> void;
    auto elapsed_since_last_traj() const -> double;

    // 将过于靠近障碍物的点沿 ESDF 梯度外推到安全距离，确保 A*/碰撞检测可通过
    auto get_safe_pos(const Eigen::Vector2d& pos, const grid_map::GridMap& grid_map, const double& safe_threshold)
        -> Eigen::Vector2d;
    auto check_trajectory_collision(
        const ma_spline_opt::MAsplineOutput& out,
        double t_from,
        const grid_map::GridMap& grid_map,
        double hard_clearance
    ) const -> bool;
    // 反向重规划：沿速度方向生成匀减速刹车段（ESDF 射线检测可用距离）
    auto plan_brake_segment(
        const Eigen::Vector2d& p0,
        const Eigen::Vector2d& v0,
        const grid_map::GridMap& grid_map,
        const double& safe_threshold
    ) const -> ma_spline_opt::BrakeSegment;
};

FsmReplan::FsmReplan(): impl_(std::make_unique<Impl>()) {}
FsmReplan::~FsmReplan() = default;
FsmReplan::FsmReplan(FsmReplan&&) noexcept = default;
FsmReplan& FsmReplan::operator=(FsmReplan&&) noexcept = default;

auto FsmReplan::Impl::transition(Event event) -> void {
    // START: 可规划态 -> PLANNING；成功回 MONITORING，失败回 RETRY_PENDING。
    switch (event) {
        case Event::START:
            if (state_ == State::IDLE || state_ == State::MONITORING || state_ == State::RETRY_PENDING) {
                state_ = State::PLANNING;
            }
            break;
        case Event::PLAN_SUCCEEDED:
            if (state_ == State::PLANNING) {
                state_ = State::MONITORING;
            }
            break;
        case Event::PLAN_FAILED:
            if (state_ == State::PLANNING) {
                state_ = State::RETRY_PENDING;
            }
            break;
        case Event::GOAL_REACHED:
        case Event::KEEP_MONITORING:
            state_ = State::MONITORING;
            break;
    }
}

auto FsmReplan::Impl::set_param(const PlannerConfig& planner_config) -> void {
    planner_config_ = planner_config;
    ma_opt_.set_config(planner_config_.ma_spline_opt_params);
    path_planning.set_param(planner_config_.path_planning_params);
}

auto FsmReplan::Impl::set_clock(utils::Clock clock) -> void {
    clock_ = clock;
    last_trajectory_time_sec_.reset();
}

auto FsmReplan::Impl::request_replan(int detour) -> void {
    detour_ = detour;
    yielding_ = false;
    if (detour) {
        passing_point_.reset(); // 上一次绕行已经受阻，不能把同一个出口再强加给换侧候选。
        retry_after_ = clock_.nowSec() + .3;
    }
    // 仅丢弃已提交轨迹缓存与监控时刻，保留 old_goals_/working_goals_/working_active_idx_ 等多点进度；
    // 下一次同目标 plan() 因 !has_cur_traj 进入完整重规划，且不再复用旧轨迹做热启动或监控。
    result_.planning_traj = {};
    result_.ma_spline_traj = {};
    result_.is_new_trajectory = false;
    result_.path_state = PathState::IDLE;
    result_.active_goal_index = working_active_idx_;
    result_.remaining_goals =
        working_goals_.size() > working_active_idx_ ? (working_goals_.size() - working_active_idx_) : 0;
    last_trajectory_time_sec_.reset();
    last_monitor_t_ = 0.0;
}

auto FsmReplan::Impl::reset_task() -> void {
    detour_ = 0;
    retry_after_ = 0;
    blocked_goal_.reset();
    blocked_retries_ = 0;
    yielding_ = false;
    retreat_since_.reset();
    passing_point_.reset();
    state_ = State::IDLE;
    old_goals_.clear();
    working_goals_.clear();
    working_active_idx_ = 0;
    window_via_goal_indices_.clear();
    window_includes_final_ = true;
    result_ = ResultPath {};
    last_trajectory_time_sec_.reset();
    last_monitor_t_ = 0.0;
}

auto FsmReplan::Impl::elapsed_since_last_traj() const -> double {
    if (!last_trajectory_time_sec_.has_value()) {
        return std::numeric_limits<double>::infinity();
    }
    const double dt = clock_.nowSec() - last_trajectory_time_sec_.value();
    // 兼容仿真/回放时钟回拨：倒退时视为刹车段已结束，避免卡死在旧刹车段
    return (dt >= 0.0) ? dt : std::numeric_limits<double>::infinity();
}

FsmReplan::FsmReplan(const PlannerConfig& planner_config): FsmReplan() {
    impl_->set_param(planner_config);
}

auto FsmReplan::set_param(const PlannerConfig& planner_config) -> void {
    impl_->set_param(planner_config);
}

auto FsmReplan::set_clock(utils::Clock clock) -> void {
    impl_->set_clock(clock);
}

auto FsmReplan::request_replan(int detour) -> void {
    impl_->request_replan(detour);
}

auto FsmReplan::reset_task() -> void {
    impl_->reset_task();
}

auto FsmReplan::plan(
    const utils::RobotState& goal_pose,
    const utils::RobotState& current_pose,
    grid_map::GridMap::ConstPtr grid_map
) -> path {
    return impl_->plan_goals(std::span<const utils::RobotState>(&goal_pose, 1), current_pose, std::move(grid_map));
}

auto FsmReplan::plan(
    const std::vector<utils::RobotState>& goals,
    const utils::RobotState& current_pose,
    grid_map::GridMap::ConstPtr grid_map
) -> path {
    return impl_->plan_goals(goals, current_pose, std::move(grid_map));
}

auto FsmReplan::plan(
    const std::vector<utils::RobotState>& goals,
    const utils::RobotState& current_pose,
    grid_map::GridMap::ConstPtr grid_map,
    const std::function<void()>& on_collision,
    const ma_map::MotionFrame* motion
) -> path {
    return impl_->plan_goals(goals, current_pose, std::move(grid_map), on_collision, motion);
}

auto FsmReplan::Impl::plan_goals(
    std::span<const utils::RobotState> goals,
    const utils::RobotState& current_pose,
    grid_map::GridMap::ConstPtr grid_map,
    const std::function<void()>& on_collision,
    const ma_map::MotionFrame* motion
) -> path {
    const auto& rp = planner_config_.replan_params;
    const Eigen::Vector2d current_xy = state_xy(current_pose);
    if (!validate_plan_inputs(goals, current_xy, grid_map.get(), rp)) {
        return tl::make_unexpected(PathError::PLANNING_FAILED);
    }

    result_.is_new_trajectory = false;

    const bool oob_occupied = (grid_map->outOfBoundsPolicy() == grid_map::OutOfBoundsPolicy::OCCUPIED);
    const double safe_threshold = planner_config_.path_planning_params.safe_threshold;
    const double hard_clearance = std::min(std::max(1e-3, rp.hard_clearance), safe_threshold);
    const double r_pass = std::max(0.0, rp.via_pass_radius);
    const double r_opt = std::clamp(rp.via_opt_radius, 0.0, r_pass);
    const double via_hyst = std::max(0.0, rp.via_time_pass_hysteresis);
    const double elapsed_traj = elapsed_since_last_traj();
    const auto* foreground = motion && motion->valid(clock_.nowSec()) ? motion : nullptr;
    if (!foreground
        || std::none_of(
            foreground->targets.begin(),
            foreground->targets.begin() + foreground->count,
            [](const auto& t) { return t.moving; }
        ))
        motion = nullptr;
    bool notified = false;
    const auto stop_once = [&]() {
        if (!notified && on_collision) on_collision();
        notified = true;
    };

    const bool goals_changed = goals_sequence_changed(old_goals_, goals, rp.goal_deviation.head<2>());
    const auto& cur_traj = result_.ma_spline_traj;
    const bool has_cur_traj = is_traj_valid(cur_traj);
    const bool reusing_task = (!goals_changed && !working_goals_.empty());
    if (detour_ && (!reusing_task || !current_pose.rcv)) detour_ = 0;
    if (detour_ && (clock_.nowSec() < retry_after_ || current_pose.v.head<2>().norm() > .1)) {
        stop_once();
        return tl::make_unexpected(PathError::PLANNING_FAILED);
    }

    std::vector<utils::RobotState> new_goals;
    size_t candidate_active_idx = 0;
    std::optional<TrajProjection> proj_opt;

    auto project_cur = [&]() {
        return project_on_trajectory(
            cur_traj,
            current_xy,
            elapsed_traj,
            last_monitor_t_,
            rp.projection_search_resolution,
            rp.replan_lateral_dev
        );
    };

    if (reusing_task) {
        if (has_cur_traj) {
            proj_opt = project_cur();
            last_monitor_t_ = proj_opt->t;
        }

        // 严格按序推进队首中间途径点：空间半径或轨迹时间锚点越过（未偏离轨迹）满足任一即推进，
        // 避免绕障无法进入途径点半径时回头死循环；推进本身不触发重规划。
        const bool can_time_pass = proj_opt.has_value() && proj_opt->dist <= rp.replan_lateral_dev
            && window_via_goal_indices_.size() == cur_traj.via_anchor_times.size();
        while (working_active_idx_ + 1 < working_goals_.size()) {
            bool passed = ((current_xy - state_xy(working_goals_[working_active_idx_])).norm() <= r_pass);
            if (!passed && can_time_pass) {
                for (size_t k = 0; k < window_via_goal_indices_.size(); ++k) {
                    if (window_via_goal_indices_[k] == working_active_idx_) {
                        passed = (proj_opt->t > cur_traj.via_anchor_times[k] + via_hyst);
                        break;
                    }
                }
            }
            if (!passed) {
                break;
            }
            ++working_active_idx_;
        }
        candidate_active_idx = working_active_idx_;
    } else {
        // 新任务：在局部候选中过滤相邻冗余中间点，并跳过出发即已在通过半径内的前导中间点。
        new_goals = filter_redundant_via_points(goals, std::max(0.0, rp.via_min_spacing));
        while (candidate_active_idx + 1 < new_goals.size()
               && (current_xy - state_xy(new_goals[candidate_active_idx])).norm() <= r_pass)
        {
            ++candidate_active_idx;
        }
    }

    // 半径是任务容差。运动中只有同任务的安全末段可以继续跟踪，仍须经过下方碰撞监控。
    const auto& active_goals = reusing_task ? working_goals_ : new_goals;
    const bool inside_final = candidate_active_idx + 1 == active_goals.size()
        && (current_xy - state_xy(active_goals.back())).norm() < rp.goal_reached_radius;
    if (inside_final) {
        if (!reusing_task) {
            old_goals_.assign(goals.begin(), goals.end());
            working_goals_ = std::move(new_goals);
            working_active_idx_ = candidate_active_idx;
            window_via_goal_indices_.clear();
            window_includes_final_ = true;
        }
        if (!current_pose.rcv || current_pose.v.head<2>().norm() <= 0.1) {
            result_.path_state = PathState::SUCCESSED;
            result_.active_goal_index = working_active_idx_;
            result_.remaining_goals = 0;
            transition(Event::GOAL_REACHED);
            return result_;
        }
    }

    bool must_replan = (state_ == State::IDLE) || (state_ == State::RETRY_PENDING) || goals_changed || !has_cur_traj;
    bool replace_required = false;
    bool shortcut = false;
    const double warning = safe_threshold - hard_clearance;
    // 高速时按一帧行程及换向响应提前尝试换轨。只影响软预警，不能缩短制动窗口。
    const double preview =
        warning + (motion && current_pose.rcv ? std::min(.35, .15 * current_pose.v.head<2>().norm()) : 0.);
    // 固定选边时的行进轴；并排或短时失联时不能因目标方向旋转而误判已经超过。
    bool holding = false;
    if (passing_point_ && !goals_changed) {
        auto& pass = *passing_point_;
        const double now = clock_.nowSec();
        holding = now >= pass.seen && now - pass.seen <= .35;
        if (foreground) {
            const ma_map::MotionFrame::Target* tracked = nullptr;
            int nearby = 0;
            for (int i = 0; i < foreground->count; ++i) {
                const auto& t = foreground->targets[i];
                if (t.missed) continue;
                if (t.id == pass.id) {
                    tracked = &t;
                    nearby = 1;
                    break;
                }
                // 切面换 ID 时只允许唯一近邻继承引导；不改动感知侧的关联结果。
                if (holding && (t.center - pass.last_center).norm() < .4) {
                    tracked = &t;
                    ++nearby;
                }
            }
            if (tracked && nearby == 1) {
                const auto& t = *tracked;
                pass.id = t.id;
                pass.last_center = t.center;
                pass.seen = foreground->received;
                const Eigen::Vector2d normal(-pass.axis.y(), pass.axis.x());
                holding = (current_xy - t.center).dot(pass.axis) < t.radius + safe_threshold
                    && std::abs((t.center - pass.origin).dot(normal)) < .55 + t.radius;
                if (!holding) pass.seen = -std::numeric_limits<double>::infinity();
                // 目标仍沿原轴前行时提前推迟回归点；只在有完整侧向通道时接续。
                if (holding && t.moving && t.velocity.dot(pass.axis) > .25 && std::abs(t.velocity.dot(normal)) < .4
                    && elapsed_traj >= .3 && !inside_final && candidate_active_idx + 1 == active_goals.size())
                {
                    const double remaining = (state_xy(active_goals.back()) - pass.point).dot(pass.axis);
                    const double advance = std::min(remaining - .25, (t.center - pass.point).dot(pass.axis) + 1.3);
                    const Eigen::Vector2d exit = pass.point + advance * pass.axis;
                    if (advance > .45 && grid_map->isInsideMap(exit)
                        && path_planning::detail::clear_snap_segment(*grid_map, pass.point, exit, safe_threshold))
                    {
                        pass.point = exit;
                        must_replan = true;
                    }
                }
            }
        }
    }
    if (yielding_) {
        // 侧让终点不是任务终点。停稳后回到占点检查，沿用退避计时和剩余次数；途中解除占用仍立即切回。
        const auto& path = result_.planning_traj.optimized_path;
        const bool settled = current_pose.rcv && current_pose.v.head<2>().norm() <= .1 && !path.empty()
            && (current_xy - path.back()).norm() < .1;
        must_replan |= settled || !grid_map->isCollision(state_xy(active_goals.back()), safe_threshold);
    }
    // 滚动延伸失败时旧轨迹仍可能在执行，RETRY_PENDING 和横偏不能短路碰撞通知。
    if (proj_opt && (!must_replan || on_collision)) {
        const TrajProjection& proj = *proj_opt;
        const bool collision = check_trajectory_collision(cur_traj, proj.t, *grid_map, hard_clearance);
        if (collision) stop_once();
        must_replan = must_replan || collision || proj.dist > rp.replan_lateral_dev;
        if (!collision && motion) {
            const auto risk = closest_encounter(cur_traj, proj.t, *motion, clock_.nowSec(), hard_clearance);
            replace_required = risk.gap <= 0;
            // 近端风险即刻撤销；远端预测交叉先求替代解，失败仍撤销。控制组独立检查 MPC 和制动段。
            const double decel = std::min(rp.brake_acc, planner_config_.path_planning_params.max_acc);
            if (replace_required
                && (!current_pose.rcv || !(decel > 0.)
                    || risk.first_conflict <= .1 + current_pose.v.head<2>().norm() / decel))
                stop_once();
            must_replan |= replace_required || (!inside_final && risk.gap < preview && elapsed_traj >= .15);
        }
        if (!must_replan && !window_includes_final_ && rp.horizon_length > 0.0 && elapsed_traj >= 0.3) {
            const double eff_replan_dist = std::min(std::max(0.0, rp.horizon_replan_dist), 0.7 * rp.horizon_length);
            must_replan = (remaining_arc_length(cur_traj, proj.t) <= eff_replan_dist);
        }
        // 只在低速、末个工作点且直达恢复时收回绕行。已有速度时不为瞬时空隙打断绕行。
        if (!must_replan && !inside_final && !holding && (foreground || passing_point_) && elapsed_traj >= .2
            && candidate_active_idx + 1 == active_goals.size() && proj.t >= cur_traj.brake.duration && current_pose.rcv
            && current_pose.v.head<2>().norm() < .5)
        {
            const Eigen::Vector2d dest = state_xy(active_goals.back());
            const double distance = (dest - current_xy).norm();
            if ((passing_point_ || result_.planning_traj.optimized_path.size() > 2) && distance >= 1.
                && current_pose.v.head<2>().dot(dest - current_xy) >= 0.
                && !grid_map->isCollision(current_xy, safe_threshold) && !grid_map->isCollision(dest, safe_threshold)
                && path_planning::detail::clear_snap_segment(*grid_map, current_xy, dest, safe_threshold)
                && (passing_point_ || remaining_arc_length(cur_traj, proj.t) > distance + .4))
            {
                passing_point_.reset();
                shortcut = must_replan = true;
            }
        }
    }
    if (inside_final) {
        // 已越过规划停车点（可能由原目标外推）时不反向追点；清空缓存以便滑出后重算。
        const auto& path_points = result_.planning_traj.optimized_path;
        const bool approaching = !must_replan && proj_opt && window_includes_final_ && !path_points.empty()
            && proj_opt->t < ma_spline_opt::total_duration(cur_traj) && current_pose.v.head<2>().allFinite()
            && (path_points.back() - current_xy).dot(current_pose.v.head<2>()) > 0.0;
        if (!approaching) {
            request_replan();
            result_.path_state = PathState::RUNNING;
            return result_;
        }
    }
    const auto monitor = [&]() -> path {
        result_.active_goal_index = working_active_idx_;
        result_.remaining_goals = working_goals_.size() - working_active_idx_;
        transition(Event::KEEP_MONITORING);
        return result_;
    };
    if (!must_replan) return monitor();

    const bool new_task = state_ == State::IDLE && !reusing_task && !has_cur_traj;
    transition(Event::START);
    auto fail = [&](PathError err) -> path {
        // 仅尝试缩短已通过本轮复核的旧绕行；新解不可用时沿用原轨迹，不切入强制重试。
        if (shortcut && !notified) return monitor();
        if (replace_required) stop_once();
        transition(Event::PLAN_FAILED);
        return tl::make_unexpected(err);
    };

    utils::TimeConsuming timer("planner_fsm", true); // true 表示允许打印

    // 滑动规划视野截断：至少包含下一个目标点；视野内保留全部中间途径点直到累计弧长达到 horizon_length
    std::vector<size_t> win_via_indices;
    size_t win_goal_idx = candidate_active_idx;
    const int max_via_in_window = std::max(0, planner_config_.path_planning_params.max_traj_num - 1);
    double accum_dist = (state_xy(active_goals[candidate_active_idx]) - current_xy).norm();
    while (win_goal_idx + 1 < active_goals.size()) {
        if ((rp.horizon_length > 0.0 && accum_dist >= rp.horizon_length)
            || static_cast<int>(win_via_indices.size()) >= max_via_in_window)
        {
            break;
        }
        win_via_indices.push_back(win_goal_idx);
        accum_dist += (state_xy(active_goals[win_goal_idx + 1]) - state_xy(active_goals[win_goal_idx])).norm();
        ++win_goal_idx;
    }
    const bool win_includes_final = (win_goal_idx + 1 == active_goals.size());
    const utils::RobotState& win_goal_state = active_goals[win_goal_idx];

    // 若起点/中间点/窗口终点过于靠近障碍物或导航模式轻微越界，沿 ESDF/虚拟墙梯度外推到安全点
    const Eigen::Vector2d robot_pos = current_xy;
    Eigen::Vector2d start = get_safe_pos(robot_pos, *grid_map, safe_threshold);
    // 前端只看外推后的起点，须在此检查真实起点到落点的直连段。越界距离已经入口校验。
    if (start != robot_pos && !path_planning::detail::clear_snap_segment(*grid_map, robot_pos, start, safe_threshold)) {
        return fail(PathError::PLANNING_FAILED);
    }
    const Eigen::Vector2d requested_goal = state_xy(win_goal_state);
    // 目标被占时撤销执行权，低频检查可达停车点；障碍移开立即恢复。不要改变用户目标或刷新截止时间。
    const bool blocked = win_includes_final && grid_map->isCollision(requested_goal, safe_threshold);
    bool yield = false;
    if (blocked && blocked_goal_ && *blocked_goal_ == requested_goal && clock_.nowSec() < retry_after_) {
        stop_once();
        return fail(PathError::PLANNING_FAILED);
    }
    // 同一个目标短暂露出一帧时立即尝试直达，但不重新发放侧让次数。
    if (!blocked_goal_ || *blocked_goal_ != requested_goal || (!blocked && (requested_goal - robot_pos).norm() > 1.8)) {
        blocked_goal_.reset();
        blocked_retries_ = 0;
    }
    Eigen::Vector2d goal = get_safe_pos(requested_goal, *grid_map, safe_threshold);
    if (blocked
        && (grid_map->isCollision(goal, safe_threshold) || (goal - requested_goal).norm() >= rp.goal_reached_radius))
    {
        // 梯度在障碍内部可能退化。仅在原到达圆内试探两圈，最终仍经图搜索、样条和动态复核。
        double best = std::numeric_limits<double>::infinity();
        for (double scale: {.5, .85}) {
            for (int k = 0; k < 16; ++k) {
                const double angle = k * std::acos(-1.) / 8.;
                const Eigen::Vector2d p =
                    requested_goal + scale * rp.goal_reached_radius * Eigen::Vector2d(std::cos(angle), std::sin(angle));
                if (!grid_map->isInsideMap(p) || grid_map->isCollision(p, safe_threshold)) continue;
                const double score = (p - start).norm() + (p - requested_goal).norm();
                if (score < best) {
                    best = score;
                    goal = p;
                }
            }
        }
        if (!std::isfinite(best)) {
            stop_once();
            blocked_goal_ = requested_goal;
            retry_after_ = clock_.nowSec() + 0.25;
            // 持续互等时给占点车辆留出通路。只在最后一段、已停稳、有新鲜目标证据时试两次横移。
            const Eigen::Vector2d to_goal = requested_goal - robot_pos;
            if (foreground && win_via_indices.empty() && current_pose.rcv && current_pose.v.head<2>().norm() <= .1
                && to_goal.norm() < 1.8 && to_goal.norm() > rp.goal_reached_radius
                && std::any_of(
                    foreground->targets.begin(),
                    foreground->targets.begin() + foreground->count,
                    [&](const auto& t) { return !t.missed && (t.center - requested_goal).norm() < t.radius + .5; }
                ))
            {
                ++blocked_retries_;
                if (blocked_retries_ == 4 || blocked_retries_ == 8) {
                    const Eigen::Vector2d lateral(-to_goal.y(), to_goal.x());
                    double clearance = safe_threshold;
                    for (double offset: {0.85, -0.85, 0.55, -0.55}) {
                        const Eigen::Vector2d p = robot_pos + offset * lateral.normalized();
                        if (!grid_map->isInsideMap(p) || grid_map->getDistance(p) <= clearance
                            || !path_planning::detail::clear_snap_segment(*grid_map, robot_pos, p, safe_threshold))
                            continue;
                        clearance = grid_map->getDistance(p);
                        goal = p;
                        yield = true;
                    }
                }
            }
            if (!yield) return fail(PathError::PLANNING_FAILED);
        }
    }
    // 只修正最终目标到其可完成范围；滑动窗口中间终点仍可绕障调整。
    if (!yield && win_includes_final && (goal - requested_goal).norm() >= rp.goal_reached_radius) {
        stop_once();
        return fail(PathError::PLANNING_FAILED);
    }
    if (oob_occupied && !grid_map->isInsideMap(robot_pos)
        && (!grid_map->isInsideMap(start) || grid_map->isCollision(start, safe_threshold)))
    {
        logger::warn(
            logger::fsm_replan,
            "Failed to recover out-of-bounds start ({:.2f}, {:.2f}) into safe navigation map interior",
            robot_pos.x(),
            robot_pos.y()
        );
        return fail(PathError::PLANNING_FAILED);
    }
    if (oob_occupied && !grid_map->isInsideMap(goal)) {
        logger::warn(
            logger::fsm_replan,
            "Adjusted goal ({:.2f}, {:.2f}) landed outside navigation map bounds",
            goal.x(),
            goal.y()
        );
        return fail(PathError::PLANNING_FAILED);
    }

    std::vector<Eigen::Vector2d> safe_vias;
    safe_vias.reserve(win_via_indices.size());
    for (size_t idx: win_via_indices) {
        const Eigen::Vector2d safe_via = get_safe_pos(state_xy(active_goals[idx]), *grid_map, safe_threshold);
        if (oob_occupied && !grid_map->isInsideMap(safe_via)) {
            logger::warn(
                logger::fsm_replan,
                "Adjusted via[{}] ({:.2f}, {:.2f}) landed outside navigation map bounds",
                idx,
                safe_via.x(),
                safe_via.y()
            );
            return fail(PathError::PLANNING_FAILED);
        }
        safe_vias.push_back(safe_via);
    }

    const bool start_moved = (start - robot_pos).norm() > 1e-6;

    // 近车挡在直达线上时选前方仍有净空的一侧。临时引导不计入任务途径点。
    const Eigen::Vector2d forward = (goal - start).normalized();
    if (detour_ || yield || !safe_vias.empty() || (!holding && (goal - start).norm() < 1.5)) {
        passing_point_.reset();
    } else {
        if (passing_point_) {
            auto& pass = *passing_point_;
            const double ahead = (pass.point - start).dot(pass.axis);
            if (holding && ahead < .25) {
                // 旧锚点落到车后时只沿原侧向前平移，禁止为追锚点倒车或越过终点。
                pass.point += (std::min(.5, (goal - start).dot(pass.axis) - .2) - ahead) * pass.axis;
            }
            if (goals_changed || (pass.point - start).dot(pass.axis) < .1
                || grid_map->isCollision(pass.point, safe_threshold)
                || (!holding && (pass.point - start).dot(forward) < .25))
                passing_point_.reset();
        }
        if (!passing_point_ && foreground && !shortcut) {
            const Eigen::Vector2d normal(-forward.y(), forward.x());
            double nearest = std::min(1.65 + preview - warning, (goal - start).norm() - .6);
            for (int i = 0; i < foreground->count; ++i) {
                const auto& target = foreground->targets[i];
                const Eigen::Vector2d delta = target.center - start;
                const double lateral = target.moving ? target.velocity.dot(normal) : 0.;
                // 横向来车尚未压到直线时，按穿越时刻的纵向位置提早选车尾侧。
                const double cross_time = std::abs(lateral) > .4 ? -delta.dot(normal) / lateral : -1.;
                const bool crossing = cross_time > 0. && cross_time < ma_map::MotionFrame::horizon;
                const double along = delta.dot(forward) + (crossing ? cross_time * target.velocity.dot(forward) : 0.);
                if (target.missed || along < .5 || along >= nearest) continue;
                if (!crossing
                    && (std::abs(delta.dot(normal)) > .45
                        || !grid_map->isCollision(start + along * forward, safe_threshold)))
                    continue;
                double best = 0.;
                // 两侧先试原宽度。狭窄通道里外侧点可能压墙，再向内收约 0.10 / 0.19 m 找出口。
                for (double side: {1., -1., .9, -.9, .8, -.8}) {
                    if (std::abs(side) < 1. && std::abs(lateral) > .4) break;
                    // 高速交会提前选边时，先排除侧向引导落在静态隔墙背面的情况。
                    const Eigen::Vector2d p = start + along * forward + side * .95 * normal;
                    if (!grid_map->isInsideMap(p) || grid_map->isCollision(p, safe_threshold)) continue;
                    if (along > 1.65 && !path_planning::detail::clear_snap_segment(*grid_map, start, p, safe_threshold))
                        continue;
                    // 只看紧邻的两个采样会偏向先宽后封的死角。沿前进方向累计可用净空，远处空旷不抵消近处堵塞。
                    double room = 0.;
                    for (int j = 0; j < 8 && along + .3 * j < (goal - start).norm(); ++j) {
                        const double d = grid_map->getDistance(p + (.3 * j) * forward);
                        if (std::abs(lateral) <= .4 && d < safe_threshold) break;
                        room += std::clamp(d - hard_clearance, 0., safe_threshold);
                    }
                    // 近处宽、远处封闭时，优先选能沿同一侧持续前进且可回到目标的出口。
                    const Eigen::Vector2d exit = p + std::min(1.2, (goal - start).norm() - along - .6) * forward;
                    const bool extend = std::abs(lateral) <= .4 && !grid_map->isCollision(exit, safe_threshold)
                        && path_planning::detail::clear_snap_segment(*grid_map, p, exit, safe_threshold);
                    if (extend && path_planning::detail::clear_snap_segment(*grid_map, exit, goal, safe_threshold))
                        room += 4. * safe_threshold;
                    // 横穿时优先从车尾通过，避免反复向车头抢行；只有车头侧可用时仍保留该解。
                    if (side * lateral > .4) room *= .15;
                    if (room > best) {
                        passing_point_ =
                            Pass {extend ? exit : p, forward, start, target.center, target.id, foreground->received};
                        best = room;
                        nearest = along;
                    }
                }
            }
        }
        if (passing_point_) safe_vias.push_back(passing_point_->point);
    }

    // 旧轨迹提供热启动加速度；无测速的离线调用仍沿用原参考速度。
    Eigen::Vector2d start_vel = Eigen::Vector2d::Zero();
    Eigen::Vector2d start_acc = Eigen::Vector2d::Zero();
    bool hot_start = false;
    if (has_cur_traj) {
        const double best_t = proj_opt.has_value() ? proj_opt->t : project_cur().t;
        // 投影到旧参考终点（已走完）时按静止处理
        if (best_t < ma_spline_opt::total_duration(cur_traj)) {
            Eigen::Vector2d p;
            ma_spline_opt::sample_xy(cur_traj, best_t, p, start_vel, start_acc);
            hot_start = true;
        }
    }

    if (current_pose.rcv) {
        start_vel = current_pose.v.head<2>();
        if (!start_vel.allFinite()) return fail(PathError::PLANNING_FAILED);
    }

    int timeout_ms = std::max(1, planner_config_.path_planning_params.search_timeout_ms);
    path_planning.set_velocity(Eigen::Vector3d(start_vel.x(), start_vel.y(), current_pose.wz), Eigen::Vector3d::Zero());

    auto run_frontend = [&](const Eigen::Vector2d& from) {
        if (safe_vias.empty()) {
            return path_planning.path_planning(*grid_map, from, goal, current_pose.yaw, win_goal_state.yaw, timeout_ms);
        }
        return path_planning.path_planning_through_poses(
            *grid_map,
            from,
            safe_vias,
            goal,
            current_pose.yaw,
            win_goal_state.yaw,
            timeout_ms
        );
    };

    const auto search_start = std::chrono::steady_clock::now();
    auto trajectory = run_frontend(start);
    // 临时点落在障碍另一面时，强行追点可能绕过整块场地。先比较无锚点的可行路线。
    auto route_length = [](const auto& path) {
        double length = 0.;
        for (size_t i = 1; i < path.size(); ++i)
            length += (path[i] - path[i - 1]).norm();
        return length;
    };
    if (passing_point_ && (!trajectory || route_length(trajectory->optimized_path) > 1.6 * (goal - start).norm() + 1.))
    {
        safe_vias.clear();
        const auto used = std::chrono::steady_clock::now() - search_start;
        timeout_ms -= static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(used).count());
        if (timeout_ms > 0) {
            auto direct = run_frontend(start);
            if (direct
                && (!trajectory || route_length(direct->optimized_path) + .5 < route_length(trajectory->optimized_path)
                ))
            {
                passing_point_.reset();
                trajectory = std::move(direct);
            }
        }
        if (!trajectory) passing_point_.reset();
        if (passing_point_) safe_vias.push_back(passing_point_->point);
    }
    if (!trajectory.has_value()) {
        logger::warn(logger::fsm_replan, "planning failed");
        return fail(PathError::PLANNING_FAILED);
    }

    // 新路径首段方向，用于反向判定与速度投影
    Eigen::Vector2d first_dir = path_first_dir(trajectory->optimized_path);
    // 横穿使最短路瞬时换边时，优先停车等通路恢复，避免追着障碍来回绕。持续封路仍允许规划绕远路。
    if (!yield && foreground && reusing_task && win_via_indices.empty() && first_dir.dot(forward) < -.15) {
        const double now = clock_.nowSec();
        if (!retreat_since_) retreat_since_ = now;
        if (now - *retreat_since_ < ma_map::MotionFrame::fresh) {
            stop_once();
            return fail(PathError::PLANNING_FAILED);
        }
    } else {
        retreat_since_.reset();
    }

    // ---------- 反向：速度与新路径首段夹角 > 90° ----------
    // 先沿当前速度方向匀减速刹停（刹车段），再从刹停点以零速规划反向轨迹。
    ma_spline_opt::BrakeSegment brake;
    constexpr double kMinBrakeSpeed = 0.1; // 与控制侧实测停稳阈值一致，单位 m/s
    const double speed = start_vel.norm();
    if (first_dir.norm() > 0.5 && speed > 1e-6 && start_vel.dot(first_dir) < 0.0) {
        if (speed > kMinBrakeSpeed) {
            brake = plan_brake_segment(robot_pos, start_vel, *grid_map, safe_threshold);
            const Eigen::Vector2d stop = brake_pos(brake, brake.duration);
            start = get_safe_pos(stop, *grid_map, safe_threshold);
            // 刹停点不享受定位轻微越界的恢复豁免。
            if (oob_occupied && !grid_map->isInsideMap(stop)) return fail(PathError::PLANNING_FAILED);
            if (start != stop && !path_planning::detail::clear_snap_segment(*grid_map, stop, start, safe_threshold)) {
                return fail(PathError::PLANNING_FAILED);
            }
            logger::info(
                logger::fsm_replan,
                "reverse replan: v={:.2f} brake a={:.2f} T={:.2f}s dist={:.2f}m emergency={}",
                speed,
                brake.acc.norm(),
                brake.duration,
                (stop - robot_pos).norm(),
                brake.emergency
            );

            path_planning.set_velocity(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
            trajectory = run_frontend(start);
            if (!trajectory.has_value()) {
                logger::warn(logger::fsm_replan, "planning from brake stop point failed");
                return fail(PathError::PLANNING_FAILED);
            }
            first_dir = path_first_dir(trajectory->optimized_path);
        }
        hot_start = false;
        start_vel.setZero();
        start_acc.setZero();
    } else if (first_dir.norm() > 0.5 && speed > 0.1 && start_vel.normalized().dot(first_dir) < 0.5) {
        // 夹角 60°~90°：只保留沿新路径首段方向的速度分量，横向分量和加速度清零
        start_vel = start_vel.dot(first_dir) * first_dir;
        start_acc.setZero();
    }

    minco_opt::GridMapESDF grid_map_esdf(grid_map);
    auto ma_input = ma_spline_opt::from_path_planning_trajectory(trajectory.value());

    // 注入中间途径点软球约束锚点（单点导航 safe_vias 为空时零开销跳过）
    std::vector<size_t> active_win_via_goal_indices;
    if (passing_point_) {
        if (trajectory->via_knot_indices.size() == 1) {
            const int idx = trajectory->via_knot_indices.front();
            if (idx > 0 && idx < static_cast<int>(ma_input.timed_trajectory.size()) - 1)
                ma_input.via_anchors.push_back(
                    {idx, passing_point_->point, .1, planner_config_.ma_spline_opt_params.via_point_weight}
                );
        }
        trajectory->via_knot_indices.clear();
    }
    if (!win_via_indices.empty() && trajectory->via_knot_indices.size() == safe_vias.size()
        && ma_input.timed_trajectory.size() == trajectory->timed_trajectory.size())
    {
        const int num_knots = static_cast<int>(ma_input.timed_trajectory.size());
        const double via_weight = std::max(0.0, planner_config_.ma_spline_opt_params.via_point_weight);
        ma_input.via_anchors.reserve(safe_vias.size());
        active_win_via_goal_indices.reserve(safe_vias.size());
        for (size_t k = 0; k < safe_vias.size(); ++k) {
            const int knot_idx = trajectory->via_knot_indices[k];
            if (knot_idx <= 0 || knot_idx >= num_knots - 1) {
                continue;
            }
            ma_input.via_anchors.push_back(ma_spline_opt::ViaPointAnchor {knot_idx, safe_vias[k], r_opt, via_weight});
            active_win_via_goal_indices.push_back(win_via_indices[k]);
        }
    }

    // 起点被挪开：速度只保留沿新路径首段方向的分量（反向置 0），加速度置 0
    if (start_moved) {
        const double along = first_dir.norm() > 0.5 ? std::max(0.0, start_vel.dot(first_dir)) : 0.0;
        start_vel = along * first_dir;
        start_acc.setZero();
    } else if (rp.start_acc > 0.0 && current_pose.rcv && brake.duration == 0.0
               && ((new_task && speed <= .03) || shortcut))
    {
        // 直达恢复时低速重新提速，不继承绕行时指向侧方的加速度；短首段仍不补偿。
        const auto& path = trajectory->optimized_path;
        const double min_run = std::max(1.0, 2.0 * rp.goal_reached_radius);
        if (path.size() >= 2 && (path[1] - path[0]).norm() >= min_run && (goal - start).norm() >= min_run
            && (state_xy(active_goals[candidate_active_idx]) - robot_pos).norm() >= min_run)
        {
            const double limit =
                std::min(planner_config_.path_planning_params.max_acc, planner_config_.ma_spline_opt_params.a_max);
            if (limit > 0.0) start_acc = std::min(rp.start_acc, limit) * first_dir;
        }
    }

    ma_input.start_vel = start_vel;
    ma_input.start_acc = start_acc;
    ma_input.model = ma_spline_opt::OptModel::OMNI_XY;
    logger::debug(
        logger::fsm_replan,
        "start state: hot={} moved={} v=({:.2f},{:.2f}) a=({:.2f},{:.2f}) vias={}",
        hot_start,
        start_moved,
        start_vel.x(),
        start_vel.y(),
        start_acc.x(),
        start_acc.y(),
        ma_input.via_anchors.size()
    );

    auto ma_output = ma_opt_.optimize(ma_input, grid_map_esdf);
    if (!ma_output.success) {
        logger::info(logger::fsm_replan, "ma opt failed");
        return fail(PathError::MINCO_OPT_FIALED);
    }
    ma_output.brake = brake; // 刹车段拼在样条前面（无刹车时 duration=0）
    for (double& t_anchor: ma_output.via_anchor_times) {
        t_anchor += brake.duration;
    }
    // 统一提交门禁：用与监控态一致的 check_trajectory_collision 校验整条执行轨迹的硬净空与地图边界
    // （导航模式下 OutOfBoundsPolicy::OCCUPIED 时 isCollision 同步拦截越界点），避免提交违规轨迹导致下帧震荡重规划。
    if (check_trajectory_collision(ma_output, 0.0, *grid_map, hard_clearance)) {
        logger::warn(
            logger::fsm_replan,
            "ma opt trajectory violated hard_clearance ({:.2f}m) or map bounds, rejecting",
            hard_clearance
        );
        return fail(PathError::MINCO_OPT_FIALED);
    }

    const int detour = std::exchange(detour_, 0);
    if (motion || detour) {
        auto encounter =
            motion ? closest_encounter(ma_output, 0, *motion, clock_.nowSec(), hard_clearance) : Encounter {};
        const bool conflict = encounter.gap <= 0;
        const bool proactive = !conflict && !detour && encounter.gap < preview && encounter.time > .1
            && brake.duration == 0 && !start_moved && first_dir.norm() >= .5;
        if (conflict || detour || proactive) {
            if (conflict) replace_required = true;
            ExecTrajSampler sampler(ma_output);
            const double duration = ma_spline_opt::total_duration(ma_output);
            if (!conflict && detour) {
                encounter.time = std::min(0.8, 0.5 * duration);
                encounter.point = sampler.sample(encounter.time);
            }
            if (brake.duration > 0 || start_moved || encounter.time <= 0.1 || first_dir.norm() < 0.5)
                return fail(PathError::PLANNING_FAILED);
            // 用冲突点附近的实际切向（而非首段）定向。候选共用原预算，临时引导点不推进任务。
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(25);
            const auto expired = [&]() {
                return std::chrono::steady_clock::now() >= deadline || (motion && !motion->valid(clock_.nowSec()));
            };
            // 原轨迹与替代候选同口径计分。硬冲突先淘汰，软代价按秒折算。
            const double score_time = clock_.nowSec();
            auto execution_cost = [&](const ma_spline_opt::MAsplineOutput& out, double gap) {
                ExecTrajSampler path(out);
                double cost = ma_spline_opt::total_duration(out) + std::max(0., preview - gap);
                const Eigen::Vector2d v = (path.sample(.3) - path.sample(0.)) / .3;
                if (current_pose.rcv) {
                    const Eigen::Vector2d measured = current_pose.v.head<2>();
                    cost += .12 * (v - measured).norm();
                    if (measured.norm() > .3)
                        cost += .25 * std::max(0., measured.norm() - v.dot(measured.normalized()));
                }
                if (passing_point_) {
                    const auto& pass = *passing_point_;
                    const Eigen::Vector2d side(-pass.axis.y(), pass.axis.x());
                    if ((path.sample(encounter.time) - pass.origin).dot(side) * (pass.point - pass.origin).dot(side)
                        < 0.)
                        cost += .5;
                }
                if (motion) {
                    for (int k = 1; k <= 10; ++k) {
                        const double t = k * .1;
                        const double d = motion->nearest(path.sample(t), t, score_time, hard_clearance)[0].gap;
                        cost += .2 * std::max(0., .15 - d);
                    }
                }
                return cost;
            };
            double best =
                proactive ? execution_cost(ma_output, encounter.gap) : std::numeric_limits<double>::infinity();
            Eigen::Vector2d tangent = sampler.sample(encounter.time + .05) - sampler.sample(encounter.time - .05);
            if (tangent.norm() < 1e-5) tangent = first_dir;
            tangent.normalize();
            const Eigen::Vector2d normal(-tangent.y(), tangent.x());
            auto consider = [&](ma_spline_opt::MAsplineOutput trial, bool extra, double penalty) {
                if (expired() || !is_traj_valid(trial)
                    || trial.via_anchor_times.size() != ma_input.via_anchors.size() + extra
                    || check_trajectory_collision(trial, 0., *grid_map, hard_clearance))
                    return;
                const double gap = motion ? closest_encounter(trial, 0, *motion, clock_.nowSec(), hard_clearance).gap
                                          : std::numeric_limits<double>::infinity();
                if (gap <= 0) return;
                const double score = execution_cost(trial, gap) + penalty;
                if (score < best) {
                    if (extra) trial.via_anchor_times.pop_back();
                    ma_output = std::move(trial);
                    best = score;
                }
            };
            for (double side: {-.6, .6, -1., 1., -1.5, 1.5}) {
                if (detour && std::abs(side) < 1.) continue;
                if (proactive && std::abs(side) > 1.) break;
                if (expired()) break;
                const Eigen::Vector2d guide = encounter.point + side * (safe_threshold + 0.35) * normal;
                if (!grid_map->isInsideMap(guide) || grid_map->isCollision(guide, safe_threshold)) continue;
                auto input = ma_input;
                auto& knots = input.timed_trajectory;
                if (knots.size() < 2) break;
                auto it = std::lower_bound(
                    knots.begin() + 1,
                    knots.end() - 1,
                    std::min(1., encounter.time / duration) * knots.back().t,
                    [](const auto& knot, double t) { return knot.t < t; }
                );
                const int idx = static_cast<int>(it - knots.begin());
                const double time = 0.5 * ((it - 1)->t + it->t);
                if (!(time > (it - 1)->t && time < it->t)) continue;
                knots.insert(it, ma_spline_opt::TimedReferencePoint {time, guide, 0.});
                for (auto& anchor: input.via_anchors)
                    if (anchor.knot_index >= idx) ++anchor.knot_index;
                input.via_anchors.push_back({idx, guide, 0.05, planner_config_.ma_spline_opt_params.via_point_weight});
                const bool alternate = (detour == 1 && side < 0) || (detour == 2 && side > 0);
                consider(ma_opt_.optimize(input, grid_map_esdf), true, alternate ? 1. : 0.);
            }
            if (conflict && !std::isfinite(best) && !expired()) {
                // 让行候选重新求解时间和形状，保留实测起始速度；不能只改时间戳。
                auto slow = planner_config_.ma_spline_opt_params;
                slow.v_max *= .5;
                slow.stage1.weight_time *= .25;
                slow.stage2.weight_time *= .25;
                decltype(ma_opt_) yielding;
                yielding.set_config(slow);
                consider(yielding.optimize(ma_input, grid_map_esdf), false, 0.);
            }
            if (!std::isfinite(best)) return fail(PathError::PLANNING_FAILED);
        }
        const double now = clock_.nowSec();
        if (motion && (!motion->valid(now) || closest_encounter(ma_output, 0, *motion, now, hard_clearance).gap <= 0)) {
            if (!shortcut) stop_once();
            return fail(PathError::PLANNING_FAILED);
        }
    }
    // 优化成功后再组装并整体提交，失败时保持旧轨迹与旧任务进度不变。
    if (passing_point_) ma_output.via_anchor_times.clear();
    ResultPath candidate;
    candidate.planning_traj = std::move(trajectory.value());
    candidate.ma_spline_traj = std::move(ma_output);
    candidate.is_new_trajectory = true;
    candidate.path_state = PathState::SUCCESSED;
    candidate.active_goal_index = candidate_active_idx;
    candidate.remaining_goals = active_goals.size() - candidate_active_idx;
    last_trajectory_time_sec_ = clock_.nowSec();
    last_monitor_t_ = 0.0;
    result_ = std::move(candidate);
    old_goals_.assign(goals.begin(), goals.end());
    if (!reusing_task) {
        working_goals_ = std::move(new_goals);
    }
    working_active_idx_ = candidate_active_idx;
    window_via_goal_indices_ = std::move(active_win_via_goal_indices);
    window_includes_final_ = win_includes_final;
    yielding_ = yield;
    transition(Event::PLAN_SUCCEEDED);
    return result_;
}

auto FsmReplan::Impl::check_trajectory_collision(
    const ma_spline_opt::MAsplineOutput& out,
    double t_from,
    const grid_map::GridMap& grid_map,
    double hard_clearance
) const -> bool {
    if (!is_traj_valid(out)) {
        return true;
    }

    const double dur = ma_spline_opt::total_duration(out);
    const double brake_T = out.brake.duration;
    const double max_spatial_step = std::max(planner_config_.path_planning_params.dense_sample_resolution, 0.05);
    constexpr double kTimeStep = 0.05;
    ExecTrajSampler sampler(out);

    // 沿局部时间区间 [t_begin, t_end] 采样执行轨迹；相邻采样间距超过 max_spatial_step 时按线段细分，
    // 防止高速段漏检薄障碍物，同时保证区间起止端点精确受检。
    auto check_interval = [&](double t_begin, double t_end, double thr) -> bool {
        return for_each_traj_step(
            sampler,
            t_begin,
            t_end,
            kTimeStep,
            [&](const Eigen::Vector2d& prev_p, const Eigen::Vector2d& cur_p, bool first) {
                if (!first) {
                    const double seg_len = (cur_p - prev_p).norm();
                    if (seg_len > max_spatial_step) {
                        const int n = static_cast<int>(std::ceil(seg_len / max_spatial_step));
                        for (int j = 1; j < n; ++j) {
                            const double r = static_cast<double>(j) / n;
                            if (grid_map.isCollision(prev_p + r * (cur_p - prev_p), thr)) {
                                return true;
                            }
                        }
                    }
                }
                return grid_map.isCollision(cur_p, thr);
            }
        );
    };

    const double t_clamped = std::clamp(t_from, 0.0, dur);

    // 1. 若仍在非急停刹车段内，先检剩余刹车段 [t_clamped, brake_T]；
    //    若为急停刹车段（emergency=true），控制器原地发零速并在刹车结束后跳至样条起点，跳过刹车几何段。
    if (brake_T > 0.0 && t_clamped < brake_T && !out.brake.emergency) {
        const double brake_thr = brake_clearance_threshold(sampler.sample(t_clamped), grid_map, hard_clearance);
        if (check_interval(t_clamped, brake_T, brake_thr)) {
            return true;
        }
    }

    // 2. 仅检查剩余前向样条段 [max(t_clamped, brake_T), dur]，不检测已走过的身后路段
    return check_interval(std::max(t_clamped, brake_T), dur, hard_clearance);
}

auto FsmReplan::Impl::get_safe_pos(
    const Eigen::Vector2d& pos,
    const grid_map::GridMap& grid_map,
    const double& safe_threshold
) -> Eigen::Vector2d {
    if (!grid_map.isCollision(pos, safe_threshold)) {
        return pos;
    }
    Eigen::Vector2d safe = pos;
    constexpr double kMaxPush = 1.5; // 最大外推距离，避免把起点推得太远
    double pushed = 0.0;
    for (int i = 0; i < 200; ++i) {
        double d = 0.0;
        Eigen::Vector2d g;
        if (!grid_map.getDistanceAndGradient(safe, d, g)) {
            break;
        }
        const double gn = g.norm();
        if (gn < 1e-6) {
            break; // 梯度退化，无法继续外推
        }
        const double step = std::min((safe_threshold - d) + 0.05, kMaxPush - pushed);
        if (step <= 0.0) {
            break;
        }
        safe += (g / gn) * step; // 梯度指向远离障碍或指向地图内部方向
        pushed += step;
        if (!grid_map.isCollision(safe, safe_threshold) || pushed >= kMaxPush) {
            return safe;
        }
    }
    return safe;
}

// 沿速度方向匀减速刹停（参考 navkit backup_traj_optimizer_s4）：
// 1. 沿 v 方向在 ESDF 上射线检测，得到距离 < safe_threshold 前的可用距离 L_geo；
// 2. 常规刹车距离 L = v²/(2·brake_acc) 放得下就用 brake_acc；
// 3. 放不下就把减速度提到 v²/(2·L_geo)，上限 brake_acc_max；
// 4. 上限仍放不下：emergency=true，控制器在刹车段内直接发零速，参考段仍按 brake_acc_max 生成。
auto FsmReplan::Impl::plan_brake_segment(
    const Eigen::Vector2d& p0,
    const Eigen::Vector2d& v0,
    const grid_map::GridMap& grid_map,
    const double& safe_threshold
) const -> ma_spline_opt::BrakeSegment {
    ma_spline_opt::BrakeSegment brake;
    const double speed = v0.norm();
    if (speed < 1e-6) {
        return brake;
    }

    const auto& rp = planner_config_.replan_params;
    const double available = std::max(1e-3, planner_config_.path_planning_params.max_acc);
    const double a_nom = std::clamp(rp.brake_acc, 1e-3, available);
    const double a_cap = std::clamp(rp.brake_acc_max, a_nom, available);
    const Eigen::Vector2d dir = v0 / speed;

    // 射线最远只需检查以最小减速度刹停的距离
    const double max_check = speed * speed / (2.0 * a_nom);
    const double step = std::max(grid_map.getResolution() * 0.5, 0.02);
    const double thr = brake_clearance_threshold(p0, grid_map, safe_threshold);
    double l_geo = max_check;
    for (double s = step; s <= max_check + 1e-9; s += step) {
        if (grid_map.isCollision(p0 + dir * s, thr)) {
            l_geo = std::max(0.0, s - step);
            break;
        }
    }

    double a_brake = a_nom;
    if (l_geo < max_check - 1e-9) {
        a_brake = l_geo > 1e-3 ? speed * speed / (2.0 * l_geo) : std::numeric_limits<double>::infinity();
        if (a_brake > a_cap) {
            a_brake = a_cap;
            brake.emergency = true;
        }
    }

    brake.p0 = p0;
    brake.v0 = v0;
    brake.acc = -a_brake * dir;
    brake.duration = speed / a_brake;
    return brake;
}

} // namespace replan
