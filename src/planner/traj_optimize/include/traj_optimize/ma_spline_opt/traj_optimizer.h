#pragma once

#include "SplineTrajectory/SplineOptimizer.hpp"
#include "optimizer_config.h"
#include "cost.hpp"
#include "traj_optimize/esdf_Interface.hpp"
#include "utils/expected.hpp"
#include "utils/lbfgs.hpp"
#include "utils/logger.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace ma_spline_opt {

// ============================================================================
// 主优化器
// ============================================================================
template <typename ESDF>
class MaSplineTrajectoryOptimizer {
public:
    using Spline2D = SplineTrajectory::QuinticSplineND<2>;
    using Spline3D = SplineTrajectory::QuinticSplineND<3>;
    using Opt2D = SplineTrajectory::SplineOptimizer<Spline2D>;
    using Opt3D = SplineTrajectory::SplineOptimizer<Spline3D>;

    void set_config(const MaSplineOptimizerConfig& config) {
        config_ = config;
    }

    void set_esdf_interface(const ESDF* esdf) {
        esdf_ = esdf;
    }

    // ========================================================================
    // 统一入口
    // ========================================================================
    auto optimize(const MaSplineInput& input) -> MAsplineOutput;
    // 同步只读借用 esdf，返回或异常退出前自动清空内部指针，避免悬挂指向临时适配器。
    auto optimize(const MaSplineInput& input, const ESDF& esdf) -> MAsplineOutput;

    auto check_trajectory_collision(const MAsplineOutput& out, const ESDF* esdf, double safe_distance)->bool;

private:
    enum MaOptError{
        TIMED_TRAJ_NULL,
        LBFGS_OPT_FAILED,
        SYNC_WORKING_STATE_FAILED,
    };
    using output= tl::expected<MAsplineOutput,MaOptError>;

private:
    // ========================================================================
    // 2D xy 优化 L-BFGS 回调
    // ========================================================================
    struct CallbackCtx {
        Opt2D* optimizer = nullptr;
        MaObjective<Spline2D, ESDF>* objective = nullptr;
    };

    static double cost_callback_2d(void* instance, const Eigen::VectorXd& x, Eigen::VectorXd& g) {
        auto* c = static_cast<CallbackCtx*>(instance);
        return c->optimizer->evaluate(x, g, *c->objective).cost;
    }
    auto optimize_2d_stage(
        const SplineTrajectory::SplineInput<2>& problem,
        const SplineTrajectory::OptimizationMask& mask,
        const StageOptimizerConfig& stage,
        bool split_esdf,
        const std::vector<ViaPointAnchor>* via_anchors,
        Eigen::VectorXd& x,
        double& final_cost
    ) -> bool;
    // ========================================================================
    // 2D xy 轨迹优化
    // 直接使用 timed_trajectory，不降采样
    // 点密度由上游 time_resolution 控制
    // ========================================================================
    auto optimize_xy(const MaSplineInput& input) -> output;

private:
    struct CallbackCtx3D {
        Opt3D* optimizer = nullptr;
        MaObjective<Spline3D, ESDF>* objective = nullptr;
    };
    static double cost_callback_3d(void* instance, const Eigen::VectorXd& x, Eigen::VectorXd& g) {
        auto* c = static_cast<CallbackCtx3D*>(instance);
        return c->optimizer->evaluate(x, g, *c->objective).cost;
    }
    auto optimize_3d_stage(
        const SplineTrajectory::SplineInput<3>& problem,
        const SplineTrajectory::OptimizationMask& mask,
        const StageOptimizerConfig& stage,
        bool split_esdf,
        const std::vector<ViaPointAnchor>* via_anchors,
        Eigen::VectorXd& x,
        double& final_cost
    ) -> bool;

    // ========================================================================
    // 联合优化 (x,y,yaw)
    // ========================================================================
    auto optimize_xy_yaw_joint(const MaSplineInput& input) -> output;

private:
    MaSplineOptimizerConfig config_;
    const ESDF* esdf_ = nullptr;

    Opt2D optimizer_2d_;
    Opt3D optimizer_3d_;
};

inline auto
compute_via_anchor_times(const std::vector<ViaPointAnchor>& anchors, const std::vector<double>& time_segments)
    -> std::vector<double> {
    std::vector<double> times;
    times.reserve(anchors.size());
    const int num_segs = static_cast<int>(time_segments.size());
    for (const auto& anchor: anchors) {
        const int k_limit = std::clamp(anchor.knot_index, 0, num_segs);
        double t_acc = 0.0;
        for (int j = 0; j < k_limit; ++j) {
            t_acc += time_segments[static_cast<size_t>(j)];
        }
        times.push_back(t_acc);
    }
    return times;
}

inline auto extend_xy_with_zero_yaw(const SplineTrajectory::PPolyND<2, 6>& xy_poly)
    -> SplineTrajectory::PPolyND<3, 6> {
    if (!xy_poly.isValid()) return {};

    const auto& c2 = xy_poly.coefficients();
    SplineTrajectory::PPolyND<3, 6>::CoefficientMatrix c3(c2.rows(), 3);
    c3.leftCols<2>() = c2;
    c3.col(2).setZero();

    return SplineTrajectory::PPolyND<3, 6>::create(
        xy_poly.breakpoints(),
        c3,
        xy_poly.coefficientCount()
    );
}

template <typename ESDF>
auto MaSplineTrajectoryOptimizer<ESDF>::check_trajectory_collision(
    const MAsplineOutput& out,
    const ESDF* esdf,
    double safe_distance
) ->bool {
    if (!out.success || !out.trajectory.isValid()) return false;

    const auto& traj = out.trajectory;
    auto sampler = traj.makeSampler<0>();

    for (double t = traj.startTime(); t <= traj.endTime() + 1e-6; t += 0.05) {
        Eigen::Vector2d p = sampler.evaluate(t).head<2>();

        if (esdf && esdf->isCollision(p.x(), p.y(), safe_distance)) {
            return false;
        }
    }

    return true;
}
template<typename ESDF>
auto MaSplineTrajectoryOptimizer<ESDF>::optimize(const MaSplineInput& input, const ESDF& esdf) -> MAsplineOutput {
    struct ScopedEsdfReset {
        const ESDF*& slot;
        ~ScopedEsdfReset() {
            slot = nullptr;
        }
    };
    esdf_ = &esdf;
    ScopedEsdfReset reset_guard {esdf_};
    return optimize(input);
}

template <typename ESDF>
auto MaSplineTrajectoryOptimizer<ESDF>::optimize(const MaSplineInput& input) -> MAsplineOutput {
    switch (input.model) {
        case OMNI_XY_YAW_JOINT: {
            auto result = optimize_xy_yaw_joint(input);

            if (!result) {
                MAsplineOutput out;
                out.success = false;
                return out;
            }

            return std::move(result.value());
        }

        case OMNI_XY: {
            auto result = optimize_xy(input);

            if (!result) {
                MAsplineOutput out;
                out.success = false;
                return out;
            }

            return std::move(result.value());
        }
    }

    return MAsplineOutput {};
}

// ========================================================================
// 2D xy 轨迹优化
// 直接使用 timed_trajectory，不降采样
// 点密度由上游 time_resolution 控制
// ========================================================================
template <typename ESDF>
auto MaSplineTrajectoryOptimizer<ESDF>::optimize_xy(const MaSplineInput& input) -> output {
    MAsplineOutput out;

    const auto& timed = input.timed_trajectory;
    if (timed.size() < 2) {
        logger::warn(logger::traj_opt, "timed tarj null");
        return tl::make_unexpected(MaOptError::TIMED_TRAJ_NULL);
    }
    // 构造 problem
    const int N = static_cast<int>(timed.size()) - 1;
    SplineTrajectory::SplineInput<2> problem;
    problem.start_time = timed.front().t;
    problem.durations.reserve(N);
    problem.waypoints.resize(timed.size(), 2);
    for (size_t i = 0; i < timed.size(); ++i) {
        problem.waypoints.row(static_cast<Eigen::Index>(i)) = timed[i].pos.transpose();
        if (i > 0) {
            problem.durations.push_back(timed[i].t - timed[i - 1].t);
        }
    }

    problem.boundary.start.v = input.start_vel;
    problem.boundary.end.v = input.end_vel;
    problem.boundary.start.a = input.start_acc;
    problem.boundary.end.a = input.end_acc;

    SplineTrajectory::OptimizationMask mask;
    mask.durations.assign(N, 1);
    mask.waypoints.assign(N + 1, 1);
    mask.waypoints.front() = 0;
    mask.waypoints.back() = 0;

    Eigen::VectorXd x;

    double cost_stage1 = 0.0;
    if (!optimize_2d_stage(problem, mask, config_.stage1, false, &input.via_anchors, x, cost_stage1)) {
        logger::warn(logger::traj_opt, "lbfgs opt1 failed");
        return tl::make_unexpected(MaOptError::LBFGS_OPT_FAILED);
    }

    const Eigen::VectorXd x_stage1 = x;
    double cost_stage2 = 0.0;
    if (!optimize_2d_stage(problem, mask, config_.stage2, true, &input.via_anchors, x, cost_stage2)) {
        logger::warn(logger::traj_opt, "lbfgs opt2 failed, keep stage1");
        x = x_stage1;
        cost_stage2 = cost_stage1;
    }

    // 同步最终结果
    auto status = optimizer_2d_.update(x);
    if (!status) {
        logger::warn(logger::traj_opt, "synchronize owrk state failed");
        return tl::make_unexpected(MaOptError::SYNC_WORKING_STATE_FAILED);
    }
    const auto params = optimizer_2d_.parameters();
    out.trajectory = extend_xy_with_zero_yaw(optimizer_2d_.polynomial());
    out.time_segments = params.durations;
    out.start_time = params.start_time;
    out.via_anchor_times = compute_via_anchor_times(input.via_anchors, out.time_segments);
    out.cost = cost_stage2;
    out.success = out.trajectory.isValid();

    return out;
}

template<typename ESDF>
auto MaSplineTrajectoryOptimizer<ESDF>::optimize_2d_stage(
    const SplineTrajectory::SplineInput<2>& problem,
    const SplineTrajectory::OptimizationMask& mask,
    const StageOptimizerConfig& stage,
    bool split_esdf,
    const std::vector<ViaPointAnchor>* via_anchors,
    Eigen::VectorXd& x,
    double& final_cost
) -> bool {
    SplineTrajectory::OptimizerOptions opt_cfg1;
    opt_cfg1.energy_weight = stage.rho_energy;
    opt_cfg1.integration_steps = config_.integral_num_steps;
    opt_cfg1.mask = mask;

    MaObjective<Spline2D, ESDF> objective1;
    objective1.parameter.time_cost.w_time = stage.weight_time;
    objective1.parameter.time_cost.w_mean = stage.weight_mean_time;
    objective1.parameter.time_cost.mean_lower = stage.mean_lower;
    objective1.parameter.time_cost.mean_upper = stage.mean_upper;
    objective1.parameter.time_cost.w_min_time = stage.weight_min_time;
    objective1.parameter.time_cost.min_time = stage.min_time;
    objective1.parameter.via_cost.anchors = via_anchors;

    objective1.integral.esdf = esdf_;
    objective1.integral.split_esdf = split_esdf;
    objective1.integral.w_obs = stage.weight_obstacle;
    objective1.integral.safe_distance = config_.safe_distance;
    objective1.integral.w_vel = stage.weight_vel;
    objective1.integral.w_acc = stage.weight_acc;
    objective1.integral.v_max = config_.v_max;
    objective1.integral.a_max = config_.a_max;

    auto status1 = optimizer_2d_.prepare(problem, opt_cfg1, objective1);
    if (!status1) {
        return false;
    }
    if (x.size() == 0) {
        x = optimizer_2d_.initialGuess();
    } else if (x.size() != optimizer_2d_.decisionDimension() || !x.allFinite()) {
        return false;
    }

    CallbackCtx cb {&optimizer_2d_, &objective1};

    lbfgs::lbfgs_parameter_t params;
    params.max_iterations = stage.max_iterations;
    params.g_epsilon = stage.g_epsilon;
    params.mem_size = stage.lbfgs_mem_size;
    params.past = 3;
    params.delta = stage.lbfgs_delta;
    params.min_step = 1e-32;

    const int result = lbfgs::lbfgs_optimize(
        x,
        final_cost,
        &MaSplineTrajectoryOptimizer::cost_callback_2d,
        nullptr,
        nullptr,
        &cb,
        params
    );
    if(result<0){
        logger::error(logger::traj_opt, "L-BFGS failed: {}",lbfgs::lbfgs_strerror(result));
    }
    return result >= 0 && std::isfinite(final_cost) && x.allFinite();
};

template<typename ESDF>
auto MaSplineTrajectoryOptimizer<ESDF>::optimize_3d_stage(
    const SplineTrajectory::SplineInput<3>& problem,
    const SplineTrajectory::OptimizationMask& mask,
    const StageOptimizerConfig& stage,
    bool split_esdf,
    const std::vector<ViaPointAnchor>* via_anchors,
    Eigen::VectorXd& x,
    double& final_cost
) -> bool {
    SplineTrajectory::OptimizerOptions opt_cfg;
    opt_cfg.energy_weight = stage.rho_energy;
    opt_cfg.integration_steps = config_.integral_num_steps;
    opt_cfg.mask = mask;

    //使用 RobotIntegralCost<3>
    /**p.head<2>() 用于 ESDF；
        v.head<2>() 用于 XY 速度约束；
        a.head<2>() 用于 XY 加速度约束；
        v[2] 用于 yaw rate；
        a[2] 用于 yaw acceleration。 
    */
    MaObjective<Spline3D, ESDF> objective;
    objective.integral.esdf = esdf_;
    objective.integral.split_esdf = split_esdf;
    objective.integral.w_obs = stage.weight_obstacle;
    objective.integral.safe_distance = config_.safe_distance;

    objective.integral.w_vel = stage.weight_vel;
    objective.integral.w_acc = stage.weight_acc;
    objective.integral.v_max = config_.v_max;
    objective.integral.a_max = config_.a_max;

    objective.integral.w_yaw_vel = config_.weight_yaw_vel;
    objective.integral.w_yaw_acc = config_.weight_yaw_acc;
    objective.integral.yaw_rate_max = config_.yaw_rate_max;
    objective.integral.yaw_acc_max = config_.yaw_acc_max;

    //时间代价保持不变
    objective.parameter.time_cost.w_time = stage.weight_time;
    objective.parameter.time_cost.w_mean = stage.weight_mean_time;
    objective.parameter.time_cost.mean_lower = stage.mean_lower;
    objective.parameter.time_cost.mean_upper = stage.mean_upper;
    objective.parameter.time_cost.w_min_time = stage.weight_min_time;
    objective.parameter.time_cost.min_time = stage.min_time;
    objective.parameter.via_cost.anchors = via_anchors;

    auto status = optimizer_3d_.prepare(problem, opt_cfg, objective);
    if (!status) return false;

    if (x.size() == 0) {
        x = optimizer_3d_.initialGuess();
    } else if (x.size() != optimizer_3d_.decisionDimension() || !x.allFinite()) {
        return false;
    }

    CallbackCtx3D callback_ctx;
    callback_ctx.optimizer = &optimizer_3d_;
    callback_ctx.objective = &objective;

    lbfgs::lbfgs_parameter_t params;
    params.max_iterations = stage.max_iterations;
    params.g_epsilon = stage.g_epsilon;
    params.mem_size = stage.lbfgs_mem_size;
    params.past = 3;
    params.delta = stage.lbfgs_delta;
    params.min_step = 1e-32;

    const int result = lbfgs::lbfgs_optimize(
        x,
        final_cost,
        &MaSplineTrajectoryOptimizer::cost_callback_3d,
        nullptr,
        nullptr,
        &callback_ctx,
        params
    );

    return result >= 0 && std::isfinite(final_cost) && x.allFinite();
}

template <typename ESDF>
auto MaSplineTrajectoryOptimizer<ESDF>::optimize_xy_yaw_joint(const MaSplineInput& input) -> output {
    MAsplineOutput out;

    //构造三维 waypoint
    const auto& timed = input.timed_trajectory;

    if (timed.size() < 2) {
        return tl::make_unexpected(MaOptError::TIMED_TRAJ_NULL);
    }
    const int N = static_cast<int>(timed.size()) - 1;
    SplineTrajectory::SplineInput<3> problem;
    problem.start_time = timed.front().t;
    problem.durations.reserve(N);
    problem.waypoints.resize(timed.size(), 3);

    const auto yaw_unwrapped = build_unwrapped_yaw(timed);

    for (size_t i = 0; i < timed.size(); ++i) {
        problem.waypoints(static_cast<Eigen::Index>(i), 0) = timed[i].pos.x();
        problem.waypoints(static_cast<Eigen::Index>(i), 1) = timed[i].pos.y();
        problem.waypoints(static_cast<Eigen::Index>(i), 2) = yaw_unwrapped[i];
        if (i > 0) {
            problem.durations.push_back(timed[i].t - timed[i - 1].t);
        }
    }

    //构造三维边界条件
    problem.boundary.start.v << input.start_vel.x(), input.start_vel.y(), input.start_yaw_rate;
    problem.boundary.start.a << input.start_acc.x(), input.start_acc.y(), input.start_yaw_acc;
    problem.boundary.end.v << input.end_vel.x(), input.end_vel.y(), input.end_yaw_rate;
    problem.boundary.end.a << input.end_acc.x(), input.end_acc.y(), input.end_yaw_acc;

    //构造优化 mask
    SplineTrajectory::OptimizationMask mask;
    mask.durations.assign(N, 1);
    mask.waypoints.assign(N + 1, 1);

    // 起点、终点固定
    mask.waypoints.front() = 0;
    mask.waypoints.back() = 0;

    Eigen::VectorXd x;

    double cost_stage1 = 0.0;
    if (!optimize_3d_stage(problem, mask, config_.stage1, false, &input.via_anchors, x, cost_stage1)) {
        return tl::make_unexpected(MaOptError::LBFGS_OPT_FAILED);
    }

    const Eigen::VectorXd x_stage1 = x;
    double cost_stage2 = 0.0;
    if (!optimize_3d_stage(problem, mask, config_.stage2, true, &input.via_anchors, x, cost_stage2)) {
        logger::warn(logger::traj_opt, "lbfgs opt2 failed, keep stage1");
        x = x_stage1;
        cost_stage2 = cost_stage1;
    }

    auto status = optimizer_3d_.update(x);
    if (!status) {
        return tl::make_unexpected(MaOptError::SYNC_WORKING_STATE_FAILED);
    }
    const auto params = optimizer_3d_.parameters();
    out.trajectory = optimizer_3d_.copyPolynomial();
    out.time_segments = params.durations;
    out.start_time = params.start_time;
    out.via_anchor_times = compute_via_anchor_times(input.via_anchors, out.time_segments);
    out.cost = cost_stage2;
    out.success = out.trajectory.isValid();
    return out;
}
} // namespace ma_spline_opt