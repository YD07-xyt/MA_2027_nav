#pragma once

#include <Eigen/Core>
#include <Eigen/Sparse>
#include <OsqpEigen/Solver.hpp>
#include "controller/execution_safety.hpp"
#include "controller/traj_interface.hpp"
#include <chrono>
#include <memory>
#include <vector>

namespace control {
static constexpr int K_STATE_DIM = 4; // x, y, vx, vy
static constexpr int K_INPUT_DIM = 2; // ax, ay
using StateVector = Eigen::Matrix<double, K_STATE_DIM, 1>;
using InputVector = Eigen::Matrix<double, K_INPUT_DIM, 1>;
struct MpcParam {
    int N = 20;
    double dt = 0.05;

    // 状态权重
    Eigen::Matrix<double, K_STATE_DIM, K_STATE_DIM> Q = Eigen::Matrix<double, K_STATE_DIM, K_STATE_DIM>::Zero();
    Eigen::Matrix<double, K_STATE_DIM, K_STATE_DIM> QN = Eigen::Matrix<double, K_STATE_DIM, K_STATE_DIM>::Zero();

    // 控制权重
    Eigen::Matrix<double, K_INPUT_DIM, K_INPUT_DIM> R = Eigen::Matrix<double, K_INPUT_DIM, K_INPUT_DIM>::Zero();
    Eigen::Matrix<double, K_INPUT_DIM, K_INPUT_DIM> Rd = Eigen::Matrix<double, K_INPUT_DIM, K_INPUT_DIM>::Zero();

    // 状态/控制限幅
    StateVector x_min = StateVector::Constant(-10.0);
    StateVector x_max = StateVector::Constant(10.0);
    InputVector u_min = InputVector::Constant(-3.0);
    InputVector u_max = InputVector::Constant(3.0);

    // 上一个控制量，用于 Rd 项
    InputVector u_prev = InputVector::Zero();
};

// 只在起步段沿 MPC 已选的方向补足速度请求，避免低速静摩擦；短路径、折叠与制动由调用方排除。
inline auto launch_request(
    const InputVector& acceleration,
    const Eigen::Vector2d& ahead,
    const Eigen::Vector2d& measured,
    double start_acc,
    double max_acc
) -> double {
    const double speed = ahead.norm();
    if (start_acc <= 0. || speed < .1 || measured.norm() >= .5 || measured.dot(ahead) < -.03 * speed
        || acceleration.dot(ahead) < .9 * acceleration.norm() * speed || acceleration.norm() < .05)
        return 0.;
    return std::min({.5, .25 * start_acc, .25 * max_acc});
}

// 用实际控制周期（秒）积分世界系速度（m/s）。caution 为预警强度 [0,1]，launch 为起步请求 (m/s)。
// measured 保留原始测速，刹车时不允许再加速或反向。调用方随后应用折叠门禁和制动复核。
inline auto limited_velocity(
    const MpcParam& bounds,
    const Eigen::Vector2d& previous,
    const Eigen::Vector2d& measured,
    const InputVector& acceleration,
    double dt,
    double max_acc,
    double max_vel,
    double caution,
    bool braking,
    double launch
) -> Eigen::Vector2d {
    const Eigen::Vector2d error = previous - measured.cwiseMax(bounds.x_min.tail<2>()).cwiseMin(bounds.x_max.tail<2>());
    const bool starting = launch > 0 && !braking && caution <= 0;
    // 起步段允许额外一个预测步的速度差；实际增量仍逐拍限幅。
    const double lead_dt = bounds.dt * (starting ? 2. : 1.);
    const Eigen::Vector2d lead = error.cwiseMax(bounds.u_min * lead_dt).cwiseMin(bounds.u_max * lead_dt);
    Eigen::Vector2d requested = lead - error + acceleration * dt;
    // 速度下限只作为请求，不能跳过分轴和合加速度限制，也不能在时钟暂停时推进。
    if (starting && previous.norm() < launch && acceleration.norm() > 0.) {
        const double extra = std::min(max_acc * dt, launch - previous.norm());
        requested = lead - error + std::max(extra, acceleration.norm() * dt) * acceleration.normalized();
    }
    if (caution > 0 && !braking) {
        // 原先整向量替换成制动，连横向绕行也被抹掉。只压低沿当前速度的分量，保留转向。
        const Eigen::Vector2d along = (previous.norm() > 1e-6 ? previous : requested).normalized();
        const double longitudinal = requested.dot(along);
        const double cap = std::max(-previous.norm(), (1. - 2. * caution) * max_acc * dt);
        requested -= std::max(0., longitudinal - cap) * along;
    }
    Eigen::Vector2d delta = requested.cwiseMax(bounds.u_min * dt).cwiseMin(bounds.u_max * dt);
    const double max_step = max_acc * dt;
    if (delta.norm() > max_step) delta *= max_step / delta.norm();
    Eigen::Vector2d velocity = (previous + delta).cwiseMax(bounds.x_min.tail<2>()).cwiseMin(bounds.x_max.tail<2>());
    if (velocity.norm() > max_vel) velocity *= max_vel / velocity.norm();
    if (braking) {
        const double cap = std::min(previous.norm(), measured.norm());
        if (velocity.dot(measured) <= 0.) velocity.setZero();
        else if (velocity.norm() > cap) velocity *= cap / velocity.norm();
    }
    return velocity;
}

// ============================================================
// MPC
// ============================================================
template<typename Trajectory>
class Mpc {
public:
    using TrajectoryPtr = std::shared_ptr<Trajectory>;

    explicit Mpc(const MpcParam& param);
    ~Mpc() = default;

    void set_trajectory(TrajectoryPtr traj);

    bool solve(const StateVector& x0, double t_now, InputVector& u_cmd);

    bool solve(
        const StateVector& x0,
        double t_now,
        InputVector& u_cmd,
        std::vector<StateVector>& predicted_states,
        std::vector<InputVector>& predicted_inputs
    );

    // 控制组单写。借用本拍地图与运动快照，now 为接收时钟，t_now 为样条局部秒数。
    // 至多两次 QP；失败返回 false 时输出不可用。成功仍需调用方用最新快照独立复核。
    bool solve_tracking(
        const StateVector& x0,
        double t_now,
        InputVector& u_cmd,
        std::vector<StateVector>& states,
        std::vector<InputVector>& inputs,
        const ma_map::MotionFrame& motion,
        double now,
        double margin,
        const grid_map::GridMap& map,
        bool allow_refine
    );

private:
    Mpc(const MpcParam& param, bool soft);
    const bool soft_;
    std::unique_ptr<Mpc> avoidance_; // 初始化时另建固定稀疏结构，常规跟踪不承担松弛变量开销。
    void discretize();
    void init_solver();
    bool build_problem(
        const StateVector& x0,
        double t_now,
        const ma_map::MotionFrame* motion,
        double now,
        double margin,
        std::span<const StateVector> primary,
        double pace
    );
    bool solve_qp(
        const StateVector& x0,
        double t_now,
        InputVector& u_cmd,
        std::vector<StateVector>& states,
        std::vector<InputVector>& inputs,
        const ma_map::MotionFrame* motion,
        double now,
        double margin,
        std::span<const StateVector> primary,
        double pace = 1.
    );

    MpcParam param_;
    TrajectoryPtr traj_;

    // 离散模型
    Eigen::Matrix<double, K_STATE_DIM, K_STATE_DIM> A_;
    Eigen::Matrix<double, K_STATE_DIM, K_INPUT_DIM> B_;

    // OSQP
    OsqpEigen::Solver solver_;

    // QP 数据
    Eigen::SparseMatrix<double> H_;
    Eigen::VectorXd g_;
    Eigen::SparseMatrix<double> A_lin_;
    Eigen::VectorXd lb_;
    Eigen::VectorXd ub_;

    int n_vars_ = 0;
    int n_constraints_ = 0;
};

// ============================================================
// 构造函数
// ============================================================
template<typename Trajectory>
Mpc<Trajectory>::Mpc(const MpcParam& param): Mpc(param, false) {
    avoidance_.reset(new Mpc(param, true));
}

template<typename Trajectory>
Mpc<Trajectory>::Mpc(const MpcParam& param, bool soft): soft_(soft), param_(param) {
    // 1. 离散化世界系线性模型
    discretize();

    // 2. 初始化 OSQP，并一次性构建常数矩阵 H_ / A_lin_
    init_solver();
}

// ============================================================
// 设置轨迹接口
// ============================================================
template<typename Trajectory>
auto Mpc<Trajectory>::set_trajectory(TrajectoryPtr traj) ->void{
    if (avoidance_) avoidance_->traj_ = traj;
    traj_ = std::move(traj);
}

// ============================================================
// 离散化模型
//
// 状态：
//   x = [x, y, vx, vy]^T
//
// 控制：
//   u = [ax, ay]^T
//
// 离散模型：
//   x_{k+1} = A_d x_k + B_d u_k
// ============================================================
template<typename Trajectory>
auto Mpc<Trajectory>::discretize()->void {
    const double dt = param_.dt;
    constexpr int kStateDim = K_STATE_DIM; // 4
    constexpr int kInputDim = K_INPUT_DIM; // 2
    constexpr int kVelDim = kStateDim - 2; // 2

    // A_d = I + A * dt
    A_ = Eigen::Matrix<double, kStateDim, kStateDim>::Identity();
    A_.template block<kVelDim, kVelDim>(0, 2) = Eigen::Matrix<double, kVelDim, kVelDim>::Identity() * dt;

    // B_d = B * dt
    B_ = Eigen::Matrix<double, kStateDim, kInputDim>::Zero();
    B_.template block<kVelDim, kInputDim>(2, 0) = Eigen::Matrix<double, kVelDim, kInputDim>::Identity() * dt;
}

// ============================================================
// 初始化 OSQP
//
// 决策变量：
//   z = [x_0, x_1, ..., x_N, u_0, u_1, ..., u_{N-1}]
//
// 约束：
//   1. 初始状态等式：4
//   2. 动力学等式：N * 4
//   3. 速度不等式：N * 2       只约束 vx, vy，且 k = 1...N
//   4. 控制不等式：N * 2
// ============================================================
template<typename Trajectory>
auto Mpc<Trajectory>::init_solver()->void {
    const int N = param_.N;
    constexpr int kStateDim = K_STATE_DIM; // 4
    constexpr int kInputDim = K_INPUT_DIM; // 2

    const int nx = kStateDim;
    const int nu = kInputDim;

    const int slack = soft_ ? 2 * N : 0;
    n_vars_ = nx * (N + 1) + nu * N + slack;

    // 只对 vx,vy 做状态硬约束，k=1..N
    const int n_eq = nx + N * nx;
    const int n_ineq_state = N * 2;
    const int n_ineq_u = N * nu;
    n_constraints_ = n_eq + n_ineq_state + n_ineq_u + 2 * slack;

    H_.resize(n_vars_, n_vars_);
    g_.resize(n_vars_);
    A_lin_.resize(n_constraints_, n_vars_);
    lb_.resize(n_constraints_);
    ub_.resize(n_constraints_);

    g_.setZero();
    lb_.setZero();
    ub_.setZero();
    // ============================================================
    // 构建 Hessian H_（常数）
    // ============================================================
    H_.setZero();
    std::vector<Eigen::Triplet<double>> h_triplets;

    // 状态代价
    for (int k = 0; k <= N; ++k) {
        const auto& Qk = (k == N) ? param_.QN : param_.Q;
        const int offset = k * nx;

        for (int i = 0; i < nx; ++i) {
            h_triplets.emplace_back(offset + i, offset + i, 2.0 * Qk(i, i));
        }
    }

    // 控制代价 + 控制增量代价
    for (int k = 0; k < N; ++k) {
        const int offset = nx * (N + 1) + k * nu;

        for (int i = 0; i < nu; ++i) {
            h_triplets.emplace_back(offset + i, offset + i, 2.0 * param_.R(i, i));
        }

        // Rd：惩罚 u_k - u_{k-1}
        if (k > 0) {
            const int prev_offset = nx * (N + 1) + (k - 1) * nu;

            for (int i = 0; i < nu; ++i) {
                h_triplets.emplace_back(offset + i, offset + i, 2.0 * param_.Rd(i, i));
                h_triplets.emplace_back(prev_offset + i, prev_offset + i, 2.0 * param_.Rd(i, i));
                h_triplets.emplace_back(offset + i, prev_offset + i, -2.0 * param_.Rd(i, i));
                h_triplets.emplace_back(prev_offset + i, offset + i, -2.0 * param_.Rd(i, i));
            }
        }
    }

    for (int i = n_vars_ - slack; i < n_vars_; ++i)
        h_triplets.emplace_back(i, i, 2. * 90.);
    H_.setFromTriplets(h_triplets.begin(), h_triplets.end());

    // ============================================================
    // 构建固定稀疏模式。动态 QP 仅更新法向系数。
    // ============================================================
    A_lin_.setZero();
    std::vector<Eigen::Triplet<double>> a_triplets;
    int row = 0;

    // 1. 初始状态等式约束
    for (int i = 0; i < nx; ++i) {
        a_triplets.emplace_back(row, i, 1.0);
        ++row;
    }

    // 2. 动力学等式约束
    for (int k = 0; k < N; ++k) {
        const int xk_offset = k * nx;
        const int xk1_offset = (k + 1) * nx;
        const int uk_offset = nx * (N + 1) + k * nu;

        for (int i = 0; i < nx; ++i) {
            a_triplets.emplace_back(row, xk1_offset + i, 1.0);

            for (int j = 0; j < nx; ++j) {
                if (std::abs(A_(i, j)) > 1e-12) {
                    a_triplets.emplace_back(row, xk_offset + j, -A_(i, j));
                }
            }

            for (int j = 0; j < nu; ++j) {
                if (std::abs(B_(i, j)) > 1e-12) {
                    a_triplets.emplace_back(row, uk_offset + j, -B_(i, j));
                }
            }

            ++row;
        }
    }

    // 3. 状态不等式：只约束 vx,vy，且 k = 1...N
    //    状态布局: [x, y, vx, vy]
    for (int k = 1; k <= N; ++k) {
        const int offset = k * nx;

        // vx
        a_triplets.emplace_back(row, offset + 2, 1.0);
        ++row;

        // vy
        a_triplets.emplace_back(row, offset + 3, 1.0);
        ++row;
    }

    // 4. 控制不等式
    for (int k = 0; k < N; ++k) {
        const int offset = nx * (N + 1) + k * nu;

        for (int i = 0; i < nu; ++i) {
            a_triplets.emplace_back(row, offset + i, 1.0);
            ++row;
        }
    }

    for (int i = 0; i < slack; ++i) {
        const int col = nx * (1 + i / 2);
        a_triplets.emplace_back(row, col, 1.);
        a_triplets.emplace_back(row, col + 1, 1.);
        a_triplets.emplace_back(row++, n_vars_ - slack + i, 1.);
        a_triplets.emplace_back(row++, n_vars_ - slack + i, 1.);
    }
    A_lin_.setFromTriplets(a_triplets.begin(), a_triplets.end());

    // ============================================================
    // 初始化 OSQP
    // ============================================================
    solver_.settings()->setVerbosity(false);
    solver_.settings()->setWarmStart(true);
    if (soft_) {
        // 换边和解除软约束时，默认容差会让上拍侧向加速度残留到首拍。
        solver_.settings()->setAbsoluteTolerance(1e-5);
        solver_.settings()->setRelativeTolerance(1e-5);
        solver_.settings()->setMaxIteration(300);
    }

    solver_.data()->setNumberOfVariables(n_vars_);
    solver_.data()->setNumberOfConstraints(n_constraints_);

    solver_.data()->setHessianMatrix(H_);
    solver_.data()->setGradient(g_);
    solver_.data()->setLinearConstraintsMatrix(A_lin_);
    solver_.data()->setLowerBound(lb_);
    solver_.data()->setUpperBound(ub_);

    solver_.initSolver();
}

// ============================================================
// 构建每帧 QP 数据
// ============================================================
template<typename Trajectory>
auto Mpc<Trajectory>::build_problem(
    const StateVector& x0,
    double t_now,
    const ma_map::MotionFrame* motion,
    double now,
    double margin,
    std::span<const StateVector> primary,
    double pace
) -> bool {
    if (!traj_ || !traj_->valid()) {
        return false;
    }

    const int N = param_.N;
    constexpr int kStateDim = K_STATE_DIM;
    constexpr int kInputDim = K_INPUT_DIM;

    const int nx = kStateDim;
    const int nu = kInputDim;

    // 1. 采样参考轨迹
    std::vector<typename Trajectory::ReferencePoint> refs;
    traj_->sample_sequence(t_now, pace * param_.dt, N, refs);

    if (refs.size() < static_cast<size_t>(N + 1)) {
        return false;
    }
    if (pace < 1.) {
        // 仅改变跟踪参考，动力学和障碍预测始终使用真实 dt。
        for (auto& ref: refs) {
            ref.state.template tail<2>() *= pace;
            ref.input *= pace * pace;
        }
    } else if (!primary.empty()) {
        double t = t_now;
        for (int k = 1; k <= N; ++k) {
            const Eigen::Vector2d v = primary[k].tail<2>(), ref = refs[k].state.template tail<2>();
            const double scale =
                v.norm() > .2 && ref.norm() > .2 ? std::clamp(v.normalized().dot(ref.normalized()), .35, 1.) : 1.;
            t += scale * param_.dt;
            if (!traj_->sample(t, refs[k])) return false;
        }
    }

    // ============================================================
    // 2. 更新梯度 g_
    // ============================================================
    g_.setZero();

    for (int k = 0; k <= N; ++k) {
        const auto& Qk = (k == N) ? param_.QN : param_.Q;
        const int offset = k * nx;

        g_.segment(offset, nx) = -2.0 * Qk * refs[k].state;
    }

    for (int k = 0; k < N; ++k) {
        const int offset = nx * (N + 1) + k * nu;

        g_.segment(offset, nu) = -2.0 * param_.R * refs[k].input;
    }

    // ============================================================
    // 3. 更新约束边界 lb_ / ub_
    // ============================================================
    lb_.setZero();
    ub_.setZero();

    int row = 0;

    // 3.1 初始状态等式约束
    for (int i = 0; i < nx; ++i) {
        lb_(row) = x0(i);
        ub_(row) = x0(i);
        ++row;
    }

    // 3.2 动力学等式约束
    for (int k = 0; k < N; ++k) {
        for (int i = 0; i < nx; ++i) {
            lb_(row) = 0.0;
            ub_(row) = 0.0;
            ++row;
        }
    }

    // 3.3 状态不等式：只约束 vx,vy，k = 1...N
    for (int k = 1; k <= N; ++k) {
        // vx
        lb_(row) = param_.x_min(2);
        ub_(row) = param_.x_max(2);
        ++row;

        // vy
        lb_(row) = param_.x_min(3);
        ub_(row) = param_.x_max(3);
        ++row;
    }

    // 3.4 控制不等式
    for (int k = 0; k < N; ++k) {
        for (int i = 0; i < nu; ++i) {
            lb_(row) = param_.u_min(i);
            ub_(row) = param_.u_max(i);
            ++row;
        }
    }

    if (soft_) {
        // n·(p - ref) + ε >= 0.15 - gap(ref), ε >= 0。空槽解除约束，不沿用上拍下界。
        for (int k = 1; k <= N; ++k) {
            const Eigen::Vector2d p = refs[k].state.template head<2>();
            for (const auto& s: motion->nearest(p, k * param_.dt, now, margin)) {
                const bool active = s.gap < .35;
                A_lin_.coeffRef(row, k * nx) = active ? s.normal.x() : 0.;
                A_lin_.coeffRef(row, k * nx + 1) = active ? s.normal.y() : 0.;
                lb_(row) = active ? s.normal.dot(p) + .15 - s.gap : -1e20;
                ub_(row++) = 1e20;
                ub_(row++) = 1e20;
            }
        }
        if (!solver_.updateLinearConstraintsMatrix(A_lin_)) return false;
    }
    return true;
}

// ============================================================
// 求解 MPC，只返回当前控制量
// ============================================================
template<typename Trajectory>
auto Mpc<Trajectory>::solve(const StateVector& x0, double t_now, InputVector& u_cmd) ->bool{
    std::vector<StateVector> states;
    std::vector<InputVector> inputs;

    return solve(x0, t_now, u_cmd, states, inputs);
}

// ============================================================
// 求解 MPC，返回控制量和预测轨迹
// ============================================================
template<typename Trajectory>
auto Mpc<Trajectory>::solve(
    const StateVector& x0,
    double t_now,
    InputVector& u_cmd,
    std::vector<StateVector>& predicted_states,
    std::vector<InputVector>& predicted_inputs
) -> bool {
    return solve_qp(x0, t_now, u_cmd, predicted_states, predicted_inputs, nullptr, 0., 0., {});
}

template<typename Trajectory>
auto Mpc<Trajectory>::solve_tracking(
    const StateVector& x0,
    double t_now,
    InputVector& u_cmd,
    std::vector<StateVector>& states,
    std::vector<InputVector>& inputs,
    const ma_map::MotionFrame& motion,
    double now,
    double margin,
    const grid_map::GridMap& map,
    bool allow_refine
) -> bool {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(1);
    if (motion.overloaded) return false;
    Mpc* qp = this;
    if (motion.valid(now)) {
        for (int i = 0; i < motion.count; ++i) {
            if (motion.targets[i].moving) {
                qp = avoidance_.get();
                break;
            }
        }
    }
    if (!qp->solve_qp(x0, t_now, u_cmd, states, inputs, &motion, now, margin, {})) return false;
    if (!allow_refine || x0.tail<2>().norm() < .3) return true;
    // 中科大二次参考：仅在连续方向偏差且有横向误差时缩短参考步长，动力学和障碍时间轴不变。
    int divergent = 0;
    for (int k = 1; k <= param_.N; ++k) {
        typename Trajectory::ReferencePoint ref;
        if (!traj_->sample(t_now + k * param_.dt, ref)) return true;
        const Eigen::Vector2d v = states[k].tail<2>(), r = ref.state.template tail<2>();
        const Eigen::Vector2d e = states[k].head<2>() - ref.state.template head<2>();
        if (r.norm() > .2 && v.norm() > .2 && r.dot(v) < .87 * v.norm() * r.norm()
            && std::abs(r.x() * e.y() - r.y() * e.x()) > .06 * r.norm())
            ++divergent;
        else divergent = 0;
        if (divergent >= 3) break;
    }
    // 没有运动目标时，转弯切角才尝试慢参考。运动目标由时序 QP 和规划器处理，避免二次慢行堵在交叉点。
    const bool blocked = qp == this && prediction_blocked(map, states, margin);
    if ((!blocked && divergent < 3) || std::chrono::steady_clock::now() >= deadline) return true;
    std::vector<StateVector> refined;
    std::vector<InputVector> controls;
    InputVector u;
    if (qp->solve_qp(x0, t_now, u, refined, controls, &motion, now, margin, states, blocked ? .55 : 1.)
        && !prediction_blocked(map, refined, margin))
    {
        const double gap = minimum_gap(motion, refined, param_.dt, now, margin);
        if (gap > 0 && gap >= std::min(.15, minimum_gap(motion, states, param_.dt, now, margin))) {
            states.swap(refined);
            inputs.swap(controls);
            u_cmd = u;
        }
    }
    return true;
}

template<typename Trajectory>
auto Mpc<Trajectory>::solve_qp(
    const StateVector& x0,
    double t_now,
    InputVector& u_cmd,
    std::vector<StateVector>& predicted_states,
    std::vector<InputVector>& predicted_inputs,
    const ma_map::MotionFrame* motion,
    double now,
    double margin,
    std::span<const StateVector> primary,
    double pace
) -> bool {
    // 求解前检查
    if (!x0.allFinite() || !std::isfinite(t_now)) {
        logger::error(logger::controller, "[MPC] invalid input: x0 finite={}, t_now={}", x0.allFinite(), t_now);
        return false;
    }

    // 1. 构建 QP 数据
    if (!build_problem(x0, t_now, motion, now, margin, primary, pace)) {
        logger::error(logger::controller, "[MPC] build_problem failed");
        return false;
    }

    // 2. 数据检查
    if (!g_.allFinite() || !lb_.allFinite() || !ub_.allFinite()) {
        logger::error(
            logger::controller,
            "[MPC] non-finite QP data: g={}, lb={}, ub={}",
            g_.allFinite(),
            lb_.allFinite(),
            ub_.allFinite()
        );
        return false;
    }

    if (g_.size() != n_vars_ || lb_.size() != n_constraints_ || ub_.size() != n_constraints_) {
        logger::error(
            logger::controller,
            "[MPC] QP dimension mismatch: g={}, lb={}, ub={}, expected vars={}, constraints={}",
            g_.size(),
            lb_.size(),
            ub_.size(),
            n_vars_,
            n_constraints_
        );
        return false;
    }

    if ((lb_.array() > ub_.array()).any()) {
        logger::error(logger::controller, "[MPC] invalid bounds: some lower bounds exceed upper bounds");
        return false;
    }

    // 3. 更新 OSQP
    if (!solver_.updateGradient(g_) || !solver_.updateBounds(lb_, ub_)) {
        logger::error(logger::controller, "[MPC] OSQP data update failed");
        return false;
    }

    // 4. 求解
    const auto solve_status = solver_.solveProblem();
    if (solve_status != OsqpEigen::ErrorExitFlag::NoError) {
        logger::error(logger::controller, "[MPC] OSQP solve failed, status={}", static_cast<int>(solve_status));
        return false;
    }

    // 重要：必须检查 OSQP 是否真的求解成功
    const auto solver_status = solver_.getStatus();
    if (solver_status != OsqpEigen::Status::Solved && solver_status != OsqpEigen::Status::SolvedInaccurate) {
        logger::error(logger::controller, "[MPC] OSQP not solved, status={}", static_cast<int>(solver_status));
        return false;
    }

    // 5. 提取解
    Eigen::VectorXd solution = solver_.getSolution();

    if (solution.size() != n_vars_) {
        logger::error(logger::controller, "[MPC] invalid solution size: got={}, expected={}", solution.size(), n_vars_);
        return false;
    }

    if (!solution.allFinite()) {
        logger::error(logger::controller, "[MPC] solution contains NaN/Inf");
        return false;
    }

    const int N = param_.N;
    constexpr int kStateDim = K_STATE_DIM;
    constexpr int kInputDim = K_INPUT_DIM;

    const int nx = kStateDim;
    const int nu = kInputDim;

    // 5.1 当前控制量
    u_cmd = solution.segment<kInputDim>(nx * (N + 1));

    // 5.2 预测状态和控制序列
    predicted_states.clear();
    predicted_inputs.clear();

    for (int k = 0; k <= N; ++k) {
        predicted_states.push_back(solution.segment<kStateDim>(k * nx));
    }

    for (int k = 0; k < N; ++k) {
        predicted_inputs.push_back(solution.segment<kInputDim>(nx * (N + 1) + k * nu));
    }

    // 5.3 再次检查
    if (!u_cmd.allFinite()) {
        logger::error(logger::controller, "[MPC] current control contains NaN/Inf: {}", u_cmd.transpose());
        return false;
    }

    for (int k = 0; k <= N; ++k) {
        if (!predicted_states[k].allFinite()) {
            logger::error(logger::controller, "[MPC] predicted state {} contains NaN/Inf", k);
            return false;
        }
    }

    for (int k = 0; k < N; ++k) {
        if (!predicted_inputs[k].allFinite()) {
            logger::error(logger::controller, "[MPC] predicted input {} contains NaN/Inf", k);
            return false;
        }
    }

    // 6. 保存上一次控制量
    param_.u_prev = u_cmd;

    return true;
}

} // namespace control
