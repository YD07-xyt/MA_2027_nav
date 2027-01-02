/*
 * NAV 核心管线离线基准测试（无 ROS 依赖、零仓库副作用）。
 *
 * 覆盖模块（按 Google Benchmark 名称前缀分组，可用 --benchmark_filter 按模块筛选）：
 *   - GridMap/*      : ESDF 计算（复用工作区 vs 无工作区）、占据脏检查、快照 ESDF 复用拷贝
 *   - MaMap/*        : 占据不变跳过 ESDF、单格变化完整发布、语义多边形复用 ESDF、单线程/并发快照读取
 *   - PathPlanning/* : A* / JPS 缓存命中、JPS 跨快照缓存重建、前端完整流程（JPS + 后处理）
 *   - TrajOptimize/* : MaSplineTrajectoryOptimizer 两阶段 L-BFGS（RAII 作用域 ESDF）
 *   - FsmReplan/*    : 稳态监控快路径、端到端完整重规划
 *   - Controller/*   : 线性 MPC（OSQP）单步求解
 *
 * 约定：
 *   - 只读读取 images/rmuc2024.png、config/map.yaml、config/planner.yaml，不向仓库目录写图或 CSV。
 *   - 启动基准前执行全模块正确性自检，任一失败立即返回非零退出码；传 --sanity-only 仅跑自检。
 *   - 推荐配合 --benchmark_repetitions=5 --benchmark_out=.cache/bench/<name>.json
 *     --benchmark_out_format=json 与 scripts/compare_bench.py 进行改前/改后对比。
 */

#include "controller/fold_guard.hpp"
#include "controller/input_gate.hpp"
#include "controller/mpc.h"
#include "controller/traj_interface.hpp"
#include "crossing_guard_checks.hpp"
#include "cv2map.hpp"
#include "../../map/src/core/map_io_test_hook.hpp"
#include "../../map/src/perception/perception_config.hpp"
#include "map/core/grid_map.hpp"
#include "map/core/map_io.hpp"
#include "map/core/static_terrain_prior.hpp"
#include "map/layered/layered_map.hpp"
#include "map/ma_map.hpp"
#include "map/perception/dynamic_stvl_layer.hpp"
#include "map/perception/online_terrain_mapper.hpp"
#include "map/perception/sensor_model.hpp"
#include "map/perception/static_terrain_builder.hpp"
#include "path_planning/path_planning.hpp"
#include "path_planning/post_processing.h"
#include "path_planning/search/astar.h"
#include "path_planning/search/jps.h"
#include "replan/fsm_replanner.h"
#include "test_common.hpp"
#include "traj_optimize/grid_map_esdf.hpp"
#include "traj_optimize/ma_spline_opt/optimizer_config.h"
#include "traj_optimize/ma_spline_opt/traj_optimizer.h"
#include "utils/logger.hpp"
#include "utils/planner_yaml_config.hpp"
#include "utils/type_utils.hpp"

#include <Eigen/Core>
#include <benchmark/benchmark.h>
#include <pcl/point_cloud.h>
#include <spdlog/spdlog.h>

#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <iterator>
#include <limits>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#ifndef ROOT_DIR
    #define ROOT_DIR "./"
#endif

namespace {

constexpr double kResolution = 0.05;
constexpr int kNumQueries = 16;
constexpr double kMinQueryDist = 8.0;
constexpr double kMinAltGoalDist = 4.0;
constexpr int kTimeoutMs = 2000;
constexpr unsigned kSeed = 42;
constexpr int kMpcSamples = 20;

const std::string kRootDir = std::string(ROOT_DIR);
const std::string kMapImagePath = kRootDir + "images/rmuc2024.png";
const std::string kMapConfigPath = kRootDir + "config/map.yaml";
const std::string kPlannerConfigPath = kRootDir + "config/planner.yaml";

using test_utils::Query;

struct MpcSample {
    control::StateVector x0 = control::StateVector::Zero();
    double t_now = 0.0;
};

auto make_robot_state(const Eigen::Vector2d& xy) -> utils::RobotState {
    utils::RobotState st {};
    st.p = utils::Vec3f(xy.x(), xy.y(), 0.0);
    st.v = utils::Vec3f::Zero();
    st.a = utils::Vec3f::Zero();
    st.j = utils::Vec3f::Zero();
    st.yaw = 0.0;
    st.wz = 0.0;
    st.rcv_time = 0.0;
    st.rcv = true;
    st.q = utils::Quatf::Identity();
    return st;
}

// ---------------- 参数读取（复用 utils/planner_yaml_config.hpp，与 ros2/config.hpp 共享唯一实现） ----------------

auto load_planner_config(const YAML::Node& root) -> replan::FsmReplan::PlannerConfig {
    const YAML::Node pc = root["planner_config"];
    if (!pc) throw std::runtime_error("planner_config not found in " + kPlannerConfigPath);
    replan::FsmReplan::PlannerConfig cfg {};
    utils::yaml_config::load_planner_config(pc, cfg);
    return cfg;
}

auto load_mpc_param(const YAML::Node& root) -> control::MpcParam {
    const YAML::Node node = root["mpc_param"];
    if (!node) throw std::runtime_error("mpc_param not found in " + kPlannerConfigPath);
    control::MpcParam param {};
    utils::yaml_config::load_mpc_param(node, param);
    return param;
}

// ---------------- 共享基准夹具 ----------------

struct BenchEnv {
    replan::FsmReplan::PlannerConfig planner_cfg {};
    control::MpcParam mpc_param {};

    // 生产网格尺寸（与 config/map.yaml 对齐：560x400 @ 0.05m）
    std::unique_ptr<ma_map::MaMap> ma_map;
    grid_map::RowMatrixXi ma_occ_a;
    grid_map::RowMatrixXi ma_occ_b;
    std::vector<Eigen::Vector2d> sem_polygon;
    grid_map::GridMap grid_src;
    grid_map::GridMap grid_dst;

    // 规划/优化/重规划地图（images/rmuc2024.png，560x300 @ 0.05m）
    std::unique_ptr<test_utils::Cv2Map> cv_map;
    grid_map::GridMap::ConstPtr gm_a;
    grid_map::GridMap::ConstPtr gm_b;
    std::unique_ptr<minco_opt::GridMapESDF> esdf;

    std::vector<Query> queries;
    std::vector<ma_spline_opt::MaSplineInput> opt_inputs;

    // FsmReplan 交替重规划场景（同起点，两个不同可达目标点）
    utils::RobotState fsm_start {};
    utils::RobotState fsm_goal_a {};
    utils::RobotState fsm_goal_b {};

    // MPC 跟踪场景
    std::shared_ptr<control::MaSplineTrajectoryInterface> mpc_traj;
    std::vector<MpcSample> mpc_samples;
};

auto extract_occupancy_matrix(const grid_map::GridMap& gm) -> grid_map::RowMatrixXi {
    const Eigen::Vector2i n = gm.getVoxelNum();
    const auto occ_span = gm.occData();
    grid_map::RowMatrixXi occ(n.x(), n.y());
    for (int x = 0; x < n.x(); ++x) {
        for (int y = 0; y < n.y(); ++y) {
            occ(x, y) = occ_span[static_cast<size_t>(x * n.y() + y)] != 0 ? 1 : 0;
        }
    }
    return occ;
}

class ScopedSilenceStdout {
public:
    ScopedSilenceStdout() {
        std::cout.flush();
        std::fflush(stdout);
        saved_fd_ = ::dup(STDOUT_FILENO);
        if (saved_fd_ < 0) return;
        const int devnull = ::open("/dev/null", O_WRONLY);
        if (devnull < 0) {
            ::close(saved_fd_);
            saved_fd_ = -1;
            return;
        }
        if (::dup2(devnull, STDOUT_FILENO) < 0) {
            ::close(saved_fd_);
            saved_fd_ = -1;
        }
        ::close(devnull);
    }

    ~ScopedSilenceStdout() {
        if (saved_fd_ < 0) return;
        std::cout.flush();
        std::fflush(stdout);
        (void)::dup2(saved_fd_, STDOUT_FILENO);
        ::close(saved_fd_);
    }

    ScopedSilenceStdout(const ScopedSilenceStdout&) = delete;
    ScopedSilenceStdout& operator=(const ScopedSilenceStdout&) = delete;

private:
    int saved_fd_ = -1;
};

auto build_env() -> BenchEnv {
    BenchEnv env;
    const YAML::Node planner_yaml = YAML::LoadFile(kPlannerConfigPath);
    env.planner_cfg = load_planner_config(planner_yaml);
    env.mpc_param = load_mpc_param(planner_yaml);

    // 1. 加载 rmuc2024 黑白场地地图
    test_utils::Cv2Map::Options opt {};
    opt.resolution = kResolution;
    env.cv_map = std::make_unique<test_utils::Cv2Map>(kMapImagePath, opt);
    const grid_map::GridMap& base_gm = env.cv_map->grid_map();
    const grid_map::RowMatrixXi cv_occ = extract_occupancy_matrix(base_gm);

    // 构造两份几何/占据一致但 esdf_revision 不同的快照（用于 JPS 缓存命中与重建对比）
    auto gm_a_mut = std::make_shared<grid_map::GridMap>(base_gm);
    auto gm_b_mut = std::make_shared<grid_map::GridMap>(base_gm);
    grid_map::GridMap::EsdfWorkspace init_ws;
    gm_b_mut->overwriteMapAndUpdateEsdf(cv_occ, &init_ws);
    env.gm_a = gm_a_mut;
    env.gm_b = gm_b_mut;
    env.esdf = std::make_unique<minco_opt::GridMapESDF>(env.gm_a);

    // 2. 初始化生产配置 MaMap，并将 rmuc2024 障碍嵌入 560x400 占据矩阵
    {
        // 局部静默 stdout，保证基准输出与 JSON 格式干净。
        ScopedSilenceStdout silence;
        env.ma_map = std::make_unique<ma_map::MaMap>(kMapConfigPath);
    }
    const auto initial_snap = env.ma_map->get_grid_map();
    if (!initial_snap) {
        throw std::runtime_error("MaMap initial snapshot is null");
    }
    const Eigen::Vector2i ma_n = initial_snap->getVoxelNum();
    env.ma_occ_a = grid_map::RowMatrixXi::Zero(ma_n.x(), ma_n.y());
    const int copy_rows = std::min(static_cast<int>(cv_occ.rows()), ma_n.x());
    const int copy_cols = std::min(static_cast<int>(cv_occ.cols()), ma_n.y());
    for (int x = 0; x < copy_rows; ++x) {
        for (int y = 0; y < copy_cols; ++y) {
            env.ma_occ_a(x, y) = cv_occ(x, y);
        }
    }
    env.ma_occ_b = env.ma_occ_a;
    // 在中心位置翻转单格，使 PublishChanged 每帧都触发真实 ESDF 更新与池槽位切换
    const int flip_x = ma_n.x() / 2;
    const int flip_y = ma_n.y() / 2;
    env.ma_occ_b(flip_x, flip_y) = env.ma_occ_a(flip_x, flip_y) == 0 ? 1 : 0;

    // 语义多边形位于 config/map.yaml 覆盖域 [-6, 22] x [-10, 10] 内
    env.sem_polygon = {{0.0, 0.0}, {2.0, 0.0}, {2.0, 2.0}, {0.0, 2.0}};

    // GridMap 单独微基准对象（与 MaMap 同尺寸 560x400）
    const Eigen::Vector2d origin = initial_snap->getOrigin();
    const Eigen::Vector2d size = initial_snap->getMapSize();
    const double res = initial_snap->getResolution();
    env.grid_src.init(-origin.x(), origin.x() + size.x(), -origin.y(), origin.y() + size.y(), res);
    env.grid_dst.init(-origin.x(), origin.x() + size.x(), -origin.y(), origin.y() + size.y(), res);
    env.grid_src.overwriteMapAndUpdateEsdf(env.ma_occ_a, &init_ws);
    env.grid_dst.overwriteMapAndUpdateEsdf(env.ma_occ_b, &init_ws);

    // 3. 固定随机种子采样可达规划查询，并预构建轨迹优化输入
    const double safe = env.planner_cfg.path_planning_params.safe_threshold;
    const auto free_cells = test_utils::collect_free_cells(*env.cv_map, *env.gm_a, safe + kResolution);
    if (free_cells.empty()) {
        throw std::runtime_error("no collision-free cells in " + kMapImagePath);
    }

    path_planning::PathPlanning frontend;
    frontend.set_param(env.planner_cfg.path_planning_params);
    frontend.set_use_jps(true);
    frontend.set_velocity(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

    std::mt19937 rng(kSeed);
    std::uniform_int_distribution<size_t> pick(0, free_cells.size() - 1);
    for (int attempt = 0; attempt < kNumQueries * 200 && static_cast<int>(env.queries.size()) < kNumQueries; ++attempt)
    {
        const Query q {free_cells[pick(rng)], free_cells[pick(rng)]};
        if ((q.goal - q.start).norm() < kMinQueryDist) continue;
        auto traj = frontend.path_planning(*env.gm_a, q.start, q.goal, 0.0, 0.0, kTimeoutMs);
        if (!traj.has_value() || traj->timed_trajectory.size() < 2) continue;

        auto opt_in = ma_spline_opt::from_path_planning_trajectory(*traj);
        opt_in.model = ma_spline_opt::OptModel::OMNI_XY;
        opt_in.start_vel = Eigen::Vector2d::Zero();
        opt_in.start_acc = Eigen::Vector2d::Zero();

        env.queries.push_back(q);
        env.opt_inputs.push_back(std::move(opt_in));
    }
    if (static_cast<int>(env.queries.size()) < kNumQueries) {
        throw std::runtime_error("failed to sample enough reachable queries");
    }

    // 4. 为 FsmReplan 选取共用起点的双目标 (goal_a, goal_b)，确保交替调用必触发完整重规划且均成功
    const Eigen::Vector2d fsm_start_xy = env.queries[0].start;
    const Eigen::Vector2d fsm_goal_a_xy = env.queries[0].goal;
    Eigen::Vector2d fsm_goal_b_xy = Eigen::Vector2d::Zero();
    bool found_alt_goal = false;
    for (int attempt = 0; attempt < 500; ++attempt) {
        const Eigen::Vector2d cand = free_cells[pick(rng)];
        if ((cand - fsm_start_xy).norm() < kMinQueryDist) continue;
        if ((cand - fsm_goal_a_xy).norm() < kMinAltGoalDist) continue;
        auto traj = frontend.path_planning(*env.gm_a, fsm_start_xy, cand, 0.0, 0.0, kTimeoutMs);
        if (traj.has_value() && traj->timed_trajectory.size() >= 2) {
            fsm_goal_b_xy = cand;
            found_alt_goal = true;
            break;
        }
    }
    if (!found_alt_goal) {
        throw std::runtime_error("failed to find alternate goal for FsmReplan benchmark");
    }
    env.fsm_start = make_robot_state(fsm_start_xy);
    env.fsm_goal_a = make_robot_state(fsm_goal_a_xy);
    env.fsm_goal_b = make_robot_state(fsm_goal_b_xy);

    // 5. 生成 MPC 基准轨迹及沿轨扰动采样点
    replan::FsmReplan seed_fsm(env.planner_cfg);
    auto seed_res = seed_fsm.plan(env.fsm_goal_a, env.fsm_start, env.gm_a);
    if (!seed_res.has_value() || !seed_res->ma_spline_traj.success) {
        throw std::runtime_error("failed to generate reference trajectory for MPC benchmark");
    }
    env.mpc_traj = std::make_shared<control::MaSplineTrajectoryInterface>(seed_res->ma_spline_traj);
    const double dur = env.mpc_traj->duration();
    if (dur <= 0.1) {
        throw std::runtime_error("MPC reference trajectory duration too short");
    }
    for (int i = 0; i < kMpcSamples; ++i) {
        const double t_now = dur * 0.8 * static_cast<double>(i) / static_cast<double>(kMpcSamples);
        control::TrajectoryTypes::ReferencePoint ref;
        if (!env.mpc_traj->sample(t_now, ref)) {
            throw std::runtime_error("MPC trajectory sample failed");
        }
        MpcSample s;
        s.t_now = t_now;
        s.x0 = ref.state;
        s.x0(0) += (i % 2 == 0) ? 0.05 : -0.05;
        s.x0(1) += (i % 2 == 0) ? -0.04 : 0.04;
        env.mpc_samples.push_back(s);
    }

    return env;
}

// ---------------- 基准前正确性自检 ----------------

auto check(bool cond, const char* msg) -> bool {
    if (!cond) {
        std::fprintf(stderr, "[SANITY FAIL] %s\n", msg);
        return false;
    }
    return true;
}

// ---------------- 共享测试辅助：障碍图构造 / 轨迹采样断言 / 点云与体素输入拼装 ----------------

auto fill_occ_rect(grid_map::RowMatrixXi& occ, int x0, int x1, int y0, int y1, int val = 1) -> void {
    for (int x = x0; x <= x1; ++x) {
        for (int y = y0; y <= y1; ++y) {
            occ(x, y) = val;
        }
    }
}

auto make_grid_map(
    const grid_map::GridGeometry& geom,
    grid_map::OutOfBoundsPolicy policy,
    const grid_map::RowMatrixXi& occ,
    bool* esdf_ok = nullptr
) -> grid_map::GridMap {
    grid_map::GridMap gm;
    gm.init(geom, policy);
    const bool ok = gm.overwriteMapAndUpdateEsdf(occ);
    if (esdf_ok) *esdf_ok = ok;
    return gm;
}

auto make_grid_map_ptr(
    double xl,
    double xr,
    double yl,
    double yr,
    double res,
    grid_map::OutOfBoundsPolicy policy,
    const std::function<void(grid_map::RowMatrixXi&)>& fill = {},
    bool* esdf_ok = nullptr
) -> std::shared_ptr<grid_map::GridMap> {
    auto gm = std::make_shared<grid_map::GridMap>();
    gm->init(xl, xr, yl, yr, res, policy);
    const Eigen::Vector2i n = gm->getVoxelNum();
    grid_map::RowMatrixXi occ = grid_map::RowMatrixXi::Zero(n.x(), n.y());
    if (fill) fill(occ);
    const bool ok = gm->overwriteMapAndUpdateEsdf(occ);
    if (esdf_ok) *esdf_ok = ok;
    return gm;
}

auto cell_center(const grid_map::GridMap& gm, int x, int y) -> Eigen::Vector2d {
    Eigen::Vector2d p = Eigen::Vector2d::Zero();
    gm.indexToPos(Eigen::Vector2i(x, y), p);
    return p;
}

template<typename Pred>
auto esdf_all_match(const grid_map::GridMap& gm, Pred&& pred) -> bool {
    for (const double v: gm.esdfData()) {
        if (!pred(v)) return false;
    }
    return true;
}

auto check_wall_dist_and_normal(
    const grid_map::GridMap& gm,
    const Eigen::Vector2d& pt,
    double expected_d,
    const Eigen::Vector2d& expected_normal,
    const char* msg
) -> bool {
    double d = 0.0;
    Eigen::Vector2d g = Eigen::Vector2d::Zero();
    return check(
        gm.getDistanceAndGradient(pt, d, g) && std::abs(d - expected_d) < 1e-6 && (g - expected_normal).norm() < 1e-6,
        msg
    );
}

auto trajectory_min_esdf(const ma_spline_opt::MAsplineOutput& out, const minco_opt::GridMapESDF& esdf, double dt = 0.05)
    -> double {
    const double dur = ma_spline_opt::total_duration(out);
    double min_esdf = std::numeric_limits<double>::max();
    const int steps = std::max(1, static_cast<int>(std::ceil(dur / dt)));
    for (int k = 0; k <= steps; ++k) {
        const double t = std::min(dur, k * dt);
        Eigen::Vector2d p, v, a;
        ma_spline_opt::sample_xy(out, t, p, v, a);
        if (esdf.isInside(p.x(), p.y())) {
            min_esdf = std::min(min_esdf, esdf.getDistance(p.x(), p.y()));
        }
    }
    return min_esdf;
}

auto trajectory_all_inside(const SplineTrajectory::PPolyND<3, 6>& tr, const grid_map::GridMap& gm, double dt = 0.05)
    -> bool {
    for (double t = tr.startTime(); t <= tr.endTime(); t += dt) {
        if (!gm.isInsideMap(tr.evaluate(t, 0).head<2>())) return false;
    }
    return gm.isInsideMap(tr.evaluate(tr.endTime(), 0).head<2>());
}

auto sample_xy_pos_vel(const ma_spline_opt::MAsplineOutput& out, double t)
    -> std::pair<Eigen::Vector2d, Eigen::Vector2d> {
    Eigen::Vector2d p, v, a;
    ma_spline_opt::sample_xy(out, t, p, v, a);
    return {p, v};
}

template<typename PlanRes>
auto check_plan_new(const PlanRes& res, const char* msg) -> bool {
    return check(res.has_value() && res->is_new_trajectory && res->ma_spline_traj.success, msg);
}

template<typename PlanRes>
auto check_plan_monitor(const PlanRes& res, const char* msg) -> bool {
    return check(res.has_value() && !res->is_new_trajectory, msg);
}

template<typename PlanRes>
auto check_plan_failed(const PlanRes& res, const char* msg) -> bool {
    return check(!res.has_value() && res.error() == replan::FsmReplan::PathError::PLANNING_FAILED, msg);
}

auto make_mid360_sensor(
    const Eigen::Vector3d& t_base_lidar = Eigen::Vector3d(0.0, 0.0, 0.194),
    const Eigen::Vector3d& rpy_deg = Eigen::Vector3d(0.0, -20.0, 0.0)
) -> ma_map::SensorModel {
    ma_map::SensorModel::Config scfg;
    scfg.t_base_lidar = t_base_lidar;
    scfg.rpy_deg = rpy_deg;
    return ma_map::SensorModel(scfg);
}

auto append_plane_xy(
    std::vector<Eigen::Vector3d>& pts,
    double x0,
    double x1,
    double y0,
    double y1,
    double z,
    double step = 0.05
) -> void {
    for (double x = x0; x <= x1; x += step) {
        for (double y = y0; y <= y1; y += step) {
            pts.emplace_back(x, y, z);
        }
    }
}

auto append_box_xyz(
    std::vector<Eigen::Vector3d>& pts,
    double x0,
    double x1,
    double y0,
    double y1,
    double z0,
    double z1,
    double step_xy = 0.05,
    double step_z = 0.05
) -> void {
    for (double x = x0; x <= x1; x += step_xy) {
        for (double y = y0; y <= y1; y += step_xy) {
            for (double z = z0; z <= z1; z += step_z) {
                pts.emplace_back(x, y, z);
            }
        }
    }
}

auto integrate_frames(
    ma_map::OnlineTerrainMapper& mapper,
    const std::vector<Eigen::Vector3d>& pts,
    const ma_map::SensorPose& sp,
    const Eigen::Quaterniond& q_base,
    const ma_map::SensorModel& sm,
    int n_frames,
    bool preview = false
) -> void {
    for (int f = 0; f < n_frames; ++f) {
        (void)mapper.integrateFrame(pts, sp, q_base, sm, preview);
    }
}

auto make_ramp_grid(const grid_map::GridGeometry& geom, float deg) -> ma_map::StaticTerrainBuilder::VoxelColumnGrid {
    auto grid = ma_map::StaticTerrainBuilder::VoxelColumnGrid::create(geom, true, false);
    const float slope = std::tan(deg * 3.14159265f / 180.0f);
    const int nx = geom.voxel_num.x();
    const int ny = geom.voxel_num.y();
    const float res = static_cast<float>(geom.resolution);
    for (int ix = 0; ix < nx; ++ix) {
        const float z = static_cast<float>(ix) * res * slope;
        for (int iy = 0; iy < ny; ++iy) {
            grid.occ_spans[static_cast<size_t>(ix * ny + iy)].push_back({z - 0.10f, z});
        }
    }
    return grid;
}

auto lookup_built_cell(
    const std::optional<ma_map::StaticTerrainBuilder::BuildResult>& built,
    const Eigen::Vector2d& xy,
    ma_map::CellState* state_out = nullptr,
    float* ground_z_out = nullptr,
    float* overhang_z_out = nullptr
) -> bool {
    if (!built || !built->geometry.isValid()) return false;
    const auto idx = built->geometry.posToIndex(xy);
    if (!built->geometry.isInside(idx)) return false;
    const size_t addr = static_cast<size_t>(built->geometry.toAddress(idx));
    if (state_out) *state_out = built->cells[addr];
    if (ground_z_out) *ground_z_out = built->terrain_prior.ground_z[addr];
    if (overhang_z_out) *overhang_z_out = built->terrain_prior.overhang_min_z[addr];
    return true;
}

auto make_ring_cloud(int count, int ring_mod, double r_step, double z_thresh, double z_scale, int z_mod)
    -> std::vector<Eigen::Vector3d> {
    std::vector<Eigen::Vector3d> pts;
    pts.reserve(static_cast<size_t>(count));
    for (int i = 0; i < count; ++i) {
        const double az = (static_cast<double>(i % 360) * 3.14159265358979323846) / 180.0;
        const double r = 0.6 + r_step * static_cast<double>((i / 360) % ring_mod);
        const double z = (r > z_thresh) ? (0.1 + z_scale * static_cast<double>(i % z_mod)) : 0.0;
        pts.emplace_back(r * std::cos(az), r * std::sin(az), z);
    }
    return pts;
}

struct ScopedTempDir {
    std::filesystem::path dir;
    explicit ScopedTempDir(const std::string& tag, bool create = false):
        dir(std::filesystem::temp_directory_path() / (tag + "_" + std::to_string(::getpid()))) {
        if (create) std::filesystem::create_directories(dir);
    }
    ~ScopedTempDir() {
        std::error_code ec;
        std::filesystem::remove_all(dir, ec);
    }
};

struct SpanRect {
    int x0, x1, y0, y1;
    float z_lo, z_hi;
    bool cleared = false;
    bool replace_occ = false;
};

auto apply_span_rects(ma_map::StaticTerrainBuilder::VoxelColumnGrid& g, std::initializer_list<SpanRect> rects) -> void {
    const int ny = g.geometry.voxel_num.y();
    for (const auto& r: rects) {
        for (int ix = r.x0; ix <= r.x1; ++ix) {
            for (int iy = r.y0; iy <= r.y1; ++iy) {
                const size_t idx = static_cast<size_t>(ix * ny + iy);
                if (r.cleared) {
                    g.cleared_spans[idx].push_back({r.z_lo, r.z_hi});
                } else {
                    if (r.replace_occ) g.occ_spans[idx].clear();
                    g.occ_spans[idx].push_back({r.z_lo, r.z_hi});
                }
            }
        }
    }
}

auto make_voxel_scene(
    const grid_map::GridGeometry& geom,
    bool solid_mesh,
    bool ray_clearing,
    std::initializer_list<SpanRect> rects
) -> ma_map::StaticTerrainBuilder::VoxelColumnGrid {
    auto g = ma_map::StaticTerrainBuilder::VoxelColumnGrid::create(geom, solid_mesh, ray_clearing);
    apply_span_rects(g, rects);
    return g;
}

inline auto cell_at(const ma_map::StaticTerrainBuilder::BuildResult& r, int ix, int iy) -> ma_map::CellState {
    return r.cells[static_cast<size_t>(ix * r.geometry.voxel_num.y() + iy)];
}

inline auto ground_at(const ma_map::StaticTerrainBuilder::BuildResult& r, int ix, int iy) -> float {
    return r.terrain_prior.ground_z[static_cast<size_t>(ix * r.geometry.voxel_num.y() + iy)];
}

inline auto overhang_at(const ma_map::StaticTerrainBuilder::BuildResult& r, int ix, int iy) -> float {
    return r.terrain_prior.overhang_min_z[static_cast<size_t>(ix * r.geometry.voxel_num.y() + iy)];
}

auto make_layered_config(double xl, double xr, double yl, double yr, double res = 0.05) -> ma_map::LayeredMap::Config {
    ma_map::LayeredMap::Config cfg;
    cfg.x_left = xl;
    cfg.x_right = xr;
    cfg.y_left = yl;
    cfg.y_right = yr;
    cfg.resolution = res;
    return cfg;
}

auto snapshot_is_occ(const grid_map::GridMap::ConstPtr& snap, double x, double y) -> bool {
    Eigen::Vector2i id;
    snap->posToIndex(Eigen::Vector2d(x, y), id);
    return snap->isOccupied(id);
}

auto append_pcl_box(
    rog_map::PointCloud& pc,
    double x0,
    double x1,
    double y0,
    double y1,
    double z0,
    double z1,
    double step = 0.05,
    float intensity = 10.0f
) -> void {
    for (double x = x0; x <= x1; x += step) {
        for (double y = y0; y <= y1; y += step) {
            for (double z = z0; z <= z1; z += step) {
                pcl::PointXYZI pt;
                pt.x = static_cast<float>(x);
                pt.y = static_cast<float>(y);
                pt.z = static_cast<float>(z);
                pt.intensity = intensity;
                pc.push_back(pt);
            }
        }
    }
}

auto make_flat_prior(const grid_map::GridGeometry& geom, float ground_z = 0.0f) -> ma_map::StaticTerrainPrior {
    auto prior = ma_map::StaticTerrainPrior::createEmpty(geom);
    std::fill(prior.ground_z.begin(), prior.ground_z.end(), ground_z);
    return prior;
}

auto make_save_opts(bool crop, int margin, bool clean_pinholes, bool save_prior) -> ma_map::SaveOptions {
    ma_map::SaveOptions o;
    o.crop_to_explored = crop;
    o.margin_cells = margin;
    o.cleanup_free_pinholes = clean_pinholes;
    o.max_pinhole_cells = 4;
    o.save_terrain_prior = save_prior;
    return o;
}

auto make_mapper_cfg(
    double trust_range = 4.0,
    double clear_range = 8.0,
    int min_hits = 2,
    double preview_r = -1.0,
    int max_clear_rays = -1
) -> ma_map::OnlineTerrainMapper::Config {
    ma_map::OnlineTerrainMapper::Config c;
    c.resolution = 0.05;
    c.trust_range = trust_range;
    c.clear_range = clear_range;
    c.static_min_hits = min_hits;
    if (preview_r > 0.0) c.preview_radius = preview_r;
    if (max_clear_rays > 0) c.max_clear_rays_per_frame = max_clear_rays;
    return c;
}

auto make_terrain_frame(
    double res,
    std::initializer_list<Eigen::Vector3d> obs = {},
    std::initializer_list<Eigen::Vector3d> free = {},
    std::initializer_list<Eigen::Vector3d> cleared = {},
    bool authoritative_free = false
) -> ma_map::LocalTerrainFrame {
    ma_map::LocalTerrainFrame f;
    f.terrain_resolution = res;
    f.authoritative_free = authoritative_free;
    for (const auto& p: obs)
        f.obstacle_cells.emplace_back(p.x(), p.y(), p.z());
    for (const auto& p: free)
        f.free_cells.emplace_back(p.x(), p.y(), p.z());
    for (const auto& p: cleared)
        f.cleared_cells.emplace_back(p.x(), p.y(), p.z());
    return f;
}

auto run_sanity_checks(BenchEnv& env) -> bool {
    bool ok = true;
    ok &= check_crossing_guard();
    {
        const control::MpcParam bounds;
        const auto launch = control::launch_request({.25, 0}, {.18, 0}, {0, 0}, 2., 3.);
        const auto first =
            control::limited_velocity(bounds, {0., 0.}, {0., 0.}, {.25, 0}, .01, 3., 3., 0., false, launch);
        ok &= check(
            first.isApprox(Eigen::Vector2d(.03, 0.))
                && control::launch_request({.25, 0}, {0., .18}, {0, 0}, 2., 3.) == 0.
                && control::launch_request({.25, 0}, {.18, 0}, {0, 0}, 0., 3.) == 0.,
            "launch uses available acceleration only for an aligned, enabled start"
        );
        const auto turn = control::limited_velocity(bounds, {1., 0.}, {1., 0.}, {1., 2.}, .01, 3., 3., .8, false, 0.);
        ok &= check(
            turn.x() < 1. && turn.y() > 0. && (turn - Eigen::Vector2d(1., 0.)).norm() <= .030001,
            "warning preserves lateral action during bounded deceleration"
        );
        const auto held =
            control::limited_velocity(bounds, {0., 0.}, {0., 0.}, {1., 0.}, .01, 3., 3., .8, false, launch);
        ok &= check(held.isZero(), "strong warning cannot restart a stopped chassis");
        Eigen::Vector2d drive = Eigen::Vector2d::Zero();
        bool bounded = true;
        for (int tick = 0; tick < 30; ++tick) {
            const auto next =
                control::limited_velocity(bounds, drive, {0., 0.}, {1., 0.}, .01, 3., 3., 0., false, launch);
            bounded &= (next - drive).norm() <= .030001;
            drive = next;
        }
        ok &=
            check(bounded && drive.x() > .25 && drive.x() <= .330001 && drive.y() == 0., "no runaway on stalled start");
    }
    {
        control::InputGate gate(0., 0.);
        const auto old = gate.snapshot();
        gate.on_capacity_exceeded();
        const auto blocked = gate.snapshot();
        gate.on_cloud();
        const auto recovered = gate.snapshot();
        ok &= check(
            !blocked.fresh && blocked.recovery_required && recovered.fresh && recovered.recovery_required
                && gate.commit_new_plan(old.stale_epoch, recovered.now_sec + 1.) == control::PlanCommitResult::Rejected
                && gate.commit_new_plan(recovered.stale_epoch, recovered.now_sec + 1.)
                    == control::PlanCommitResult::Accepted,
            "overload revokes even without timeouts; only a healthy frame plus new plan recovers"
        );
    }
    if (!env.queries.empty()) {
        path_planning::AStar astar;
        path_planning::JPS jps;
        astar.set_safe_threshold(env.planner_cfg.path_planning_params.safe_threshold);
        jps.set_safe_threshold(env.planner_cfg.path_planning_params.safe_threshold);
        jps.set_max_snap_radius(env.planner_cfg.path_planning_params.jps_start_snap_radius);
        const auto& q = env.queries.front();
        ok &= check(astar.original_astar_search(*env.gm_a, q.start, q.goal, 0).empty(), "A* zero budget");
        ok &= check(jps.jps_search(*env.gm_a, q.start, q.goal, 0).empty(), "JPS zero budget");
        ok &= check(!astar.original_astar_search(*env.gm_a, q.start, q.goal, kTimeoutMs).empty(), "A* retry");
        ok &= check(!jps.jps_search(*env.gm_a, q.start, q.goal, kTimeoutMs).empty(), "JPS retry");
    }

    // 1. GridMap: ESDF 工作区等价性、脏检查与快照复用
    {
        grid_map::GridMap ws_map;
        grid_map::GridMap raw_map;
        const Eigen::Vector2d origin = env.grid_src.getOrigin();
        const Eigen::Vector2d size = env.grid_src.getMapSize();
        const double res = env.grid_src.getResolution();
        ws_map.init(-origin.x(), origin.x() + size.x(), -origin.y(), origin.y() + size.y(), res);
        raw_map.init(-origin.x(), origin.x() + size.x(), -origin.y(), origin.y() + size.y(), res);

        grid_map::GridMap::EsdfWorkspace ws;
        ok &= check(ws_map.overwriteMapAndUpdateEsdf(env.ma_occ_a, &ws), "GridMap overwriteMapAndUpdateEsdf(ws)");
        ok &= check(raw_map.overwriteMapAndUpdateEsdf(env.ma_occ_a, nullptr), "GridMap overwriteMapAndUpdateEsdf(raw)");
        ok &= check(ws_map.equalsOccupancy(env.ma_occ_a), "GridMap equalsOccupancy true on identical occ");
        ok &= check(!ws_map.equalsOccupancy(env.ma_occ_b), "GridMap equalsOccupancy false on modified occ");

        const auto esdf_ws = ws_map.esdfData();
        const auto esdf_raw = raw_map.esdfData();
        ok &= check(esdf_ws.size() == esdf_raw.size() && !esdf_ws.empty(), "GridMap esdfData size match");
        double max_diff = 0.0;
        for (size_t i = 0; i < esdf_ws.size(); ++i) {
            max_diff = std::max(max_diff, std::abs(esdf_ws[i] - esdf_raw[i]));
        }
        ok &= check(max_diff < 1e-9, "GridMap ESDF workspace vs raw bit-consistent");

        grid_map::GridMap reused;
        reused.init(-origin.x(), origin.x() + size.x(), -origin.y(), origin.y() + size.y(), res);
        const uint64_t rev_before = reused.revision();
        ok &= check(reused.copyOccAndEsdfFrom(ws_map), "GridMap copyOccAndEsdfFrom");
        ok &= check(
            reused.esdf_revision() == ws_map.esdf_revision(),
            "GridMap copyOccAndEsdfFrom preserves esdf_revision"
        );
        ok &= check(reused.revision() > rev_before, "GridMap copyOccAndEsdfFrom increments revision");
    }

    // 2. MaMap: 快照发布、脏检查跳过、语义更新不重算 ESDF、旧快照不可变
    {
        env.ma_map->set_global_map(env.ma_occ_a);
        const auto snap1 = env.ma_map->get_grid_map();
        ok &= check(snap1 != nullptr, "MaMap snapshot non-null after set_global_map");
        if (snap1) {
            const uint64_t rev1 = snap1->revision();
            const uint64_t esdf_rev1 = snap1->esdf_revision();

            env.ma_map->set_global_map(env.ma_occ_a);
            const auto snap1_same = env.ma_map->get_grid_map();
            ok &= check(
                snap1_same.get() == snap1.get() && snap1_same->revision() == rev1,
                "MaMap unchanged occupancy skips republish"
            );

            env.ma_map->set_global_map(env.ma_occ_b);
            const auto snap2 = env.ma_map->get_grid_map();
            ok &= check(
                snap2 != nullptr && snap2.get() != snap1.get() && snap2->revision() > rev1
                    && snap2->esdf_revision() != esdf_rev1,
                "MaMap changed occupancy publishes new snapshot with new esdf_revision"
            );
            ok &= check(snap1->equalsOccupancy(env.ma_occ_a), "MaMap retained old snapshot remains immutable");

            const uint64_t rev2 = snap2->revision();
            const uint64_t esdf_rev2 = snap2->esdf_revision();
            env.ma_map->set_semantics_polygon(env.sem_polygon, grid_map::GridMap::Semantics::TUNNEL);
            const auto snap3 = env.ma_map->get_grid_map();
            ok &= check(
                snap3 != nullptr && snap3->revision() > rev2 && snap3->esdf_revision() == esdf_rev2,
                "MaMap set_semantics_polygon increments revision and reuses esdf_revision"
            );
            env.ma_map->set_semantics_polygon(env.sem_polygon, grid_map::GridMap::Semantics::NONE);
        }
    }

    // 3. PathPlanning: A* / JPS / Frontend 正确性与跨快照缓存切换
    {
        path_planning::AStar astar;
        path_planning::JPS jps;
        astar.set_safe_threshold(env.planner_cfg.path_planning_params.safe_threshold);
        jps.set_safe_threshold(env.planner_cfg.path_planning_params.safe_threshold);
        jps.set_max_snap_radius(env.planner_cfg.path_planning_params.jps_start_snap_radius);

        path_planning::PathPlanning frontend;
        frontend.set_param(env.planner_cfg.path_planning_params);
        frontend.set_use_jps(true);
        frontend.set_velocity(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

        for (size_t i = 0; i < env.queries.size(); ++i) {
            const auto& q = env.queries[i];
            const auto pa = astar.original_astar_search(*env.gm_a, q.start, q.goal, kTimeoutMs);
            const auto pj_a = jps.jps_search(*env.gm_a, q.start, q.goal, kTimeoutMs);
            const auto pj_b = jps.jps_search(*env.gm_b, q.start, q.goal, kTimeoutMs);
            const auto pf = frontend.path_planning(*env.gm_a, q.start, q.goal, 0.0, 0.0, kTimeoutMs);
            ok &= check(pa.size() >= 2, "AStar valid path");
            ok &= check(pj_a.size() >= 2 && pj_b.size() >= 2, "JPS valid path across snapshots");
            ok &= check(
                pf.has_value() && pf->total_time > 0.0 && !pf->optimized_path.empty(),
                "PathPlanning frontend valid trajectory"
            );
            if (!ok) break;
        }
    }

    // 09. JPS 起点恢复：0.25 m 栅格，虚拟墙净空要求 0.375 m。
    {
        bool esdf_ok = false;
        const auto gm = make_grid_map_ptr(
            2.0,
            2.0,
            2.0,
            2.0,
            0.25,
            grid_map::OutOfBoundsPolicy::OCCUPIED,
            [](grid_map::RowMatrixXi& occ) {
                fill_occ_rect(occ, 6, 10, 6, 10);
                fill_occ_rect(occ, 7, 9, 7, 9, 0);
            },
            &esdf_ok
        );
        ok &= check(esdf_ok, "JPS snap fixture ESDF init");
        path_planning::JPS jps;
        const Eigen::Vector2d goal = cell_center(*gm, 13, 1);
        jps.set_safe_threshold(0.1875);
        jps.set_max_snap_radius(0.25);
        const Eigen::Vector2d safe_corner(-1.8125, -1.8125);
        ok &= check(
            !gm->isCollision(safe_corner, 0.1875) && jps.jps_search(*gm, safe_corner, goal, kTimeoutMs).empty(),
            "JPS rejects square-ring corner outside metric disk even when exact start is safe"
        );
        jps.set_safe_threshold(0.375);
        const Eigen::Vector2d corner = cell_center(*gm, 0, 0);
        jps.set_max_snap_radius(0.3);
        ok &= check(
            jps.jps_search(*gm, corner, goal, kTimeoutMs).empty(),
            "JPS rejects diagonal snap sqrt(2)*0.25 beyond 0.30 m"
        );
        jps.set_max_snap_radius(0.375);
        const auto diagonal = jps.jps_search(*gm, corner, goal, kTimeoutMs);
        ok &= check(
            !diagonal.empty() && diagonal.front() == cell_center(*gm, 1, 1) && diagonal.back() == goal,
            "JPS retreats from virtual corner to nearest safe center"
        );
        const Eigen::Vector2d near_wall(-0.625, 0.125);
        const Eigen::Vector2d away(-1.625, 0.125);
        jps.set_max_snap_radius(0.25);
        const auto retreat = jps.jps_search(*gm, near_wall, away, kTimeoutMs);
        ok &= check(
            !retreat.empty() && retreat.front() == Eigen::Vector2d(-0.875, 0.125) && retreat.back() == away,
            "JPS allows retreat from ESDF margin exactly at radius"
        );
        const Eigen::Vector2d same_cell_goal(-0.9375, 0.125);
        const auto short_path = jps.jps_search(*gm, near_wall, same_cell_goal, kTimeoutMs);
        ok &= check(
            short_path.size() == 2 && short_path.front() == Eigen::Vector2d(-0.875, 0.125)
                && short_path.back() == same_cell_goal,
            "JPS preserves validated snap center when goal shares its cell"
        );
        ok &= check(
            jps.jps_search(*gm, Eigen::Vector2d(-0.5625, 0.125), away, kTimeoutMs).empty(),
            "JPS measures radius from exact start rather than its cell center"
        );
        jps.set_max_snap_radius(1.25);
        const Eigen::Vector2d pocket = cell_center(*gm, 8, 8);
        ok &= check(
            !gm->isCollision(pocket, 0.375) && jps.jps_search(*gm, pocket, goal, kTimeoutMs).empty(),
            "JPS cannot snap out of an isolated safe cell across a closed one-cell wall"
        );
        ok &= check(
            jps.jps_search(*gm, cell_center(*gm, 6, 8), away, kTimeoutMs).empty(),
            "JPS rejects start in solid wall"
        );
        jps.set_max_snap_radius(0.0);
        const auto direct = jps.jps_search(*gm, away, cell_center(*gm, 1, 1), kTimeoutMs);
        ok &= check(
            !direct.empty() && direct.front() == away && jps.jps_search(*gm, near_wall, away, kTimeoutMs).empty(),
            "JPS zero radius disables recovery but preserves normal search"
        );
    }

    // 4. TrajOptimize: 作用域 ESDF 优化成功且不穿墙
    {
        ma_spline_opt::MaSplineTrajectoryOptimizer<minco_opt::GridMapESDF> opt;
        opt.set_config(env.planner_cfg.ma_spline_opt_params);
        for (const auto& in: env.opt_inputs) {
            const auto out = opt.optimize(in, *env.esdf);
            ok &= check(
                out.success && out.trajectory.isValid() && std::isfinite(out.cost),
                "TrajOptimize success with finite cost"
            );
            const double dur = ma_spline_opt::total_duration(out);
            ok &= check(dur > 0.0, "TrajOptimize positive duration");
            if (ok) {
                ok &=
                    check(trajectory_min_esdf(out, *env.esdf) >= -1e-3, "TrajOptimize collision-free (min_esdf >= 0)");
            }
            if (!ok) break;
        }
    }

    // 5. FsmReplan: 空快照保护、监控快路径、目标切换重规划、失败保留旧轨迹
    {
        replan::FsmReplan fsm(env.planner_cfg);

        ok &= check_plan_failed(
            fsm.plan(env.fsm_goal_a, env.fsm_start, nullptr),
            "FsmReplan returns PLANNING_FAILED on null snapshot"
        );
        ok &= check_plan_new(
            fsm.plan(env.fsm_goal_a, env.fsm_start, env.gm_a),
            "FsmReplan initial plan produces new trajectory"
        );
        ok &= check_plan_monitor(
            fsm.plan(env.fsm_goal_a, env.fsm_start, env.gm_a),
            "FsmReplan steady state hits monitoring fast path"
        );
        ok &= check_plan_failed(
            fsm.plan(env.fsm_goal_a, env.fsm_start, nullptr),
            "FsmReplan rejects null snapshot after valid plan"
        );
        ok &= check_plan_monitor(
            fsm.plan(env.fsm_goal_a, env.fsm_start, env.gm_a),
            "FsmReplan preserves committed trajectory after null failure"
        );
        fsm.request_replan();
        ok &= check_plan_new(
            fsm.plan(env.fsm_goal_a, env.fsm_start, env.gm_a),
            "FsmReplan request_replan forces new trajectory for same goal retry/recovery"
        );
        ok &= check_plan_monitor(
            fsm.plan(env.fsm_goal_a, env.fsm_start, env.gm_a),
            "FsmReplan returns to monitoring fast path after forced replan"
        );
        ok &= check_plan_new(fsm.plan(env.fsm_goal_b, env.fsm_start, env.gm_a), "FsmReplan replans on goal_b");
        ok &= check_plan_new(fsm.plan(env.fsm_goal_a, env.fsm_start, env.gm_a), "FsmReplan replans back on goal_a");
    }

    // 5a. FsmReplan new task generation resets cached goals/progress (near goal / multi-waypoint retry)
    {
        replan::FsmReplan near_fsm(env.planner_cfg);
        ok &= check_plan_new(
            near_fsm.plan(env.fsm_goal_a, env.fsm_start, env.gm_a),
            "FsmReplan new generation baseline plan"
        );
        const Eigen::Vector2d old_goal_xy(env.fsm_goal_a.p.x(), env.fsm_goal_a.p.y());
        const double safe_thr = env.planner_cfg.path_planning_params.safe_threshold;
        Eigen::Vector2d near_xy = old_goal_xy;
        bool near_found = false;
        for (double dx: {-0.03, -0.02, 0.02, 0.03}) {
            for (double dy: {-0.03, -0.02, 0.02, 0.03}) {
                const Eigen::Vector2d cand(old_goal_xy.x() + dx, old_goal_xy.y() + dy);
                if ((cand - old_goal_xy).norm() < env.planner_cfg.replan_params.goal_deviation.x()
                    && env.gm_a->isInsideMap(cand) && !env.gm_a->isCollision(cand, safe_thr))
                {
                    near_xy = cand;
                    near_found = true;
                    break;
                }
            }
            if (near_found) break;
        }
        ok &= check(
            near_found && (near_xy - old_goal_xy).norm() < env.planner_cfg.replan_params.goal_deviation.x(),
            "FsmReplan near-goal fixture within goal_deviation tolerance"
        );
        near_fsm.reset_task();
        const auto r_near = near_fsm.plan(make_robot_state(near_xy), env.fsm_start, env.gm_a);
        ok &= check_plan_new(r_near, "FsmReplan new generation force-plans near goal within old deviation tolerance");
        if (r_near.has_value()) {
            const Eigen::Vector2d final_xy = r_near->planning_traj.final_state_XYTheta.head<2>();
            ok &= check(
                (final_xy - near_xy).norm() < 1e-3,
                "FsmReplan new generation targets new near goal instead of old cached goal"
            );
        }
    }

    // 5b. InputGate / odometry validity: atomic snapshots, timeout, rollback, commit epoch
    {
        using control::InputGate;
        using control::PlanCommitResult;
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const double inf = std::numeric_limits<double>::infinity();

        ok &= check(control::is_valid_odom_pose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0), "InputGate valid odom pose");
        ok &= check(!control::is_valid_odom_pose(nan, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0), "InputGate rejects NaN position");
        ok &=
            check(!control::is_valid_odom_pose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0), "InputGate rejects zero quaternion");
        ok &= check(!control::is_valid_quaternion(0.0, 0.0, 0.0, inf), "InputGate rejects non-finite quaternion");
        ok &= check(control::is_valid_odom_twist(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), "InputGate valid odom twist");
        ok &= check(!control::is_valid_odom_twist(0.0, nan, 0.0, 0.0, 0.0, 0.0), "InputGate rejects NaN velocity");

        utils::ManualClock gate_clk;
        gate_clk.setSec(0.0);
        InputGate disabled;
        disabled.set_clock(gate_clk.asClock());
        gate_clk.setSec(100.0);
        auto snap = disabled.snapshot();
        ok &= check(
            snap.fresh && snap.control_odom_fresh && snap.cloud_fresh && !snap.recovery_required
                && !disabled.timeouts_enabled(),
            "InputGate default disabled fresh without data"
        );
        disabled.on_control_odom();
        gate_clk.setSec(1000.0);
        ok &= check(disabled.snapshot().fresh, "InputGate disabled ignores receive age");

        InputGate invalid_cfg(-1.0, nan);
        invalid_cfg.set_clock(gate_clk.asClock());
        gate_clk.setSec(1001.0);
        ok &= check(
            !invalid_cfg.timeouts_enabled() && invalid_cfg.snapshot().fresh,
            "InputGate negative/non-finite timeout disabled"
        );

        utils::ManualClock odom_clk;
        odom_clk.setSec(1.0);
        InputGate odom_only(0.5, 0.0);
        odom_only.set_clock(odom_clk.asClock());
        snap = odom_only.snapshot();
        ok &= check(
            !snap.control_odom_fresh && snap.cloud_fresh && !snap.fresh && snap.recovery_required,
            "InputGate enabled odom not received stale while cloud disabled fresh"
        );
        const uint64_t epoch_after_not_received = snap.stale_epoch;
        ok &= check(epoch_after_not_received > 0, "InputGate stale sets non-zero stale epoch");
        odom_clk.setSec(2.0);
        odom_only.on_control_odom();
        snap = odom_only.snapshot();
        ok &= check(
            snap.fresh && snap.control_odom_fresh && snap.cloud_fresh && snap.recovery_required
                && snap.stale_epoch == epoch_after_not_received,
            "InputGate recovery latch waits for new plan"
        );
        ok &= check(
            odom_only.commit_new_plan(epoch_after_not_received, inf) == PlanCommitResult::Accepted,
            "InputGate fresh new plan clears recovery latch"
        );
        snap = odom_only.snapshot();
        ok &= check(!snap.recovery_required, "InputGate recovery latch cleared after accepted commit");
        odom_clk.setSec(2.4);
        snap = odom_only.snapshot();
        ok &= check(snap.fresh, "InputGate fresh inside timeout boundary");
        ok &= check(
            odom_only.commit_new_plan(snap.stale_epoch, 2.35) == PlanCommitResult::Expired,
            "InputGate commit rejects expired deadline"
        );
        odom_clk.setSec(2.6);
        snap = odom_only.snapshot();
        ok &= check(!snap.fresh && snap.recovery_required, "InputGate timeout boundary exceeded");
        const uint64_t epoch_after_timeout = snap.stale_epoch;
        odom_clk.setSec(4.0);
        odom_only.on_control_odom();
        snap = odom_only.snapshot();
        ok &= check(
            snap.fresh && snap.recovery_required && snap.stale_epoch > epoch_after_timeout,
            "InputGate receive after timeout gap requires new plan"
        );
        ok &= check(
            odom_only.commit_new_plan(snap.stale_epoch, inf) == PlanCommitResult::Accepted,
            "InputGate accepts fresh plan after timeout recovery"
        );

        // 10.0 收样、10.4 检查、回拨 10.2 仍晚于收样：仍需检测回拨，回拨后等待新输入且有效时钟连续
        utils::ManualClock rollback_clk;
        rollback_clk.setSec(10.0);
        InputGate rollback_gate(0.5, 0.0);
        rollback_gate.set_clock(rollback_clk.asClock());
        rollback_gate.on_control_odom();
        rollback_clk.setSec(10.4);
        snap = rollback_gate.snapshot();
        ok &= check(snap.fresh && !snap.clock_rollback && !snap.recovery_required, "InputGate rollback baseline fresh");
        const uint64_t epoch_before_rollback = snap.stale_epoch;
        rollback_clk.setSec(10.2);
        snap = rollback_gate.snapshot();
        ok &= check(
            !snap.fresh && snap.clock_rollback && snap.recovery_required && snap.stale_epoch > epoch_before_rollback
                && std::abs(snap.now_sec - 10.4) < 1e-6,
            "InputGate detects rollback even when 10.2 is still later than 10.0 receive"
        );
        snap = rollback_gate.snapshot();
        ok &= check(!snap.fresh && snap.recovery_required, "InputGate rollback waits for fresh input after rollback");
        rollback_clk.setSec(10.3);
        const double effective_now = rollback_gate.clock_now_sec();
        ok &= check(
            std::abs(effective_now - 10.5) < 1e-6,
            "InputGate rollback keeps effective task clock continuous without extending time"
        );
        rollback_gate.on_control_odom();
        snap = rollback_gate.snapshot();
        ok &= check(
            snap.fresh && snap.control_odom_fresh && snap.recovery_required && !snap.clock_rollback,
            "InputGate new receive after rollback refreshes input but still requires new plan"
        );
        ok &= check(
            rollback_gate.commit_new_plan(snap.stale_epoch, inf) == PlanCommitResult::Accepted,
            "InputGate accepts post-rollback recovery plan with current epoch"
        );
        ok &= check(
            rollback_gate.commit_new_plan(snap.stale_epoch - 1, inf) == PlanCommitResult::Rejected,
            "InputGate commit rejects stale epoch"
        );
        rollback_clk.setSec(10.9);
        snap = rollback_gate.snapshot();
        ok &= check(
            !snap.fresh && snap.recovery_required,
            "InputGate post-rollback timeout uses effective clock (not extended by rollback)"
        );

        // /clock 回调即时 observe_clock：两次门控采样之间 10.4 -> 10.2 -> 10.5 仍检测回拨
        utils::ManualClock sim_clk;
        sim_clk.setSec(10.0);
        InputGate sim_gate(0.5, 0.0);
        sim_gate.set_clock(sim_clk.asClock());
        sim_gate.on_control_odom();
        sim_clk.setSec(10.4);
        snap = sim_gate.snapshot();
        const uint64_t sim_epoch_before = snap.stale_epoch;
        const uint64_t sim_rollback_before = snap.rollback_epoch;
        sim_clk.setSec(10.2);
        const auto rollback_obs = sim_gate.observe_clock();
        ok &= check(
            rollback_obs.rollback && rollback_obs.rollback_epoch > sim_rollback_before,
            "InputGate immediate clock observation detects rollback between snapshots"
        );
        sim_clk.setSec(10.5);
        snap = sim_gate.snapshot();
        ok &= check(
            !snap.fresh && snap.recovery_required && snap.stale_epoch > sim_epoch_before
                && snap.rollback_epoch > sim_rollback_before,
            "InputGate consumer after intermediate rollback still rejects stale input"
        );
        sim_gate.on_control_odom();
        snap = sim_gate.snapshot();
        ok &= check(
            snap.fresh && snap.recovery_required,
            "InputGate first post-rollback odom accepted but recovery plan required"
        );

        utils::ManualClock cloud_clk;
        cloud_clk.setSec(5.0);
        InputGate cloud_only(0.0, 0.3);
        cloud_only.set_clock(cloud_clk.asClock());
        snap = cloud_only.snapshot();
        ok &= check(
            snap.control_odom_fresh && !snap.cloud_fresh && !snap.fresh,
            "InputGate cloud timeout independent enable"
        );
        cloud_clk.setSec(5.1);
        cloud_only.on_cloud();
        snap = cloud_only.snapshot();
        ok &= check(snap.fresh && snap.cloud_fresh && snap.control_odom_fresh, "InputGate cloud fresh after receive");
        cloud_clk.setSec(5.5);
        snap = cloud_only.snapshot();
        ok &= check(!snap.cloud_fresh && snap.control_odom_fresh && !snap.fresh, "InputGate cloud timeout age check");
    }

    // 6. Controller: 线性 MPC 求解成功且控制量有限、在限幅内
    {
        control::Mpc<control::MaSplineTrajectoryInterface> mpc(env.mpc_param);
        mpc.set_trajectory(env.mpc_traj);
        for (const auto& s: env.mpc_samples) {
            control::InputVector u_cmd = control::InputVector::Zero();
            const bool solved = mpc.solve(s.x0, s.t_now, u_cmd);
            const bool finite = std::isfinite(u_cmd(0)) && std::isfinite(u_cmd(1));
            const bool bounded = u_cmd(0) >= env.mpc_param.u_min(0) - 1e-3 && u_cmd(0) <= env.mpc_param.u_max(0) + 1e-3
                && u_cmd(1) >= env.mpc_param.u_min(1) - 1e-3 && u_cmd(1) <= env.mpc_param.u_max(1) + 1e-3;
            ok &= check(solved && finite && bounded, "MPC solve valid and within bounds");
            if (!ok) break;
        }
    }

    {
        struct Straight: control::TrajectoryTypes {
            int sequence_calls = 0;
            bool valid() const {
                return true;
            }
            bool sample(double t, ReferencePoint& ref) const {
                ref.state << t, 0., 1., 0.;
                return true;
            }
            bool sample_sequence(double t, double dt, int n, std::vector<ReferencePoint>& refs) {
                ++sequence_calls;
                refs.resize(n + 1);
                for (int i = 0; i <= n; ++i)
                    sample(t + dt * i, refs[i]);
                return true;
            }
        };
        auto line = std::make_shared<Straight>();
        control::Mpc<Straight> mpc(env.mpc_param);
        mpc.set_trajectory(line);
        bool grid_ok = false;
        const auto map = make_grid_map_ptr(6., 6., 2., 2., .05, grid_map::OutOfBoundsPolicy::OCCUPIED, {}, &grid_ok);
        control::InputVector u;
        std::vector<control::StateVector> states;
        std::vector<control::InputVector> inputs;
        ma_map::MotionFrame f;
        f.count = 1;
        f.targets[0].moving = true;
        f.targets[0].radius = .2;
        auto solve = [&](double y, double now, double vy) {
            f.targets[0].center = {.55, y};
            line->sequence_calls = 0;
            return grid_ok && mpc.solve_tracking({0., 0., 1., vy}, 0., u, states, inputs, f, now, .2, *map, true);
        };
        ok &= check(
            solve(.46, 0., 0.) && u.y() < -.1 && states[10].y() < -.02,
            "QP actively steers right before left obstacle"
        );
        ok &= check(solve(-.46, 0., 0.) && u.y() > .1 && states[10].y() > .02, "new QP normal replaces old side");
        ok &= check(
            solve(3., 0., 0.) && std::abs(u.y()) < .01 && line->sequence_calls == 1,
            "inactive constraints release without extra solve"
        );
        ok &= check(
            solve(.46, .21, 1.8) && line->sequence_calls == 2 && states.back().x() < 1.,
            "large cross-track mismatch conditionally resamples once"
        );
        // 直行 1 m/s 的首解在 1 s 内会切入墙体，慢参考应在同样的预测跨度内留出净空。
        const auto corner = make_grid_map_ptr(
            6.,
            6.,
            2.,
            2.,
            .05,
            grid_map::OutOfBoundsPolicy::OCCUPIED,
            [](grid_map::RowMatrixXi& occ) { occ.row(140).setOnes(); },
            &grid_ok
        );
        line->sequence_calls = 0;
        ok &= check(
            grid_ok && mpc.solve_tracking({0., 0., 1., 0.}, 0., u, states, inputs, {}, 0., .2, *corner, true)
                && line->sequence_calls == 2 && states.back().x() < .8 && states.back().x() > .4 && u.x() < 0.
                && !control::prediction_blocked(*corner, states, .2),
            "static cut-in tries one feasible slower reference without shortening the prediction horizon"
        );
        f.overloaded = true;
        ok &= check(!solve(.46, 0., 0.), "overload cannot enter dynamic QP");
    }

    // 7. 双模式地图架构自检：GridGeometry / Option A 虚拟墙 / MapIO / LayeredMap 动态扩图 / 导航越界闭环
    {
        // 7a. GridGeometry 半开区间与 GridMap Option A 四边界虚拟墙
        const auto geom =
            grid_map::GridGeometry::fromOriginAndSize(Eigen::Vector2d(-2.0, -2.0), Eigen::Vector2i(40, 40), 0.1);
        ok &= check(geom.isValid(), "GridGeometry valid");
        ok &= check(geom.isInside(Eigen::Vector2d(-2.0, -2.0)), "GridGeometry min_boundary inside");
        ok &= check(!geom.isInside(Eigen::Vector2d(2.0, 0.0)), "GridGeometry max_boundary X outside");
        ok &= check(!geom.isInside(Eigen::Vector2d(0.0, 2.0)), "GridGeometry max_boundary Y outside");
        ok &= check(
            !geom.isInside(Eigen::Vector2d(std::numeric_limits<double>::quiet_NaN(), 0.0)),
            "GridGeometry NaN outside"
        );
        ok &= check(
            geom.posToIndex(Eigen::Vector2d(-2.05, -2.05)) == Eigen::Vector2i(-1, -1),
            "GridGeometry floor negative"
        );

        grid_map::GridMap vwall;
        vwall.init(geom, grid_map::OutOfBoundsPolicy::FREE);
        const grid_map::RowMatrixXi all_free = grid_map::RowMatrixXi::Zero(40, 40);
        ok &= check(vwall.overwriteMapAndUpdateEsdf(all_free), "GridMap all-free ESDF");
        ok &= check(
            std::isfinite(vwall.getDistance(Eigen::Vector2d(0.0, 0.0)))
                && vwall.getDistance(Eigen::Vector2d(0.0, 0.0)) > 4.0,
            "GridMap all-free short-circuit finite positive"
        );
        ok &= check(!vwall.isCollision(Eigen::Vector2d(3.0, 0.0), 0.3), "GridMap FREE policy OOB non-collision");

        const uint64_t rev_free = vwall.esdf_revision();
        vwall.setOutOfBoundsPolicy(grid_map::OutOfBoundsPolicy::OCCUPIED);
        ok &= check(vwall.esdf_revision() != rev_free, "GridMap setOutOfBoundsPolicy bumps esdf_revision");

        // 图内四边界虚拟墙与图外（边外、角外、精确上边界）距离与向内单位法向
        struct WallProbe {
            Eigen::Vector2d pos;
            double dist;
            Eigen::Vector2d normal;
            const char* msg;
        };
        const WallProbe wall_probes[] = {
            {{-1.85, 0.0}, 0.15, {1.0, 0.0}, "GridMap OCCUPIED left virtual wall distance & normal"},
            {{1.85, 0.0}, 0.15, {-1.0, 0.0}, "GridMap OCCUPIED right virtual wall distance & normal"},
            {{0.0, -1.85}, 0.15, {0.0, 1.0}, "GridMap OCCUPIED bottom virtual wall distance & normal"},
            {{0.0, 1.85}, 0.15, {0.0, -1.0}, "GridMap OCCUPIED top virtual wall distance & normal"},
            {{2.3, 0.0}, -0.3, {-1.0, 0.0}, "GridMap OCCUPIED edge OOB negative distance & inward normal"},
            {{2.3, 2.4}, -0.5, {-0.6, -0.8}, "GridMap OCCUPIED corner OOB negative distance & inward normal"},
            {{2.0, 0.0}, 0.0, {-1.0, 0.0}, "GridMap OCCUPIED exact max_boundary distance=0 & inward normal"},
        };
        ok &= check(vwall.isCollision(Eigen::Vector2d(2.3, 0.0), 0.3), "GridMap OCCUPIED OOB collision");
        for (const auto& wp: wall_probes) {
            ok &= check_wall_dist_and_normal(vwall, wp.pos, wp.dist, wp.normal, wp.msg);
        }

        const grid_map::RowMatrixXi all_occ = grid_map::RowMatrixXi::Ones(40, 40);
        ok &= check(vwall.overwriteMapAndUpdateEsdf(all_occ), "GridMap all-occupied ESDF");
        ok &= check(
            std::isfinite(vwall.getDistance(Eigen::Vector2d(0.0, 0.0)))
                && vwall.getDistance(Eigen::Vector2d(0.0, 0.0)) < -4.0,
            "GridMap all-occupied short-circuit finite negative"
        );

        // 7b. MapIO: 现行 map/rmuc2027.pgm 兼容加载 + 三态裁剪/针孔清理/往返精度（仅写系统临时目录并自动清理）
        const std::string legacy_map_path = kRootDir + "map/rmuc2027.pgm";
        const auto legacy = ma_map::MapIO::load(legacy_map_path);
        ok &= check(
            legacy.has_value() && legacy->geometry.voxel_num == Eigen::Vector2i(470, 320)
                && std::abs(legacy->geometry.resolution - 0.05) < 1e-9
                && (legacy->geometry.origin - Eigen::Vector2d(-3.1, -9.6)).norm() < 1e-9 && legacy->occupied_count > 0
                && legacy->free_count > 0,
            "MapIO loads map/rmuc2027.pgm with exact geometry"
        );

        ScopedTempDir tmp_guard("ma_nav_sanity");
        const auto& tmp_dir = tmp_guard.dir;

        const auto io_geom =
            grid_map::GridGeometry::fromOriginAndSize(Eigen::Vector2d(-2.0, -1.5), Eigen::Vector2i(20, 16), 0.1);
        std::vector<ma_map::CellState> io_cells(io_geom.cellCount(), ma_map::CellState::UNKNOWN);
        // 拒绝保存全 UNKNOWN 图
        const auto empty_save = ma_map::MapIO::save((tmp_dir / "empty").string(), io_geom, io_cells);
        ok &= check(!empty_save.has_value(), "MapIO rejects saving completely unexplored map");

        // 构造局部已探索块 x in [5..12], y in [4..10]
        auto set_io = [&](int x, int y, ma_map::CellState st) {
            io_cells[static_cast<size_t>(io_geom.toAddress(x, y))] = st;
        };
        for (int x = 5; x <= 12; ++x) {
            for (int y = 4; y <= 10; ++y)
                set_io(x, y, ma_map::CellState::FREE);
        }
        // 一个障碍格 + 紧邻障碍的 UNKNOWN（不可被清理）+ 两个内部小 UNKNOWN 针孔（应当被清理）
        set_io(6, 5, ma_map::CellState::OCCUPIED);
        set_io(6, 6, ma_map::CellState::UNKNOWN);
        set_io(9, 7, ma_map::CellState::UNKNOWN);
        set_io(9, 8, ma_map::CellState::UNKNOWN);

        const auto saved = ma_map::MapIO::save(
            (tmp_dir / "crop_test").string(),
            io_geom,
            io_cells,
            make_save_opts(true, 1, true, false)
        );
        ok &= check(saved.has_value(), "MapIO cropped trinary save succeeds");
        if (saved) {
            ok &= check(
                saved->saved_geometry.voxel_num == Eigen::Vector2i(10, 9),
                "MapIO cropped dimensions match explored bbox + margin"
            );
            ok &= check(saved->cleaned_pinholes == 2, "MapIO cleaned only FREE-surrounded pinholes");

            const auto reload_occ = ma_map::MapIO::load(saved->pgm_path, ma_map::LoadOptions {true});
            const auto reload_free = ma_map::MapIO::load(saved->pgm_path, ma_map::LoadOptions {false});
            ok &= check(reload_occ.has_value() && reload_free.has_value(), "MapIO reload succeeds");
            if (reload_occ && reload_free) {
                ok &= check(
                    reload_occ->geometry.voxel_num == saved->saved_geometry.voxel_num
                        && (reload_occ->geometry.origin - saved->saved_geometry.origin).norm() < 1e-9,
                    "MapIO round-trip preserves exact geometry and origin"
                );
                auto reload_addr = [&](const ma_map::LoadedMap& m, int x, int y) {
                    return static_cast<size_t>(m.geometry.toAddress(m.geometry.posToIndex(io_geom.indexToPos({x, y}))));
                };
                const size_t obs_a = reload_addr(*reload_occ, 6, 5);
                const size_t unk_a = reload_addr(*reload_occ, 6, 6);
                const size_t pin_a = reload_addr(*reload_occ, 9, 7);
                ok &= check(
                    reload_occ->cells[obs_a] == ma_map::CellState::OCCUPIED,
                    "MapIO round-trip preserves OCCUPIED world cell"
                );
                ok &= check(
                    reload_occ->cells[unk_a] == ma_map::CellState::UNKNOWN && reload_occ->occupancy[unk_a] == 1
                        && reload_free->occupancy[unk_a] == 0,
                    "MapIO unknown_as_occupied controls UNKNOWN occupancy"
                );
                ok &= check(reload_occ->cells[pin_a] == ma_map::CellState::FREE, "MapIO pinhole cell restored as FREE");
            }
        }

        // 7c. LayeredMap: 双模式、动态扩图（细胞中心保持 + 语义重光栅化 + 上限拦截）、持久化往返与导航固定边界
        auto lm_cfg = make_layered_config(1.0, 1.0, 1.0, 1.0, 0.1);
        lm_cfg.expand_chunk_m = 1.0;
        lm_cfg.max_map_size_x = 5.0;
        lm_cfg.max_map_size_y = 5.0;
        lm_cfg.save_margin_cells = 1;
        lm_cfg.unknown_as_occupied = true;

        ma_map::LayeredMap lm(lm_cfg);
        ok &= check(lm.mode() == ma_map::MapMode::MAPPING, "LayeredMap starts in MAPPING mode");
        const auto s0 = lm.getSnapshot();
        ok &= check(
            s0 && s0->outOfBoundsPolicy() == grid_map::OutOfBoundsPolicy::FREE
                && s0->getVoxelNum() == Eigen::Vector2i(20, 20),
            "LayeredMap initial snapshot FREE policy and 20x20"
        );

        const std::vector<Eigen::Vector2d> tunnel_poly = {{0.1, 0.1}, {0.6, 0.1}, {0.6, 0.6}, {0.1, 0.6}};
        ok &= check(
            lm.setSemanticsPolygon(tunnel_poly, grid_map::GridMap::Semantics::TUNNEL),
            "LayeredMap setSemanticsPolygon succeeds"
        );

        // 同帧 obstacle + free 重叠时障碍优先；连续 2 帧 free 才清除旧障碍
        auto fr1 =
            make_terrain_frame(0.1, {{0.45, 0.45, 0.0}, {-0.45, -0.45, 0.0}}, {{0.45, 0.45, 0.0}, {0.25, 0.25, 0.0}});
        fr1.has_robot_pos = true;
        fr1.robot_pos = Eigen::Vector2d(0.0, 0.0);
        fr1.robot_footprint_radius = 0.2;
        lm.updateFromPerception(fr1);
        ok &= check(
            snapshot_is_occ(lm.getSnapshot(), 0.45, 0.45),
            "LayeredMap obstacle prioritized over same-frame free"
        );

        const auto fr2 = make_terrain_frame(0.1, {}, {{0.45, 0.45, 0.0}});
        lm.updateFromPerception(fr2);
        ok &= check(snapshot_is_occ(lm.getSnapshot(), 0.45, 0.45), "LayeredMap 1 free frame keeps persistent obstacle");

        lm.updateFromPerception(fr2);
        ok &= check(
            !snapshot_is_occ(lm.getSnapshot(), 0.45, 0.45),
            "LayeredMap 2 consecutive free frames clear persistent obstacle"
        );

        // authoritative_free=true 单帧清障；cleared_cells 仅把旧 OCCUPIED 退回 UNKNOWN（不覆写 FREE/同帧障碍）
        lm.updateFromPerception(make_terrain_frame(0.1, {{0.55, 0.45, 0.0}, {0.65, 0.45, 0.0}}, {{0.75, 0.45, 0.0}}));
        lm.updateFromPerception(
            make_terrain_frame(0.1, {}, {{0.55, 0.45, 0.0}}, {{0.65, 0.45, 0.0}, {0.75, 0.45, 0.0}}, true)
        );
        const auto s_auth = lm.getSnapshot();
        ok &= check(
            !snapshot_is_occ(s_auth, 0.55, 0.45) && !snapshot_is_occ(s_auth, 0.65, 0.45)
                && !snapshot_is_occ(s_auth, 0.75, 0.45),
            "LayeredMap authoritative_free clears OCC in 1 frame and cleared_cells resets stale OCC"
        );

        // 感知触发动态扩图（超出 [-1, 1] -> 按 1.0m 块扩展），保留旧障碍与语义多边形
        lm.updateFromPerception(make_terrain_frame(0.1, {{1.45, 0.25, 0.0}}, {{1.25, 0.25, 0.0}}));
        const auto s_exp = lm.getSnapshot();
        ok &= check(
            s_exp->getVoxelNum().x() >= 30 && s_exp->isInsideMap(Eigen::Vector2d(1.45, 0.25)),
            "LayeredMap perception dynamically expands map"
        );
        ok &= check(
            snapshot_is_occ(s_exp, -0.45, -0.45) && snapshot_is_occ(s_exp, 1.45, 0.25),
            "LayeredMap expansion preserves old & new cells"
        );
        ok &= check(
            s_exp->is_tunnel(Eigen::Vector2d(0.35, 0.35)),
            "LayeredMap expansion re-rasterizes semantics polygon"
        );

        // ensureCovers：上限内扩图成功，超 max_map_size 或 NaN 拒收且不改图几何
        ok &=
            check(lm.ensureCovers(Eigen::Vector2d(-1.5, -1.5)), "LayeredMap ensureCovers expands within max_map_size");
        const auto geom_before_reject = lm.getSnapshot()->geometry();
        ok &=
            check(!lm.ensureCovers(Eigen::Vector2d(100.0, 0.0)), "LayeredMap ensureCovers rejects beyond max_map_size");
        ok &= check(
            !lm.ensureCovers(Eigen::Vector2d(std::numeric_limits<double>::infinity(), 0.0)),
            "LayeredMap ensureCovers rejects non-finite point"
        );
        ok &= check(
            lm.getSnapshot()->geometry() == geom_before_reject,
            "LayeredMap rejected ensureCovers leaves geometry unchanged"
        );

        // 导出已探索地图并切换导航模式加载：严格固定边界 + OCCUPIED 策略 + 动态层逐帧刷新
        const auto lm_saved = lm.saveExploredMap((tmp_dir / "layered_saved").string());
        ok &= check(lm_saved.has_value(), "LayeredMap saveExploredMap succeeds");
        if (lm_saved) {
            lm.setMode(ma_map::MapMode::NAVIGATION);
            const auto lm_loaded = lm.loadStaticMap(lm_saved->pgm_path);
            ok &= check(lm_loaded.has_value(), "LayeredMap loadStaticMap succeeds");
            const auto s_nav = lm.getSnapshot();
            ok &= check(
                s_nav && s_nav->outOfBoundsPolicy() == grid_map::OutOfBoundsPolicy::OCCUPIED
                    && s_nav->geometry().voxel_num == lm_saved->saved_geometry.voxel_num
                    && std::abs(s_nav->geometry().resolution - lm_saved->saved_geometry.resolution) < 1e-9
                    && (s_nav->geometry().origin - lm_saved->saved_geometry.origin).norm() < 1e-9,
                "LayeredMap nav mode inherits exact loaded geometry with OCCUPIED policy"
            );
            ok &= check(
                !lm.ensureCovers(Eigen::Vector2d(50.0, 50.0)) && lm.getSnapshot()->geometry() == s_nav->geometry(),
                "LayeredMap nav mode never expands"
            );
            lm.updateFromPerception(make_terrain_frame(0.1, {{0.25, 0.25, 0.0}}));
            ok &= check(snapshot_is_occ(lm.getSnapshot(), 0.25, 0.25), "LayeredMap nav mode overlays dynamic obstacle");

            lm.updateFromPerception(make_terrain_frame(0.1));
            ok &= check(
                !snapshot_is_occ(lm.getSnapshot(), 0.25, 0.25),
                "LayeredMap nav mode clears vanished dynamic obstacle immediately"
            );
        }

        // 7d. 导航模式越界闭环：A*/JPS/PostProc/GridMapESDF/FsmReplan（OOB 目标拒收保旧轨 + 起点轻微越界向内恢复）
        bool nav_esdf_ok = false;
        auto nav_gm = make_grid_map_ptr(
            3.0,
            3.0,
            3.0,
            3.0,
            0.05,
            grid_map::OutOfBoundsPolicy::OCCUPIED,
            [](grid_map::RowMatrixXi& occ) { fill_occ_rect(occ, 55, 64, 55, 64); },
            &nav_esdf_ok
        );
        ok &= check(nav_esdf_ok, "Nav test GridMap ESDF init");

        path_planning::JPS nav_jps;
        nav_jps.set_safe_threshold(0.35);
        ok &= check(
            nav_jps.jps_search(*nav_gm, Eigen::Vector2d(-1.5, -1.5), Eigen::Vector2d(4.0, 0.0), kTimeoutMs).empty(),
            "JPS rejects OOB goal in OCCUPIED nav map"
        );
        ok &= check(
            !nav_jps.jps_search(*nav_gm, Eigen::Vector2d(-1.5, -1.5), Eigen::Vector2d(1.5, 1.5), kTimeoutMs).empty(),
            "JPS finds interior path in OCCUPIED nav map"
        );

        minco_opt::GridMapESDF nav_esdf(nav_gm);
        ok &= check(nav_esdf.outOfBoundsOccupied(), "GridMapESDF reports outOfBoundsOccupied=true");
        ok &= check(nav_esdf.isCollision(3.5, 0.0, 0.3), "GridMapESDF isCollision true on OOB");

        replan::FsmReplan nav_fsm(env.planner_cfg);
        const utils::RobotState nav_start = make_robot_state(Eigen::Vector2d(-1.8, -1.8));
        const utils::RobotState nav_goal_in = make_robot_state(Eigen::Vector2d(1.8, 1.8));
        const utils::RobotState nav_goal_oob = make_robot_state(Eigen::Vector2d(4.0, 0.0));
        const utils::RobotState nav_start_far_oob = make_robot_state(Eigen::Vector2d(-3.8, 0.0));
        const utils::RobotState nav_start_near_oob = make_robot_state(Eigen::Vector2d(-3.12, -1.5));

        {
            utils::ManualClock now;
            now.setSec(10.);
            replan::FsmReplan dynamic_fsm(env.planner_cfg);
            dynamic_fsm.set_clock(now.asClock());
            // 复用的地图原点有一根方柱，选择 y=-1.25 m 的双侧开阔走廊。
            auto start = make_robot_state({-1.8, -1.25});
            start.rcv = true;
            start.v = Eigen::Vector3d(1., 0., 0.);
            const std::vector<utils::RobotState> goals {make_robot_state({1.8, -1.25})};
            const auto straight = dynamic_fsm.plan(goals, start, nav_gm);
            ok &= check_plan_new(straight, "open corridor initial trajectory");
            ma_map::MotionFrame motion;
            motion.received = 10.;
            motion.count = 1;
            auto& target = motion.targets[0];
            target.center = {-0.7, 0.35};
            target.velocity = {0., -2.};
            target.radius = .18;
            target.moving = true;
            int stops = 0;
            const auto turn = dynamic_fsm.plan(goals, start, nav_gm, [&]() { ++stops; }, &motion);
            bool safe = turn && turn->is_new_trajectory && turn->ma_spline_traj.via_anchor_times.empty();
            double lateral = 0.;
            if (safe)
                for (int i = 0; i <= 200; ++i) {
                    const double t = .005 * i;
                    Eigen::Vector2d p, v, a;
                    ma_spline_opt::sample_xy(turn->ma_spline_traj, t, p, v, a);
                    lateral = std::max(lateral, std::abs(p.y() + 1.25));
                    safe &= (p - Eigen::Vector2d(-.7, .35 - 2. * t)).norm() > .38;
                }
            ok &= check(safe && lateral > .05 && stops == 0, "distant crossing changes spline without zeroing drive");
            if (!safe || lateral <= .05 || stops != 0)
                std::fprintf(
                    stderr,
                    "side spline: returned=%d lateral=%.4f stops=%d\n",
                    int(turn.has_value()),
                    lateral,
                    stops
                );
            target.center = start.p.head<2>();
            stops = 0;
            const auto blocked = dynamic_fsm.plan(goals, start, nav_gm, [&]() { ++stops; }, &motion);
            ok &= check(!blocked && stops == 1, "no safe candidate revokes exactly once");
            now.setSec(10.3);
            ok &= check_plan_new(
                dynamic_fsm.plan(goals, start, nav_gm, {}, &motion),
                "stale prediction does not block retry"
            );
            start.v.setZero();
            for (int attempt: {1, 2}) {
                dynamic_fsm.request_replan(attempt);
                int held = 0;
                const auto wait = dynamic_fsm.plan(goals, start, nav_gm, [&]() { ++held; });
                ok &= check(!wait && held == 1, "stalled vehicle waits before retry");
                now.setSec(10.3 + .4 * attempt);
                const auto retry = dynamic_fsm.plan(goals, start, nav_gm);
                bool shifted = false;
                if (retry && retry->is_new_trajectory && retry->ma_spline_traj.via_anchor_times.empty()) {
                    const auto& out = retry->ma_spline_traj;
                    for (int i = 1; i < 100; ++i) {
                        Eigen::Vector2d p, v, a;
                        ma_spline_opt::sample_xy(out, .01 * i * ma_spline_opt::total_duration(out), p, v, a);
                        shifted |= (attempt == 1 ? 1. : -1.) * (p.y() + 1.25) > .1;
                    }
                }
                ok &= check(shifted, "stuck retry changes side without consuming task anchors");
            }
        }

        ok &= check_plan_new(
            nav_fsm.plan(nav_goal_in, nav_start, nav_gm),
            "FsmReplan nav mode initial interior plan succeeds"
        );
        ok &= check_plan_failed(nav_fsm.plan(nav_goal_oob, nav_start, nav_gm), "FsmReplan nav mode rejects OOB goal");
        ok &= check_plan_monitor(
            nav_fsm.plan(nav_goal_in, nav_start, nav_gm),
            "FsmReplan nav mode preserves committed trajectory after OOB goal rejection"
        );
        ok &= check_plan_failed(
            nav_fsm.plan(nav_goal_in, nav_start_far_oob, nav_gm),
            "FsmReplan nav mode rejects start beyond start_oob_recover_dist"
        );

        // 09. 同一轻微越界起点，外推落点虽安全，但入图第一列有实体墙时必须拒绝。
        bool entry_ok = false;
        const auto entry_wall = make_grid_map_ptr(
            3.0,
            3.0,
            3.0,
            3.0,
            0.05,
            grid_map::OutOfBoundsPolicy::OCCUPIED,
            [](grid_map::RowMatrixXi& occ) {
                fill_occ_rect(occ, 55, 64, 55, 64);
                fill_occ_rect(occ, 0, 0, 0, 119);
            },
            &entry_ok
        );
        replan::FsmReplan blocked_entry_fsm(env.planner_cfg);
        ok &= check(
            entry_ok && !entry_wall->isCollision(Eigen::Vector2d(-2.65, -1.5), 0.3),
            "FsmReplan entry wall leaves projected start clear"
        );
        ok &= check_plan_failed(
            blocked_entry_fsm.plan(nav_goal_in, nav_start_near_oob, entry_wall),
            "FsmReplan rejects slightly OOB recovery through a one-cell entry wall"
        );

        replan::FsmReplan recover_fsm(env.planner_cfg);
        const auto nav_rec = recover_fsm.plan(nav_goal_in, nav_start_near_oob, nav_gm);
        ok &= check_plan_new(nav_rec, "FsmReplan nav mode recovers slightly OOB start within start_oob_recover_dist");
        if (nav_rec.has_value() && nav_rec->ma_spline_traj.trajectory.isValid()) {
            ok &= check(
                trajectory_all_inside(nav_rec->ma_spline_traj.trajectory, *nav_gm),
                "FsmReplan nav recovered trajectory stays strictly inside map"
            );
        }
    }

    // 8. 新感知架构自检：.terrain.bin 先验 / SensorModel / StaticTerrainBuilder / OnlineTerrainMapper / DynamicStvlLayer
    {
        ScopedTempDir tmp_guard("ma_nav_stvl_sanity");
        const auto& tmp_dir = tmp_guard.dir;

        // 8a. StaticTerrainPrior & MapIO .terrain.bin 往返、裁剪针孔插值与缺失/失配降级
        const auto p_geom =
            grid_map::GridGeometry::fromOriginAndSize(Eigen::Vector2d(-1.0, -1.0), Eigen::Vector2i(20, 16), 0.1);
        std::vector<ma_map::CellState> p_cells(p_geom.cellCount(), ma_map::CellState::UNKNOWN);
        ma_map::StaticTerrainPrior prior = ma_map::StaticTerrainPrior::createEmpty(p_geom);
        for (int ix = 4; ix <= 14; ++ix) {
            for (int iy = 3; iy <= 12; ++iy) {
                const size_t idx = static_cast<size_t>(p_geom.toAddress(ix, iy));
                p_cells[idx] = ma_map::CellState::FREE;
                prior.ground_z[idx] = 0.25f;
            }
        }
        const size_t oh_idx = static_cast<size_t>(p_geom.toAddress(8, 6));
        prior.overhang_min_z[oh_idx] = 0.55f;
        // 内部被 FREE 包围的针孔：MapIO 清理针孔时同步邻域插值 ground_z
        const size_t pin_idx = static_cast<size_t>(p_geom.toAddress(9, 7));
        p_cells[pin_idx] = ma_map::CellState::UNKNOWN;
        prior.ground_z[pin_idx] = std::numeric_limits<float>::quiet_NaN();

        const auto psaved = ma_map::MapIO::save(
            (tmp_dir / "prior_rt").string(),
            p_geom,
            p_cells,
            make_save_opts(true, 1, true, true),
            &prior
        );
        ok &= check(psaved.has_value() && psaved->saved_terrain_prior, "MapIO saves companion .terrain.bin");
        if (psaved) {
            const auto ploaded = ma_map::MapIO::load(psaved->pgm_path);
            ok &= check(
                ploaded.has_value() && ploaded->terrain_prior.has_value() && ploaded->terrain_prior->isValid(),
                "MapIO loads companion .terrain.bin automatically"
            );
            if (ploaded && ploaded->terrain_prior) {
                const float gz_pin = ploaded->terrain_prior->sampleGroundZ(p_geom.indexToPos({9, 7}), 0);
                const float oh_val = ploaded->terrain_prior->sampleOverhangMinZ(p_geom.indexToPos({8, 6}), 0);
                ok &= check(
                    std::isfinite(gz_pin) && std::abs(gz_pin - 0.25f) < 1e-4f,
                    "MapIO .terrain.bin interpolates ground_z on cleaned pinhole"
                );
                ok &= check(
                    std::isfinite(oh_val) && std::abs(oh_val - 0.55f) < 1e-4f,
                    "MapIO .terrain.bin round-trips overhang_min_z exactly"
                );
            }
            // 删除 .terrain.bin 后仍可无阻塞加载静态图
            std::error_code ec;
            std::filesystem::remove(psaved->terrain_prior_path, ec);
            const auto no_prior = ma_map::MapIO::load(psaved->pgm_path);
            ok &= check(
                no_prior.has_value() && !no_prior->terrain_prior.has_value(),
                "MapIO gracefully falls back when .terrain.bin is absent"
            );
            // 写入几何失配的 .terrain.bin 后仍可降级忽略而不失败
            const auto bad_geom =
                grid_map::GridGeometry::fromOriginAndSize(Eigen::Vector2d(0.0, 0.0), Eigen::Vector2i(5, 5), 0.2);
            ok &= check(
                ma_map::StaticTerrainPrior::save(
                    psaved->terrain_prior_path,
                    ma_map::StaticTerrainPrior::createEmpty(bad_geom)
                )
                    .has_value(),
                "StaticTerrainPrior save mismatch test"
            );
            const auto mis_prior = ma_map::MapIO::load(psaved->pgm_path);
            ok &= check(
                mis_prior.has_value() && !mis_prior->terrain_prior.has_value(),
                "MapIO ignores geometry-mismatched .terrain.bin gracefully"
            );
        }

        // 8b. SensorModel REP-103 6-DoF 外参、自遮挡盒、视场与倾角跳变
        {
            const ma_map::SensorModel sm = make_mid360_sensor(); // REP-103: pitch=-20° => +X 上仰 20°
            const ma_map::SensorPose sp =
                sm.computePose(Eigen::Vector3d(1.0, 2.0, 0.0), Eigen::Quaterniond::Identity());
            const Eigen::Vector3d p_w = sp.p_lidar_w + sp.R_w_lidar * Eigen::Vector3d(1.0, 0.0, 0.0);
            const double rad20 = 20.0 * 3.14159265358979323846 / 180.0;
            ok &= check(
                std::abs(p_w.x() - (1.0 + std::cos(rad20))) < 1e-6 && std::abs(p_w.y() - 2.0) < 1e-6
                    && std::abs(p_w.z() - (0.194 + std::sin(rad20))) < 1e-6,
                "SensorModel REP-103 pitch=-20deg pitches +X upward"
            );
            ok &= check(
                (sp.worldToLidar(p_w) - Eigen::Vector3d(1.0, 0.0, 0.0)).norm() < 1e-9,
                "SensorPose worldToLidar round-trip"
            );
            ok &= check(
                sm.isSelfHit({1.1, 2.0, 0.15}, sp) && !sm.isSelfHit({2.5, 2.0, 0.15}, sp),
                "SensorModel base-frame AABB self-filter"
            );
            ok &= check(
                sm.inFov({2.0, 0.0, 0.5}, 10.0) && !sm.inFov({2.0, 0.0, -1.5}, 10.0),
                "SensorModel Mid-360 vertical FOV check"
            );
            const Eigen::Quaterniond q_id = Eigen::Quaterniond::Identity();
            const Eigen::Quaterniond q_yaw(Eigen::AngleAxisd(1.2, Eigen::Vector3d::UnitZ()));
            const Eigen::Quaterniond q_pitch(
                Eigen::AngleAxisd(10.0 * 3.14159265358979323846 / 180.0, Eigen::Vector3d::UnitY())
            );
            ok &= check(
                ma_map::SensorModel::tiltAngleDeg(q_id, q_yaw) < 1e-6
                    && std::abs(ma_map::SensorModel::tiltAngleDeg(q_id, q_pitch) - 10.0) < 1e-3,
                "SensorModel tiltAngleDeg ignores pure yaw and measures pitch accurately"
            );
        }

        // 8c. StaticTerrainBuilder: 20° 缓坡 / 40° 陡坡 / 0.20m 高台边沿 / 0.25m 限高杆 / 0.16m 低杆 / 竖直墙
        {
            const auto t_geom =
                grid_map::GridGeometry::fromOriginAndSize(Eigen::Vector2d(0.0, 0.0), Eigen::Vector2i(40, 20), 0.05);
            ma_map::StaticTerrainBuilder builder;

            // 20° 缓坡（应全 FREE）与 40° 陡坡（内部应判 OCCUPIED）
            const auto r20 = builder.build(make_ramp_grid(t_geom, 20.0f));
            ok &= check(r20.occupied_count == 0 && r20.free_count == 800, "StaticTerrainBuilder 20deg ramp all FREE");

            const auto r40 = builder.build(make_ramp_grid(t_geom, 40.0f));
            ok &= check(
                cell_at(r40, 20, 10) == ma_map::CellState::OCCUPIED,
                "StaticTerrainBuilder 40deg steep slope OCCUPIED"
            );

            // 0.20m 实心高台 + 0.25m 限高杆（可通行 + overhang_min_z）+ 0.16m 低杆（障碍）
            const auto rs = builder.build(make_voxel_scene(
                t_geom,
                true,
                false,
                {
                    {0, 39, 0, 19, -0.05f, 0.0f},
                    {25, 35, 5, 15, -0.05f, 0.20f, false, true},
                    {8, 10, 5, 15, 0.25f, 0.35f},
                    {16, 18, 5, 15, 0.16f, 0.24f},
                }
            ));
            ok &= check(
                cell_at(rs, 30, 10) == ma_map::CellState::FREE && cell_at(rs, 27, 10) == ma_map::CellState::FREE
                    && std::abs(ground_at(rs, 30, 10) - 0.20f) < 1e-4f
                    && cell_at(rs, 25, 10) == ma_map::CellState::OCCUPIED,
                "StaticTerrainBuilder 0.20m platform top FREE without edge bleed and curb OCCUPIED"
            );
            ok &= check(
                cell_at(rs, 9, 10) == ma_map::CellState::FREE && std::isfinite(overhang_at(rs, 9, 10))
                    && std::abs(overhang_at(rs, 9, 10) - 0.25f) < 1e-4f,
                "StaticTerrainBuilder 0.25m height-limit bar FREE with accurate overhang_min_z"
            );
            ok &= check(
                cell_at(rs, 17, 10) == ma_map::CellState::OCCUPIED,
                "StaticTerrainBuilder 0.16m low bar OCCUPIED"
            );

            // 8c-2. 点云模式：宽厚/分层无地面隧道悬空过滤 + 无地面/开放 0.16m 矮杆保持 OCCUPIED
            const auto rt = builder.build(make_voxel_scene(
                t_geom,
                false,
                true,
                {
                    {0, 39, 0, 19, -0.01f, 0.01f},
                    {7, 11, 3, 16, 0.30f, 0.48f, false, true},
                    {12, 16, 3, 16, 0.30f, 0.34f, false, true},
                    {12, 16, 3, 16, 0.42f, 0.46f},
                    {17, 21, 3, 16, 0.30f, 0.34f, false, true},
                    {7, 21, 3, 16, 0.02f, 0.28f, true},
                    {25, 27, 3, 16, 0.16f, 0.20f, false, true},
                    {25, 27, 3, 16, -0.01f, 0.15f, true},
                    {30, 38, 3, 16, 0.16f, 0.20f},
                    {30, 38, 3, 16, 0.02f, 0.15f, true},
                }
            ));
            ok &= check(
                cell_at(rt, 9, 10) == ma_map::CellState::FREE && cell_at(rt, 14, 10) == ma_map::CellState::FREE
                    && cell_at(rt, 19, 10) == ma_map::CellState::FREE && std::abs(ground_at(rt, 14, 10)) < 0.03f
                    && std::isfinite(overhang_at(rt, 14, 10)) && std::abs(overhang_at(rt, 14, 10) - 0.30f) < 0.03f,
                "StaticTerrainBuilder filters wide thick/split groundless tunnel overhang"
            );
            ok &= check(
                cell_at(rt, 26, 10) == ma_map::CellState::OCCUPIED
                    && cell_at(rt, 34, 10) == ma_map::CellState::OCCUPIED,
                "StaticTerrainBuilder keeps groundless 0.16m low bar and ray-cleared 0.16m awning OCCUPIED"
            );

            // 8c-3. 点云模式：空心高台底缝透射低地漏点恢复 + 内部单格孔洞修补 + 台沿/柱子/窄低杆保持 OCCUPIED
            auto plat_scene = make_voxel_scene(
                t_geom,
                false,
                true,
                {
                    {0, 39, 0, 19, -0.01f, 0.01f},
                    {5, 14, 5, 14, 0.18f, 0.22f},
                    {4, 4, 4, 15, -0.01f, 0.22f, false, true},
                    {15, 15, 4, 15, -0.01f, 0.22f, false, true},
                    {4, 15, 4, 4, -0.01f, 0.22f, false, true},
                    {4, 15, 15, 15, -0.01f, 0.22f, false, true},
                    {12, 13, 12, 13, 0.18f, 0.60f, false, true},
                    {9, 9, 9, 9, -0.01f, 0.01f, false, true},
                    {22, 24, 4, 15, 0.16f, 0.20f},
                }
            );
            plat_scene.occ_spans[static_cast<size_t>(10 * 20 + 10)].clear(); // 1 格未观测扫描缝
            const auto rp = builder.build(plat_scene);
            ok &= check(
                cell_at(rp, 7, 7) == ma_map::CellState::FREE && cell_at(rp, 9, 9) == ma_map::CellState::FREE
                    && cell_at(rp, 10, 10) == ma_map::CellState::FREE && std::abs(ground_at(rp, 7, 7) - 0.20f) < 0.03f
                    && std::abs(ground_at(rp, 9, 9) - 0.20f) < 0.03f && std::abs(ground_at(rp, 10, 10) - 0.20f) < 0.03f,
                "StaticTerrainBuilder recovers hollow 0.20m platform with leaked low floor and fills 1-cell interior holes"
            );
            ok &= check(
                cell_at(rp, 4, 10) == ma_map::CellState::OCCUPIED && cell_at(rp, 12, 12) == ma_map::CellState::OCCUPIED
                    && cell_at(rp, 23, 10) == ma_map::CellState::OCCUPIED,
                "StaticTerrainBuilder preserves raised-platform curb, interior pillar, and narrow 0.16m bar OCCUPIED"
            );

            // 8c-4. R3/R4/R5 回归：远距限高杆 + 墙边离群噪点 + 隧道出口顶沿延续，同时守住高台矮杆/0.30m 落差底线
            const auto g4 =
                grid_map::GridGeometry::fromOriginAndSize(Eigen::Vector2d(0.0, 0.0), Eigen::Vector2i(36, 20), 0.05);
            const auto r4 = builder.build(make_voxel_scene(
                g4,
                false,
                true,
                {
                    {0, 6, 2, 17, -0.23f, -0.21f},
                    {14, 20, 2, 2, -0.22f, 0.55f},
                    {14, 20, 17, 17, -0.22f, 0.55f},
                    {16, 18, 3, 16, 0.08f, 0.28f},
                    {17, 17, 3, 3, 0.01f, 0.28f, false, true},
                    {16, 18, 3, 16, -0.18f, 0.05f, true},
                    {19, 19, 3, 16, 0.08f, 0.13f},
                    {20, 27, 2, 17, -0.23f, -0.21f},
                    {28, 35, 2, 17, 0.07f, 0.09f},
                }
            ));
            ok &= check(
                cell_at(r4, 17, 10) == ma_map::CellState::FREE && cell_at(r4, 17, 4) == ma_map::CellState::FREE
                    && cell_at(r4, 19, 10) == ma_map::CellState::FREE && cell_at(r4, 20, 10) == ma_map::CellState::FREE,
                "StaticTerrainBuilder clears distant noisy thick bar and 1-cell unrayed tunnel exit lip"
            );
            ok &= check(
                cell_at(r4, 17, 2) == ma_map::CellState::OCCUPIED && cell_at(r4, 17, 17) == ma_map::CellState::OCCUPIED
                    && cell_at(r4, 28, 10) == ma_map::CellState::OCCUPIED,
                "StaticTerrainBuilder preserves tunnel side walls and 0.30m drop-off high edge OCCUPIED"
            );

            // 负面安全测试：高台(z=0.20) 上方的 0.16m 矮杆(z=0.36) 不得错借台外低地(z=0.0, 距离 8 格) 被误清
            const auto r_pl = builder.build(make_voxel_scene(
                g4,
                false,
                true,
                {
                    {0, 4, 0, 19, -0.01f, 0.01f},
                    {12, 15, 4, 15, 0.36f, 0.42f},
                    {12, 15, 4, 15, 0.22f, 0.34f, true},
                }
            ));
            ok &= check(
                cell_at(r_pl, 13, 10) == ma_map::CellState::OCCUPIED,
                "StaticTerrainBuilder keeps 0.16m low bar on elevated platform OCCUPIED despite distant lower floor"
            );
        }

        // 8d. OnlineTerrainMapper: 零先验建图 + 信任半径截断远距噪点 + 3D 射线清除动态过客 + 坐标严格对齐
        {
            const ma_map::SensorModel sm = make_mid360_sensor();
            const auto mcfg = make_mapper_cfg(4.0, 8.0, 2);
            ma_map::OnlineTerrainMapper mapper(mcfg);
            const Eigen::Quaterniond q_base = Eigen::Quaterniond::Identity();
            const ma_map::SensorPose sp = sm.computePose(Eigen::Vector3d::Zero(), q_base);

            auto makeFrame = [](bool with_dynamic) {
                std::vector<Eigen::Vector3d> pts;
                append_plane_xy(pts, 0.525, 3.175, -1.175, 1.175, 0.0);
                append_box_xyz(pts, 3.025, 3.025, -0.975, 0.975, 0.025, 0.725);
                if (with_dynamic) append_box_xyz(pts, 1.525, 1.525, 0.025, 0.025, 0.225, 0.525);
                // 远距噪点在 (6.525, 0.025, 0.30)（超过 trust_range=4.0m，必须被拒收）
                append_box_xyz(pts, 6.525, 6.525, 0.025, 0.025, 0.25, 0.46);
                return pts;
            };

            integrate_frames(mapper, makeFrame(true), sp, q_base, sm, 2);
            integrate_frames(mapper, makeFrame(false), sp, q_base, sm, 6);

            const auto built = mapper.buildGlobalStaticMap();
            ok &= check(built.has_value() && built->geometry.isValid(), "OnlineTerrainMapper builds global static map");
            if (built) {
                ma_map::CellState wall_st {}, dyn_st {}, flr_st {};
                float flr_gz = 0.0f;
                ok &= check(
                    lookup_built_cell(built, Eigen::Vector2d(3.025, 0.025), &wall_st)
                        && wall_st == ma_map::CellState::OCCUPIED,
                    "OnlineTerrainMapper preserves static wall at exact world coordinate"
                );
                ok &= check(
                    lookup_built_cell(built, Eigen::Vector2d(1.525, 0.025), &dyn_st)
                        && dyn_st == ma_map::CellState::FREE,
                    "OnlineTerrainMapper clears transient dynamic obstacle via 3D ray clearing"
                );
                ok &= check(
                    !built->geometry.isInside(Eigen::Vector2d(6.525, 0.025)),
                    "OnlineTerrainMapper rejects distant noise beyond trust_range"
                );
                ok &= check(
                    lookup_built_cell(built, Eigen::Vector2d(1.025, 0.525), &flr_st, &flr_gz)
                        && flr_st == ma_map::CellState::FREE && std::abs(flr_gz) < 0.03f,
                    "OnlineTerrainMapper recovers accurate ground_z"
                );
            }

            // 8d-2. 浅向下掠射防误擦除（含 hits==0 预清除保护）+ 跨 chunk Z 边界无地面悬空按需分配净空块
            {
                ma_map::OnlineTerrainMapper::Config mcfg2 = mcfg;
                mcfg2.max_clear_rays_per_frame = 4000;
                ma_map::OnlineTerrainMapper graze_mapper(mcfg2);

                std::vector<Eigen::Vector3d> graze_only;
                // origin.z=0.194 -> target.z=0.150（落差 0.044 < 0.05），浅向下掠射经过 x=1.525, z=0.172
                append_plane_xy(graze_only, 3.025, 3.025, -0.475, 0.475, 0.15);
                std::vector<Eigen::Vector3d> graze_with_plat = graze_only;
                append_plane_xy(graze_with_plat, 1.025, 2.175, -0.475, 0.475, 0.17);
                integrate_frames(graze_mapper, graze_only, sp, q_base, sm, 6);
                integrate_frames(graze_mapper, graze_with_plat, sp, q_base, sm, 3);
                const auto g_built = graze_mapper.buildGlobalStaticMap();
                ma_map::CellState g_st {};
                float g_gz = 0.0f;
                ok &= check(
                    lookup_built_cell(g_built, Eigen::Vector2d(1.525, 0.025), &g_st, &g_gz)
                        && g_st == ma_map::CellState::FREE && std::abs(g_gz - 0.17f) < 0.03f,
                    "OnlineTerrainMapper preserves platform top under shallow downward grazing rays"
                );

                ma_map::OnlineTerrainMapper overhang_mapper(mcfg2);
                std::vector<Eigen::Vector3d> ov_pts;
                // 前后地面 z=0，中间 x in [1.60, 2.40) 无地面（对应整个 chunk cx=2, cz=0 零命中）
                append_plane_xy(ov_pts, 0.525, 1.525, -0.675, 0.675, 0.0);
                append_plane_xy(ov_pts, 2.425, 3.175, -0.675, 0.675, 0.0);
                // 无地面厚顶棚位于 cz=1 (z in [0.85, 1.00], 厚度 0.15 > 0.11)，下方 cz=0 仅靠扫空射线按需分配
                append_box_xyz(ov_pts, 1.625, 2.375, -0.575, 0.575, 0.85, 1.001);
                // 远端背景墙：让穿洞射线穿过 chunk (cx=2, cz=0) 并记录净空
                append_box_xyz(ov_pts, 3.025, 3.025, -0.675, 0.675, 0.025, 0.675);
                integrate_frames(overhang_mapper, ov_pts, sp, q_base, sm, 4);
                const auto ov_built = overhang_mapper.buildGlobalStaticMap();
                ma_map::CellState ov_st {};
                float ov_gz = 0.0f;
                float ov_oz = 0.0f;
                ok &= check(
                    lookup_built_cell(ov_built, Eigen::Vector2d(2.025, 0.025), &ov_st, &ov_gz, &ov_oz)
                        && ov_st == ma_map::CellState::FREE && std::abs(ov_gz) < 0.03f && std::isfinite(ov_oz)
                        && ov_oz >= 0.80f,
                    "OnlineTerrainMapper allocates lower clear chunk and filters groundless cross-chunk thick overhang"
                );
            }

            // 8d-3. R1/R2 回归：墙沿虚影过滤 + z_min_mm 分位抗向下离群点 + 超预览半径射线清障 2D 同步
            {
                ma_map::OnlineTerrainMapper r12_mapper(make_mapper_cfg(2.0, 6.0, 2, 2.0, 4000));
                ma_map::LayeredMap sync_lm(make_layered_config(1.0, 6.0, 2.0, 2.0, 0.05));
                sync_lm.setMode(ma_map::MapMode::MAPPING);

                const ma_map::SensorPose sp0 = sm.computePose(Eigen::Vector3d::Zero(), q_base);
                auto sync_frames = [&](const std::vector<Eigen::Vector3d>& pts, const ma_map::SensorPose& pose, int n) {
                    for (int f = 0; f < n; ++f) {
                        if (const auto fr = r12_mapper.integrateFrame(pts, pose, q_base, sm, true); fr.has_value()) {
                            sync_lm.updateFromPerception(*fr);
                        }
                    }
                };
                // 步骤 1：在 x=1.525 写入 2 帧动态障碍 + 地面，并用局部预览同步进 2D LayeredMap
                std::vector<Eigen::Vector3d> init_pts;
                append_plane_xy(init_pts, 0.525, 1.925, -0.525, 0.525, 0.0);
                append_box_xyz(init_pts, 1.525, 1.525, 0.025, 0.025, 0.205, 0.405);
                sync_frames(init_pts, sp0, 2);
                const bool dyn_written_2d = snapshot_is_occ(sync_lm.getSnapshot(), 1.525, 0.025);

                // 步骤 2：机器人后退到 x=-1.5（使 x=1.525 距车 3.025m > preview_radius=2.0m 但在 clear_range=6.0m 内），
                // 发射穿过 (1.525, 0.025, 0.205..0.405) 命中 x=4.0 远墙的射线 6 帧，验证 2D 旧障碍被同步清除
                const ma_map::SensorPose sp_far = sm.computePose(Eigen::Vector3d(-1.5, 0.0, 0.0), q_base);
                std::vector<Eigen::Vector3d> far_clear_pts;
                append_box_xyz(far_clear_pts, 4.0, 4.0, 0.025, 0.025, 0.20, 0.62, 0.05, 0.02);
                sync_frames(far_clear_pts, sp_far, 6);
                ma_map::CellState r12_st {};
                const bool global_cleared =
                    lookup_built_cell(r12_mapper.buildGlobalStaticMap(), Eigen::Vector2d(1.525, 0.025), &r12_st)
                    && r12_st == ma_map::CellState::FREE;
                ok &= check(
                    dyn_written_2d,
                    "OnlineTerrainMapper local preview writes blocking obstacle to 2D LayeredMap"
                );
                ok &= check(global_cleared, "OnlineTerrainMapper 3D ray clears obstacle beyond preview_radius");
                ok &= check(
                    !snapshot_is_occ(sync_lm.getSnapshot(), 1.525, 0.025),
                    "OnlineTerrainMapper syncs outside-preview ray-erased obstacle into 2D LayeredMap"
                );

                // 步骤 3：R2b 验证单个向下漂移离群点 (0.050m) 不会永久锁死高处体素 z_min_mm，经后续 0.085m 命中可恢复
                ma_map::OnlineTerrainMapper q_mapper(mcfg);
                std::vector<Eigen::Vector3d> base_floor;
                append_plane_xy(base_floor, 0.525, 2.525, -0.525, 0.525, -0.15);
                // 第 1 帧在悬空杆处落入 1 个 0.052m 向下离群点（相对 z=-0.15 仅 0.202m < 0.225m）
                auto f_outlier = base_floor;
                f_outlier.emplace_back(1.525, 0.025, 0.052);
                integrate_frames(q_mapper, f_outlier, sp0, q_base, sm, 1);
                // 随后 40 帧在 0.088m（相对 z=-0.15 净空 0.238m >= 0.225m）稳定命中
                auto f_bar = base_floor;
                f_bar.emplace_back(1.525, 0.025, 0.088);
                integrate_frames(q_mapper, f_bar, sp0, q_base, sm, 40);
                ma_map::CellState q_st {};
                float q_oz = 0.0f;
                ok &= check(
                    lookup_built_cell(
                        q_mapper.buildGlobalStaticMap(),
                        Eigen::Vector2d(1.525, 0.025),
                        &q_st,
                        nullptr,
                        &q_oz
                    ) && q_st == ma_map::CellState::FREE
                        && std::isfinite(q_oz) && q_oz >= 0.080f,
                    "OnlineTerrainMapper z_min_mm asymmetric quantile recovers from single downward outlier"
                );

                // 步骤 4：R2a 墙沿单格虚影过滤（hits=4, clears=5 仍在 static_clear_ratio=2.0 内，紧邻稠密竖墙时应滤除，真墙保留）
                ma_map::OnlineTerrainMapper wb_mapper(mcfg);
                std::vector<Eigen::Vector3d> wb_base;
                append_plane_xy(wb_base, 0.525, 2.975, -0.325, 0.325, 0.0);
                // 沿 y=0.225 的稠密竖墙（x in [1.025, 2.525], z in [0.025, 0.525]）
                append_box_xyz(wb_base, 1.025, 2.525, 0.225, 0.225, 0.025, 0.525);
                // 先在紧邻墙面 1 格处 (1.525, 0.175, 0.225) 写入 4 帧墙沿虚影
                const ma_map::SensorPose sp_wb = sm.computePose(Eigen::Vector3d(0.0, 0.175, 0.0), q_base);
                auto wb_with_ghost = wb_base;
                wb_with_ghost.emplace_back(1.525, 0.175, 0.225);
                integrate_frames(wb_mapper, wb_with_ghost, sp_wb, q_base, sm, 4);
                // 再由穿过 (1.525, 0.175, 0.225) 命中远端 x=3.050 的射线穿透 5 帧，同时继续累积真墙至 12 帧
                auto wb_with_ray = wb_base;
                wb_with_ray.emplace_back(3.050, 0.175, 0.256);
                integrate_frames(wb_mapper, wb_with_ray, sp_wb, q_base, sm, 5);
                integrate_frames(wb_mapper, wb_base, sp_wb, q_base, sm, 3);
                const auto wb_built = wb_mapper.buildGlobalStaticMap();
                ma_map::CellState gst {}, wst {};
                ok &= check(
                    lookup_built_cell(wb_built, Eigen::Vector2d(1.525, 0.175), &gst)
                        && lookup_built_cell(wb_built, Eigen::Vector2d(1.525, 0.225), &wst)
                        && gst == ma_map::CellState::FREE && wst == ma_map::CellState::OCCUPIED,
                    "OnlineTerrainMapper filters wall-bleed fringe voxel while preserving dense wall"
                );

                // 步骤 5：选项 A 稳态跳过预览 + 显式 preview_cloud/新障碍立即恢复 + 多层乱序 Z 列（含 >64 格跨度）正确性
                ma_map::OnlineTerrainMapper opt_mapper(mcfg);
                std::vector<Eigen::Vector3d> steady_pts;
                append_plane_xy(steady_pts, 0.525, 2.025, -0.525, 0.525, 0.0);
                append_box_xyz(steady_pts, 1.825, 1.825, 0.025, 0.025, 0.05, 0.30);
                const auto f1 = opt_mapper.integrateFrame(steady_pts, sp0, q_base, sm, true);
                const auto f2 = opt_mapper.integrateFrame(steady_pts, sp0, q_base, sm, true);
                const auto f3 = opt_mapper.integrateFrame(steady_pts, sp0, q_base, sm, true);
                std::vector<Eigen::Vector3f> req_preview;
                const auto f4 = opt_mapper.integrateFrame(steady_pts, sp0, q_base, sm, true, &req_preview);
                auto changed_pts = steady_pts;
                for (double z = 0.05; z <= 0.30; z += 0.05) {
                    changed_pts.emplace_back(1.625, 0.125, z);
                }
                (void)opt_mapper.integrateFrame(changed_pts, sp0, q_base, sm, true);
                const auto f6 = opt_mapper.integrateFrame(changed_pts, sp0, q_base, sm, true);
                ok &= check(
                    f1.has_value() && f2.has_value() && !f3.has_value() && f4.has_value() && !req_preview.empty()
                        && f6.has_value(),
                    "OnlineTerrainMapper skips unchanged steady-state preview and resumes on preview_cloud or new state"
                );

                // 多层乱序 Z 列（含负 vz 与 >64 格垂向跨度触发二分回退）
                ma_map::OnlineTerrainMapper::Config zcfg = mcfg;
                zcfg.min_z = -2.0;
                zcfg.max_z = 3.0;
                ma_map::OnlineTerrainMapper zcol_mapper(zcfg);
                std::vector<Eigen::Vector3d> multi_z_pts;
                const double z_levels[] = {
                    2.425,
                    -1.525,
                    0.025,
                    1.225,
                    -0.525,
                    0.525,
                    2.025,
                    -1.025,
                    0.225,
                    0.825,
                    1.625,
                    -0.225,
                    0.125,
                    0.325,
                    0.425,
                    0.625,
                    0.725,
                    0.925
                };
                for (double zv: z_levels)
                    multi_z_pts.emplace_back(1.525, 0.025, zv);
                integrate_frames(zcol_mapper, multi_z_pts, sp0, q_base, sm, 2);
                std::vector<Eigen::Vector3f> multi_z_out;
                zcol_mapper.extractStaticVoxelCloud({1.4, -0.1, -2.0}, {1.7, 0.2, 3.0}, multi_z_out, 1000);
                ok &= check(
                    multi_z_out.size() == (sizeof(z_levels) / sizeof(z_levels[0])),
                    "OnlineTerrainMapper sorted ZColumn handles out-of-order negative and >64-span Z insertions"
                );
            }
        }

        // 8e. DynamicStvlLayer: 静态 ESDF 墙边抑制 + 2.5D 先验 Z 漂移跟踪/悬空剥离 + 移动障碍即时检测与射线清零
        {
            const auto n_geom =
                grid_map::GridGeometry::fromOriginAndSize(Eigen::Vector2d(-1.0, -2.5), Eigen::Vector2i(100, 100), 0.05);
            std::vector<ma_map::CellState> n_cells(n_geom.cellCount(), ma_map::CellState::FREE);
            ma_map::StaticTerrainPrior n_prior = make_flat_prior(n_geom, 0.0f);
            // 静态墙体 x = 3.0m（ix = 80）+ 已知静态悬空限高杆区域 x in [1.0, 1.5], y in [-1.5, -0.5]
            for (int iy = 0; iy < 100; ++iy)
                n_cells[static_cast<size_t>(n_geom.toAddress(80, iy))] = ma_map::CellState::OCCUPIED;
            for (int ix = 40; ix <= 50; ++ix) {
                for (int iy = 20; iy <= 40; ++iy)
                    n_prior.setOverhangMinZ(ix, iy, 0.25f);
            }

            const auto n_saved = ma_map::MapIO::save(
                (tmp_dir / "stvl_static").string(),
                n_geom,
                n_cells,
                make_save_opts(false, 0, false, true),
                &n_prior
            );
            ok &= check(n_saved.has_value() && n_saved->saved_terrain_prior, "DynamicStvlLayer test static map saved");

            ma_map::LayeredMap nav_lm(make_layered_config(1.0, 4.0, 2.5, 2.5, 0.05));
            nav_lm.setMode(ma_map::MapMode::NAVIGATION);
            const auto n_loaded = nav_lm.loadStaticMap(n_saved->pgm_path);
            ok &= check(
                n_loaded.has_value() && n_loaded->has_terrain_prior,
                "LayeredMap loads static map + terrain prior"
            );
            const ma_map::StaticNavContext sctx = nav_lm.getStaticNavContext();
            ok &= check(
                sctx.static_esdf != nullptr && sctx.terrain_prior != nullptr,
                "StaticNavContext exposes static_esdf and terrain_prior"
            );

            const ma_map::SensorModel sm = make_mid360_sensor();
            ma_map::DynamicStvlLayer stvl;
            const Eigen::Quaterniond q_base = Eigen::Quaterniond::Identity();
            const ma_map::SensorPose sp = sm.computePose(Eigen::Vector3d::Zero(), q_base);
            constexpr double kDriftZ = 0.10;

            auto makeNavCloud = [&](bool with_dyn) {
                std::vector<Eigen::Vector3d> pts;
                append_plane_xy(pts, 0.6, 2.7, -1.5, 1.5, kDriftZ, 0.10); // 含 +0.10m 漂移地面
                append_box_xyz(pts, 2.97, 2.97, -1.2, 1.2, 0.25 + kDriftZ, 0.65 + kDriftZ, 0.08, 0.08); // 墙边抖动
                // 静态墙体背景（覆盖最高动态体素在 x=3.025 处的射线投影 z≈1.0375m）
                append_box_xyz(pts, 3.025, 3.025, -1.2, 1.2, 0.15 + kDriftZ, 1.10 + kDriftZ, 0.05, 0.05);
                append_plane_xy(pts, 1.05, 1.45, -1.45, -0.55, 0.26 + kDriftZ, 0.05); // 已知限高杆
                if (with_dyn) append_box_xyz(pts, 1.72, 1.88, -0.10, 0.10, 0.25 + kDriftZ, 0.55 + kDriftZ);
                return pts;
            };

            const auto nav_static_only = makeNavCloud(false);
            const auto nav_with_dyn = makeNavCloud(true);

            {
                auto roof = std::make_shared<ma_map::StaticTerrainPrior>(n_prior);
                auto semantic = std::make_shared<grid_map::GridMap>();
                semantic->init(n_geom, grid_map::OutOfBoundsPolicy::OCCUPIED);
                for (int ix = 50; ix <= 60; ++ix)
                    for (int iy = 45; iy <= 55; ++iy) {
                        semantic->set_semantics({ix, iy}, grid_map::GridMap::Semantics::TUNNEL);
                        if (ix == 53 || ix == 57) roof->setOverhangMinZ(ix, iy, .25f);
                    }
                ma_map::StaticNavContext tunnel {nullptr, roof, semantic};
                ma_map::DynamicStvlLayer layer;
                std::vector<Eigen::Vector3d> beam;
                for (int iy = 48; iy <= 52; ++iy)
                    beam.emplace_back(1.775, (iy - 50) * .05 + .025, .25);
                ok &= check(
                    layer.update(beam, sp, q_base, sm, tunnel, 1.).obstacle_cells.empty(),
                    "bracketed tunnel roof gap"
                );
                for (auto& pt: beam)
                    pt.z() = .20;
                ok &= check(
                    !layer.update(beam, sp, q_base, sm, tunnel, 1.1).obstacle_cells.empty(),
                    "keep obstacle below roof"
                );
                layer.reset();
                tunnel.terrain_prior.reset();
                for (auto& pt: beam)
                    pt.z() = .30;
                ok &= check(
                    !layer.update(beam, sp, q_base, sm, tunnel, 1.2).obstacle_cells.empty(),
                    "tunnel tag alone cannot erase foreground"
                );
            }
            {
                const auto sensor = make_mid360_sensor(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
                const auto origin = sensor.computePose(Eigen::Vector3d::Zero(), q_base);
                const std::vector<Eigen::Vector3d> pair {{1.025, .025, .325}, {1.025, .075, .325}};
                const std::vector<Eigen::Vector3d> far {pair[0] * 4., pair[1] * 4.};
                const std::vector<Eigen::Vector3d> near {pair[0] * .6, pair[1] * .6};
                ma_map::DynamicStvlLayer layer;
                ok &= check(
                    layer.update(pair, origin, q_base, sensor, {}, 1.).obstacle_cells.empty(),
                    "two new sparse hits alone are unconfirmed"
                );
                layer.reset();
                (void)layer.update(far, origin, q_base, sensor, {}, 1.);
                ok &= check(
                    !layer.update(pair, origin, q_base, sensor, {}, 1.1).obstacle_cells.empty(),
                    "previous free rays support sparse pair"
                );
                const auto hidden = layer.update(near, origin, q_base, sensor, {}, 1.5);
                ok &= check(
                    !hidden.obstacle_cells.empty(),
                    "occluded old pair survives 0.4s, longer than visible timeout"
                );
                ok &= check(
                    layer.update({}, origin, q_base, sensor, {}, 1.6).obstacle_cells.empty(),
                    "occluded pair eventually expires"
                );
            }

            // Frame 1: 纯静态场景 + +0.10m Z 漂移 -> 零误检 + 精确跟踪 Z 漂移
            const auto f1 = stvl.update(nav_static_only, sp, q_base, sm, sctx, 0.0);
            ok &= check(
                f1.obstacle_cells.empty() && std::abs(stvl.estimatedDriftZ() - static_cast<float>(kDriftZ)) < 0.03f,
                "DynamicStvlLayer tracks Z-drift and emits 0 false obstacles on floor/wall-halo/overhang"
            );

            // Frame 2: 动态障碍物出现 -> 单帧 3D 成簇即刻检测
            const auto f2 = stvl.update(nav_with_dyn, sp, q_base, sm, sctx, 0.1);
            ma_map::DynamicStvlLayer::Config tiny;
            tiny.max_active_voxels = 1;
            ma_map::DynamicStvlLayer limited(tiny);
            ok &= check(
                limited.update(nav_with_dyn, sp, q_base, sm, sctx, .1).capacity_exceeded
                    && !limited.update(nav_static_only, sp, q_base, sm, sctx, .2).capacity_exceeded,
                "STVL new voxel rejection is reported for the affected frame only"
            );
            ok &= check(
                !f2.obstacle_cells.empty(),
                "DynamicStvlLayer detects moving obstacle immediately via 3D cluster confirm"
            );

            // Frame 3 & 4: 动态障碍物移开 -> 极坐标深度图射线穿透在 2 帧内清零（零拖影）
            (void)stvl.update(nav_static_only, sp, q_base, sm, sctx, 0.2);
            const auto f4 = stvl.update(nav_static_only, sp, q_base, sm, sctx, 0.3);
            ok &= check(
                f4.obstacle_cells.empty() && stvl.activeVoxelCount() == 0,
                "DynamicStvlLayer ray-clears vanished dynamic obstacle within 2 frames (zero ghosting)"
            );

            // 快速确认后下一帧未命中仍保持输出，直到清除或过期（不因 confirm_min_frames 重新判定丢失）
            ma_map::DynamicStvlLayer::Config fast_cfg;
            fast_cfg.confirm_min_frames = 4;
            fast_cfg.fast_confirm_with_neighbor = true;
            fast_cfg.decay_in_fov_sec = 0.30f;
            fast_cfg.decay_blind_sec = 0.30f;
            ma_map::DynamicStvlLayer fast_layer(fast_cfg);
            (void)fast_layer.update(nav_static_only, sp, q_base, sm, sctx, 0.0);
            std::vector<Eigen::Vector3f> current_hits;
            const auto ff1 =
                fast_layer.update(nav_with_dyn, sp, q_base, sm, sctx, 0.1, nullptr, nullptr, &current_hits);
            ok &= check(!current_hits.empty(), "actual hits available without visualization");
            const auto ff2 =
                fast_layer.update(nav_static_only, sp, q_base, sm, sctx, 0.2, nullptr, nullptr, &current_hits);
            ok &= check(current_hits.empty(), "unmatched STVL occupancy is not a measurement");
            ok &= check(
                !ff1.obstacle_cells.empty() && !ff2.obstacle_cells.empty() && fast_layer.activeVoxelCount() > 0,
                "DynamicStvlLayer fast-confirmed obstacle persists across unmatched frame until clear/expire"
            );

            // 射线穿透计数被无穿透证据的帧打断，非连续两帧穿透不得清除体素
            ma_map::DynamicStvlLayer::Config ray_cfg = fast_cfg;
            ray_cfg.miss_clear_frames = 2;
            ma_map::DynamicStvlLayer ray_layer(ray_cfg);
            (void)ray_layer.update(nav_static_only, sp, q_base, sm, sctx, 0.0);
            (void)ray_layer.update(nav_with_dyn, sp, q_base, sm, sctx, 0.1);
            (void)ray_layer.update(nav_static_only, sp, q_base, sm, sctx, 0.2);
            (void)ray_layer.update({}, sp, q_base, sm, sctx, 0.3);
            const auto rf = ray_layer.update(nav_static_only, sp, q_base, sm, sctx, 0.4);
            ok &= check(
                !rf.obstacle_cells.empty() && ray_layer.activeVoxelCount() > 0,
                "DynamicStvlLayer non-consecutive ray penetration keeps voxel alive"
            );

            // 倾角暂停帧不写入/清除/衰减，同时打断连续射线清除证据
            ma_map::DynamicStvlLayer tilt_layer(ray_cfg);
            (void)tilt_layer.update(nav_static_only, sp, q_base, sm, sctx, 0.0);
            (void)tilt_layer.update(nav_with_dyn, sp, q_base, sm, sctx, 0.1);
            (void)tilt_layer.update(nav_static_only, sp, q_base, sm, sctx, 0.2);
            const Eigen::Quaterniond q_tilt(
                Eigen::AngleAxisd(10.0 * 3.14159265358979323846 / 180.0, Eigen::Vector3d::UnitY())
            );
            const auto th1 = tilt_layer.update(nav_static_only, sp, q_tilt, sm, sctx, 0.3);
            const bool th1_held = tilt_layer.tiltHeld();
            const auto th2 = tilt_layer.update(nav_static_only, sp, q_tilt, sm, sctx, 0.31);
            const auto th3 = tilt_layer.update(nav_static_only, sp, q_tilt, sm, sctx, 0.7);
            const auto tr = tilt_layer.update(nav_static_only, sp, q_tilt, sm, sctx, 0.71);
            ok &= check(
                th1_held && !tilt_layer.tiltHeld() && th1.obstacle_cells.empty() && th2.obstacle_cells.empty()
                    && th3.obstacle_cells.empty() && !tr.obstacle_cells.empty() && tilt_layer.activeVoxelCount() > 0,
                "DynamicStvlLayer tilt pause interrupts ray-clear evidence and keeps voxel"
            );
        }

        // 8f. 地图回归：稀疏动态层、MapIO 组合保存、MaMap 帧门控/时间源/有界导出
        {
            // 稀疏动态层：重复点/重复刷新/带数据 resize/reset/清空与模式切换
            ma_map::DynamicObstacleLayer dyn;
            const auto dg1 =
                grid_map::GridGeometry::fromOriginAndSize(Eigen::Vector2d(0.0, 0.0), Eigen::Vector2i(10, 10), 0.1);
            dyn.resize(dg1, Eigen::Vector2i::Zero(), false);
            const auto dyn_frame = make_terrain_frame(0.1, {{0.25, 0.25, 0.0}, {0.25, 0.25, 0.0}, {0.55, 0.55, 0.0}});
            auto dyn_count = [&dyn]() {
                return static_cast<size_t>(
                    std::count(dyn.occupancy().begin(), dyn.occupancy().end(), static_cast<uint8_t>(1))
                );
            };
            const bool d_ch1 = dyn.updateChanged(dyn_frame);
            const bool d_ch2 = dyn.updateChanged(dyn_frame);
            const bool d_dup = d_ch1 && !d_ch2 && dyn_count() == 2;
            const auto dg2 =
                grid_map::GridGeometry::fromOriginAndSize(Eigen::Vector2d(-0.1, -0.1), Eigen::Vector2i(12, 12), 0.1);
            dyn.resize(dg2, Eigen::Vector2i(1, 1), true);
            const bool d_resize = dyn_count() == 2 && dyn.occupancy()[static_cast<size_t>(dg2.toAddress(3, 3))] == 1
                && dyn.occupancy()[static_cast<size_t>(dg2.toAddress(6, 6))] == 1;
            const bool d_clear1 = dyn.updateChanged(make_terrain_frame(0.1));
            const bool d_clear2 = dyn.updateChanged(make_terrain_frame(0.1));
            const bool d_clear = d_clear1 && !d_clear2 && dyn_count() == 0;
            (void)dyn.updateChanged(make_terrain_frame(0.1, {{0.25, 0.25, 0.0}}));
            dyn.reset();
            ok &= check(
                d_dup && d_resize && d_clear && dyn_count() == 0,
                "DynamicObstacleLayer sparse duplicate/resize/reset/clear equivalence"
            );
            auto partial = make_terrain_frame(
                .1,
                {{.45, .25, .2}, {.45, .35, .2}, {.45, .45, .2}, {.45, .55, .2}, {.45, .65, .2}}
            );
            partial.has_robot_pos = true;
            const bool expanded = dyn.updateChanged(partial) && dyn.observedCells().size() == 5
                && dyn.occupancy()[dg2.toAddress(7, 5)] && dyn.occupancy()[dg2.toAddress(8, 5)]
                && !dyn.updateChanged(partial);
            partial.robot_pos.x() = -1.;
            const bool tapered = dyn.updateChanged(partial) && !dyn.occupancy()[dg2.toAddress(8, 5)]
                && dyn.occupancy()[dg2.toAddress(7, 5)];
            partial.obstacle_cells.resize(2);
            ok &= check(dyn.updateChanged(partial) && dyn_count() == 2, "distant sparse returns do not expand");
            partial.robot_pos.setZero();
            ok &= check(
                dyn.updateChanged(partial) && dyn.observedCells().size() == 2 && dyn.occupancy()[dg2.toAddress(7, 3)]
                    && !dyn.occupancy()[dg2.toAddress(8, 3)],
                "two close confirmed cells reserve one footprint radius, not a full missing face"
            );
            partial.obstacle_cells.resize(1);
            ok &= check(
                expanded && tapered && dyn.updateChanged(partial) && dyn_count() == 1
                    && dyn.observedCells().size() == 1,
                "only supported foreground gets temporary clearance; never persist padding as returns"
            );
            partial.obstacle_cells.clear();
            for (int i = 0; i < 4; ++i)
                for (int j = 0; j < 4; ++j)
                    partial.obstacle_cells.emplace_back(.15 + .1 * i, .25 + .1 * j, .2);
            ok &= check(
                dyn.updateChanged(partial) && dyn.observedCells().size() == 16 && dyn.occupancy()[dg2.toAddress(7, 5)]
                    && !dyn.occupancy()[dg2.toAddress(8, 5)],
                "well observed foreground retains clearance without duplicating missing-face padding"
            );

            const auto dup_frame = make_terrain_frame(0.1, {{0.25, 0.25, 0.0}, {0.25, 0.25, 0.0}, {-0.25, -0.25, 0.0}});
            ma_map::LayeredMap sp_lm(make_layered_config(1.0, 1.0, 1.0, 1.0, 0.1));
            sp_lm.setMode(ma_map::MapMode::NAVIGATION);
            sp_lm.updateFromPerception(dup_frame);
            const auto sp_same = sp_lm.getSnapshot();
            sp_lm.updateFromPerception(dup_frame);
            const bool sp_dup_stable = sp_lm.getSnapshot() == sp_same && snapshot_is_occ(sp_same, 0.25, 0.25)
                && snapshot_is_occ(sp_same, -0.25, -0.25);
            sp_lm.setMode(ma_map::MapMode::MAPPING);
            sp_lm.setMode(ma_map::MapMode::NAVIGATION);
            const bool sp_mode_clear = !snapshot_is_occ(sp_lm.getSnapshot(), 0.25, 0.25)
                && !snapshot_is_occ(sp_lm.getSnapshot(), -0.25, -0.25);
            sp_lm.updateFromPerception(dup_frame);
            sp_lm.updateFromPerception(make_terrain_frame(0.1));
            const bool sp_clear = !snapshot_is_occ(sp_lm.getSnapshot(), 0.25, 0.25)
                && !snapshot_is_occ(sp_lm.getSnapshot(), -0.25, -0.25);
            ok &= check(
                sp_dup_stable && sp_mode_clear && sp_clear,
                "LayeredMap dynamic duplicate keeps snapshot and clear/mode-switch equivalent"
            );

            // 按模式懒分配图层：MAPPING->NAV->MAPPING 保留建图数据，扩图与切回后继续可用；NAV 加载后切回建图不读空缓冲
            {
                auto lazy_cfg = make_layered_config(1.0, 1.0, 1.0, 1.0, 0.1);
                lazy_cfg.max_map_size_x = 8.0;
                lazy_cfg.max_map_size_y = 8.0;
                ma_map::LayeredMap lazy_lm(lazy_cfg);
                lazy_lm.updateFromPerception(make_terrain_frame(0.1, {{0.45, 0.45, 0.0}}));
                lazy_lm.updateFromPerception(make_terrain_frame(0.1, {{1.45, 0.25, 0.0}}, {{1.25, 0.25, 0.0}}));
                const bool expanded = snapshot_is_occ(lazy_lm.getSnapshot(), 0.45, 0.45)
                    && snapshot_is_occ(lazy_lm.getSnapshot(), 1.45, 0.25);
                lazy_lm.setMode(ma_map::MapMode::NAVIGATION);
                const bool nav_hidden = !snapshot_is_occ(lazy_lm.getSnapshot(), 0.45, 0.45)
                    && !snapshot_is_occ(lazy_lm.getSnapshot(), 1.45, 0.25);
                lazy_lm.updateFromPerception(make_terrain_frame(0.1, {{0.25, 0.25, 0.0}}));
                const bool nav_dynamic = snapshot_is_occ(lazy_lm.getSnapshot(), 0.25, 0.25);
                lazy_lm.setMode(ma_map::MapMode::MAPPING);
                const bool mapping_restored = snapshot_is_occ(lazy_lm.getSnapshot(), 0.45, 0.45)
                    && snapshot_is_occ(lazy_lm.getSnapshot(), 1.45, 0.25)
                    && !snapshot_is_occ(lazy_lm.getSnapshot(), 0.25, 0.25);
                lazy_lm.updateFromPerception(make_terrain_frame(0.1, {{-1.45, 0.25, 0.0}}));
                const bool remap_expand_ok = snapshot_is_occ(lazy_lm.getSnapshot(), 0.45, 0.45)
                    && snapshot_is_occ(lazy_lm.getSnapshot(), 1.45, 0.25)
                    && snapshot_is_occ(lazy_lm.getSnapshot(), -1.45, 0.25);
                ok &= check(
                    expanded && nav_hidden && nav_dynamic && mapping_restored && remap_expand_ok,
                    "LayeredMap lazy layers preserve MAPPING data across mode switch and expansion"
                );
            }
            {
                const auto lazy_geom = grid_map::GridGeometry::fromOriginAndSize(
                    Eigen::Vector2d(-0.5, -0.5),
                    Eigen::Vector2i(20, 20),
                    0.1
                );
                std::vector<ma_map::CellState> lazy_cells(lazy_geom.cellCount(), ma_map::CellState::FREE);
                lazy_cells[static_cast<size_t>(lazy_geom.toAddress(5, 5))] = ma_map::CellState::OCCUPIED;
                const auto lazy_saved = ma_map::MapIO::save(
                    (tmp_dir / "lazy_nav_map").string(),
                    lazy_geom,
                    lazy_cells,
                    make_save_opts(false, 0, false, false)
                );
                ma_map::LayeredMap lazy_lm(make_layered_config(1.0, 1.0, 1.0, 1.0, 0.1));
                lazy_lm.setMode(ma_map::MapMode::NAVIGATION);
                const bool lazy_loaded = lazy_saved && lazy_lm.loadStaticMap(lazy_saved->pgm_path).has_value();
                lazy_lm.setMode(ma_map::MapMode::MAPPING);
                const Eigen::Vector2d probe = lazy_geom.indexToPos(lazy_geom.posToIndex(Eigen::Vector2d(0.25, 0.25)));
                lazy_lm.updateFromPerception(make_terrain_frame(0.1, {{probe.x(), probe.y(), 0.0}}));
                const auto lazy_snap = lazy_lm.getSnapshot();
                const bool lazy_remap = lazy_loaded && lazy_snap != nullptr
                    && lazy_snap->outOfBoundsPolicy() == grid_map::OutOfBoundsPolicy::FREE
                    && snapshot_is_occ(lazy_snap, probe.x(), probe.y());
                const auto lazy_resaved = lazy_lm.saveExploredMap((tmp_dir / "lazy_remap_save").string());
                ok &= check(
                    lazy_remap && lazy_resaved.has_value(),
                    "LayeredMap NAV load then MAPPING reallocates persistent without empty-buffer read"
                );
            }

            {
                ma_map::LayeredMap streak_lm(make_layered_config(1.0, 1.0, 1.0, 1.0, 0.1));
                streak_lm.updateFromPerception(make_terrain_frame(0.1, {{0.45, 0.45, 0.0}}, {{-0.45, -0.45, 0.0}}));
                streak_lm.updateFromPerception(make_terrain_frame(0.1, {}, {{0.45, 0.45, 0.0}}));
                const bool first_free_keeps_occ = snapshot_is_occ(streak_lm.getSnapshot(), 0.45, 0.45);
                streak_lm.setMode(ma_map::MapMode::NAVIGATION);
                streak_lm.setMode(ma_map::MapMode::MAPPING);
                const bool restored_occ = snapshot_is_occ(streak_lm.getSnapshot(), 0.45, 0.45);
                streak_lm.updateFromPerception(make_terrain_frame(0.1, {}, {{0.45, 0.45, 0.0}}));
                const bool second_free_clears = !snapshot_is_occ(streak_lm.getSnapshot(), 0.45, 0.45);
                bool reloaded_free = false;
                if (const auto saved = streak_lm.saveExploredMap(
                        (tmp_dir / "streak_saved").string(),
                        make_save_opts(false, 0, false, false)
                    ))
                {
                    const auto loaded = ma_map::MapIO::load(saved->yaml_path);
                    if (loaded) {
                        const Eigen::Vector2i a = loaded->geometry.posToIndex(Eigen::Vector2d(0.45, 0.45));
                        const Eigen::Vector2i b = loaded->geometry.posToIndex(Eigen::Vector2d(-0.45, -0.45));
                        reloaded_free = loaded->geometry.isInside(a) && loaded->geometry.isInside(b)
                            && loaded->cells[static_cast<size_t>(loaded->geometry.toAddress(a))]
                                == ma_map::CellState::FREE
                            && loaded->cells[static_cast<size_t>(loaded->geometry.toAddress(b))]
                                == ma_map::CellState::FREE;
                    }
                }
                ok &= check(
                    first_free_keeps_occ && restored_occ && second_free_clears && reloaded_free,
                    "LayeredMap preserves free-clear streak and explored FREE across mode switch and save/reload"
                );
            }

            // 语义更新复用已匹配槽位时跳过 ESDF/占据复制，逐轮核对 ESDF、槽位复用、快照不可变与 FoldGuard 门禁
            ma_map::LayeredMap sem_lm(make_layered_config(1.0, 1.0, 1.0, 1.0, 0.1));
            const auto sem_geom = sem_lm.getSnapshot()->geometry();
            grid_map::RowMatrixXi sem_occ = grid_map::RowMatrixXi::Zero(sem_geom.voxel_num.x(), sem_geom.voxel_num.y());
            fill_occ_rect(sem_occ, 4, 8, 3, 7);
            sem_lm.setGlobalOccupancy(sem_occ);
            const std::vector<Eigen::Vector2d> sem_poly = {
                {0.05, 0.05},
                {0.45, 0.05},
                {0.45, 0.45},
                {0.05, 0.45},
            };
            const bool sem_set0 = sem_lm.setSemanticsPolygon(sem_poly, grid_map::GridMap::Semantics::TUNNEL);
            const auto sem_front0 = sem_lm.getSnapshot();
            const bool sem_base_ok = sem_set0 && sem_front0 && sem_front0->equalsOccupancy(sem_occ)
                && sem_front0->is_tunnel(Eigen::Vector2d(0.25, 0.25));
            const uint64_t sem_esdf_rev = sem_base_ok ? sem_front0->esdf_revision() : 0;
            const uint64_t sem_rev0 = sem_base_ok ? sem_front0->revision() : 0;
            std::vector<double> sem_esdf0;
            std::vector<uint8_t> sem_sem0;
            if (sem_base_ok) {
                sem_esdf0.assign(sem_front0->esdfData().begin(), sem_front0->esdfData().end());
                sem_sem0.assign(sem_front0->semanticsData().begin(), sem_front0->semanticsData().end());
            }
            control::FoldParams sem_fold_params;
            sem_fold_params.unfold_confirm_time = 0.0;
            control::FoldGuard sem_guard(sem_fold_params);
            const Eigen::Vector2d sem_pos(0.25, 0.25);
            const auto sem_fd0 = sem_base_ok ? sem_guard.update(sem_front0.get(), nullptr, 0.0, sem_pos, 20.0)
                                             : control::FoldDecision {};
            bool sem_ok = sem_base_ok && sem_fd0.fold_cmd && sem_fd0.gate_active && sem_fd0.max_speed <= 1e-9;
            uint64_t prev_rev = sem_rev0;
            const grid_map::GridMap* round_ptrs[5] = {nullptr, nullptr, nullptr, nullptr, nullptr};
            for (int i = 0; i < 5 && sem_ok; ++i) {
                const bool expect_tunnel = (i % 2 == 1);
                const auto sem =
                    expect_tunnel ? grid_map::GridMap::Semantics::TUNNEL : grid_map::GridMap::Semantics::NONE;
                sem_lm.setSemanticsPolygon(sem_poly, sem);
                const auto snap = sem_lm.getSnapshot();
                round_ptrs[i] = snap ? snap.get() : nullptr;
                sem_ok = snap && snap->equalsOccupancy(sem_occ) && snap->esdf_revision() == sem_esdf_rev
                    && snap->revision() > prev_rev && snap->is_tunnel(sem_pos) == expect_tunnel;
                if (sem_ok) {
                    const auto esdf_now = snap->esdfData();
                    sem_ok = esdf_now.size() == sem_esdf0.size()
                        && std::equal(esdf_now.begin(), esdf_now.end(), sem_esdf0.begin());
                }
                if (sem_ok) {
                    const auto fd =
                        sem_guard.update(snap.get(), nullptr, 0.0, sem_pos, 20.1 + 0.1 * static_cast<double>(i));
                    sem_ok = fd.fold_cmd == expect_tunnel && fd.gate_active == expect_tunnel && fd.cmd_changed
                        && (expect_tunnel ? fd.max_speed <= 1e-9 : std::isinf(fd.max_speed));
                    prev_rev = snap->revision();
                }
            }
            // 槽位循环复用发生；旧快照占据/语义/ESDF 逐字节不变，同一 FoldGuard 消费旧快照仍按旧语义门禁
            sem_ok = sem_ok && round_ptrs[2] == round_ptrs[0] && round_ptrs[3] == round_ptrs[1]
                && round_ptrs[4] == round_ptrs[0] && sem_front0 && sem_front0->revision() == sem_rev0
                && sem_front0->is_tunnel(sem_pos) && sem_front0->equalsOccupancy(sem_occ)
                && sem_front0->esdf_revision() == sem_esdf_rev && sem_front0->esdfData().size() == sem_esdf0.size()
                && std::equal(sem_front0->esdfData().begin(), sem_front0->esdfData().end(), sem_esdf0.begin())
                && sem_front0->semanticsData().size() == sem_sem0.size()
                && std::equal(sem_front0->semanticsData().begin(), sem_front0->semanticsData().end(), sem_sem0.begin());
            if (sem_ok && sem_front0) {
                const auto old_fd = sem_guard.update(sem_front0.get(), nullptr, 0.0, sem_pos, 21.0);
                sem_ok = old_fd.fold_cmd && old_fd.gate_active && old_fd.max_speed <= 1e-9 && old_fd.cmd_changed;
            }
            ok &= check(
                sem_ok,
                "LayeredMap semantics toggle reuses slots with per-round ESDF/FoldGuard checks and immutable old snapshot"
            );

            // MapIO：无先验重存清除同名旧先验；组合保存失败保留旧 pgm/yaml/prior 并清理临时文件
            auto read_bytes = [](const std::filesystem::path& p) -> std::string {
                std::ifstream f(p, std::ios::binary);
                return std::string((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
            };
            auto write_marker = [](const std::filesystem::path& p, const std::string& marker) {
                std::ofstream f(p, std::ios::binary | std::ios::trunc);
                f << marker;
            };
            const auto keep_other = tmp_dir / "keep_other.terrain.bin";
            write_marker(keep_other, "KEEP");
            const auto with_prior = ma_map::MapIO::save(
                (tmp_dir / "noprior_rt").string(),
                p_geom,
                p_cells,
                make_save_opts(true, 1, true, true),
                &prior
            );
            const std::string old_prior_path = with_prior ? with_prior->terrain_prior_path : std::string();
            const bool with_prior_ok = with_prior.has_value() && with_prior->saved_terrain_prior
                && !old_prior_path.empty() && std::filesystem::exists(old_prior_path);
            const auto no_prior_save = ma_map::MapIO::save(
                (tmp_dir / "noprior_rt").string(),
                p_geom,
                p_cells,
                make_save_opts(true, 1, true, false),
                &prior
            );
            const auto no_prior_load = no_prior_save ? ma_map::MapIO::load(no_prior_save->pgm_path)
                                                     : tl::make_unexpected(std::string("save failed"));
            ok &= check(
                with_prior_ok && no_prior_save.has_value() && !no_prior_save->saved_terrain_prior
                    && !std::filesystem::exists(old_prior_path) && no_prior_load.has_value()
                    && !no_prior_load->terrain_prior.has_value() && read_bytes(keep_other) == "KEEP",
                "MapIO no-prior resave removes stale companion prior without touching unrelated files"
            );

            auto stage_dirs_left = [&]() {
                for (const auto& entry: std::filesystem::directory_iterator(tmp_dir)) {
                    if (entry.path().filename().string().rfind(".ma_map_save_", 0) == 0) {
                        return true;
                    }
                }
                return false;
            };

            // 首次有/无先验保存（新文件 not_found 不得误报错误）
            const auto first_prior = ma_map::MapIO::save(
                (tmp_dir / "first_prior").string(),
                p_geom,
                p_cells,
                make_save_opts(true, 1, true, true),
                &prior
            );
            const auto first_prior_load = first_prior ? ma_map::MapIO::load(first_prior->pgm_path)
                                                      : tl::make_unexpected(std::string("save failed"));
            const auto first_noprior = ma_map::MapIO::save(
                (tmp_dir / "first_noprior").string(),
                p_geom,
                p_cells,
                make_save_opts(true, 1, true, false),
                nullptr
            );
            const auto first_noprior_load = first_noprior ? ma_map::MapIO::load(first_noprior->pgm_path)
                                                          : tl::make_unexpected(std::string("save failed"));
            ok &= check(
                first_prior.has_value() && first_prior->saved_terrain_prior && first_prior_load.has_value()
                    && first_prior_load->terrain_prior.has_value() && first_noprior.has_value()
                    && !first_noprior->saved_terrain_prior && first_noprior_load.has_value()
                    && !first_noprior_load->terrain_prior.has_value()
                    && !std::filesystem::exists(ma_map::StaticTerrainPrior::companionPath(first_noprior->pgm_path)),
                "MapIO first save with/without prior succeeds on new-file not_found"
            );

            const std::string long_stem(240, 'x');
            const auto long_pgm = tmp_dir / (long_stem + ".pgm");
            const auto long_saved =
                ma_map::MapIO::save(long_pgm.string(), p_geom, p_cells, make_save_opts(true, 1, true, true), &prior);
            const auto long_loaded = long_saved ? ma_map::MapIO::load(long_saved->pgm_path)
                                                : tl::make_unexpected(std::string("save failed"));
            ok &= check(
                long_saved.has_value() && long_saved->saved_terrain_prior && long_loaded.has_value()
                    && long_loaded->terrain_prior.has_value() && read_bytes(long_pgm).rfind("P5\n", 0) == 0
                    && !stage_dirs_left(),
                "MapIO long target filenames save via short-named temp subdir without leftovers"
            );

            // 提交阶段失败隔离注入：旧 pgm/yaml/prior 逐字节恢复且无临时目录残留
            const auto trx_saved = ma_map::MapIO::save(
                (tmp_dir / "trx_fail.pgm").string(),
                p_geom,
                p_cells,
                make_save_opts(true, 1, true, true),
                &prior
            );
            const bool trx_old_ok = trx_saved.has_value() && trx_saved->saved_terrain_prior;
            const std::string trx_old_pgm = trx_old_ok ? read_bytes(trx_saved->pgm_path) : std::string();
            const std::string trx_old_yaml = trx_old_ok ? read_bytes(trx_saved->yaml_path) : std::string();
            const std::string trx_old_prior = trx_old_ok ? read_bytes(trx_saved->terrain_prior_path) : std::string();
            auto commit_fail_hook = [](std::string_view stage, std::string_view target) {
                return stage == "commit" && target.size() >= 5 && target.substr(target.size() - 5) == ".yaml";
            };
            struct FaultHookScope {
                ma_map::detail::MapIOSaveFaultHook prev;
                explicit FaultHookScope(ma_map::detail::MapIOSaveFaultHook hook):
                    prev(ma_map::detail::setMapIOSaveFaultHookForTest(hook)) {}
                ~FaultHookScope() {
                    (void)ma_map::detail::setMapIOSaveFaultHookForTest(prev);
                }
            };
            const std::vector<ma_map::CellState> changed_cells(p_geom.cellCount(), ma_map::CellState::OCCUPIED);
            const auto commit_failed = [&]() {
                FaultHookScope hook_scope(commit_fail_hook);
                return ma_map::MapIO::save(
                    (tmp_dir / "trx_fail.pgm").string(),
                    p_geom,
                    changed_cells,
                    make_save_opts(true, 1, true, true),
                    &prior
                );
            }();
            ok &= check(
                trx_old_ok && !commit_failed.has_value()
                    && commit_failed.error().find("Injected commit failure") != std::string::npos
                    && read_bytes(trx_saved->pgm_path) == trx_old_pgm
                    && read_bytes(trx_saved->yaml_path) == trx_old_yaml
                    && read_bytes(trx_saved->terrain_prior_path) == trx_old_prior && !stage_dirs_left(),
                "MapIO commit-phase failure injection restores old pgm/yaml/prior byte-for-byte"
            );

            // 目标为符号链接（含悬空链接）时拒绝覆盖，失败后链接与原目标保持不变
            const auto sym_target = tmp_dir / "sym_old.pgm";
            write_marker(sym_target, "SYM_OLD");
            const auto sym_link = tmp_dir / "sym_map.pgm";
            std::error_code sym_ec;
            std::filesystem::create_symlink(sym_target.filename(), sym_link, sym_ec);
            const auto sym_saved =
                ma_map::MapIO::save(sym_link.string(), p_geom, p_cells, make_save_opts(true, 1, true, false), nullptr);
            const auto dangling_link = tmp_dir / "dangling_map.pgm";
            std::error_code dangling_ec;
            std::filesystem::create_symlink("missing_target.pgm", dangling_link, dangling_ec);
            const auto dangling_saved = ma_map::MapIO::save(
                dangling_link.string(),
                p_geom,
                p_cells,
                make_save_opts(true, 1, true, false),
                nullptr
            );
            ok &= check(
                !sym_saved.has_value() && !dangling_saved.has_value() && !sym_ec
                    && std::filesystem::is_symlink(sym_link)
                    && std::filesystem::read_symlink(sym_link) == sym_target.filename()
                    && read_bytes(sym_target) == "SYM_OLD" && !dangling_ec && std::filesystem::is_symlink(dangling_link)
                    && std::filesystem::read_symlink(dangling_link) == std::filesystem::path("missing_target.pgm")
                    && !stage_dirs_left(),
                "MapIO rejects symlink targets and preserves old symlink on failure"
            );

            // 建图有效帧复用 mapper hit/clear 判据：10m 回波（超出 clear/trust）不写脚印/版本；离线脚印直接调用保持兼容
            ma_map::OnlineTerrainMapper map_gate(make_mapper_cfg(4.0, 8.0, 2));
            const ma_map::SensorModel map_gate_sm = make_mid360_sensor();
            const Eigen::Quaterniond q_map_gate = Eigen::Quaterniond::Identity();
            const auto map_gate_sp = map_gate_sm.computePose(Eigen::Vector3d::Zero(), q_map_gate);
            std::vector<Eigen::Vector3d> far10_pts = {{10.0, 0.0, 0.3}};
            bool map_obs = true;
            const auto far10_frame =
                map_gate
                    .integrateFrame(far10_pts, map_gate_sp, q_map_gate, map_gate_sm, true, nullptr, nullptr, &map_obs);
            ok &= check(
                !far10_frame.has_value() && !map_obs && map_gate.revision() == 0
                    && map_gate.stats().footprint_cells == 0,
                "OnlineTerrainMapper rejects 10m-only echo as invalid frame without footprint/revision"
            );
            ma_map::OnlineTerrainMapper footprint_mapper(make_mapper_cfg(4.0, 8.0, 2));
            std::vector<Eigen::Vector3d> empty_pts;
            (void)footprint_mapper.integrateFrame(empty_pts, map_gate_sp, q_map_gate, map_gate_sm, false);
            ok &= check(
                footprint_mapper.stats().footprint_cells > 0,
                "OnlineTerrainMapper direct footprint-only offline interface remains compatible"
            );

            // MaMap：无效 odom/不同步/空或全无效点拒绝；有效帧不依赖占据变化；时间源切换跟随注入时钟；超限拒绝并保留旧文件
            utils::ManualClock mm_clk;
            mm_clk.setSec(5.0);
            std::unique_ptr<ma_map::MaMap> mm_ptr;
            {
                ScopedSilenceStdout silence;
                mm_ptr = std::make_unique<ma_map::MaMap>(kMapConfigPath);
            }
            ma_map::MaMap& mm = *mm_ptr;
            mm.set_clock(mm_clk.asClock());
            mm.set_mode(ma_map::MapMode::NAVIGATION);
            mm.set_viz_capture(ma_map::MaMap::VizCaptureFlags {false, true});
            const Eigen::Quaterniond q_gate = Eigen::Quaterniond::Identity();
            const rog_map::Pose gate_pose {Eigen::Vector3d::Zero(), q_gate};
            auto make_gate_pc = [](bool obstacle) {
                rog_map::PointCloud pc;
                if (obstacle) {
                    append_pcl_box(pc, 2.0, 2.15, -0.05, 0.05, 0.25, 0.45);
                } else {
                    pcl::PointXYZI pt;
                    pt.x = 2.0f;
                    pt.y = 0.0f;
                    pt.z = -0.10f;
                    pt.intensity = 10.0f;
                    pc.push_back(pt);
                }
                return pc;
            };
            const double gate_nan = std::numeric_limits<double>::quiet_NaN();
            const auto snap_init = mm.get_grid_map();
            std::vector<Eigen::Vector3f> dyn_vec;
            const bool no_odom_rejected =
                !mm.process_cloud(make_gate_pc(true), 1000.0) && mm.get_grid_map() == snap_init;
            mm.update_odom(rog_map::Pose {Eigen::Vector3d::Zero(), Eigen::Quaterniond(0.0, 0.0, 0.0, 0.0)}, 1000.0);
            const bool zero_quat_rejected = !mm.process_cloud(make_gate_pc(true), 1000.0)
                && mm.get_grid_map() == snap_init && !mm.get_robot_position().has_value();
            mm.update_odom(rog_map::Pose {Eigen::Vector3d(gate_nan, 0.0, 0.0), q_gate}, 1000.0);
            const bool nan_pos_rejected =
                !mm.process_cloud(make_gate_pc(true), 1000.0) && mm.get_grid_map() == snap_init;
            mm.update_odom(gate_pose, 1000.0);
            const bool sync_rejected = !mm.process_cloud(make_gate_pc(true), 1000.5) && mm.get_grid_map() == snap_init;
            const bool valid_accepted = mm.process_cloud(make_gate_pc(true), 1000.0);
            (void)mm.copy_dynamic_3d_cloud(dyn_vec);
            const bool obstacle_written = valid_accepted && !dyn_vec.empty();
            const bool duplicate_same_occ = mm.process_cloud(make_gate_pc(true), 1000.0)
                && mm.copy_dynamic_3d_cloud(dyn_vec) > 0 && !dyn_vec.empty();
            const bool empty_rejected = !mm.process_cloud(rog_map::PointCloud {}, 1000.0);
            rog_map::PointCloud nan_pc;
            pcl::PointXYZI nan_pt;
            nan_pt.x = static_cast<float>(gate_nan);
            nan_pt.y = 0.0f;
            nan_pt.z = 0.0f;
            nan_pt.intensity = 10.0f;
            nan_pc.push_back(nan_pt);
            const bool invalid_pts_rejected = !mm.process_cloud(std::move(nan_pc), 1000.0);
            ok &= check(
                no_odom_rejected && zero_quat_rejected && nan_pos_rejected && sync_rejected && obstacle_written
                    && duplicate_same_occ && empty_rejected && invalid_pts_rejected,
                "MaMap process_cloud gates invalid odom/sync/empty/all-invalid and accepts valid frame without occupancy change"
            );

            mm_clk.setSec(5.0);
            mm.update_odom(gate_pose, gate_nan);
            const bool switched_valid = mm.process_cloud(make_gate_pc(false), gate_nan);
            (void)mm.copy_dynamic_3d_cloud(dyn_vec);
            const bool still_present = switched_valid && !dyn_vec.empty();
            mm_clk.advanceSec(0.6);
            mm.update_odom(gate_pose, gate_nan);
            const bool decayed_valid = mm.process_cloud(make_gate_pc(false), gate_nan);
            (void)mm.copy_dynamic_3d_cloud(dyn_vec);
            ok &= check(
                still_present && decayed_valid && dyn_vec.empty(),
                "MaMap no-event frame switch uses injected clock for STVL decay"
            );

            mm.set_mode(ma_map::MapMode::MAPPING);
            const auto map_snap0 = mm.get_grid_map();
            const uint64_t map_rev0 = mm.static_3d_revision();
            mm.update_odom(gate_pose, 1999.0);
            rog_map::PointCloud echo10;
            append_pcl_box(echo10, 10.0, 10.0, 0.0, 0.0, 0.3, 0.3);
            const bool echo_rejected = !mm.process_cloud(std::move(echo10), 1999.0)
                && mm.static_3d_revision() == map_rev0 && mm.get_grid_map() == map_snap0;
            ok &= check(
                echo_rejected,
                "MaMap mapping 10m-only echo is rejected without refreshing frame or writing footprint"
            );
            mm.update_odom(gate_pose, 2000.0);
            const bool map_a = mm.process_cloud(make_gate_pc(true), 2000.0);
            const rog_map::Pose far_pose {Eigen::Vector3d(100.0, 0.0, 0.0), q_gate};
            rog_map::PointCloud far_pc;
            append_pcl_box(far_pc, 101.0, 101.15, -0.05, 0.05, 0.25, 0.45);
            mm.update_odom(far_pose, 2000.1);
            const bool map_b = mm.process_cloud(std::move(far_pc), 2000.1);
            const auto old_pgm = tmp_dir / "over_old.pgm";
            const auto old_yaml = tmp_dir / "over_old.yaml";
            const auto old_prior = tmp_dir / "over_old.terrain.bin";
            write_marker(old_pgm, "OLD_PGM");
            write_marker(old_yaml, "OLD_YAML");
            write_marker(old_prior, "OLD_PRIOR");
            const auto over_saved = mm.save_explored_map(old_pgm.string(), make_save_opts(true, 1, true, true));
            ok &= check(
                map_a && map_b && !over_saved.has_value() && read_bytes(old_pgm) == "OLD_PGM"
                    && read_bytes(old_yaml) == "OLD_YAML" && read_bytes(old_prior) == "OLD_PRIOR",
                "MaMap bounded map export rejects over-limit extent and preserves old files"
            );

            const auto inv_snap = mm.get_grid_map();
            mm.update_odom(gate_pose, 4000.0);
            mm.update_cloud(make_gate_pc(true), 4000.0);
            mm.invalidate_odom();
            mm.update_map();
            ok &= check(
                !mm.process_cloud(make_gate_pc(true), 4000.0) && !mm.get_robot_position().has_value()
                    && mm.get_grid_map() == inv_snap,
                "MaMap invalidate_odom clears old odom and pending cloud frame"
            );
            mm.set_mode(ma_map::MapMode::NAVIGATION);
            mm.set_viz_capture(ma_map::MaMap::VizCaptureFlags {true, false});
            mm.update_odom(gate_pose, 5000.0);
            mm.update_cloud(make_gate_pc(true), 5000.0);
            const auto newest_one_point = make_gate_pc(false);
            mm.update_cloud(newest_one_point, 5000.1);
            mm.update_map();
            std::vector<Eigen::Vector3f> step_filtered;
            (void)mm.copy_filtered_cloud(step_filtered);
            ok &= check(
                step_filtered.size() == newest_one_point.size(),
                "MaMap step input keeps latest overwritten cloud frame"
            );

            // 实际链路：障碍→穿透→空/全无效帧→穿透；倾角暂停同样打断连续射线证据且不刷新有效帧
            std::unique_ptr<ma_map::MaMap> chain_ptr;
            {
                ScopedSilenceStdout silence;
                chain_ptr = std::make_unique<ma_map::MaMap>(kMapConfigPath);
            }
            ma_map::MaMap& chain = *chain_ptr;
            chain.set_mode(ma_map::MapMode::NAVIGATION);
            chain.set_viz_capture(ma_map::MaMap::VizCaptureFlags {false, true});
            auto make_bg_pc = []() {
                rog_map::PointCloud pc;
                append_pcl_box(pc, 6.0, 6.0, -0.5, 0.5, -0.5, 1.5, 0.1);
                return pc;
            };
            auto make_obs_bg_pc = [&]() {
                rog_map::PointCloud pc = make_bg_pc();
                append_pcl_box(pc, 2.0, 2.15, -0.05, 0.05, 0.25, 0.45);
                return pc;
            };
            auto feed_chain = [&](const rog_map::Pose& pose, rog_map::PointCloud&& pc, double t) {
                chain.update_odom(pose, t);
                return chain.process_cloud(std::move(pc), t);
            };
            const rog_map::Pose chain_pose {Eigen::Vector3d::Zero(), q_gate};
            const bool c1 = feed_chain(chain_pose, make_obs_bg_pc(), 3000.0);
            (void)chain.copy_dynamic_3d_cloud(dyn_vec);
            const bool c1_dyn = c1 && !dyn_vec.empty();
            const bool c2 = feed_chain(chain_pose, make_bg_pc(), 3000.01);
            const bool c3 = feed_chain(chain_pose, rog_map::PointCloud {}, 3000.02);
            const bool c4 = feed_chain(chain_pose, make_bg_pc(), 3000.03);
            (void)chain.copy_dynamic_3d_cloud(dyn_vec);
            const bool c4_kept = c4 && !dyn_vec.empty();
            rog_map::PointCloud bad_pc;
            pcl::PointXYZI bad_pt;
            bad_pt.x = static_cast<float>(gate_nan);
            bad_pt.y = 0.0f;
            bad_pt.z = 0.0f;
            bad_pt.intensity = 10.0f;
            bad_pc.push_back(bad_pt);
            const bool c5 = feed_chain(chain_pose, std::move(bad_pc), 3000.04);
            const bool c6 = feed_chain(chain_pose, make_bg_pc(), 3000.05);
            (void)chain.copy_dynamic_3d_cloud(dyn_vec);
            const bool c6_kept = c6 && !dyn_vec.empty();
            const bool c7 = feed_chain(chain_pose, make_bg_pc(), 3000.06);
            (void)chain.copy_dynamic_3d_cloud(dyn_vec);
            ok &= check(
                c1_dyn && c2 && !c3 && c4 && c4_kept && !c5 && c6_kept && c7 && dyn_vec.empty(),
                "MaMap process_cloud empty/all-invalid frames interrupt consecutive ray-clear evidence"
            );

            chain.set_mode(ma_map::MapMode::MAPPING);
            chain.set_mode(ma_map::MapMode::NAVIGATION);
            const bool t1 = feed_chain(chain_pose, make_obs_bg_pc(), 3001.0);
            const bool t2 = feed_chain(chain_pose, make_bg_pc(), 3001.01);
            const Eigen::Quaterniond q_tilt(
                Eigen::AngleAxisd(10.0 * 3.14159265358979323846 / 180.0, Eigen::Vector3d::UnitY())
            );
            const rog_map::Pose tilt_pose {Eigen::Vector3d::Zero(), q_tilt};
            const bool t3 = feed_chain(tilt_pose, make_bg_pc(), 3001.02);
            const bool t4 = feed_chain(tilt_pose, make_bg_pc(), 3001.03);
            const bool t5 = feed_chain(tilt_pose, make_bg_pc(), 3002.03);
            const bool t6 = feed_chain(chain_pose, make_bg_pc(), 3002.04);
            const bool t7 = feed_chain(chain_pose, make_bg_pc(), 3002.05);
            const bool t8 = feed_chain(chain_pose, make_bg_pc(), 3002.06);
            const bool t9 = feed_chain(chain_pose, make_bg_pc(), 3002.07);
            (void)chain.copy_dynamic_3d_cloud(dyn_vec);
            ok &= check(
                t1 && t2 && !t3 && !t4 && !t5 && !t6 && !t7 && !t8 && t9 && !dyn_vec.empty(),
                "MaMap process_cloud tilt hold interrupts evidence and returns false while paused"
            );

            // MaMap 默认关闭超时：同步空/全无效帧超过衰减期后仍推进 STVL 衰减并清除障碍，但不返回有效帧
            chain.set_mode(ma_map::MapMode::MAPPING);
            chain.set_mode(ma_map::MapMode::NAVIGATION);
            const bool d1 = feed_chain(chain_pose, make_obs_bg_pc(), 4000.0);
            (void)chain.copy_dynamic_3d_cloud(dyn_vec);
            const bool d1_dyn = d1 && !dyn_vec.empty();
            const bool d_empty = feed_chain(chain_pose, rog_map::PointCloud {}, 4001.0);
            (void)chain.copy_dynamic_3d_cloud(dyn_vec);
            const bool d_empty_decayed = !d_empty && dyn_vec.empty();
            const bool d2 = feed_chain(chain_pose, make_obs_bg_pc(), 4002.0);
            rog_map::PointCloud bad_decay_pc;
            bad_decay_pc.push_back(bad_pt);
            const bool d_invalid = feed_chain(chain_pose, std::move(bad_decay_pc), 4003.0);
            (void)chain.copy_dynamic_3d_cloud(dyn_vec);
            ok &= check(
                d1_dyn && d_empty_decayed && d2 && !d_invalid && dyn_vec.empty(),
                "MaMap empty/all-invalid navigation frames advance STVL decay beyond expiration"
            );
        }
    }

    // 9. 回归自检：边界/退化输入与算法修复（mergeSpans NaN、Z 漂移重捕获、无先验斜坡、ESDF/碰撞边界）
    {
        const float kNaN = std::numeric_limits<float>::quiet_NaN();

        // 9a. StaticTerrainBuilder::mergeSpans：过滤 NaN/Inf，并在排序前归一化倒置上下界
        {
            const auto ms_geom =
                grid_map::GridGeometry::fromOriginAndSize(Eigen::Vector2d(0.0, 0.0), Eigen::Vector2i(4, 4), 0.05);
            ma_map::StaticTerrainBuilder ms_builder;
            const auto ms_res = ms_builder.build(make_voxel_scene(
                ms_geom,
                true,
                false,
                {
                    {0, 3, 0, 3, -0.05f, 0.0f},
                    {0, 3, 0, 3, 0.10f, 0.0f}, // 倒置：应归一化为 [0.0, 0.10] 后与地面段合并
                    {0, 0, 0, 0, kNaN, kNaN},
                    {0, 0, 0, 0, kNaN, 0.20f},
                }
            ));
            bool ms_ok = ms_res.free_count == 16 && ms_res.occupied_count == 0 && ms_res.unknown_count == 0;
            for (float gz: ms_res.terrain_prior.ground_z) {
                ms_ok = ms_ok && std::isfinite(gz) && std::abs(gz - 0.10f) < 1e-4f;
            }
            ok &= check(ms_ok, "StaticTerrainBuilder mergeSpans filters NaN/Inf and normalizes inverted spans");
        }

        // 9b. DynamicStvlLayer：LIO Z 突跳 > 0.25m 后 3 帧内用宽门限立即重捕获（不再永久锁死）
        {
            const auto dg_geom =
                grid_map::GridGeometry::fromOriginAndSize(Eigen::Vector2d(-1.0, -1.0), Eigen::Vector2i(100, 100), 0.05);
            ma_map::StaticNavContext dctx;
            dctx.terrain_prior = std::make_shared<ma_map::StaticTerrainPrior>(make_flat_prior(dg_geom, 0.0f));

            ma_map::DynamicStvlLayer::Config dcfg;
            dcfg.drift_max_abs = 0.60f; // 允许 0.30m 突跳落入宽门限
            dcfg.drift_min_samples = 30;
            ma_map::DynamicStvlLayer drift_layer(dcfg);
            ma_map::SensorModel dsm;

            const Eigen::Quaterniond q_id = Eigen::Quaterniond::Identity();
            const ma_map::SensorPose d_sp = dsm.computePose(Eigen::Vector3d::Zero(), q_id);

            auto make_ground = [](double z_off) {
                std::vector<Eigen::Vector3d> pts;
                append_plane_xy(pts, 0.6, 3.0 + 1e-9, -1.5, 1.5 + 1e-9, z_off, 0.10);
                return pts;
            };

            const auto g_base = make_ground(0.02);
            (void)drift_layer.update(g_base, d_sp, q_id, dsm, dctx, 0.0);
            ok &= check(
                std::abs(drift_layer.estimatedDriftZ() - 0.02f) < 0.03f,
                "DynamicStvlLayer acquires initial Z-drift within wide gate"
            );

            const auto g_jump = make_ground(0.32); // +0.30m，超过 0.25m 窄门限但 <= drift_max_abs
            for (int f = 1; f <= 3; ++f) {
                (void)drift_layer.update(g_jump, d_sp, q_id, dsm, dctx, 0.1 * static_cast<double>(f));
            }
            ok &= check(
                std::abs(drift_layer.estimatedDriftZ() - 0.32f) < 0.03f && drift_layer.estimatedDriftZ() > 0.10f,
                "DynamicStvlLayer re-acquires >0.25m Z-drift jump within 3 frames"
            );
        }

        // 9c. DynamicStvlLayer 无先验：±20° 倾斜坡面零误检，且能检测坡面上 0.35m 障碍
        {
            ma_map::DynamicStvlLayer::Config rcfg;
            rcfg.fast_confirm_with_neighbor = true;
            ma_map::DynamicStvlLayer ramp_layer(rcfg);
            ma_map::SensorModel rsm;
            ma_map::StaticNavContext no_prior_ctx; // 无 terrain_prior / static_esdf / snapshot

            constexpr double kPi = 3.14159265358979323846;
            const double rad20 = 20.0 * kPi / 180.0;

            for (const int sign: {-1, 1}) {
                const double theta = static_cast<double>(sign) * rad20;
                const double tan_theta = std::tan(theta);
                const Eigen::Quaterniond q_ramp(Eigen::AngleAxisd(theta, Eigen::Vector3d::UnitY()));
                const ma_map::SensorPose ramp_sp = rsm.computePose(Eigen::Vector3d::Zero(), q_ramp);
                const Eigen::Vector3d base_z = ramp_sp.R_w_base.col(2);
                ok &= check(
                    std::abs(base_z.z() - std::cos(rad20)) < 1e-9,
                    "DynamicStvlLayer no-prior ramp test uses 20deg tilted base Z axis"
                );

                // 坡面过原点且与 base Z 轴垂直：z = -tan(theta) * x。
                auto make_ramp = [&](bool with_obstacle) {
                    std::vector<Eigen::Vector3d> pts;
                    for (double x = 0.8; x <= 3.0 + 1e-9; x += 0.08) {
                        for (double y = -1.0; y <= 1.0 + 1e-9; y += 0.10) {
                            pts.emplace_back(x, y, -tan_theta * x);
                        }
                    }
                    if (with_obstacle) {
                        for (int ix = -1; ix <= 1; ++ix) {
                            for (int iy = -1; iy <= 1; ++iy) {
                                for (int iz = 0; iz <= 2; ++iz) {
                                    const double x = 1.8 + 0.05 * static_cast<double>(ix);
                                    const double y = 0.05 * static_cast<double>(iy);
                                    const Eigen::Vector3d base_on_plane(x, y, -tan_theta * x);
                                    pts.push_back(base_on_plane + base_z * (0.35 + 0.05 * static_cast<double>(iz)));
                                }
                            }
                        }
                    }
                    return pts;
                };

                const auto ramp_only = make_ramp(false);
                const auto ramp_with_obstacle = make_ramp(true);

                const auto r0 = ramp_layer.update(ramp_only, ramp_sp, q_ramp, rsm, no_prior_ctx, 0.0);
                ok &= check(
                    r0.obstacle_cells.empty(),
                    sign < 0 ? "DynamicStvlLayer no-prior -20deg ramp emits zero false obstacles"
                             : "DynamicStvlLayer no-prior +20deg ramp emits zero false obstacles"
                );

                (void)ramp_layer.update(ramp_with_obstacle, ramp_sp, q_ramp, rsm, no_prior_ctx, 0.1);
                const auto r2 = ramp_layer.update(ramp_with_obstacle, ramp_sp, q_ramp, rsm, no_prior_ctx, 0.2);
                ok &= check(
                    !r2.obstacle_cells.empty(),
                    sign < 0 ? "DynamicStvlLayer no-prior -20deg ramp detects 0.35m obstacle above tilted ground"
                             : "DynamicStvlLayer no-prior +20deg ramp detects 0.35m obstacle above tilted ground"
                );

                ramp_layer.reset();
            }
        }

        // 9d/9e/9f 共用 21x21 单障碍 GridMap（occ(10,10)=1）
        {
            const auto g_geom =
                grid_map::GridGeometry::fromOriginAndSize(Eigen::Vector2d(0.0, 0.0), Eigen::Vector2i(21, 21), 0.1);
            grid_map::RowMatrixXi occ = grid_map::RowMatrixXi::Zero(21, 21);
            occ(10, 10) = 1;
            bool single_ok = false;
            const auto surf = make_grid_map(g_geom, grid_map::OutOfBoundsPolicy::FREE, occ, &single_ok);

            // 9d. GridMap：safe_threshold <= 0 时占据格仍判碰撞，相邻自由格不误判
            ok &= check(single_ok, "GridMap single-obstacle ESDF for collision boundary test");
            const Eigen::Vector2d p_occ = cell_center(surf, 10, 10);
            const Eigen::Vector2d p_free = cell_center(surf, 11, 10);
            ok &= check(
                std::abs(surf.getDistance(p_occ)) < 1e-12 && surf.isCollision(p_occ, 0.0)
                    && surf.isCollision(p_occ, -1.0),
                "GridMap isCollision(threshold<=0) true on zero-ESDF occupied cell"
            );
            ok &= check(
                surf.getDistance(p_free) > 0.0 && !surf.isCollision(p_free, 0.0),
                "GridMap isCollision(threshold=0) false on adjacent free cell (esdf=+res)"
            );

            // 地图边界格（采样走双线性分支）同样不得漏判
            const auto b_geom =
                grid_map::GridGeometry::fromOriginAndSize(Eigen::Vector2d(0.0, 0.0), Eigen::Vector2i(11, 11), 0.1);
            grid_map::RowMatrixXi bocc = grid_map::RowMatrixXi::Zero(11, 11);
            bocc(0, 0) = 1;
            bool border_ok = false;
            const auto border = make_grid_map(b_geom, grid_map::OutOfBoundsPolicy::FREE, bocc, &border_ok);
            ok &= check(border_ok, "GridMap border-obstacle ESDF");
            ok &= check(
                border.isCollision(cell_center(border, 0, 0), 0.0)
                    && !border.isCollision(cell_center(border, 1, 0), 0.0),
                "GridMap border obstacle collision at threshold 0 without adjacent free false positive"
            );

            // 9e. GridMap::isLineOccupancy：精确终点 p2、对角内部障碍与自由线
            ok &= check(single_ok, "GridMap line-occupancy ESDF");
            ok &= check(
                surf.isLineOccupancy(cell_center(surf, 5, 10), cell_center(surf, 10, 10)),
                "GridMap isLineOccupancy checks exact endpoint p2"
            );
            ok &= check(
                surf.isLineOccupancy(cell_center(surf, 6, 6), cell_center(surf, 14, 14)),
                "GridMap isLineOccupancy catches diagonal interior obstacle"
            );
            ok &= check(
                !surf.isLineOccupancy(cell_center(surf, 5, 5), cell_center(surf, 9, 9)),
                "GridMap isLineOccupancy free line remains clear"
            );

            // 9f. GridMap ESDF：混合图全有限且对角距离精确；全空闲/全占据退化仍有限
            ok &= check(single_ok, "GridMap mixed ESDF");
            const double expected = std::sqrt(200.0) * 0.1;
            ok &= check(
                esdf_all_match(surf, [](double v) { return std::isfinite(v); })
                    && std::abs(surf.getDistance(cell_center(surf, 0, 0)) - expected) < 1e-4,
                "GridMap fillESDF skips +inf sites without NaN and keeps exact diagonal distance"
            );

            bool free_ok = false;
            const auto deg_free =
                make_grid_map(g_geom, grid_map::OutOfBoundsPolicy::FREE, grid_map::RowMatrixXi::Zero(21, 21), &free_ok);
            ok &= check(free_ok, "GridMap all-free fillESDF guard");
            ok &= check(
                esdf_all_match(deg_free, [](double v) { return std::isfinite(v) && v > 0.0; }),
                "GridMap all-free ESDF is finite positive"
            );

            bool occ_ok = false;
            const auto deg_occ =
                make_grid_map(g_geom, grid_map::OutOfBoundsPolicy::FREE, grid_map::RowMatrixXi::Ones(21, 21), &occ_ok);
            ok &= check(occ_ok, "GridMap all-occupied fillESDF guard");
            ok &= check(
                esdf_all_match(deg_occ, [](double v) { return std::isfinite(v) && v < 0.0; }),
                "GridMap all-occupied ESDF is finite negative"
            );
        }

        // 9g. SensorModel::setConfig：NaN / 倒置边界净化后仍可安全计算
        {
            const double dNaN = std::numeric_limits<double>::quiet_NaN();
            ma_map::SensorModel::Config bad;
            bad.t_base_lidar = Eigen::Vector3d::Constant(dNaN);
            bad.rpy_deg = Eigen::Vector3d::Constant(dNaN);
            bad.min_range = dNaN;
            bad.max_range = dNaN;
            bad.fov_min_elev_deg = 60.0; // 倒置：min > max
            bad.fov_max_elev_deg = -10.0;
            bad.fov_margin_deg = -5.0; // 负容差必须钳制为非负
            bad.self_filter_min = Eigen::Vector3d::Constant(dNaN);
            bad.self_filter_max = Eigen::Vector3d::Constant(dNaN);

            ma_map::SensorModel bad_sm(bad);
            const auto& bcfg = bad_sm.config();
            ok &= check(
                bcfg.t_base_lidar.allFinite() && bcfg.rpy_deg.allFinite() && bcfg.self_filter_min.allFinite()
                    && bcfg.self_filter_max.allFinite(),
                "SensorModel setConfig sanitizes non-finite extrinsics/self-filter"
            );
            ok &= check(
                std::isfinite(bcfg.min_range) && std::isfinite(bcfg.max_range) && bcfg.min_range <= bcfg.max_range
                    && bcfg.fov_min_elev_deg <= bcfg.fov_max_elev_deg && bcfg.fov_margin_deg >= 0.0,
                "SensorModel setConfig sanitizes NaN/inverted range and FOV bounds"
            );

            const auto bad_pose = bad_sm.computePose(Eigen::Vector3d::Constant(dNaN), Eigen::Quaterniond::Identity());
            ok &= check(
                bad_pose.p_base_w.allFinite() && bad_pose.R_w_base.allFinite() && bad_pose.p_lidar_w.allFinite(),
                "SensorModel computePose guards non-finite base position"
            );
            ok &= check(
                !bad_sm.inFov(Eigen::Vector3d::Constant(dNaN)),
                "SensorModel inFov rejects non-finite lidar point"
            );

            ma_map::SensorModel::Config inverted;
            inverted.min_range = 20.0;
            inverted.max_range = 0.5;
            ma_map::SensorModel inverted_sm(inverted);
            ok &= check(
                inverted_sm.config().min_range <= inverted_sm.config().max_range,
                "SensorModel setConfig clamps inverted range bounds"
            );
        }

        // 9h. utils::Clock / ManualClock / AtomicClockSource 与时钟回退保护
        {
            utils::ManualClock mclk;
            mclk.setNs(1'000'000'000LL);
            const utils::Clock clk = mclk.asClock();
            ok &= check(std::abs(clk.nowSec() - 1.0) < 1e-9, "utils::ManualClock initial time");
            mclk.advanceSec(0.5);
            ok &= check(std::abs(clk.nowSec() - 1.5) < 1e-9, "utils::ManualClock advanceSec");

            utils::AtomicClockSource aclk;
            aclk.storeSec(42.25);
            ok &= check(std::abs(aclk.asClock().nowSec() - 42.25) < 1e-6, "utils::AtomicClockSource store/load");

            const ma_map::SensorModel sm = make_mid360_sensor({0.0, 0.0, 0.15}, Eigen::Vector3d::Zero());
            const auto sp = sm.computePose(Eigen::Vector3d(0.0, 0.0, 0.06), Eigen::Quaterniond::Identity());

            ma_map::DynamicStvlLayer::Config dc;
            dc.decay_in_fov_sec = 0.30f;
            dc.decay_blind_sec = 0.30f;
            dc.fallback_ground_offset = 0.06f;
            ma_map::DynamicStvlLayer dl(dc);
            dl.setClock(clk);

            ma_map::StaticNavContext empty_ctx;
            std::vector<Eigen::Vector3d> obs_pts;
            append_box_xyz(obs_pts, 1.6, 1.8, -0.1, 0.1, 0.25, 0.45);
            dl.update(obs_pts, sp, Eigen::Quaterniond::Identity(), sm, empty_ctx, -1.0);
            const size_t active_before = dl.activeVoxelCount();
            // 模拟仿真重置时钟回退：体素不应因负 dt 崩溃或异常消失
            mclk.setSec(0.1);
            dl.update({}, sp, Eigen::Quaterniond::Identity(), sm, empty_ctx, -1.0);
            const size_t active_after_back = dl.activeVoxelCount();
            // 回退后再推进超过 decay 时间：应正常按注入时钟衰减清除
            mclk.advanceSec(0.5);
            dl.update({}, sp, Eigen::Quaterniond::Identity(), sm, empty_ctx, -1.0);
            ok &= check(
                active_before > 0 && active_after_back == active_before && dl.activeVoxelCount() == 0,
                "DynamicStvlLayer handles injected ManualClock and backward clock jump"
            );
        }

        // 9i. stvl_prior 3D 可视化按需采集：过滤后点云 / 动态 3D / 建图静态 3D / 2.5D 先验快照版本号
        {
            ma_map::SensorModel::Config sc;
            sc.t_base_lidar = Eigen::Vector3d(0.0, 0.0, 0.2);
            sc.rpy_deg = Eigen::Vector3d::Zero();
            sc.min_range = 0.25;
            sc.max_range = 8.0;
            sc.self_filter_min = Eigen::Vector3d(-0.35, -0.35, -0.10);
            sc.self_filter_max = Eigen::Vector3d(0.35, 0.35, 0.55);
            ma_map::SensorModel sm(sc);
            const Eigen::Quaterniond q_id = Eigen::Quaterniond::Identity();
            const auto sp = sm.computePose(Eigen::Vector3d::Zero(), q_id);

            // 9i-1. OnlineTerrainMapper: filtered_cloud 与 extractStaticVoxelCloud + revision
            auto mc = make_mapper_cfg(5.0, 8.0, 2, 4.0);
            mc.min_z = -0.5;
            mc.max_z = 2.0;
            ma_map::OnlineTerrainMapper mapper(mc);

            const double dNaN = std::numeric_limits<double>::quiet_NaN();
            const std::vector<Eigen::Vector3d> map_pts = {
                {dNaN, 0.0, 0.0}, // NaN：滤除
                {0.1, 0.0, 0.2}, // 自遮挡：滤除
                {2.0, 0.0, 3.0}, // 超 max_z：滤除
                {6.5, 0.0, 0.3}, // 超 trust_range：滤除
                {2.0, 0.0, 0.3}, // 有效点 1
                {2.0, 0.5, 0.5}, // 有效点 2
            };

            std::vector<Eigen::Vector3f> filtered;
            const uint64_t rev0 = mapper.revision();
            mapper.integrateFrame(map_pts, sp, q_id, sm, false, nullptr, &filtered);
            const uint64_t rev1 = mapper.revision();
            mapper.integrateFrame(map_pts, sp, q_id, sm, false, nullptr, &filtered);
            const uint64_t rev2 = mapper.revision();
            ok &= check(
                rev0 == 0 && rev1 > rev0 && rev2 > rev1 && filtered.size() == 2,
                "OnlineTerrainMapper filtered_cloud retains only valid in-range non-self points and bumps revision"
            );

            std::vector<Eigen::Vector3f> static_voxels, capped_voxels, out_box_voxels, reset_voxels;
            const Eigen::Vector3d box_lo(-1.0, -1.0, -0.5), box_hi(4.0, 1.0, 2.0);
            const uint64_t ext_rev = mapper.extractStaticVoxelCloud(box_lo, box_hi, static_voxels, 1000);
            mapper.extractStaticVoxelCloud(box_lo, box_hi, capped_voxels, 1);
            mapper.extractStaticVoxelCloud({10.0, 10.0, 0.0}, {12.0, 12.0, 2.0}, out_box_voxels, 1000);
            ok &= check(
                ext_rev == rev2 && static_voxels.size() == 2 && capped_voxels.size() == 1 && out_box_voxels.empty(),
                "OnlineTerrainMapper extractStaticVoxelCloud honors AABB window and max_points cap"
            );

            mapper.reset();
            const uint64_t reset_rev = mapper.extractStaticVoxelCloud(box_lo, box_hi, reset_voxels, 1000);
            ok &= check(
                reset_rev > rev2 && reset_voxels.empty(),
                "OnlineTerrainMapper reset bumps revision and clears static 3D voxels"
            );

            // 9i-2. DynamicStvlLayer: filtered_cloud 与 debug_cloud
            ma_map::DynamicStvlLayer::Config dc;
            dc.voxel_size = 0.05;
            dc.confirm_min_frames = 2;
            dc.fast_confirm_with_neighbor = true;
            dc.fallback_ground_offset = 0.0;
            ma_map::DynamicStvlLayer stvl(dc);
            ma_map::StaticNavContext empty_ctx;

            std::vector<Eigen::Vector3d> nav_pts = {{dNaN, 0.0, 0.0}, {0.05, 0.0, 0.2}, {9.5, 0.0, 0.3}};
            append_box_xyz(nav_pts, 2.0, 2.15, -0.05, 0.05, 0.25, 0.45);
            const size_t valid_nav_pts = nav_pts.size() - 3;
            std::vector<Eigen::Vector3f> dyn_debug, nav_filtered;
            stvl.update(nav_pts, sp, q_id, sm, empty_ctx, 1.0, &dyn_debug, &nav_filtered);
            ok &= check(
                nav_filtered.size() == valid_nav_pts && !dyn_debug.empty(),
                "DynamicStvlLayer outputs filtered 3D cloud and confirmed 3D dynamic voxels"
            );
            stvl.reset();
            stvl.update({}, sp, q_id, sm, empty_ctx, 2.0, &dyn_debug, &nav_filtered);
            ok &= check(
                nav_filtered.empty() && dyn_debug.empty(),
                "DynamicStvlLayer clears filtered_cloud and debug_cloud on empty scan"
            );

            // 9i-3. LayeredMap::getStaticTerrainPrior 轻量快照与版本号
            {
                ScopedTempDir prior_tmp("ma_nav_viz_prior_test", true);
                ma_map::LayeredMap lm(make_layered_config(2.0, 2.0, 2.0, 2.0, 0.1));

                uint64_t prior_rev_init = 999;
                const auto prior_init = lm.getStaticTerrainPrior(&prior_rev_init);
                ok &= check(
                    prior_init == nullptr && prior_rev_init == 0,
                    "LayeredMap getStaticTerrainPrior initially null with rev=0"
                );

                // 构建含地面+悬空的最小 .pgm/.yaml + .terrain.bin 并加载验证 revision 递增
                const auto geom = grid_map::GridGeometry::fromOriginAndSize(
                    Eigen::Vector2d(-2.0, -2.0),
                    Eigen::Vector2i(40, 40),
                    0.1
                );
                std::vector<ma_map::CellState> cells(geom.cellCount(), ma_map::CellState::FREE);
                auto prior = make_flat_prior(geom, 0.0f);
                prior.setOverhangMinZ(20, 20, 1.2f);
                const auto saved = ma_map::MapIO::save(
                    (prior_tmp.dir / "prior_viz_map").string(),
                    geom,
                    cells,
                    make_save_opts(false, 0, false, true),
                    &prior
                );
                const auto loaded =
                    saved ? lm.loadStaticMap(saved->yaml_path) : tl::make_unexpected(std::string("save failed"));
                uint64_t prior_rev_loaded = 0;
                const auto prior_loaded = lm.getStaticTerrainPrior(&prior_rev_loaded);
                ok &= check(
                    saved.has_value() && loaded.has_value() && loaded->has_terrain_prior && prior_loaded != nullptr
                        && prior_loaded->isValid() && prior_rev_loaded > 0
                        && std::isfinite(prior_loaded->overhangMinZAt(20, 20)),
                    "LayeredMap getStaticTerrainPrior returns valid snapshot and increments revision on load"
                );
            }

            // 9i-4. MaMap 端到端按需采集：关闭时零采集，开启后可读取 filtered/dynamic_3d，关闭后立即清缓存
            const auto orig_mode = env.ma_map->mode();
            env.ma_map->set_global_map(grid_map::RowMatrixXi::Zero(env.ma_occ_a.rows(), env.ma_occ_a.cols()));
            env.ma_map->set_mode(ma_map::MapMode::NAVIGATION);
            env.ma_map->set_viz_capture(ma_map::MaMap::VizCaptureFlags {false, false});

            const rog_map::Pose pose_zero {Eigen::Vector3d::Zero(), q_id};
            rog_map::PointCloud pc;
            append_pcl_box(pc, 2.0, 2.15, -0.05, 0.05, 0.25, 0.45);
            append_pcl_box(pc, 0.05, 0.05, 0.0, 0.0, 0.15, 0.15); // 自遮挡点，必须被剔除
            const size_t expected_filtered_cnt = pc.size() - 1;

            auto feed_and_copy = [&](double t, std::vector<Eigen::Vector3f>& f_out, std::vector<Eigen::Vector3f>& d_out
                                 ) {
                env.ma_map->update_odom(pose_zero, t);
                env.ma_map->update_cloud(pc, t);
                env.ma_map->update_map();
                return std::pair<uint64_t, uint64_t> {
                    env.ma_map->copy_filtered_cloud(f_out),
                    env.ma_map->copy_dynamic_3d_cloud(d_out),
                };
            };
            const uint64_t f_rev_off0 = env.ma_map->filtered_cloud_revision();
            const uint64_t d_rev_off0 = env.ma_map->dynamic_3d_revision();
            std::vector<Eigen::Vector3f> mm_filtered, mm_dyn;
            feed_and_copy(100.0, mm_filtered, mm_dyn);
            ok &= check(
                env.ma_map->filtered_cloud_revision() == f_rev_off0 && env.ma_map->dynamic_3d_revision() == d_rev_off0
                    && mm_filtered.empty() && mm_dyn.empty(),
                "MaMap unsubscribed viz capture keeps zero capture and empty debug caches"
            );

            env.ma_map->set_viz_capture(ma_map::MaMap::VizCaptureFlags {true, true});
            const auto [f_rev_on, d_rev_on] = feed_and_copy(100.1, mm_filtered, mm_dyn);
            ok &= check(
                f_rev_on > f_rev_off0 && d_rev_on > d_rev_off0 && mm_filtered.size() == expected_filtered_cnt
                    && !mm_dyn.empty(),
                "MaMap subscribed viz capture populates filtered_cloud and dynamic_3d"
            );

            env.ma_map->set_viz_capture(ma_map::MaMap::VizCaptureFlags {false, false});
            env.ma_map->copy_filtered_cloud(mm_filtered);
            env.ma_map->copy_dynamic_3d_cloud(mm_dyn);
            ok &= check(
                mm_filtered.empty() && mm_dyn.empty(),
                "MaMap disabling viz capture immediately clears cached debug clouds"
            );

            env.ma_map->set_mode(orig_mode);
            env.ma_map->set_global_map(env.ma_occ_a);

            // 9j. 删除 legacy_rog / ROGMap 后，单进程可构造多实例 MaMap 且配置加载与 get_robot_position 语义正确
            std::unique_ptr<ma_map::MaMap> second_map;
            {
                ScopedSilenceStdout silence;
                second_map = std::make_unique<ma_map::MaMap>(kMapConfigPath);
            }
            const auto loaded_cfg = second_map->get_config();
            ok &= check(
                std::abs(loaded_cfg.perception_footprint_radius - 0.20) < 1e-9
                    && std::abs(loaded_cfg.perception_footprint_ground_offset - 0.09) < 1e-9
                    && std::abs(loaded_cfg.perception_robot_height - 0.24f) < 1e-6f
                    && std::abs(loaded_cfg.perception_map_min_overhang_clearance - 0.225f) < 1e-6f
                    && loaded_cfg.perception_map_overhang_ground_radius == 6,
                "MaMap loads consolidated perception robot/mapping parameters from config/map.yaml"
            );
            {
                const auto sensor_cfg = ma_map::detail::makeSensorModelConfig(loaded_cfg);
                ma_map::OnlineTerrainMapper::Config base_cfg;
                base_cfg.resolution = 0.2;
                ma_map::detail::applySharedOnlineTerrainMapperConfig(loaded_cfg, base_cfg);
                const auto full_cfg = ma_map::detail::makeOnlineTerrainMapperConfig(loaded_cfg);
                ok &= check(
                    (sensor_cfg.t_base_lidar - loaded_cfg.perception_t_base_lidar).norm() < 1e-12
                        && (sensor_cfg.rpy_deg - loaded_cfg.perception_rpy_deg).norm() < 1e-12
                        && sensor_cfg.max_range == loaded_cfg.perception_sensor_max_range && base_cfg.resolution == 0.2
                        && base_cfg.trust_range == loaded_cfg.perception_map_trust_range
                        && base_cfg.footprint_ground_offset == 0.0
                        && std::abs(full_cfg.resolution - loaded_cfg.grid_map_resolution) < 1e-12
                        && full_cfg.footprint_ground_offset == loaded_cfg.perception_footprint_ground_offset
                        && full_cfg.terrain.robot_height == loaded_cfg.perception_robot_height,
                    "Shared online/offline perception config conversion preserves overrides and defaults"
                );
            }
            ok &= check(
                !second_map->get_robot_position().has_value(),
                "Second MaMap constructs without init_once failure and starts with empty robot position"
            );
            second_map->update_odom(
                rog_map::Pose {Eigen::Vector3d(1.25, -2.5, 0.3), Eigen::Quaterniond::Identity()},
                200.0
            );
            const auto pos_after = second_map->get_robot_position();
            ok &= check(
                pos_after.has_value() && (*pos_after - Eigen::Vector3d(1.25, -2.5, 0.3)).norm() < 1e-9,
                "MaMap get_robot_position returns updated finite position"
            );
            const rog_map::Pose nan_pose {
                Eigen::Vector3d(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0),
                Eigen::Quaterniond::Identity()
            };
            second_map->update_odom(nan_pose, 200.1);
            ok &= check(
                !second_map->get_robot_position().has_value(),
                "MaMap get_robot_position rejects non-finite odom position"
            );
        }

        // 9k. control::FoldGuard：闭环云台折叠状态机、2D 隧道距离场、洞口虚拟门禁与出洞滞回/去抖
        {
            bool fg_ok = false;
            auto fg_map =
                make_grid_map_ptr(6.0, 6.0, 2.0, 2.0, 0.05, grid_map::OutOfBoundsPolicy::OCCUPIED, {}, &fg_ok);
            ok &= check(fg_ok, "FoldGuard test GridMap init");
            const std::vector<Eigen::Vector2d> fg_tunnel = {
                Eigen::Vector2d(1.0, -1.0),
                Eigen::Vector2d(2.5, -1.0),
                Eigen::Vector2d(2.5, 1.0),
                Eigen::Vector2d(1.0, 1.0),
            };
            ok &= check(
                fg_map->semantics_polygon_region(fg_tunnel, grid_map::GridMap::Semantics::TUNNEL),
                "FoldGuard test tunnel polygon rasterized"
            );

            replan::FsmReplan fg_fsm(env.planner_cfg);
            const auto fg_plan = fg_fsm.plan(
                make_robot_state(Eigen::Vector2d(5.0, 0.0)),
                make_robot_state(Eigen::Vector2d(-5.0, 0.0)),
                fg_map
            );
            ok &= check(
                fg_plan.has_value() && fg_plan->ma_spline_traj.success && fg_plan->ma_spline_traj.trajectory.isValid(),
                "FoldGuard test trajectory through tunnel planned"
            );
            if (fg_plan.has_value() && fg_plan->ma_spline_traj.success) {
                control::MaSplineTrajectoryInterface fg_traj(fg_plan->ma_spline_traj);
                control::FoldParams fp {};
                fp.fold_time = 1.0;
                fp.unfold_time = 1.0;
                fp.fold_margin = 0.5;
                fp.gimbal_radius = 0.3;
                fp.unfold_hysteresis = 0.2;
                fp.unfold_confirm_time = 0.4;
                fp.feedback_timeout = 0.3;
                fp.fold_timeout_margin = 0.5;
                fp.gate_brake_acc = 3.0;
                fp.gate_stop_buffer = 0.15;
                control::FoldGuard guard(fp);
                auto step_at = [&](double x, double t_now) {
                    const Eigen::Vector2d pos(x, 0.0);
                    return guard.update(fg_map.get(), &fg_traj, fg_traj.nearest_time(pos), pos, t_now);
                };

                // 远离隧道：不触发折叠
                const auto d_far = guard.update(fg_map.get(), &fg_traj, 0.0, Eigen::Vector2d(-5.0, 0.0), 10.0);
                ok &= check(!d_far.fold_cmd && d_far.feedback_stale, "FoldGuard stays unfolded far from tunnel");

                // 逼近隧道入口（T_in 左边界 x≈0.70）：未确认折叠时触发 fold_cmd 并激活门禁制动包络
                const auto d_approach = step_at(-0.6, 10.1);
                ok &= check(
                    d_approach.fold_cmd && d_approach.cmd_changed && d_approach.gate_active
                        && std::isfinite(d_approach.max_speed) && d_approach.max_speed > 0.0,
                    "FoldGuard triggers fold_cmd and finite braking envelope approaching tunnel"
                );

                const auto pending = step_at(.30, 10.15);
                ok &= check(
                    pending.gate_active && pending.max_speed > 0.
                        && pending.max_speed * .2 + pending.max_speed * pending.max_speed / 6. <= .25 + 1e-6,
                    "unconfirmed gate reserves chassis response distance before braking"
                );
                // 从缓冲区边缘逐格靠近，不能因亚格余量发出不稳定的微小速度。
                for (int i = 0; i <= 20; ++i) {
                    const auto gate = step_at(.44 + i * .005, 10.16 + i * .001);
                    ok &= check(gate.gate_active && (gate.max_speed == 0. || gate.max_speed > .1), "no gate creep");
                }
                const auto d_stop = step_at(0.60, 10.2);
                Eigen::Vector2d v_cmd(2.0, 0.0);
                const bool clamped_zero = control::FoldGuard::apply_velocity_gate(v_cmd, d_stop);
                ok &= check(
                    d_stop.gate_active && d_stop.max_speed <= 1e-6 && clamped_zero && v_cmd.norm() <= 1e-9,
                    "FoldGuard hard-stops velocity outside T_in stop buffer when unconfirmed"
                );

                // 超过 fold_time + fold_timeout_margin 仍未到位：置 fold_timeout 并维持锁定
                const auto d_timeout = step_at(0.60, 12.0);
                ok &= check(
                    d_timeout.fold_timeout && d_timeout.gate_active && d_timeout.max_speed <= 1e-6,
                    "FoldGuard reports fold_timeout and keeps gate locked"
                );

                // 收到新鲜确认反馈（DOWN）：门禁立即放行
                guard.on_feedback(true, 12.1);
                const auto d_go = step_at(0.60, 12.15);
                ok &= check(
                    d_go.confirmed_folded && !d_go.feedback_stale && !d_go.fold_timeout && !d_go.gate_active,
                    "FoldGuard unlocks gate immediately upon fresh DOWN feedback"
                );

                // 洞内反馈超时：立即锁定零速并维持 fold_cmd=true
                const auto d_lost = step_at(1.75, 12.6);
                ok &= check(
                    d_lost.fold_cmd && d_lost.feedback_stale && d_lost.gate_active && d_lost.max_speed <= 1e-6,
                    "FoldGuard locks zero speed if feedback goes stale inside tunnel"
                );

                // 出洞但在 T_out 滞回带内（x=2.85 <= 2.5+0.5=3.0）：禁止抬升
                guard.on_feedback(true, 12.7);
                ok &= check(step_at(2.85, 12.75).fold_cmd, "FoldGuard holds folded inside T_out hysteresis zone");

                // 离开 T_out 且前瞻无隧道：去抖期内维持折叠，满 unfold_confirm_time 后抬升
                const auto d_deb1 = step_at(4.0, 13.0);
                guard.on_feedback(true, 13.4);
                const auto d_deb2 = step_at(4.0, 13.45);
                ok &= check(
                    d_deb1.fold_cmd && !d_deb2.fold_cmd && d_deb2.cmd_changed,
                    "FoldGuard unfolds after unfold_confirm_time outside T_out"
                );
            }
        }

        // 9l. FsmReplan：前向执行轨迹碰撞监控（不误检身后、物理硬净空生效）与 utils::Clock 刹车段计时
        {
            bool mon_ok = false;
            auto mon_gm =
                make_grid_map_ptr(6.0, 6.0, 2.0, 2.0, 0.05, grid_map::OutOfBoundsPolicy::OCCUPIED, {}, &mon_ok);
            ok &= check(mon_ok, "FsmReplan monitor test GridMap init");

            replan::FsmReplan mon_fsm(env.planner_cfg);
            utils::ManualClock mon_clk;
            mon_clk.setSec(10.0);
            mon_fsm.set_clock(mon_clk.asClock());

            const auto st_start = make_robot_state(Eigen::Vector2d(-4.0, 0.0));
            const auto st_mid = make_robot_state(Eigen::Vector2d(0.0, 0.0));
            const auto st_goal = make_robot_state(Eigen::Vector2d(4.0, 0.0));

            // 用优化后的实际样条检查起步边界，不能只检查传给优化器的参数。
            {
                auto cfg = env.planner_cfg;
                auto& rp = cfg.replan_params;
                for (const char* invalid: {"-1", ".nan", ".inf"}) {
                    bool rejected = false;
                    try {
                        utils::yaml_config::load_replan_param(YAML::Load(std::string("start_acc: ") + invalid), rp);
                    } catch (const std::invalid_argument&) {
                        rejected = true;
                    }
                    ok &= check(rejected, "FsmReplan rejects invalid start_acc");
                }
                const auto initial_acc = [](const auto& result, double expected_x) {
                    if (!result || !result->is_new_trajectory) return false;
                    Eigen::Vector2d p, v, a;
                    ma_spline_opt::sample_xy(result->ma_spline_traj, 0.0, p, v, a);
                    return (a - Eigen::Vector2d(expected_x, 0.0)).norm() < 1e-6;
                };
                replan::FsmReplan cold(cfg);
                ok &= check(initial_acc(cold.plan(st_goal, st_mid, mon_gm), 0.0), "Default start remains smooth");
                utils::yaml_config::load_replan_param(YAML::Load("start_acc: 2.0"), rp);
                cfg.path_planning_params.max_acc = 1.5;
                cold.set_param(cfg);
                cold.reset_task();
                ok &= check(initial_acc(cold.plan(st_start, st_mid, mon_gm), -1.5), "Cold start direction and cap");
                cold.request_replan();
                ok &= check(initial_acc(cold.plan(st_start, st_mid, mon_gm), 0.0), "No boost on recovery");
                cold.reset_task();
                const auto nearby = make_robot_state(Eigen::Vector2d(0.6, 0.0));
                ok &= check(initial_acc(cold.plan(nearby, st_mid, mon_gm), 0.0), "No boost on short goals");
                cold.reset_task();
                auto rolling = st_mid;
                rolling.v.x() = 0.2;
                ok &= check(initial_acc(cold.plan(st_goal, rolling, mon_gm), 0.0), "No boost while moving");
                cold.reset_task();
                auto unknown = st_mid;
                unknown.rcv = false;
                ok &= check(initial_acc(cold.plan(st_goal, unknown, mon_gm), 0.0), "No boost without odometry");
                cold.reset_task();
                const std::vector<utils::RobotState> short_leg {nearby, st_goal};
                ok &= check(initial_acc(cold.plan(short_leg, st_mid, mon_gm), 0.0), "No boost before a near via");
                cfg.ma_spline_opt_params.a_max = 1.2;
                cold.set_param(cfg);
                cold.reset_task();
                ok &= check(initial_acc(cold.plan(st_goal, st_mid, mon_gm), 1.2), "Respect spline acceleration cap");
            }

            ok &= check_plan_new(
                mon_fsm.plan(st_goal, st_start, mon_gm),
                "FsmReplan monitor test initial trajectory planned"
            );

            // 身后已走过路段 (-2.0, 0.0) 出现障碍：不得误触发重规划
            bool behind_ok = false;
            auto mon_gm_behind = make_grid_map_ptr(
                6.0,
                6.0,
                2.0,
                2.0,
                0.05,
                grid_map::OutOfBoundsPolicy::OCCUPIED,
                [](grid_map::RowMatrixXi& occ) { fill_occ_rect(occ, 79, 81, 39, 41); },
                &behind_ok
            );
            ok &= check(behind_ok, "FsmReplan behind obstacle map init");
            const std::vector<utils::RobotState> single_goal {st_goal};
            // x=1 近车遮挡；下侧入口宽但 x>=2.1 被封，上侧只有入口略窄。
            bool corridor_ok = false;
            auto corridor = make_grid_map_ptr(
                6.0,
                6.0,
                2.0,
                2.0,
                .05,
                grid_map::OutOfBoundsPolicy::OCCUPIED,
                [](grid_map::RowMatrixXi& occ) {
                    fill_occ_rect(occ, 135, 144, 35, 44);
                    fill_occ_rect(occ, 162, 185, 15, 25);
                    fill_occ_rect(occ, 136, 143, 68, 69);
                },
                &corridor_ok
            );
            replan::FsmReplan passing(env.planner_cfg);
            passing.set_clock(mon_clk.asClock());
            ma_map::MotionFrame stopped_car;
            stopped_car.received = mon_clk.asClock().nowSec();
            stopped_car.count = 1;
            stopped_car.targets[0].center = {1., 0.};
            const auto around = passing.plan(single_goal, st_mid, corridor, {}, &stopped_car);
            ok &= check(
                corridor_ok && around && around->remaining_goals == 1 && around->ma_spline_traj.via_anchor_times.empty()
                    && around->planning_traj.via_knot_indices.empty()
                    && std::any_of(
                        around->planning_traj.optimized_path.begin(),
                        around->planning_traj.optimized_path.end(),
                        [](const auto& p) { return p.y() > .5; }
                    ),
                "near foreground chooses open exit without advancing task anchors"
            );
            auto tight = make_grid_map_ptr(
                6.,
                6.,
                2.,
                2.,
                .05,
                grid_map::OutOfBoundsPolicy::OCCUPIED,
                [](grid_map::RowMatrixXi& occ) {
                    fill_occ_rect(occ, 135, 144, 35, 44);
                    fill_occ_rect(occ, 162, 185, 15, 25);
                    fill_occ_rect(occ, 120, 200, 64, 65);
                },
                &corridor_ok
            );
            passing.reset_task();
            const auto compact = passing.plan(single_goal, st_mid, tight, {}, &stopped_car);
            ok &= check(
                corridor_ok && tight->isCollision({1., .95}, .3) && compact
                    && std::any_of(
                        compact->planning_traj.optimized_path.begin(),
                        compact->planning_traj.optimized_path.end(),
                        [](const auto& p) { return p.y() > .5; }
                    ),
                "choose a narrower through lane over the wide blind alley"
            );
            // 临时目标在前方换 ID 且同向移动；原侧保持到新出口，单帧消失不能抢回直线。
            replan::FsmReplan overtake(env.planner_cfg);
            overtake.set_clock(mon_clk.asClock());
            auto leader = stopped_car;
            leader.targets[0].id = 7;
            ok &= check(overtake.plan(single_goal, st_mid, corridor, {}, &leader).has_value(), "overtake entry");
            mon_clk.setSec(10.2);
            leader.received = 10.2;
            leader.targets[0].center.x() = 1.3;
            leader.targets[0].id = 8;
            leader.targets[0].moving = true;
            leader.targets[0].velocity.x() = .6;
            ok &= check_plan_monitor(
                overtake.plan(single_goal, st_mid, mon_gm, {}, &leader),
                "hold side after ID switch"
            );
            mon_clk.setSec(10.4);
            leader.received = 10.4;
            leader.targets[0].center.x() = 1.6;
            const auto extended = overtake.plan(single_goal, st_mid, mon_gm, {}, &leader);
            ok &= check(
                extended && extended->is_new_trajectory && extended->remaining_goals == 1
                    && std::any_of(
                        extended->planning_traj.optimized_path.begin(),
                        extended->planning_traj.optimized_path.end(),
                        [](const auto& p) { return p.x() > 2.6 && p.y() > .5; }
                    ),
                "moving leader shifts exit forward on same side"
            );
            mon_clk.setSec(10.65);
            ok &= check_plan_monitor(overtake.plan(single_goal, st_mid, mon_gm), "dropout cannot immediately cut back");
            mon_clk.setSec(10.85);
            const auto clear = overtake.plan(single_goal, st_mid, mon_gm);
            ok &= check(
                clear && clear->is_new_trajectory && clear->planning_traj.optimized_path.size() == 2,
                "expired hold releases clear direct path"
            );
            // 横穿车移开，绕行路仍然安全；直达恢复后应切回短路，不能一直追旧的侧向引导点。
            mon_clk.setSec(10.4);
            stopped_car.received = 10.4;
            stopped_car.targets[0].center.y() = 1.5;
            int interrupted = 0;
            auto committed_turn = st_mid;
            committed_turn.v = Eigen::Vector3d(.65, .75, 0.);
            const auto keep_turn =
                passing.plan(single_goal, committed_turn, mon_gm, [&]() { ++interrupted; }, &stopped_car);
            ok &= check_plan_monitor(keep_turn, "do not cut across a fast lateral pass for a transient opening");
            const auto direct = passing.plan(single_goal, st_mid, mon_gm, [&]() { ++interrupted; }, &stopped_car);
            ok &= check(
                direct && direct->is_new_trajectory && interrupted == 0 && direct->remaining_goals == 1
                    && std::all_of(
                        direct->planning_traj.optimized_path.begin(),
                        direct->planning_traj.optimized_path.end(),
                        [](const auto& p) { return std::abs(p.y()) < .1; }
                    ),
                "cleared crossing releases the temporary detour without stopping"
            );
            mon_clk.setSec(10.0);
            // 两侧都开阔，横穿车向 +Y 运动；应从车尾侧通过，避免追着它向 +Y 转向。
            auto crossing_map = make_grid_map_ptr(
                6.0,
                6.0,
                2.0,
                2.0,
                .05,
                grid_map::OutOfBoundsPolicy::OCCUPIED,
                [](grid_map::RowMatrixXi& occ) { fill_occ_rect(occ, 135, 144, 35, 44); },
                &corridor_ok
            );
            passing.reset_task();
            auto transverse = stopped_car;
            transverse.received = 10.;
            transverse.targets[0].center = {1., 0.};
            transverse.targets[0].moving = true;
            transverse.targets[0].velocity = {0., .9};
            transverse.targets[0].radius = .25;
            const auto behind = passing.plan(single_goal, st_mid, crossing_map, {}, &transverse);
            ok &= check(
                corridor_ok && behind && behind->ma_spline_traj.via_anchor_times.empty()
                    && std::any_of(
                        behind->planning_traj.optimized_path.begin(),
                        behind->planning_traj.optimized_path.end(),
                        [](const auto& p) { return p.y() < -.5; }
                    ),
                "pass behind a crossing vehicle when both sides are open"
            );
            passing.reset_task();
            transverse.targets[0].center = {1., -.65};
            const auto early = passing.plan(single_goal, st_mid, mon_gm, {}, &transverse);
            ok &= check(
                early && early->remaining_goals == 1 && early->ma_spline_traj.via_anchor_times.empty()
                    && std::any_of(
                        early->planning_traj.optimized_path.begin(),
                        early->planning_traj.optimized_path.end(),
                        [](const auto& p) { return p.y() < -.5; }
                    ),
                "crossing before occupancy selects tail side without adding a mission goal"
            );
            int collision_count = 0;
            const auto notify = [&]() { ++collision_count; };
            ok &= check_plan_monitor(
                mon_fsm.plan(single_goal, st_mid, mon_gm_behind, notify),
                "FsmReplan ignores obstacle on already-traversed behind segment"
            );
            ok &= check(collision_count == 0, "FsmReplan does not revoke for an obstacle behind");

            // x=2 m 的横墙封住全宽，前端无解；重试仍要复查尚未替换的旧轨迹。
            bool wall_ok = false;
            auto wall = make_grid_map_ptr(
                6.0,
                6.0,
                2.0,
                2.0,
                0.05,
                grid_map::OutOfBoundsPolicy::OCCUPIED,
                [](grid_map::RowMatrixXi& occ) { occ.row(160).setOnes(); },
                &wall_ok
            );
            ok &= check(wall_ok, "FsmReplan blocking wall map init");
            for (int attempt = 1; attempt <= 2; ++attempt) {
                const auto blocked = mon_fsm.plan(single_goal, st_mid, wall, notify);
                ok &= check(
                    !blocked && blocked.error() == replan::FsmReplan::PLANNING_FAILED && collision_count == attempt,
                    "FsmReplan notifies collision even on failed search and retry"
                );
            }
            ok &= check_plan_new(mon_fsm.plan(single_goal, st_mid, mon_gm, notify), "FsmReplan recovers with new path");
            ok &= check(collision_count == 2, "FsmReplan clear recovery emits no collision");

            // 前方路段 (2.025, 0.125) 出现净空 0.125m 障碍（0.06 < 0.125 < hard_clearance=0.20）：必须触发重规划
            bool ahead_ok = false;
            auto mon_gm_ahead = make_grid_map_ptr(
                6.0,
                6.0,
                2.0,
                2.0,
                0.05,
                grid_map::OutOfBoundsPolicy::OCCUPIED,
                [](grid_map::RowMatrixXi& occ) { occ(160, 42) = 1; },
                &ahead_ok
            );
            ok &= check(ahead_ok, "FsmReplan ahead obstacle map init");
            ok &= check_plan_new(
                mon_fsm.plan(single_goal, st_mid, mon_gm_ahead, notify),
                "FsmReplan replans when forward spline violates physical hard_clearance"
            );
            ok &= check(collision_count == 3, "FsmReplan revokes even when a detour succeeds");

            // 右边界 x=6，原目标仅距墙 1cm；外推到净空 0.35m 会超过 0.30m 到达半径。
            replan::FsmReplan near_wall_fsm(env.planner_cfg);
            const std::vector<utils::RobotState> edge_goal {make_robot_state(Eigen::Vector2d(5.99, 0.0))};
            bool stopped = false;
            const auto shifted = near_wall_fsm.plan(edge_goal, st_mid, mon_gm, [&]() { stopped = true; });
            ok &= check(!shifted && stopped, "FsmReplan rejects adjusted final outside arrival radius");
            replan::FsmReplan arrival(env.planner_cfg);
            auto coasting = st_goal;
            coasting.v.x() = 0.11;
            const auto waiting = arrival.plan(st_goal, coasting, mon_gm);
            ok &= check(
                waiting && waiting->path_state == replan::FsmReplan::RUNNING && waiting->remaining_goals == 1
                    && !waiting->is_new_trajectory,
                "FsmReplan coasting through final point must wait for stop"
            );
            ok &= check_plan_new(arrival.plan(st_goal, st_mid, mon_gm), "FsmReplan replans after overshoot");
            auto approaching = make_robot_state(Eigen::Vector2d(3.75, 0.0));
            approaching.v.x() = 0.6;
            const auto tail = arrival.plan(single_goal, approaching, mon_gm, notify);
            ok &= check(
                tail && tail->path_state == replan::FsmReplan::SUCCESSED && tail->remaining_goals == 1
                    && !tail->is_new_trajectory && tail->ma_spline_traj.success && collision_count == 3,
                "FsmReplan keeps the safe final spline while approaching inside the radius"
            );
            bool end_ok = false;
            auto blocked_end = make_grid_map_ptr(
                6.0,
                6.0,
                2.0,
                2.0,
                0.05,
                grid_map::OutOfBoundsPolicy::OCCUPIED,
                [](grid_map::RowMatrixXi& occ) { occ.row(200).setOnes(); },
                &end_ok
            );
            ok &= check(end_ok, "FsmReplan final wall map init");
            replan::FsmReplan occupied_goal(env.planner_cfg);
            utils::ManualClock goal_clock;
            goal_clock.setSec(1.);
            occupied_goal.set_clock(goal_clock.asClock());
            int waits = 0;
            auto stop_goal = [&]() { ++waits; };
            const auto no_goal = occupied_goal.plan(single_goal, st_mid, blocked_end, stop_goal);
            goal_clock.setSec(1.1);
            const auto still_blocked = occupied_goal.plan(single_goal, st_mid, blocked_end, stop_goal);
            ok &= check(!no_goal && !still_blocked && waits == 2, "occupied goal holds zero without false arrival");
            ok &= check_plan_new(
                occupied_goal.plan(single_goal, st_mid, mon_gm, stop_goal),
                "cleared goal resumes before retry backoff expires"
            );
            ma_map::MotionFrame parked_car;
            parked_car.count = 1;
            parked_car.targets[0].center = {4., 0.};
            parked_car.targets[0].radius = .25;
            const auto near_goal = make_robot_state({3., 0.});
            auto stopped_side = near_goal;
            for (int retry = 0; retry < 4; ++retry) {
                parked_car.received = 2. + .3 * retry;
                goal_clock.setSec(parked_car.received);
                const auto side = occupied_goal.plan(single_goal, near_goal, blocked_end, stop_goal, &parked_car);
                if (retry < 3) {
                    ok &= check(!side, "occupied goal waits before lateral yield");
                } else {
                    ok &= check(
                        side && side->remaining_goals == 1 && side->is_new_trajectory
                            && !side->planning_traj.optimized_path.empty()
                            && std::abs(side->planning_traj.optimized_path.back().y()) > .5,
                        "safe side step is not task completion"
                    );
                    if (side && !side->planning_traj.optimized_path.empty())
                        stopped_side = make_robot_state(side->planning_traj.optimized_path.back());
                }
            }
            // 首次侧让已经停稳，目标仍被占：必须能进入第二次有限尝试，不能永久监控已走完的轨迹。
            for (int retry = 0; retry < 4; ++retry) {
                parked_car.received = 6. + .3 * retry;
                goal_clock.setSec(parked_car.received);
                const auto next = occupied_goal.plan(single_goal, stopped_side, blocked_end, stop_goal, &parked_car);
                if (retry < 3) {
                    ok &= check(!next, "completed side step resumes occupied-goal backoff");
                } else {
                    ok &= check(
                        next && next->is_new_trajectory && next->remaining_goals == 1
                            && !next->planning_traj.optimized_path.empty()
                            && (next->planning_traj.optimized_path.back() - stopped_side.p.head<2>()).norm() > .5,
                        "persistent occupancy permits a second side step"
                    );
                    if (next && !next->planning_traj.optimized_path.empty())
                        stopped_side = make_robot_state(next->planning_traj.optimized_path.back());
                }
            }
            goal_clock.setSec(9.8);
            const auto glimpse = occupied_goal.plan(single_goal, stopped_side, mon_gm, stop_goal);
            ok &= check(glimpse && glimpse->is_new_trajectory, "a brief release still permits immediate approach");
            for (int retry = 0; retry < 5; ++retry) {
                parked_car.received = 10. + .3 * retry;
                goal_clock.setSec(parked_car.received);
                const int before = waits;
                const auto held = occupied_goal.plan(single_goal, stopped_side, blocked_end, stop_goal, &parked_car);
                ok &= check(!held && waits == before + 1, "no third side step while occupancy persists");
            }
            const auto released = occupied_goal.plan(single_goal, stopped_side, mon_gm, stop_goal);
            ok &= check(
                released && released->is_new_trajectory && !released->planning_traj.optimized_path.empty()
                    && (released->planning_traj.optimized_path.back() - st_goal.p.head<2>()).norm() < .1,
                "yielding vehicle replans to original goal as soon as it clears"
            );
            ok &= check(
                control::braking_blocked(*blocked_end, {3.4, 0}, {2., 0}, {0., 0}, .05, 3., .2)
                    && control::braking_blocked(*blocked_end, {3.4, 0}, {0., 0}, {2., 0}, .05, 3., .2)
                    && !control::braking_blocked(*blocked_end, {3.4, 0}, {0., 0}, {0., .5}, .05, 3., .2),
                "wall at x=4: measured slide and final command checked independently; parallel exit allowed"
            );
            const auto unsafe = arrival.plan(single_goal, approaching, blocked_end, notify);
            ok &= check(
                unsafe && unsafe->path_state == replan::FsmReplan::RUNNING && !unsafe->ma_spline_traj.success
                    && collision_count == 4,
                "FsmReplan revokes a blocked final spline inside the radius"
            );
            ok &= check_plan_new(arrival.plan(st_goal, st_mid, mon_gm), "FsmReplan recovers after final wall");
            auto past = approaching;
            past.p.x() = 4.05;
            const auto overshoot = arrival.plan(st_goal, past, mon_gm);
            ok &= check(
                overshoot && overshoot->path_state == replan::FsmReplan::RUNNING && !overshoot->ma_spline_traj.success,
                "FsmReplan stops instead of chasing the endpoint backwards"
            );
            ok &= check_plan_new(arrival.plan(st_goal, st_mid, mon_gm), "FsmReplan replaces exhausted final spline");
            coasting.v.x() = 0.1;
            const auto parked = arrival.plan(st_goal, coasting, mon_gm);
            ok &= check(parked && parked->remaining_goals == 0, "FsmReplan accepts exact stop speed threshold");
            ok &= check_plan_new(
                near_wall_fsm.plan(make_robot_state(Eigen::Vector2d(5.8, 0.0)), st_mid, mon_gm),
                "FsmReplan permits small final adjustment within radius"
            );

            // 反向刹车段计时跟随注入的 utils::ManualClock
            replan::FsmReplan preempt(env.planner_cfg);
            auto moving = st_mid;
            moving.rcv = true;
            moving.v << 1.2, 0.0, 0.0;
            preempt.reset_task();
            const auto reverse = preempt.plan(st_start, moving, mon_gm);
            ok &= check(
                reverse && reverse->ma_spline_traj.brake.duration > 0.0
                    && reverse->ma_spline_traj.brake.v0.isApprox(Eigen::Vector2d(1.2, 0.0)),
                "FsmReplan preserves measured velocity across task reset"
            );
            replan::FsmReplan brake_fsm(env.planner_cfg);
            mon_clk.setSec(20.0);
            brake_fsm.set_clock(mon_clk.asClock());
            const auto r_fwd = brake_fsm.plan(st_goal, st_start, mon_gm);
            const auto r_rev = brake_fsm.plan(st_start, moving, mon_gm);
            const bool has_brake = r_fwd.has_value() && r_rev.has_value() && r_rev->is_new_trajectory
                && r_rev->ma_spline_traj.brake.duration > 1e-3;
            ok &= check(has_brake, "FsmReplan generates reverse brake segment for clock test");
            if (has_brake) {
                ok &= check(
                    r_rev->ma_spline_traj.brake.acc.norm() <= env.planner_cfg.path_planning_params.max_acc + 1e-9,
                    "FsmReplan brake acceleration within planning limit"
                );
                const double half_brake = 0.5 * r_rev->ma_spline_traj.brake.duration;
                mon_clk.advanceSec(half_brake);
                const auto [bp, bv] = sample_xy_pos_vel(r_rev->ma_spline_traj, half_brake);
                (void)bv;
                ok &= check_plan_monitor(
                    brake_fsm.plan(st_start, make_robot_state(bp), mon_gm),
                    "FsmReplan tracks brake segment elapsed time via injected utils::Clock"
                );
            }
        }

        // 多点途经规划自检：中间不减速、锚点进度推进不触发重规划、绕障时间越过推进、滑动视野滚动延伸与非法输入拒收
        {
            bool wp_ok = false;
            auto wp_gm =
                make_grid_map_ptr(10.0, 10.0, 4.0, 4.0, 0.05, grid_map::OutOfBoundsPolicy::OCCUPIED, {}, &wp_ok);
            ok &= check(wp_ok, "Multi-waypoint open GridMap ESDF init");

            replan::FsmReplan wp_fsm(env.planner_cfg);
            utils::ManualClock wp_clk;
            wp_clk.setSec(100.0);
            wp_fsm.set_clock(wp_clk.asClock());

            const utils::RobotState wp_start = make_robot_state(Eigen::Vector2d(-8.0, 0.0));
            const std::vector<utils::RobotState> wp_goals = {
                make_robot_state(Eigen::Vector2d(-3.0, 0.0)),
                make_robot_state(Eigen::Vector2d(2.0, 2.0)),
                make_robot_state(Eigen::Vector2d(7.0, 2.0)),
            };

            // 非法空列表拒收
            ok &= check_plan_failed(
                wp_fsm.plan(std::vector<utils::RobotState> {}, wp_start, wp_gm),
                "FsmReplan rejects empty multi-waypoint goal list"
            );

            // 首次多点规划成功并产出非零中间点通过速度与时间锚点
            const auto r_wp0 = wp_fsm.plan(wp_goals, wp_start, wp_gm);
            ok &= check(
                r_wp0.has_value() && r_wp0->is_new_trajectory && r_wp0->ma_spline_traj.success
                    && r_wp0->remaining_goals == wp_goals.size() && !r_wp0->ma_spline_traj.via_anchor_times.empty(),
                "FsmReplan multi-waypoint initial plan succeeds with via anchors"
            );
            if (r_wp0.has_value() && !r_wp0->ma_spline_traj.via_anchor_times.empty()) {
                const double t_via0 = r_wp0->ma_spline_traj.via_anchor_times[0];
                const auto [p_via, v_via] = sample_xy_pos_vel(r_wp0->ma_spline_traj, t_via0);
                ok &= check(
                    v_via.norm() > 0.8
                        && (p_via - Eigen::Vector2d(-3.0, 0.0)).norm()
                            <= env.planner_cfg.replan_params.via_pass_radius + 0.25,
                    "FsmReplan multi-waypoint maintains non-zero speed through intermediate via point"
                );

                // 通过第一个途径点仅推进进度，不触发重规划
                wp_clk.advanceSec(t_via0 + 0.25);
                const auto [p_past, v_past] = sample_xy_pos_vel(r_wp0->ma_spline_traj, t_via0 + 0.25);
                (void)v_past;
                const auto r_wp1 = wp_fsm.plan(wp_goals, make_robot_state(p_past), wp_gm);
                ok &= check(
                    r_wp1.has_value() && !r_wp1->is_new_trajectory && r_wp1->active_goal_index >= 1
                        && r_wp1->remaining_goals == wp_goals.size() - r_wp1->active_goal_index,
                    "FsmReplan advances passed via point without triggering replan"
                );
                if (r_wp1.has_value()) {
                    // 失败重试/超时恢复请求强制新规划，且不得丢失多点已推进进度
                    wp_fsm.request_replan();
                    const auto r_wp_replanned = wp_fsm.plan(wp_goals, make_robot_state(p_past), wp_gm);
                    ok &= check(
                        r_wp_replanned.has_value() && r_wp_replanned->is_new_trajectory
                            && r_wp_replanned->ma_spline_traj.success
                            && r_wp_replanned->active_goal_index >= r_wp1->active_goal_index
                            && r_wp_replanned->remaining_goals <= wp_goals.size() - r_wp1->active_goal_index,
                        "FsmReplan forced replan on same multi-waypoint task preserves progress"
                    );
                    ok &= check_plan_monitor(
                        wp_fsm.plan(wp_goals, make_robot_state(p_past), wp_gm),
                        "FsmReplan multi-waypoint forced replan then monitoring"
                    );
                }

                // 仅通过中间点后抵达最终点才返回 remaining_goals == 0
                const auto r_wp_mid2 = wp_fsm.plan(wp_goals, wp_goals[1], wp_gm);
                const auto r_wp_done = wp_fsm.plan(wp_goals, wp_goals[2], wp_gm);
                ok &= check(
                    r_wp_mid2.has_value() && r_wp_done.has_value() && r_wp_done->remaining_goals == 0
                        && r_wp_done->path_state == replan::FsmReplan::PathState::SUCCESSED,
                    "FsmReplan finishes multi-waypoint mission at final goal"
                );

                // 新任务代次必须重置多点进度：重试不得跳过首个航点
                wp_fsm.reset_task();
                const auto r_wp_new_gen = wp_fsm.plan(wp_goals, wp_start, wp_gm);
                ok &= check(
                    r_wp_new_gen.has_value() && r_wp_new_gen->is_new_trajectory && r_wp_new_gen->ma_spline_traj.success
                        && r_wp_new_gen->active_goal_index == 0 && r_wp_new_gen->remaining_goals == wp_goals.size(),
                    "FsmReplan reset_task resets multi-waypoint progress for new generation retry"
                );
            }
        }
    }

    return ok;
}

// ---------------- 注册各模块 Benchmark ----------------

auto register_benchmarks(BenchEnv* env) -> void {
    const auto nq = static_cast<int64_t>(env->queries.size());

    // ---- GridMap ----
    benchmark::RegisterBenchmark("GridMap/UpdateESDF_WithWorkspace", [env](benchmark::State& st) {
        grid_map::GridMap::EsdfWorkspace ws;
        for (auto _: st) {
            const bool changed = env->grid_dst.overwriteMapAndUpdateEsdf(env->ma_occ_a, &ws);
            benchmark::DoNotOptimize(changed);
        }
        st.SetItemsProcessed(st.iterations());
    })->Unit(benchmark::kMillisecond);

    benchmark::RegisterBenchmark("GridMap/UpdateESDF_NoWorkspace", [env](benchmark::State& st) {
        for (auto _: st) {
            const bool changed = env->grid_dst.overwriteMapAndUpdateEsdf(env->ma_occ_a, nullptr);
            benchmark::DoNotOptimize(changed);
        }
        st.SetItemsProcessed(st.iterations());
    })->Unit(benchmark::kMillisecond);

    benchmark::RegisterBenchmark("GridMap/EqualsOccupancy_Unchanged", [env](benchmark::State& st) {
        for (auto _: st) {
            const bool same = env->grid_src.equalsOccupancy(env->ma_occ_a);
            benchmark::DoNotOptimize(same);
        }
        st.SetItemsProcessed(st.iterations());
    })->Unit(benchmark::kMicrosecond);

    benchmark::RegisterBenchmark("GridMap/CopyOccAndEsdf", [env](benchmark::State& st) {
        for (auto _: st) {
            const bool copied = env->grid_dst.copyOccAndEsdfFrom(env->grid_src);
            benchmark::DoNotOptimize(copied);
        }
        st.SetItemsProcessed(st.iterations());
    })->Unit(benchmark::kMicrosecond);

    // ---- MaMap ----
    benchmark::RegisterBenchmark("MaMap/PublishUnchanged", [env](benchmark::State& st) {
        env->ma_map->set_global_map(env->ma_occ_a);
        for (auto _: st) {
            env->ma_map->set_global_map(env->ma_occ_a);
            const auto snap = env->ma_map->get_grid_map();
            const uint64_t rev = snap->revision();
            benchmark::DoNotOptimize(rev);
        }
        st.SetItemsProcessed(st.iterations());
    })->Unit(benchmark::kMicrosecond);

    benchmark::RegisterBenchmark("MaMap/PublishChanged", [env](benchmark::State& st) {
        env->ma_map->set_global_map(env->ma_occ_a);
        size_t toggle = 0;
        for (auto _: st) {
            env->ma_map->set_global_map((toggle++ & 1U) == 0U ? env->ma_occ_b : env->ma_occ_a);
            const auto snap = env->ma_map->get_grid_map();
            const uint64_t rev = snap->revision();
            benchmark::DoNotOptimize(rev);
        }
        st.SetItemsProcessed(st.iterations());
    })->Unit(benchmark::kMillisecond);

    benchmark::RegisterBenchmark("MaMap/SetSemanticsPolygon", [env](benchmark::State& st) {
        env->ma_map->set_global_map(env->ma_occ_a);
        env->ma_map->set_semantics_polygon(env->sem_polygon, grid_map::GridMap::Semantics::NONE);
        size_t toggle = 0;
        for (auto _: st) {
            const auto sem =
                (toggle++ & 1U) == 0U ? grid_map::GridMap::Semantics::TUNNEL : grid_map::GridMap::Semantics::NONE;
            env->ma_map->set_semantics_polygon(env->sem_polygon, sem);
            const auto snap = env->ma_map->get_grid_map();
            const uint64_t rev = snap->revision();
            benchmark::DoNotOptimize(rev);
        }
        env->ma_map->set_semantics_polygon(env->sem_polygon, grid_map::GridMap::Semantics::NONE);
        st.SetItemsProcessed(st.iterations());
    })->Unit(benchmark::kMicrosecond);

    benchmark::RegisterBenchmark("MaMap/GetSnapshot", [env](benchmark::State& st) {
        env->ma_map->set_global_map(env->ma_occ_a);
        for (auto _: st) {
            const auto snap = env->ma_map->get_grid_map();
            const uint64_t rev = snap->revision();
            const size_t n = snap->esdfData().size();
            benchmark::DoNotOptimize(rev);
            benchmark::DoNotOptimize(n);
        }
        st.SetItemsProcessed(st.iterations());
    })->Unit(benchmark::kNanosecond);

    benchmark::RegisterBenchmark("MaMap/ConcurrentGetSnapshot", [env](benchmark::State& st) {
        env->ma_map->set_global_map(env->ma_occ_a);
        std::atomic<bool> stop {false};
        std::atomic<uint64_t> published {0};
        std::thread writer([&]() {
            size_t toggle = 0;
            while (!stop.load(std::memory_order_acquire)) {
                env->ma_map->set_global_map((toggle++ & 1U) == 0U ? env->ma_occ_b : env->ma_occ_a);
                published.fetch_add(1, std::memory_order_release);
            }
        });
        while (published.load(std::memory_order_acquire) == 0) {
            std::this_thread::yield();
        }

        for (auto _: st) {
            const auto snap = env->ma_map->get_grid_map();
            if (!snap) {
                st.SkipWithError("concurrent get_grid_map returned null");
                break;
            }
            const uint64_t rev = snap->revision();
            const size_t n = snap->esdfData().size();
            benchmark::DoNotOptimize(rev);
            benchmark::DoNotOptimize(n);
        }

        stop.store(true, std::memory_order_release);
        writer.join();
        st.SetItemsProcessed(st.iterations());
        st.counters["writer_publishes"] = static_cast<double>(published.load(std::memory_order_relaxed));
    })->Unit(benchmark::kNanosecond);

    // ---- PathPlanning ----
    benchmark::RegisterBenchmark("PathPlanning/AStar_CacheHit", [env, nq](benchmark::State& st) {
        path_planning::AStar astar;
        astar.set_safe_threshold(env->planner_cfg.path_planning_params.safe_threshold);
        // 预热缓存，稳定测量命中路径
        for (const auto& q: env->queries) {
            (void)astar.original_astar_search(*env->gm_a, q.start, q.goal, kTimeoutMs);
        }
        for (auto _: st) {
            for (const auto& q: env->queries) {
                auto path = astar.original_astar_search(*env->gm_a, q.start, q.goal, kTimeoutMs);
                benchmark::DoNotOptimize(path.data());
            }
        }
        st.SetItemsProcessed(st.iterations() * nq);
        st.counters["queries"] = static_cast<double>(nq);
    })->Unit(benchmark::kMillisecond);

    benchmark::RegisterBenchmark("PathPlanning/JPS_CacheHit", [env, nq](benchmark::State& st) {
        path_planning::JPS jps;
        jps.set_safe_threshold(env->planner_cfg.path_planning_params.safe_threshold);
        for (const auto& q: env->queries) {
            (void)jps.jps_search(*env->gm_a, q.start, q.goal, kTimeoutMs);
        }
        for (auto _: st) {
            for (const auto& q: env->queries) {
                auto path = jps.jps_search(*env->gm_a, q.start, q.goal, kTimeoutMs);
                benchmark::DoNotOptimize(path.data());
            }
        }
        st.SetItemsProcessed(st.iterations() * nq);
        st.counters["queries"] = static_cast<double>(nq);
    })->Unit(benchmark::kMillisecond);

    benchmark::RegisterBenchmark("PathPlanning/JPS_CacheRebuild", [env, nq](benchmark::State& st) {
        path_planning::JPS jps;
        jps.set_safe_threshold(env->planner_cfg.path_planning_params.safe_threshold);
        size_t toggle = 0;
        for (auto _: st) {
            for (const auto& q: env->queries) {
                const grid_map::GridMap& gm = (toggle++ & 1U) == 0U ? *env->gm_a : *env->gm_b;
                auto path = jps.jps_search(gm, q.start, q.goal, kTimeoutMs);
                benchmark::DoNotOptimize(path.data());
            }
        }
        st.SetItemsProcessed(st.iterations() * nq);
        st.counters["queries"] = static_cast<double>(nq);
    })->Unit(benchmark::kMillisecond);

    benchmark::RegisterBenchmark("PathPlanning/Frontend_JPS_PostProc", [env, nq](benchmark::State& st) {
        path_planning::PathPlanning frontend;
        frontend.set_param(env->planner_cfg.path_planning_params);
        frontend.set_use_jps(true);
        frontend.set_velocity(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
        for (auto _: st) {
            for (const auto& q: env->queries) {
                auto traj = frontend.path_planning(*env->gm_a, q.start, q.goal, 0.0, 0.0, kTimeoutMs);
                benchmark::DoNotOptimize(traj);
            }
        }
        st.SetItemsProcessed(st.iterations() * nq);
        st.counters["queries"] = static_cast<double>(nq);
    })->Unit(benchmark::kMillisecond);

    // ---- TrajOptimize ----
    benchmark::RegisterBenchmark("TrajOptimize/MaSpline_ScopedEsdf", [env, nq](benchmark::State& st) {
        ma_spline_opt::MaSplineTrajectoryOptimizer<minco_opt::GridMapESDF> opt;
        opt.set_config(env->planner_cfg.ma_spline_opt_params);
        for (auto _: st) {
            for (const auto& in: env->opt_inputs) {
                auto out = opt.optimize(in, *env->esdf);
                benchmark::DoNotOptimize(out.cost);
            }
        }
        st.SetItemsProcessed(st.iterations() * nq);
        st.counters["queries"] = static_cast<double>(nq);
    })->Unit(benchmark::kMillisecond);

    // ---- FsmReplan ----
    benchmark::RegisterBenchmark("FsmReplan/MonitorFastPath", [env](benchmark::State& st) {
        replan::FsmReplan fsm(env->planner_cfg);
        const auto init = fsm.plan(env->fsm_goal_a, env->fsm_start, env->gm_a);
        if (!init.has_value() || !init->is_new_trajectory) {
            st.SkipWithError("FsmReplan initial plan failed");
            return;
        }
        for (auto _: st) {
            const auto res = fsm.plan(env->fsm_goal_a, env->fsm_start, env->gm_a);
            if (!res.has_value() || res->is_new_trajectory) {
                st.SkipWithError("FsmReplan unexpectedly triggered replan on monitor path");
                break;
            }
            const int state_val = static_cast<int>(res->path_state);
            benchmark::DoNotOptimize(state_val);
        }
        st.SetItemsProcessed(st.iterations());
    })->Unit(benchmark::kMicrosecond);

    benchmark::RegisterBenchmark("FsmReplan/FullReplan", [env](benchmark::State& st) {
        replan::FsmReplan fsm(env->planner_cfg);
        size_t toggle = 0;
        for (auto _: st) {
            const utils::RobotState& goal = (toggle++ & 1U) == 0U ? env->fsm_goal_a : env->fsm_goal_b;
            const auto res = fsm.plan(goal, env->fsm_start, env->gm_a);
            if (!res.has_value() || !res->is_new_trajectory) {
                st.SkipWithError("FsmReplan full replan failed or skipped");
                break;
            }
            const double cost = res->ma_spline_traj.cost;
            benchmark::DoNotOptimize(cost);
        }
        st.SetItemsProcessed(st.iterations());
    })->Unit(benchmark::kMillisecond);

    // ---- Controller ----
    benchmark::RegisterBenchmark("Controller/Mpc_Solve", [env](benchmark::State& st) {
        control::Mpc<control::MaSplineTrajectoryInterface> mpc(env->mpc_param);
        mpc.set_trajectory(env->mpc_traj);
        size_t idx = 0;
        for (auto _: st) {
            const auto& sample = env->mpc_samples[idx % env->mpc_samples.size()];
            ++idx;
            control::InputVector u_cmd = control::InputVector::Zero();
            const bool solved = mpc.solve(sample.x0, sample.t_now, u_cmd);
            if (!solved) {
                st.SkipWithError("MPC solve failed");
                break;
            }
            benchmark::DoNotOptimize(u_cmd.data());
        }
        st.SetItemsProcessed(st.iterations());
    })->Unit(benchmark::kMicrosecond);

    // 两个动态约束槽，交替采样位置；计时含线性化、必要时二次参考，独立于历史空场基准。
    benchmark::RegisterBenchmark("Controller/DynamicTracking", [env](benchmark::State& st) {
        control::Mpc<control::MaSplineTrajectoryInterface> mpc(env->mpc_param);
        mpc.set_trajectory(env->mpc_traj);
        ma_map::MotionFrame frame;
        frame.count = 2;
        std::vector<control::StateVector> states;
        std::vector<control::InputVector> inputs;
        std::vector<double> us;
        us.reserve(10000);
        size_t idx = 0;
        for (auto _: st) {
            const auto& s = env->mpc_samples[idx++ % env->mpc_samples.size()];
            for (int i = 0; i < 2; ++i) {
                auto& car = frame.targets[i];
                car.center = s.x0.head<2>() + Eigen::Vector2d(.6, i ? .55 : -.55);
                car.velocity = {.15, i ? -.3 : .3};
                car.moving = true;
                car.radius = .2;
            }
            control::InputVector u;
            const auto start = std::chrono::steady_clock::now();
            if (!mpc.solve_tracking(s.x0, s.t_now, u, states, inputs, frame, 0., .2, *env->gm_a, true)) {
                st.SkipWithError("dynamic MPC solve failed");
                break;
            }
            us.push_back(std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start).count());
        }
        if (!us.empty()) {
            std::sort(us.begin(), us.end());
            st.counters["p99_us"] = us[static_cast<size_t>(std::ceil(us.size() * .99)) - 1];
        }
    })->Unit(benchmark::kMicrosecond);

    // ---- Perception (新感知后端 15k 点实测单帧延迟) ----
    benchmark::RegisterBenchmark("Perception/DynamicStvl_Update_15kPts", [env](benchmark::State& st) {
        const ma_map::SensorModel sm = make_mid360_sensor();
        ma_map::DynamicStvlLayer stvl;

        const auto snap = env->gm_a;
        const ma_map::StaticNavContext sctx {
            snap,
            std::make_shared<ma_map::StaticTerrainPrior>(make_flat_prior(snap->geometry(), 0.0f)),
            snap,
        };

        const Eigen::Vector3d p_base(6.0, 4.0, 0.0);
        const Eigen::Quaterniond q_base = Eigen::Quaterniond::Identity();
        const ma_map::SensorPose sp = sm.computePose(p_base, q_base);

        // 构造 15,000 点真实密度 Mid-360 帧（地面 + 周边结构 + 移动动态障碍物）
        std::vector<Eigen::Vector3d> pts;
        pts.reserve(15000);
        for (int i = 0; i < 15000; ++i) {
            const double az = (static_cast<double>(i % 360) * 3.14159265358979323846) / 180.0;
            const double r = 0.6 + 0.18 * static_cast<double>((i / 360) % 40);
            const double z = (i % 15 == 0) ? 0.35 : 0.01 * std::sin(static_cast<double>(i));
            pts.emplace_back(p_base.x() + r * std::cos(az), p_base.y() + r * std::sin(az), z);
        }

        double t_sim = 0.0;
        for (auto _: st) {
            t_sim += 0.1;
            const auto fr = stvl.update(pts, sp, q_base, sm, sctx, t_sim);
            benchmark::DoNotOptimize(fr.obstacle_cells.size());
        }
        st.SetItemsProcessed(st.iterations());
    })->Unit(benchmark::kMillisecond);

    benchmark::RegisterBenchmark(
        "Perception/ForegroundAndTracking_15kPts",
        [](benchmark::State& st) {
            const auto sensor = make_mid360_sensor();
            const Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
            const auto pose = sensor.computePose(Eigen::Vector3d::Zero(), q);
            ma_map::DynamicStvlLayer layer;
            ma_map::DynamicTracker tracker;
            std::vector<Eigen::Vector3f> hits;
            std::vector<Eigen::Vector3d> pts;
            pts.reserve(15000);
            for (int i = 0; i < 14600; ++i)
                pts.emplace_back(.6 + .03 * (i % 146), -2. + .04 * (i / 146), .0);
            std::vector<double> times;
            times.reserve(1000);
            int i = 0;
            for (auto _: st) {
                pts.resize(14600);
                const double t = 0.1 * ++i;
                for (int j = 0; j < 4; ++j)
                    for (int k = 0; k < 100; ++k)
                        pts.emplace_back(1. + .05 * (k % 10) + .5 * std::sin(t), -1.5 + j, .15 + .05 * (k / 10));
                const auto start = std::chrono::steady_clock::now();
                const auto frame = layer.update(pts, pose, q, sensor, {}, t, nullptr, nullptr, &hits);
                const auto tracks = tracker.update(hits, .05, t, t);
                const auto end = std::chrono::steady_clock::now();
                if (tracks.count != 4 || frame.obstacle_cells.empty()) {
                    st.SkipWithError("expected four clusters");
                    break;
                }
                times.push_back(std::chrono::duration<double, std::micro>(end - start).count());
            }
            if (!times.empty()) {
                std::sort(times.begin(), times.end());
                st.counters["pipeline_p99_us"] = times[static_cast<size_t>(std::ceil(.99 * times.size())) - 1];
            }
        }
    )
        ->Iterations(1000)
        ->Unit(benchmark::kMillisecond);

    benchmark::RegisterBenchmark("Perception/OnlineMapper_Integrate_15kPts", [](benchmark::State& st) {
        const ma_map::SensorModel sm = make_mid360_sensor();
        ma_map::OnlineTerrainMapper mapper;

        const Eigen::Quaterniond q_base = Eigen::Quaterniond::Identity();
        const ma_map::SensorPose sp = sm.computePose(Eigen::Vector3d::Zero(), q_base);
        const auto pts = make_ring_cloud(15000, 40, 0.18, 3.5, 0.02, 30);

        // 预热分配一次稀疏块，测稳态单帧集成 + 3D DDA 扫空 + 局部预览耗时
        (void)mapper.integrateFrame(pts, sp, q_base, sm, true);
        for (auto _: st) {
            const auto fr = mapper.integrateFrame(pts, sp, q_base, sm, true);
            benchmark::DoNotOptimize(fr);
        }
        st.SetItemsProcessed(st.iterations());
    })->Unit(benchmark::kMillisecond);

    auto shift_cloud = [](const std::vector<Eigen::Vector3d>& src,
                          std::vector<Eigen::Vector3d>& dst,
                          double ox,
                          double oy,
                          double oz = 0.0) {
        dst.resize(src.size());
        for (size_t i = 0; i < src.size(); ++i)
            dst[i] = Eigen::Vector3d(src[i].x() + ox, src[i].y() + oy, src[i].z() + oz);
    };

    benchmark::RegisterBenchmark(
        "Perception/OnlineMapper_Integrate_15kPts_Moving",
        [shift_cloud](benchmark::State& st) {
            const ma_map::SensorModel sm = make_mid360_sensor();
            ma_map::OnlineTerrainMapper mapper;

            const Eigen::Quaterniond q_base = Eigen::Quaterniond::Identity();
            const auto base_pts = make_ring_cloud(15000, 40, 0.18, 3.5, 0.02, 30);

            // 每帧移动 0.12m 并在边界内循环，保证持续触发新体素状态跳变、3D DDA 扫空与完整预览重建
            std::vector<Eigen::Vector3d> shifted_pts(base_pts.size());
            size_t step = 0;
            for (auto _: st) {
                const size_t cycle = step % 64;
                const double ox = static_cast<double>(cycle % 16) * 0.12;
                const double oy = static_cast<double>(cycle / 16) * 0.50;
                const ma_map::SensorPose sp = sm.computePose(Eigen::Vector3d(ox, oy, 0.0), q_base);
                shift_cloud(base_pts, shifted_pts, ox, oy, (step % 2 == 0) ? 0.0 : 0.008);
                const auto fr = mapper.integrateFrame(shifted_pts, sp, q_base, sm, true);
                benchmark::DoNotOptimize(fr);
                ++step;
            }
            st.SetItemsProcessed(st.iterations());
        }
    )->Unit(benchmark::kMillisecond);

    benchmark::RegisterBenchmark("Perception/OnlineMapper_BuildGlobalMap", [shift_cloud](benchmark::State& st) {
        const ma_map::SensorModel sm = make_mid360_sensor();
        ma_map::OnlineTerrainMapper mapper;

        const Eigen::Quaterniond q_base = Eigen::Quaterniond::Identity();
        const auto base_pts = make_ring_cloud(8000, 24, 0.15, 3.2, 0.03, 20);
        std::vector<Eigen::Vector3d> shifted_pts(base_pts.size());
        for (int gx = 0; gx < 5; ++gx) {
            for (int gy = 0; gy < 3; ++gy) {
                const double ox = static_cast<double>(gx) * 2.5;
                const double oy = static_cast<double>(gy) * 2.5;
                shift_cloud(base_pts, shifted_pts, ox, oy);
                integrate_frames(mapper, shifted_pts, sm.computePose({ox, oy, 0.0}, q_base), q_base, sm, 3);
            }
        }
        for (auto _: st) {
            const auto built = mapper.buildGlobalStaticMap();
            benchmark::DoNotOptimize(built);
        }
        st.SetItemsProcessed(st.iterations());
    })->Unit(benchmark::kMillisecond);
}

} // namespace

int main(int argc, char** argv) {
    // 提取自定义参数（不传给 Google Benchmark）
    bool sanity_only = false;
    std::vector<char*> gbench_argv;
    gbench_argv.reserve(static_cast<size_t>(argc));
    for (int i = 0; i < argc; ++i) {
        if (std::string(argv[i]) == "--sanity-only") {
            sanity_only = true;
        } else {
            gbench_argv.push_back(argv[i]);
        }
    }
    int gbench_argc = static_cast<int>(gbench_argv.size());

    // 静默内部日志，避免污染计时与 JSON 标准输出
    spdlog::set_level(spdlog::level::off);

    benchmark::Initialize(&gbench_argc, gbench_argv.data());
    if (benchmark::ReportUnrecognizedArguments(gbench_argc, gbench_argv.data())) {
        return 1;
    }

    BenchEnv env;
    try {
        env = build_env();
    } catch (const std::exception& e) {
        std::fprintf(stderr, "[BENCH INIT ERROR] %s\n", e.what());
        return 1;
    }

    if (!run_sanity_checks(env)) {
        std::fprintf(stderr, "[SANITY] FAILED: aborting before running benchmarks.\n");
        return 1;
    }
    std::fprintf(stderr, "[SANITY] PASS (GridMap, MaMap, PathPlanning, TrajOptimize, FsmReplan, Controller)\n");

    if (sanity_only) {
        return 0;
    }

    register_benchmarks(&env);
    const size_t matched = benchmark::RunSpecifiedBenchmarks();
    benchmark::Shutdown();
    if (matched == 0) {
        std::fprintf(stderr, "[BENCH ERROR] no benchmarks matched the filter\n");
        return 1;
    }
    return 0;
}
