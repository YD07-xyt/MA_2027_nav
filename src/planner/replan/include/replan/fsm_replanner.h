#pragma once
#include "map/core/grid_map.hpp"
#include "map/perception/motion.hpp"
#include "traj_optimize/ma_spline_opt/optimizer_config.h"

#include "path_planning/post_processing.h"
#include "utils/clock.hpp"
#include "utils/expected.hpp"
#include "utils/type_utils.hpp"
#include <Eigen/Core>
#include <cstddef>
#include <functional>
#include <memory>
#include <vector>
namespace replan {
class FsmReplan {
public:
    //重规划触发参数
    struct ReplanParam {
        Eigen::Vector3d goal_deviation;
        //double replan_interval; // 路径最大年龄（s），超过则强制重规划
        double replan_lateral_dev; // 横向偏差阈值（m），机器人偏离参考路径超过则重规划
        double goal_reached_radius; // 最终点判定半径（m），有测速时还须合速度 <= 0.1 m/s，
        // 避免退化路径（A* 单点）与无意义的周期重规划
        // 后端执行轨迹（刹车段+样条）提交验收与监控态前向碰撞检测的统一硬净空（m），须 > 0（运行期夹紧至 <= safe_threshold）
        double hard_clearance = 0.20;
        double projection_search_resolution; ///< 投影点搜索时间分辨率 (s)，越小越精确但计算量越大
        // 反向重规划刹车段：常规减速度；空间不够时最多提到 brake_acc_max，仍不够则急停（发零速）
        double brake_acc = 6.0; ///< 常规刹车减速度 (m/s²)
        double brake_acc_max = 10.0; ///< 刹车减速度上限 (m/s²)，应 ≤ 底盘真实能力且 ≤ MPC u_max
        double start_oob_recover_dist = 0.3; ///< 导航模式下允许轻微越界起点沿虚拟墙向内恢复的最大距离 (m)
        // 多点途经导航参数（单点导航不生效）
        double via_pass_radius = 0.5; ///< 中间途径点通过判定半径 (m)，须 >= 0
        double via_opt_radius = 0.35; ///< 后端软球优化死区半径 (m)，运行期夹紧至 <= via_pass_radius
        double via_time_pass_hysteresis = 0.15; ///< 轨迹时间锚点越过判据的滞回时间 (s)，须 >= 0
        double via_min_spacing = 0.25; ///< 相邻冗余中间途径点自动合并间距 (m)，须 >= 0
        double horizon_length = 12.0; ///< 滑动规划视野长度 (m)；<= 0 表示不截断全量规划
        double horizon_replan_dist = 6.0; ///< 有后续未纳入点时触发滚动延伸的剩余弧长阈值 (m)
        int max_waypoints = 64; ///< 单次多点任务允许的最大航点数上限，须 >= 1
        double start_acc = 0.0; ///< 长直起步/低速转直的初始加速度 (m/s²)，亦限制起步请求，非负，0 关闭
    };
    struct PlannerConfig {
        ReplanParam replan_params;
        ma_spline_opt::MaSplineOptimizerConfig ma_spline_opt_params;
        path_planning::PathPostProcessing::PathPostProcessingParams path_planning_params;
    };
    //init 1
    FsmReplan();
    ~FsmReplan();
    FsmReplan(FsmReplan&&) noexcept;
    FsmReplan& operator=(FsmReplan&&) noexcept;
    FsmReplan(const FsmReplan&) = delete;
    FsmReplan& operator=(const FsmReplan&) = delete;
    // 构造或 set_param 后方可调用 plan；重复设置会更新规划器配置。
    auto set_param(const PlannerConfig& planner_config) -> void;
    // 注入时钟源（仿真/回放跟随 /clock，离线测试可注入 ManualClock；默认 steady_clock）。
    auto set_clock(utils::Clock clock) -> void;
    // 请求下一次 plan() 丢弃已提交轨迹缓存并强制完整重规划（仅用于同任务代次超时恢复/重试）。
    // 保留已确认目标与多点当前进度；若下次传入不同目标仍按新任务处理。由调用 plan() 的线程调用。
    // 同任务无进展时 detour=1/2 依次优先尝试左右局部引导，先停车再尝试；0 为普通重规划。
    auto request_replan(int detour = 0) -> void;
    // 开始新任务代次：清空轨迹缓存、目标缓存与多点进度并回到 IDLE，下一次 plan() 完整重新规划。
    // 不修改配置与时钟；由调用 plan() 的线程调用。
    auto reset_task() -> void;

    //init 2
    explicit FsmReplan(const PlannerConfig& planner_config);

public:
    // 对外导航/规划结果状态（供 ROS2 编排层判断交接与发布 nav_feedback）
    enum PathState {
        SUCCESSED, // 可执行新轨迹或继续跟踪安全轨迹（含半径内末段）；仅 remaining_goals == 0 表示到达
        FAILED, // 导航任务失败（当前主要由 ROS2 外层 20s 任务超时置位）
        RUNNING, // ROS 任务执行/重试中；plan 返回此状态表示已进最终半径，需停车等待实测停稳
        IDLE, // 初始空闲态，尚未收到目标或尚未生成有效轨迹
    };

private:
    struct ResultPath {
        path_planning::PathPostProcessing::Trajectory planning_traj;
        ma_spline_opt::MAsplineOutput ma_spline_traj;
        PathState path_state = PathState::IDLE;
        // true 表示这次返回的是新规划的轨迹
        bool is_new_trajectory = false;
        // 多点任务进度：当前待通过工作点索引，以及含最终点在内的剩余目标数（到达最终点时为 0）
        size_t active_goal_index = 0;
        size_t remaining_goals = 0;
    };

public:
    // 单次 plan() 失败的错误原因（失败不覆盖已提交轨迹，内部转入 RETRY_PENDING）
    enum PathError {
        PLANNING_FAILED, // 地图快照为空，或前端路径搜索失败（含反向刹车后从刹停点二次搜索失败）
        MINCO_OPT_FIALED, // 后端样条轨迹优化失败（保留历史枚举拼写）
    };
    using path = tl::expected<ResultPath, PathError>;
    // 两种目标共用：current_pose.rcv 为 true 时 v.xy 是实测全局速度 (m/s)，否则沿用参考热启动。
    // 接收不可变地图快照；grid_map 为空时返回 PLANNING_FAILED，不改变内部状态与已提交轨迹。
    // 失败只返回单次错误，已提交的轨迹保持不变。
    auto plan(
        const utils::RobotState& goal_pose,
        const utils::RobotState& current_pose,
        grid_map::GridMap::ConstPtr grid_map
    ) -> path;

    // 多点途经规划：按序高速通过中间途径点（不减速），仅在最终点 goals.back() 刹停。
    // 中间途径点通过仅推进内部进度，不触发重规划；goals 为空、超过 max_waypoints、含非有限坐标
    // 或在导航模式越界时返回 PLANNING_FAILED，且不改变已提交轨迹与旧任务进度。
    auto plan(
        const std::vector<utils::RobotState>& goals,
        const utils::RobotState& current_pose,
        grid_map::GridMap::ConstPtr grid_map
    ) -> path;

    // 剩余轨迹违反地图硬净空或最终目标被推出到达范围时，搜索前同步通知撤销执行权（包括失败重试）。
    // 仅在本次调用内借用，回调不得重入规划器；安全的窗口延伸不通知。缓存及错误返回同上。
    // motion 可选，借用同地图坐标系、同注入时钟的跟踪快照。过期不外推；近端冲突立即撤销。
    // 制动窗口外的预测交叉优先连续换轨，失败仍通知停车；控制侧必须独立复核实际制动风险。
    // 低速绕行中直达恢复时可尝试缩短路线，尝试失败且旧轨迹仍安全则返回监控结果。
    // 末段动态占点时可提交临时横移让行轨迹；remaining_goals 仍包含原目标，解除后重规划。
    // 同任务重试保留让行次数；reset_task 清空。计时使用 set_clock 注入的时钟（秒）。
    auto plan(
        const std::vector<utils::RobotState>& goals,
        const utils::RobotState& current_pose,
        grid_map::GridMap::ConstPtr grid_map,
        const std::function<void()>& on_collision,
        const ma_map::MotionFrame* motion = nullptr
    ) -> path;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};
} // namespace replan
