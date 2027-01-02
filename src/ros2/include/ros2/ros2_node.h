#pragma once
#include "controller/execution_safety.hpp"
#include "config.hpp"

//planner

#include "map/ma_map.hpp"
//map

//controller
#include "controller/fold_guard.hpp"
#include "controller/input_gate.hpp"
#include "controller/mpc.h"
//nav
#include "controller/traj_interface.hpp"
#include "replan/fsm_replanner.h"
//#include "fsm/fsm.hpp"

//3rd
#include <Eigen/Core>
//log
#include <spdlog/spdlog.h>
//ros2

#include "utils/clock.hpp"
#include "utils/type_utils.hpp"

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <ma_task_interfaces/msg/result.hpp>
#include <ma_task_interfaces/msg/task.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/subscription.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp/timer.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/detail/int16__struct.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int16.hpp>
#include "ros2/misc/visualizer.hpp"
//std
#include <atomic>
#include <cstdint>
#include <optional>
#include <cstddef>
#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <vector>

namespace planner {

class CrossingGuard;

class GlobalPlanner2d {
private:
    Config config;
    rclcpp::Node::SharedPtr nh;
    std::string frame_id; // 来自 planner.yaml ros2.frame_id，构造时赋值
    // frame_id 不匹配逐条拒收，每个入口只告警一次。
    bool cloud_frame_warned_ = false;
    bool odom_frame_warned_ = false;
    bool map_odom_frame_warned_ = false;
    bool target_frame_warned_ = false;
    bool waypoints_frame_warned_ = false;
    bool clicked_frame_warned_ = false;
    double last_odom_invalid_warn_sec_ = -1e9;
    double last_map_odom_invalid_warn_sec_ = -1e9;
    // 地图回调组独占：时钟回拨代次隔离与建图 odom 就绪状态。
    uint64_t mapping_clock_generation_ = 0;
    bool mapping_odom_ready_ = false;

private:
    rclcpp::CallbackGroup::SharedPtr map_cb_group_;
    rclcpp::CallbackGroup::SharedPtr planner_cb_group_;
    rclcpp::CallbackGroup::SharedPtr control_cb_group_; // 控制器

    // 点选与保存由默认互斥组串行调度；MaMap 快照读写由内部锁保护。
    mutable std::shared_mutex map_mutex_;

    // 时间源：use_sim_time 时订阅 /clock 并注入 MaMap，否则使用 steady_clock。
    bool use_sim_time_ = false;
    utils::AtomicClockSource sim_clock_source_;
    utils::Clock clock_ = utils::Clock::steady();
    rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr sim_clock_sub_;
    // 串行化 /clock 写入与门控观测，避免连续回调交错漏检中途回拨。
    std::mutex sim_clock_mtx_;
    // 可选输入超时门控：内部读取注入时钟并输出原子快照，超时/时钟倒退/未收到时要求零速与新规划。
    control::InputGate input_gate_;
    control::ProgressGuard progress_guard_; // 控制组独占
    Eigen::Vector2d blind_axis_ = Eigen::Vector2d::Zero(); // 车体系，按雷达视场下界归一化，只在初始化时写入
    int dynamic_rejections_ = 0; // 控制组独占，仅连续拒绝同一活动轨迹时累计
    int detour_request_ = 0; // nav_task_mtx_ 保护，与 prediction_replan_ 同步消费

    // 跨回调组共享状态：current_pose/current_XYTheta 由 map 组（odom_callback）写，
    // planner/control 组只读取快照；锁仅在短拷贝期间持有。
    mutable std::mutex pose_mtx_;
    // 任务状态 goal_pose/nav_state/plan_start_time_sec_ 由 control 组（target_callback）
    // 与 planner 组（plan_omni）共享，同样只做短临界区保护。
    mutable std::mutex nav_task_mtx_;
    // 轨迹交接：planner 组写入不可变轨迹快照，control 组独占消费并更新 MPC / t_track_ / 急停状态。
    mutable std::mutex traj_handoff_mtx_;

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr map_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr target_sub_;
    using Task = ma_task_interfaces::msg::Task;
    using Result = ma_task_interfaces::msg::Result;
    // Simulation only. One writer, monotonically increasing IDs, metres in config.frame_id.
    // Cache the last acknowledgement under nav_task_mtx_ (including after completion).
    rclcpp::Subscription<Task>::SharedPtr task_sub_;
    rclcpp::Publisher<Result>::SharedPtr result_pub_;
    Result ack_;
    uint64_t last_request_id_ = 0; // control group only, includes rejected attempts
    void acknowledge_locked(uint8_t state);
    void task_callback(const Task& request);
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr waypoints_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr clickedPoint_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    // 可选：建图专用位姿（与点云同状态/同时间戳），控制仍用 odom_sub_。
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr map_odom_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr fold_feedback_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr clicked_region_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr tracks_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr fold_pub_;
    rclcpp::Publisher<std_msgs::msg::Int16>::SharedPtr nav_feedback_pub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_map_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_tunnel_regions_srv_;

    // rviz2 点选区域：名字 + 4 个点
    std::vector<geometry_msgs::msg::Point> clicked_points_;
    std::vector<std::string> clicked_region_names_;
    std::vector<std::vector<geometry_msgs::msg::Point>> clicked_region_polygons_;
    // 已生成的历史区域（MarkerArray 整体重发，历史区域保持显示）
    std::vector<visualization_msgs::msg::Marker> clicked_regions_;

    rclcpp::TimerBase::SharedPtr planner_timer_;
    rclcpp::TimerBase::SharedPtr controller_timer_;
    rclcpp::TimerBase::SharedPtr pub_viz_timer_;
    std::optional<utils::RobotState> current_pose = std::nullopt;
    std::vector<utils::RobotState> goal_poses_;
    std::optional<Eigen::Vector3d> current_XYTheta = std::nullopt;
    std::atomic<bool> mapInitialized;
    // 导航模式下静态先验图是否成功加载；失败时 map_callback 不得把 mapInitialized 置 true。
    bool static_map_loaded_ = false;
    bool static_map_missing_warned_ = false;
    Visualizer visualizer;

private:
    std::optional<Eigen::Vector3d> old_goal_pose_;
    std::vector<Eigen::Vector2d> old_waypoints_;
    //地图
    std::shared_ptr<ma_map::MaMap> ma_map_;
    std::shared_ptr<CrossingGuard> crossing_guard_;
    //重规划
    replan::FsmReplan fsm_replanner;
    std::optional<double> plan_start_time_sec_;
    std::optional<double> segment_start_time_sec_;
    size_t last_active_goal_idx_ = 0;
    uint64_t nav_task_gen_ = 0;
    uint64_t collision_epoch_ = 0; // nav_task_mtx_ 保护，碰撞立即作废正在计算的旧指令
    uint64_t control_collision_epoch_ = 0; // 控制组独占，上次已处理的碰撞代次
    bool prediction_replan_ = false; // nav_task_mtx_ 保护，控制组拒绝预测路径后由规划组消费
    uint64_t fsm_task_gen_ = 0; // 规划组已通知 FsmReplan 的任务代次（变化时重置任务缓存与多点进度）
    replan::FsmReplan::PathState nav_state;
    auto pub_nav_feedback() -> std_msgs::msg::Int16;
    //FSM fsm_;
    void fold_feedback_callback(const std_msgs::msg::Bool::SharedPtr& msg);
    void publish_fold_cmd_if_due(const control::FoldDecision& decision, double now_sec);
    // 地图组独占：同步时钟回拨代次；回拨后作废旧建图 odom 并要求本代次新 odom 就绪。
    void sync_mapping_clock_generation(uint64_t rollback_epoch);

    // 跨回调组状态快照接口：持锁只做拷贝，调用方在锁外使用快照。
    auto get_current_pose() const -> std::optional<utils::RobotState>;
    auto get_current_xytheta() const -> std::optional<Eigen::Vector3d>;
    void set_current_state(const utils::RobotState& pose, const Eigen::Vector3d& xytheta);
    auto is_nav_task_current(uint64_t expected_gen) const -> bool;
    // 结束当前导航任务（成功/失败共用）：仅当代际仍匹配时清空目标与计时、撤销待交接轨迹并发布 nav_feedback；
    // 失败时清除相同目标去重缓存以允许重试，成功时保留去重。
    void finish_nav_task(replan::FsmReplan::PathState state, uint64_t expected_gen);
    // 控制组独占：撤销活动轨迹及 MPC/急停跟踪状态，设置无新轨迹时发零速。
    void revoke_active_trajectory();
    // 调用方需持有 traj_handoff_mtx_：清空待交接快照并把当前交接序号标记为已处理。
    void clear_pending_handoff_locked();
    // 发布零速并清零上一帧 MPC 速度状态。
    void publish_zero_cmd(double pause_sec = .2);

private:
    control::Mpc<control::MaSplineTrajectoryInterface> mpc_;
    control::FoldGuard fold_guard_;
    std::shared_ptr<control::MaSplineTrajectoryInterface> pending_traj_;
    uint64_t pending_traj_gen_ = 0;
    uint64_t pending_traj_task_gen_ = 0; // 待交接轨迹所属任务代次
    uint64_t active_traj_gen_ = 0; // 控制组已处理的交接序号（接受/拒绝/撤销均推进）
    uint64_t active_traj_task_gen_ = 0; // 活动轨迹所属任务代次，0 表示无活动轨迹
    bool zero_cmd_required_ = false; // 任务结束/抢占/超时撤销后无新有效轨迹时持续发零速
    std::shared_ptr<control::MaSplineTrajectoryInterface> ma_traj_interface_;
    double t_track_ = 0.0;
    std::optional<double> last_fold_cmd_pub_sec_;
    double last_fold_warn_sec_ = -1e9;
    // 上次下发的全局系速度仅用于指令积分；MPC 速度状态来自里程计。
    double last_vx_world_cmd_ = 0.0;
    double last_vy_world_cmd_ = 0.0;
    bool has_last_mpc_cmd_ = false;
    // 上一次控制回调时刻：刹车段内按时间推进跟踪游标（double 秒，跟随注入时钟）
    std::optional<double> last_control_time_sec_;
    // 反向刹车距离不够时的急停截止时刻：之前一直发零速，之后跳过刹车段从样条起点跟踪
    std::optional<double> emergency_stop_until_sec_;
    bool awaiting_brake_stop_ = false; // 控制组独占：实测停稳后才允许进入反向样条
    // 可视化发布节流时刻（double 秒，跟随注入时钟）
    double last_pub_sec_ = -1.0;

public:
    explicit GlobalPlanner2d(rclcpp::Node::SharedPtr nh_, std::string params_path);
    inline auto get_num_threads()->int{
        return config.num_threads;
    }
    void map_callback(const sensor_msgs::msg::PointCloud2::SharedPtr& msg);
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr& msg);
    // 建图位姿回调：把 world->IMU 的后验位姿转换到 base 后送入地图。
    void map_odom_callback(const nav_msgs::msg::Odometry::SharedPtr& msg);
    void target_callback(const geometry_msgs::msg::PoseStamped::SharedPtr& msg, const Task* request = nullptr);
    void waypoints_callback(const nav_msgs::msg::Path::SharedPtr& msg);
    void clicked_point_callback(const geometry_msgs::msg::PointStamped::SharedPtr& msg);
    void planner_callback();
    void controller_callback();
    void plan_omni();
    void pub_callback();
    void load_global_map(const std::string& map_path);
    void save_global_map(const std::string& map_dir); // 目录路径，自动生成 .pgm + .yaml
    bool save_clicked_regions(const std::string& yaml_path, std::string* error_msg = nullptr);
    void load_clicked_regions(const std::string& yaml_path);
    void publish_clicked_regions();
};
} // namespace planner
