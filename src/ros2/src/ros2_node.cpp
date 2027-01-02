#include "ros2/ros2_node.h"
#include "crossing_guard.hpp"
#include <fstream>
#include "map/core/grid_map.hpp"
#include "controller/mpc.h"
#include "replan/fsm_replanner.h"
#include "utils/logger.hpp"
#include "utils/type_utils.hpp"
#include <Eigen/Geometry>
#include <Eigen/src/Core/Matrix.h>
#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <exception>
#include <filesystem>
#include <limits>
#include <memory>
#include <optional>
#include <spdlog/spdlog.h>
#include <span>
#include <stdexcept>
#include <std_msgs/msg/detail/bool__struct.hpp>
#include <std_msgs/msg/detail/int16__struct.hpp>
#include <string>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <vector>
#include <yaml-cpp/yaml.h>

namespace planner {

namespace {

    template<typename T>
    auto copy_locked(std::mutex& mtx, const T& value) -> T {
        std::lock_guard<std::mutex> lock(mtx);
        return value;
    }

    template<typename StampT>
    auto stamp_to_sec(const StampT& stamp) -> double {
        return (stamp.sec != 0 || stamp.nanosec != 0) ? rclcpp::Time(stamp).seconds()
                                                      : std::numeric_limits<double>::quiet_NaN();
    }

    // 节点不做 TF 转换。每帧都校验，告警只发一次，空 frame 不能当作已知全局坐标。
    auto accepts_frame(bool& warned, const std::string& topic, const std::string& msg_frame, const std::string& expect)
        -> bool {
        if (!msg_frame.empty() && msg_frame == expect) return true;
        if (warned) return false;
        warned = true;
        logger::warn(
            logger::ros2,
            "Reject {} frame_id '{}', expected '{}'; no TF transform is applied",
            topic,
            msg_frame,
            expect
        );
        return false;
    }

    auto
    set_trigger_response(const std_srvs::srv::Trigger::Response::SharedPtr& res, bool ok, std::string message) -> void {
        res->success = ok;
        res->message = std::move(message);
    }

    auto log_saved_map(const ma_map::SaveReport& saved) -> void {
        logger::info(
            logger::ros2,
            "Saved global map {}x{} (res={:.3f}, origin=({:.2f},{:.2f}), occ={}, free={}, unk={}) -> {}",
            saved.saved_geometry.voxel_num.y(),
            saved.saved_geometry.voxel_num.x(),
            saved.saved_geometry.resolution,
            saved.saved_geometry.origin.x(),
            saved.saved_geometry.origin.y(),
            saved.occupied_count,
            saved.free_count,
            saved.unknown_count,
            saved.pgm_path
        );
    }

    auto make_nav_feedback_msg(replan::FsmReplan::PathState state) -> std_msgs::msg::Int16 {
        std_msgs::msg::Int16 msg;
        switch (state) {
            case replan::FsmReplan::PathState::IDLE:
                msg.data = 0;
                logger::info(logger::ros2, "nav_feedback:msg:IDLE");
                break;
            case replan::FsmReplan::PathState::RUNNING:
                msg.data = 1;
                //logger::info(logger::ros2, "nav_feedback:msg:RUNNING");
                break;
            case replan::FsmReplan::PathState::FAILED:
                msg.data = 2;
                logger::info(logger::ros2, "nav_feedback:msg:FAILED");
                break;
            case replan::FsmReplan::PathState::SUCCESSED:
                logger::info(logger::ros2, "nav_feedback:msg:SUCCESSED");
                msg.data = 3;
                break;
        }
        return msg;
    }

    auto compute_nav_deadline(
        double seg_start,
        const std::optional<double>& plan_start,
        size_t goal_count,
        const Config& cfg
    ) -> double {
        double deadline = seg_start + cfg.nav_segment_timeout_sec;
        if (goal_count > 1 && cfg.nav_total_timeout_sec > 0.0 && plan_start.has_value()) {
            deadline = std::min(deadline, plan_start.value() + cfg.nav_total_timeout_sec);
        }
        return deadline;
    }

    auto is_twist_valid(const geometry_msgs::msg::Twist& t, double limit = 20.0) -> bool {
        auto ok = [limit](double v) { return std::isfinite(v) && std::abs(v) <= limit; };
        return ok(t.linear.x) && ok(t.linear.y) && ok(t.angular.z);
    }

    auto pose_to_goal_state(const geometry_msgs::msg::Pose& pose, const Eigen::Vector2d& xy) -> utils::RobotState {
        utils::RobotState st {};
        st.p = Eigen::Vector3d(xy.x(), xy.y(), 1.0);
        st.yaw = std::atan2(pose.orientation.z, pose.orientation.w) * 2.0;
        return st;
    }

    auto validate_goals_in_map(
        ma_map::MaMap& ma_map,
        bool mapping_model,
        std::span<const Eigen::Vector2d> goals_xy,
        const char* label
    ) -> bool {
        if (mapping_model) {
            // 建图模式：允许对图外目标按块扩图（受 max_map_size 约束）；超出上限则拒收。
            for (size_t i = 0; i < goals_xy.size(); ++i) {
                if (!ma_map.ensure_covers(goals_xy[i])) {
                    logger::warn(
                        logger::ros2,
                        "Reject {}: pose[{}] ({:.2f}, {:.2f}) outside mapping max_map_size",
                        label,
                        i,
                        goals_xy[i].x(),
                        goals_xy[i].y()
                    );
                    return false;
                }
            }
            return true;
        }
        // 导航模式：严格在已加载静态图内，图外目标直接拒收且保留当前在途任务。
        const auto snap = ma_map.get_grid_map();
        if (!snap) {
            logger::warn(logger::ros2, "Reject {}: navigation map snapshot unavailable", label);
            return false;
        }
        for (size_t i = 0; i < goals_xy.size(); ++i) {
            if (!snap->isInsideMap(goals_xy[i])) {
                logger::warn(
                    logger::ros2,
                    "Reject {}: pose[{}] ({:.2f}, {:.2f}) outside loaded navigation map bounds",
                    label,
                    i,
                    goals_xy[i].x(),
                    goals_xy[i].y()
                );
                return false;
            }
        }
        return true;
    }

    // /lio/odom 为 world->IMU 的后验状态；建图用的 base 位姿需去掉 IMU 相对 base 的外参：
    // T_w_base = T_w_imu * inverse(T_base_imu)，参数 [x,y,z,roll,pitch,yaw] 单位 m/deg。
    auto build_T_base_imu(const Eigen::Matrix<double, 6, 1>& p) -> Eigen::Isometry3d {
        static constexpr double kDegToRad = M_PI / 180.0;
        Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
        T.linear() = (Eigen::AngleAxisd(p(5) * kDegToRad, Eigen::Vector3d::UnitZ())
                      * Eigen::AngleAxisd(p(4) * kDegToRad, Eigen::Vector3d::UnitY())
                      * Eigen::AngleAxisd(p(3) * kDegToRad, Eigen::Vector3d::UnitX()))
                         .toRotationMatrix();
        T.translation() = p.head<3>();
        return T;
    }

    auto to_eigen_polygon(const std::vector<geometry_msgs::msg::Point>& polygon) -> std::vector<Eigen::Vector2d> {
        std::vector<Eigen::Vector2d> eigen_polygon;
        eigen_polygon.reserve(polygon.size());
        for (const auto& p: polygon) {
            eigen_polygon.emplace_back(p.x, p.y);
        }
        return eigen_polygon;
    }

    auto make_region_marker(
        const rclcpp::Time& stamp,
        const std::string& frame_id,
        int id,
        const std::vector<geometry_msgs::msg::Point>& polygon
    ) -> visualization_msgs::msg::Marker {
        visualization_msgs::msg::Marker region;
        region.header.stamp = stamp;
        region.header.frame_id = frame_id;
        region.ns = "clicked_region";
        region.id = id;
        region.type = visualization_msgs::msg::Marker::LINE_STRIP;
        region.action = visualization_msgs::msg::Marker::ADD;
        region.pose.orientation.w = 1.0;
        region.scale.x = 0.05;
        region.color.r = 0.0;
        region.color.g = 1.0;
        region.color.b = 0.0;
        region.color.a = 1.0;
        region.points.reserve(polygon.size() + 1);
        for (const auto& p: polygon) {
            region.points.push_back(p);
        }
        region.points.push_back(polygon.front());
        return region;
    }

    auto motion_markers(const ma_map::MotionFrame& frame, const std_msgs::msg::Header& header)
        -> visualization_msgs::msg::MarkerArray {
        using Marker = visualization_msgs::msg::Marker;
        visualization_msgs::msg::MarkerArray result;
        result.markers.reserve(1 + frame.count * 6);
        auto& clear = result.markers.emplace_back();
        clear.header = header;
        clear.action = Marker::DELETEALL;
        for (int i = 0; i < frame.count; ++i) {
            const auto& t = frame.targets[i];
            Marker m;
            m.header = header;
            m.ns = "cluster";
            m.id = t.id;
            m.lifetime = rclcpp::Duration::from_seconds(0.2);
            m.pose.orientation.w = 1.;
            m.pose.position.x = t.center.x();
            m.pose.position.y = t.center.y();
            m.pose.position.z = 0.18;
            m.type = Marker::CYLINDER;
            m.scale.x = m.scale.y = 2 * t.radius;
            m.scale.z = 0.30;
            m.color.a = 0.5f;
            m.color.b = 1.f;
            m.color.g = t.missed > 0 ? 0.2f : 1.f;
            result.markers.push_back(m);
            if (!t.moving) continue;
            auto arrow = m;
            arrow.ns = "velocity";
            arrow.type = Marker::ARROW;
            arrow.points = {m.pose.position, m.pose.position};
            arrow.pose.position = {};
            arrow.points[1].x += t.velocity.x();
            arrow.points[1].y += t.velocity.y();
            arrow.scale.x = 0.025;
            arrow.scale.y = arrow.scale.z = 0.06;
            arrow.color.a = 1.f;
            result.markers.push_back(arrow);
            auto label = m;
            label.type = Marker::TEXT_VIEW_FACING;
            label.ns = "id";
            label.text = std::to_string(t.id);
            label.pose.position.z = 0.5;
            label.scale.z = 0.14;
            result.markers.push_back(label);
            for (int ms: {300, 600, 1000}) {
                const double dt = ms * 0.001;
                if (dt + t.missed > frame.horizon) continue;
                m.ns = "risk_" + std::to_string(ms);
                m.pose.position.x = t.center.x() + dt * t.velocity.x();
                m.pose.position.y = t.center.y() + dt * t.velocity.y();
                m.scale.x = m.scale.y = 2 * t.envelope(dt);
                m.scale.z = 0.03;
                m.color.r = 1.f;
                m.color.g = 0.3f;
                m.color.b = 0.f;
                m.color.a = 0.28f;
                result.markers.push_back(m);
            }
        }
        return result;
    }

    auto fail_with_error(const std::string& reason, std::string* error_msg) -> bool {
        logger::error(logger::ros2, "{}", reason);
        if (error_msg != nullptr) {
            *error_msg = reason;
        }
        return false;
    }

} // namespace

GlobalPlanner2d::GlobalPlanner2d(rclcpp::Node::SharedPtr nh_, std::string params_path):
    config(params_path),
    nh(nh_),
    frame_id(config.frame_id),
    mapInitialized(false),
    visualizer(nh_),
    //fsm_(config.fsm_config),
    ma_map_(std::make_shared<ma_map::MaMap>(config.map_params_path)),
    nav_state(replan::FsmReplan::PathState::IDLE),
    mpc_(config.mpc_params),
    fold_guard_(config.fold_params) {
    auto& brake = config.planner_config.replan_params;
    const double brake_limit = std::min(config.mpc_params.u_max.minCoeff(), -config.mpc_params.u_min.maxCoeff());
    if (!(brake_limit > 0.0)) {
        throw std::invalid_argument("MPC acceleration bounds must allow braking along both axes");
    }
    brake.brake_acc = std::min(brake.brake_acc, brake_limit);
    brake.brake_acc_max = std::min(brake.brake_acc_max, brake_limit);
    fsm_replanner.set_param(config.planner_config);
    const auto sensor = ma_map_->get_config();
    const double lower = sensor.perception_fov_min_elev_deg - sensor.perception_fov_margin_deg;
    if (lower < 0. && lower > -90.) {
        Eigen::Matrix<double, 6, 1> extrinsics;
        extrinsics << sensor.perception_t_base_lidar, sensor.perception_rpy_deg;
        blind_axis_ = build_T_base_imu(extrinsics).linear().col(2).head<2>() / std::sin(lower * M_PI / 180.);
    }

    // 时间源：use_sim_time=true 时全程跟随 /clock（仿真/回放）；false 使用 steady_clock（真机）。
    if (!nh->has_parameter("use_sim_time")) {
        nh->declare_parameter<bool>("use_sim_time", false);
    }
    nh->get_parameter("use_sim_time", use_sim_time_);
    if (use_sim_time_) {
        clock_ = sim_clock_source_.asClock();
    } else {
        clock_ = utils::Clock::steady();
    }
    ma_map_->set_clock(clock_);
    fsm_replanner.set_clock(clock_);
    input_gate_.set_clock(clock_);
    input_gate_.configure(config.control_odom_timeout_sec, config.cloud_timeout_sec);
    if (use_sim_time_) {
        // 订阅在时钟与门控初始化后创建；回调内串行写入并立即观测，保证中间回拨不被后续前跳掩盖。
        sim_clock_sub_ = nh->create_subscription<rosgraph_msgs::msg::Clock>(
            "/clock",
            rclcpp::ClockQoS(),
            [this](const rosgraph_msgs::msg::Clock::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(sim_clock_mtx_);
                sim_clock_source_.storeNs(rclcpp::Time(msg->clock).nanoseconds());
                (void)input_gate_.observe_clock();
            }
        );
        logger::info(logger::ros2, "use_sim_time=true, clock follows /clock");
    }

    map_cb_group_ = nh->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    planner_cb_group_ = nh->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    control_cb_group_ = nh->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    // 2. 订阅者配置选项
    rclcpp::SubscriptionOptions opts_map;
    opts_map.callback_group = map_cb_group_;
    rclcpp::SubscriptionOptions opts_odom;
    opts_odom.callback_group = map_cb_group_; // 里程计/建图位姿也更新地图，放入地图组避免同时写
    rclcpp::SubscriptionOptions opts_target;
    opts_target.callback_group = control_cb_group_; // 目标点很轻量，放控制组

    // 3. 创建订阅者（绑定回调组）
    map_sub_ = nh->create_subscription<sensor_msgs::msg::PointCloud2>(
        config.map_topic_name,
        rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) { GlobalPlanner2d::map_callback(msg); },
        opts_map
    );

    odom_sub_ = nh->create_subscription<nav_msgs::msg::Odometry>(
        config.odom_topic_name,
        rclcpp::QoS(10),
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) { GlobalPlanner2d::odom_callback(msg); },
        opts_odom
    );

    // 建图位姿可选走独立话题（如 /lio/odom：与 cloud 同一后验状态/时间戳）；控制仍用 odom_topic_name。
    if (!config.map_odom_topic_name.empty()) {
        map_odom_sub_ = nh->create_subscription<nav_msgs::msg::Odometry>(
            config.map_odom_topic_name,
            rclcpp::QoS(10),
            [this](const nav_msgs::msg::Odometry::SharedPtr msg) { GlobalPlanner2d::map_odom_callback(msg); },
            opts_odom
        );
    }
    logger::info(
        logger::ros2,
        "map odom topic: {} (control odom topic: {})",
        config.map_odom_topic_name.empty() ? config.odom_topic_name : config.map_odom_topic_name,
        config.odom_topic_name
    );

    const auto episode = nh->declare_parameter<int64_t>("task_episode", 0);
    if (episode < 0 || episode > UINT32_MAX || (episode && !use_sim_time_)) {
        throw std::invalid_argument("task_episode requires a simulation uint32 episode");
    }
    if (episode) {
        ack_.episode_id = static_cast<uint32_t>(episode);
        result_pub_ = nh->create_publisher<Result>("/ma_nav/result", 10);
        task_sub_ = nh->create_subscription<Task>(
            "/ma_nav/task",
            rclcpp::QoS(10),
            [this](const Task& request) { task_callback(request); },
            opts_target
        );
    } else {
        target_sub_ = nh->create_subscription<geometry_msgs::msg::PoseStamped>(
            config.target_topic_name,
            rclcpp::QoS(10),
            [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) { target_callback(msg); },
            opts_target
        );
        waypoints_sub_ = nh->create_subscription<nav_msgs::msg::Path>(
            config.waypoints_topic_name,
            rclcpp::QoS(10),
            [this](const nav_msgs::msg::Path::SharedPtr msg) { waypoints_callback(msg); },
            opts_target
        );
    }
    fold_feedback_sub_ = nh->create_subscription<std_msgs::msg::Bool>(
        config.fold_feedback_topic_name,
        rclcpp::QoS(10),
        [this](const std_msgs::msg::Bool::SharedPtr msg) { fold_feedback_callback(msg); },
        opts_target
    );

    // 4. 定时器（同样绑定回调组）
    planner_timer_ = nh->create_wall_timer(
        std::chrono::milliseconds(33),
        [this]() { planner_callback(); },
        planner_cb_group_ // 规划器独立组
    );

    controller_timer_ = nh->create_wall_timer(
        std::chrono::milliseconds(10),
        [this]() { controller_callback(); },
        control_cb_group_ // 控制器独立组
    );

    pub_viz_timer_ = nh->create_wall_timer(
        std::chrono::milliseconds(100),
        [this]() { pub_callback(); },
        map_cb_group_ // 可视化与地图/里程计同组串行，与控制组可并行调度
    );

    // 接收 rviz2 "Publish Point" 工具点选的点（geometry_msgs/PointStamped，默认 /clicked_point），
    // 每 4 个点连成一个封闭四边形区域并发布到 /ma_nav/clicked_regions 可视化
    clickedPoint_sub_ = nh->create_subscription<geometry_msgs::msg::PointStamped>(
        config.clickedPoint_topic_name,
        rclcpp::QoS(10),
        [this](const geometry_msgs::msg::PointStamped::SharedPtr msg) { clicked_point_callback(msg); }
    );
    cmd_vel_pub_ = nh->create_publisher<geometry_msgs::msg::Twist>(config.cmd_vel_name, 10);
    clicked_region_pub_ = nh->create_publisher<visualization_msgs::msg::MarkerArray>("/ma_nav/clicked_regions", 10);
    fold_pub_ = nh->create_publisher<std_msgs::msg::Bool>(config.fold_cmd_topic_name, 10);
    nav_feedback_pub_ = nh->create_publisher<std_msgs::msg::Int16>("/ma_nav/nav_feedback", 10);
    logger::info(
        logger::ros2,
        "fold topics: cmd={}, feedback={}",
        config.fold_cmd_topic_name,
        config.fold_feedback_topic_name
    );

    // 保存/加载全局地图的 ROS2 服务
    save_map_srv_ = nh->create_service<std_srvs::srv::Trigger>(
        config.save_map_srv_topic,
        [this](const std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr res) {
            auto saved = ma_map_->save_explored_map(config.save_global_map_path);
            if (saved) {
                log_saved_map(*saved);
                set_trigger_response(res, true, "Global map saved to " + saved->pgm_path);
            } else {
                logger::error(logger::ros2, "Failed to save global map: {}", saved.error());
                set_trigger_response(res, false, saved.error());
            }
        }
    );
    save_tunnel_regions_srv_ = nh->create_service<std_srvs::srv::Trigger>(
        config.save_tunnel_regions_srv_topic,
        [this](const std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr res) {
            std::string err;
            if (save_clicked_regions(config.tunnel_regions_path, &err)) {
                set_trigger_response(res, true, "Tunnel regions saved to " + config.tunnel_regions_path);
            } else {
                set_trigger_response(
                    res,
                    false,
                    err.empty() ? ("Failed to save tunnel regions: " + config.tunnel_regions_path) : err
                );
            }
        }
    );
    ma_map_->set_mapping_model(config.mapping_model);
    if (!config.mapping_model) {
        crossing_guard_ = std::make_shared<CrossingGuard>();
        tracks_pub_ = nh->create_publisher<visualization_msgs::msg::MarkerArray>("/ma_nav/dynamic_tracks", 1);
        load_global_map(config.global_map_path);
        load_clicked_regions(config.tunnel_regions_path);
    }
}

auto GlobalPlanner2d::get_current_pose() const -> std::optional<utils::RobotState> {
    return copy_locked(pose_mtx_, current_pose);
}

auto GlobalPlanner2d::get_current_xytheta() const -> std::optional<Eigen::Vector3d> {
    return copy_locked(pose_mtx_, current_XYTheta);
}

void GlobalPlanner2d::set_current_state(const utils::RobotState& pose, const Eigen::Vector3d& xytheta) {
    std::lock_guard<std::mutex> lock(pose_mtx_);
    current_pose = pose;
    current_XYTheta = xytheta;
}

auto GlobalPlanner2d::is_nav_task_current(uint64_t expected_gen) const -> bool {
    std::lock_guard<std::mutex> lock(nav_task_mtx_);
    return nav_task_gen_ == expected_gen && !goal_poses_.empty();
}

void GlobalPlanner2d::finish_nav_task(replan::FsmReplan::PathState state, uint64_t expected_gen) {
    {
        std::lock_guard<std::mutex> lock(nav_task_mtx_);
        if (nav_task_gen_ != expected_gen) {
            return;
        }
        nav_state = state;
        goal_poses_.clear();
        plan_start_time_sec_.reset();
        segment_start_time_sec_.reset();
        last_active_goal_idx_ = 0;
        if (state == replan::FsmReplan::PathState::FAILED) {
            // 失败允许上层重发相同目标重试；成功保留去重缓存。
            old_goal_pose_.reset();
            old_waypoints_.clear();
        }
        {
            std::lock_guard<std::mutex> traj_lock(traj_handoff_mtx_);
            clear_pending_handoff_locked();
        }
        // 持锁构建并发布终态反馈，确保终态先于新任务接收被发布。
        cmd_vel_pub_->publish(geometry_msgs::msg::Twist {});
        const auto terminal_msg = make_nav_feedback_msg(state);
        nav_feedback_pub_->publish(terminal_msg);
        if (result_pub_) {
            // Planner timeouts and generic failures do not establish route blockage.
            acknowledge_locked(state == replan::FsmReplan::PathState::SUCCESSED ? Result::SUCCESS : Result::FAILED);
        }
    }
}

void GlobalPlanner2d::revoke_active_trajectory() {
    ma_traj_interface_.reset();
    mpc_.set_trajectory(std::shared_ptr<control::MaSplineTrajectoryInterface> {});
    active_traj_task_gen_ = 0;
    t_track_ = 0.0;
    emergency_stop_until_sec_.reset();
    awaiting_brake_stop_ = false;
    zero_cmd_required_ = true;
}

void GlobalPlanner2d::clear_pending_handoff_locked() {
    pending_traj_.reset();
    pending_traj_task_gen_ = 0;
    active_traj_gen_ = pending_traj_gen_;
}

void GlobalPlanner2d::publish_zero_cmd(double pause_sec) {
    progress_guard_.pause(pause_sec);
    geometry_msgs::msg::Twist zero;
    cmd_vel_pub_->publish(zero);
    last_vx_world_cmd_ = 0.0;
    last_vy_world_cmd_ = 0.0;
    has_last_mpc_cmd_ = true;
}

void GlobalPlanner2d::sync_mapping_clock_generation(uint64_t rollback_epoch) {
    if (rollback_epoch == mapping_clock_generation_) {
        return;
    }
    mapping_clock_generation_ = rollback_epoch;
    if (crossing_guard_) crossing_guard_->reset();
    mapping_odom_ready_ = false;
    ma_map_->invalidate_odom();
}

void GlobalPlanner2d::fold_feedback_callback(const std_msgs::msg::Bool::SharedPtr& msg) {
    fold_guard_.on_feedback(msg->data, clock_.nowSec());
}

void GlobalPlanner2d::publish_fold_cmd_if_due(const control::FoldDecision& decision, double now_sec) {
    const double period = 1.0 / std::max(config.fold_params.cmd_pub_rate, 1e-3);
    const bool heartbeat_due = !last_fold_cmd_pub_sec_.has_value() || now_sec < last_fold_cmd_pub_sec_.value()
        || (now_sec - last_fold_cmd_pub_sec_.value()) >= period;
    if (decision.cmd_changed || heartbeat_due) {
        std_msgs::msg::Bool fold_msg;
        fold_msg.data = decision.fold_cmd;
        fold_pub_->publish(fold_msg);
        last_fold_cmd_pub_sec_ = now_sec;
        if (decision.cmd_changed) {
            logger::info(
                logger::ros2,
                "云台折叠指令切换: {} (confirmed_folded={}, feedback_stale={}, gate_active={})",
                decision.fold_cmd ? "FOLD" : "UNFOLD",
                decision.confirmed_folded,
                decision.feedback_stale,
                decision.gate_active
            );
        }
    }
}

void GlobalPlanner2d::controller_callback() {
    const int last_rejections = std::exchange(dynamic_rejections_, 0);
    const double now_sec = clock_.nowSec();
    std::optional<Eigen::Vector3d> current_xytheta;
    std::optional<utils::RobotState> current_pose_snapshot;
    {
        std::lock_guard<std::mutex> lock(pose_mtx_);
        current_xytheta = current_XYTheta;
        current_pose_snapshot = current_pose;
    }
    if (!current_xytheta.has_value() || !current_pose_snapshot.has_value()) {
        const auto gate_snapshot = input_gate_.snapshot();
        // 无位姿时仍维持折叠电平心跳；任务零速锁存或输入失效时发布零速。
        const auto fold_decision = fold_guard_.update(nullptr, nullptr, 0.0, Eigen::Vector2d::Zero(), now_sec);
        publish_fold_cmd_if_due(fold_decision, now_sec);
        if (!gate_snapshot.fresh || gate_snapshot.recovery_required || zero_cmd_required_) {
            publish_zero_cmd();
        }
        return;
    }

    const Eigen::Vector2d pos(current_xytheta->x(), current_xytheta->y());

    // 1. 在 nav -> traj -> gate 同一临界区内捕获快照并处理轨迹交接，
    //    与规划组提交/清恢复锁存互斥，避免旧 recovery 快照误清刚交接的新轨迹。
    control::InputSnapshot gate_snapshot;
    uint64_t task_gen = 0;
    uint64_t collision_epoch = 0;
    std::shared_ptr<control::MaSplineTrajectoryInterface> incoming_traj;
    uint64_t incoming_task_gen = 0;
    bool has_incoming = false;
    {
        std::lock_guard<std::mutex> nav_lock(nav_task_mtx_);
        std::lock_guard<std::mutex> traj_lock(traj_handoff_mtx_);
        gate_snapshot = input_gate_.snapshot();
        task_gen = goal_poses_.empty() ? 0 : nav_task_gen_;
        collision_epoch = collision_epoch_;
        if (!gate_snapshot.fresh || gate_snapshot.recovery_required) {
            // 超时/恢复待新规划期间撤销待交接轨迹，禁止旧轨迹重新送入。
            clear_pending_handoff_locked();
        } else if (pending_traj_gen_ != active_traj_gen_) {
            incoming_traj = pending_traj_;
            incoming_task_gen = pending_traj_task_gen_;
            active_traj_gen_ = pending_traj_gen_;
            pending_traj_.reset();
            pending_traj_task_gen_ = 0;
            has_incoming = true;
        }
    }
    const bool inputs_fresh = gate_snapshot.fresh;
    const bool need_new_plan = gate_snapshot.recovery_required;
    const uint64_t gate_epoch = gate_snapshot.stale_epoch;

    if (collision_epoch != control_collision_epoch_) {
        // 即使新轨迹在两次控制之间已到达，也先丢弃急停前的跟踪状态。
        control_collision_epoch_ = collision_epoch;
        revoke_active_trajectory();
        last_vx_world_cmd_ = last_vy_world_cmd_ = 0.0;
        has_last_mpc_cmd_ = true;
    }
    if (has_incoming) {
        const bool accept = inputs_fresh && !need_new_plan && task_gen != 0 && incoming_task_gen == task_gen
            && incoming_traj && incoming_traj->valid();
        if (accept) {
            ma_traj_interface_ = std::move(incoming_traj);
            active_traj_task_gen_ = incoming_task_gen;
            mpc_.set_trajectory(ma_traj_interface_);
            t_track_ = ma_traj_interface_->nearest_time(pos);
            awaiting_brake_stop_ = awaiting_brake_stop_ || ma_traj_interface_->brake_duration() > 0.0;
            if (ma_traj_interface_->brake_emergency()) {
                const auto brake_ms = static_cast<int64_t>(ma_traj_interface_->brake_duration() * 1000.0);
                emergency_stop_until_sec_ = gate_snapshot.now_sec + static_cast<double>(brake_ms) * 1e-3;
                logger::warn(logger::ros2, "brake distance not enough, emergency stop {} ms", brake_ms);
            } else {
                emergency_stop_until_sec_.reset();
            }
            zero_cmd_required_ = false;
        } else if (task_gen != 0 && incoming_task_gen == task_gen) {
            // 当前任务的新轨迹无效：撤销活动轨迹并要求零速，等待后续有效规划。
            revoke_active_trajectory();
        }
    }

    // 任务结束/抢占/输入失效时撤销活动旧轨迹，避免继续跟踪或发布旧速度。
    if (ma_traj_interface_) {
        const bool active_valid = ma_traj_interface_->valid();
        const bool active_current = (task_gen != 0 && active_traj_task_gen_ == task_gen);
        if (!active_valid || !active_current || !inputs_fresh || need_new_plan) {
            revoke_active_trajectory();
        }
    }

    const bool has_valid_traj = ma_traj_interface_ && ma_traj_interface_->valid();

    // 2. 更新急停状态与轨迹跟踪游标（保证 FoldGuard 读取到与本周期一致的 t_track_）
    bool in_emergency_stop = false;
    if (has_valid_traj && emergency_stop_until_sec_.has_value()) {
        if (gate_snapshot.now_sec < emergency_stop_until_sec_.value()) {
            in_emergency_stop = true;
        } else {
            // 急停结束：跳过刹车段，从样条上离机器人最近的点开始跟踪
            emergency_stop_until_sec_.reset();
            t_track_ = ma_traj_interface_->nearest_time_from(pos, ma_traj_interface_->brake_duration());
        }
    }

    const double dt_ctrl =
        last_control_time_sec_.has_value() ? std::clamp(now_sec - last_control_time_sec_.value(), 0.0, 0.05) : 0.0;
    last_control_time_sec_ = now_sec;
    if (has_valid_traj && awaiting_brake_stop_ && !in_emergency_stop) {
        if (current_pose_snapshot->v.head<2>().norm() <= 0.1) {
            awaiting_brake_stop_ = false;
            t_track_ = ma_traj_interface_->nearest_time_from(pos, ma_traj_interface_->brake_duration());
        } else if (t_track_ + dt_ctrl >= ma_traj_interface_->brake_duration()) {
            in_emergency_stop = true;
        }
    }
    if (has_valid_traj && !in_emergency_stop) {
        // 刹车段内按时间推进游标（反向样条与刹车段位置重合，按位置搜索会卡在刹停点附近）；之后按位置更新
        if (t_track_ < ma_traj_interface_->brake_duration()) {
            t_track_ += dt_ctrl;
        } else {
            t_track_ = ma_traj_interface_->update_track_time(pos, t_track_);
        }
    }

    // 3. 闭环云台折叠状态机与虚拟门禁（无轨迹/急停/撤销期间照常运行，保障电平心跳、出洞抬升与洞口锁定）
    const auto fold_map = ma_map_->get_grid_map();
    const auto fold_decision =
        fold_guard_.update(fold_map.get(), has_valid_traj ? ma_traj_interface_.get() : nullptr, t_track_, pos, now_sec);
    publish_fold_cmd_if_due(fold_decision, now_sec);

    const auto warn_fold_gate_throttled = [&]() {
        if (now_sec < last_fold_warn_sec_ || (now_sec - last_fold_warn_sec_) >= 1.0) {
            last_fold_warn_sec_ = now_sec;
            logger::warn(
                logger::ros2,
                "云台门禁限速/停靠等待: feedback_stale={}, fold_timeout={}, max_speed={:.2f} m/s",
                fold_decision.feedback_stale,
                fold_decision.fold_timeout,
                fold_decision.max_speed
            );
        }
    };
    if (fold_decision.fold_timeout || (fold_decision.gate_active && fold_decision.feedback_stale)) {
        warn_fold_gate_throttled();
    }

    const bool zero_required =
        !inputs_fresh || zero_cmd_required_ || (task_gen != 0 && (!has_valid_traj || need_new_plan));
    if (!has_valid_traj) {
        if (zero_required) {
            publish_zero_cmd(inputs_fresh && !need_new_plan ? dt_ctrl : .2);
        }
        return;
    }

    // 急停或门禁硬截停（身处禁入区未到位 / 已抵达停车缓冲边界）：直接发零速（不经过 MPC）
    if (in_emergency_stop || (fold_decision.gate_active && fold_decision.max_speed <= 1e-6)) {
        if (!in_emergency_stop) {
            warn_fold_gate_throttled();
        }
        publish_zero_cmd();
        return;
    }

    // 异常出口复核：任务/输入失效时撤销轨迹；任何无法生成安全指令的出口都发零速。
    auto abort_command = [&]() {
        bool still_allowed = false;
        {
            std::lock_guard<std::mutex> nav_lock(nav_task_mtx_);
            const auto commit_snapshot = input_gate_.snapshot();
            still_allowed = !goal_poses_.empty() && nav_task_gen_ == task_gen && active_traj_task_gen_ == task_gen
                && collision_epoch_ == collision_epoch && ma_traj_interface_ && ma_traj_interface_->valid()
                && commit_snapshot.fresh && !commit_snapshot.recovery_required
                && commit_snapshot.stale_epoch == gate_epoch;
        }
        if (!still_allowed) {
            revoke_active_trajectory();
        }
        publish_zero_cmd();
    };

    const double t_now = t_track_;

    // yaw 只用于速度坐标变换
    const double yaw = current_xytheta->z();
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);

    // z-localization body_odometry 和 Super-LIO base_odom 的线速度均已在全局系。
    // 仅夹紧求解输入，保留实际运动状态供制动和到达判断。
    const auto& bounds = config.mpc_params;
    control::StateVector x0;
    x0.head<2>() = pos;
    x0.tail<2>() = current_pose_snapshot->v.head<2>().cwiseMax(bounds.x_min.tail<2>()).cwiseMin(bounds.x_max.tail<2>());

    control::InputVector u_cmd;
    std::vector<control::StateVector> predicted_states;
    std::vector<control::InputVector> predicted_inputs;

    const auto& planner = config.planner_config;
    const double margin = std::min(planner.replan_params.hard_clearance, planner.path_planning_params.safe_threshold);
    const auto read_now = [this]() { return clock_.nowSec(); };
    const auto reference_map = ma_map_->get_grid_map();
    const auto forecast = crossing_guard_ ? crossing_guard_->snapshot(read_now) : ma_map::MotionFrame {};
    const bool refine = !awaiting_brake_stop_ && !fold_decision.gate_active && !fold_decision.fold_cmd;
    if (!reference_map
        || !mpc_.solve_tracking(
            x0,
            t_now,
            u_cmd,
            predicted_states,
            predicted_inputs,
            forecast,
            read_now(),
            margin,
            *reference_map,
            refine
        ))
    {
        // 调试时打印 x0，确认是不是速度导致 infeasible
        logger::warn(logger::ros2, "MPC solve failed, x0=[{:.3f}, {:.3f}, {:.3f}, {:.3f}]", x0(0), x0(1), x0(2), x0(3));
        abort_command();
        return;
    }

    // 控制输出按实际周期限制变化量，暂停/回拨时不累加。
    if (predicted_states.size() < 2) {
        abort_command();
        return;
    }

    const auto execution_map = ma_map_->get_grid_map();
    auto stop_and_replan = [&](int detour = 0) {
        {
            std::lock_guard<std::mutex> nav_lock(nav_task_mtx_);
            if (nav_task_gen_ == task_gen && !goal_poses_.empty() && collision_epoch_ == collision_epoch) {
                std::lock_guard<std::mutex> traj_lock(traj_handoff_mtx_);
                // 计算期间已交接的新轨迹须在下一拍独立验收，旧轨迹的拒绝不能撤销它。
                if (pending_traj_gen_ == active_traj_gen_) {
                    prediction_replan_ = true;
                    if (detour) detour_request_ = detour;
                    clear_pending_handoff_locked();
                }
            }
        }
        revoke_active_trajectory();
        publish_zero_cmd(dt_ctrl);
    };
    if (!execution_map || control::prediction_blocked(*execution_map, predicted_states, margin)) {
        stop_and_replan();
        return;
    }

    std::array<Eigen::Vector2d, 2> corners;
    const auto dynamic = crossing_guard_ ? crossing_guard_->snapshot(read_now, &corners) : ma_map::MotionFrame {};
    const double check_time = read_now();
    const auto& limits = planner.path_planning_params;
    const Eigen::Vector2d measured = current_pose_snapshot->v.head<2>();
    const double decel = std::min({limits.max_acc, bounds.u_max.minCoeff(), -bounds.u_min.maxCoeff()});
    const double dynamic_gap = control::minimum_gap(dynamic, predicted_states, bounds.dt, check_time, margin);
    if (dynamic_gap <= 0) {
        const int rejected = has_incoming ? 1 : last_rejections + 1;
        if (rejected >= 3
            || control::
                braking_conflict(dynamic, pos, measured, Eigen::Vector2d::Zero(), bounds.dt, decel, check_time, margin))
        {
            stop_and_replan();
        } else {
            dynamic_rejections_ = rejected;
            publish_zero_cmd(dt_ctrl);
        }
        return;
    }

    // 指令积分以实际下发值为起点，不将底盘打滑、测速跳变直接叠加到指令。
    const Eigen::Vector2d previous =
        has_last_mpc_cmd_ ? Eigen::Vector2d(last_vx_world_cmd_, last_vy_world_cmd_) : Eigen::Vector2d(x0.tail<2>());
    const double band = limits.safe_threshold - margin;
    const double caution = dynamic_gap < band ? 1. - dynamic_gap / band : 0.;
    double launch = 0.;
    if (planner.replan_params.start_acc > 0. && t_now < .4 && ma_traj_interface_->duration() - t_now > 1.
        && ma_traj_interface_->brake_duration() == 0. && !fold_decision.fold_cmd && !fold_decision.gate_active
        && !awaiting_brake_stop_ && caution == 0. && execution_map->getDistance(pos) > limits.safe_threshold + margin)
    {
        // 低速起步前几步尚未形成明显的速度方向，取前 0.4 s 内的预测末速验证方向。
        const size_t lookahead = std::clamp(.4 / bounds.dt, 1., static_cast<double>(predicted_states.size() - 1));
        const auto& ahead = predicted_states[lookahead];
        control::TrajectoryTypes::ReferencePoint end;
        const Eigen::Vector2d direction = ahead.tail<2>().normalized();
        if (ma_traj_interface_->sample(ma_traj_interface_->duration(), end) && (end.state.head<2>() - pos).norm() >= 1.
            && !execution_map->isCollision(pos + .3 * direction, limits.safe_threshold))
        {
            launch = control::launch_request(
                u_cmd,
                ahead.tail<2>(),
                measured,
                planner.replan_params.start_acc,
                limits.max_acc
            );
        }
    }
    const Eigen::Vector2d blind = Eigen::Rotation2Dd(yaw) * blind_axis_;
    if (crossing_guard_ && !awaiting_brake_stop_ && !fold_decision.gate_active && launch == 0.) {
        control::limit_corner_closing(
            u_cmd,
            previous,
            pos,
            blind,
            dynamic,
            check_time,
            dt_ctrl,
            decel,
            limits.safe_threshold,
            corners
        );
    }
    // 折叠期间按实际周期收敛到隧道巡航速度；未确认反馈的停车门禁仍有最终否决权。
    const double cruise = fold_decision.fold_cmd ? std::min(1.5, limits.max_vel) : limits.max_vel;
    if (fold_decision.fold_cmd && previous.norm() > cruise && !awaiting_brake_stop_) {
        const Eigen::Vector2d along = previous.normalized();
        u_cmd -= std::max(0., u_cmd.dot(along) + decel) * along;
    }
    Eigen::Vector2d vel_world = control::limited_velocity(
        bounds,
        previous,
        measured,
        u_cmd,
        dt_ctrl,
        limits.max_acc,
        std::min(limits.max_vel, std::max(cruise, previous.norm())),
        caution,
        awaiting_brake_stop_,
        launch
    );
    if (blind_axis_.squaredNorm() > 1. && !awaiting_brake_stop_) {
        const bool confined =
            vel_world.dot(blind) > vel_world.norm()
            && std::any_of(predicted_states.begin(), predicted_states.end(), [&](const auto& state) {
                   return execution_map->getDistance(state.template head<2>()) < 2. * limits.safe_threshold;
               });
        const bool clear_axis = confined && crossing_guard_ && caution == 0. && !corners[0].allFinite()
            && !corners[1].allFinite() && !fold_decision.fold_cmd
            && (pos - predicted_states.back().head<2>()).norm() > .6
            && execution_map->getDistance(pos + .5 * previous) > limits.safe_threshold;
        control::limit_blind_approach(vel_world, previous, blind, decel, limits.safe_threshold, confined, clear_axis);
    }
    if (control::FoldGuard::apply_velocity_gate(vel_world, fold_decision)) {
        warn_fold_gate_throttled();
    }
    // 门禁、合量限制后的实际速度与 MPC 预测可能不同，复核一个预测步及实测速度的制动包络。
    if (control::braking_blocked(*execution_map, pos, measured, vel_world, bounds.dt, decel, margin)) {
        stop_and_replan();
        return;
    }
    if (dynamic.count
        && control::braking_conflict(dynamic, pos, measured, vel_world, bounds.dt, decel, check_time, margin))
    {
        stop_and_replan();
        return;
    }
    const double drive = fold_decision.gate_active || awaiting_brake_stop_ ? 0.0 : vel_world.norm();
    const int retry = progress_guard_.update(task_gen, pos, drive, dt_ctrl);
    if (retry) {
        if (retry <= 2) stop_and_replan(retry);
        else publish_zero_cmd();
        return;
    }
    last_vx_world_cmd_ = vel_world.x();
    last_vy_world_cmd_ = vel_world.y();
    has_last_mpc_cmd_ = true;

    // world -> body 输出
    geometry_msgs::msg::Twist twist;
    twist.linear.x = c * vel_world.x() + s * vel_world.y();
    twist.linear.y = -s * vel_world.x() + c * vel_world.y();
    twist.angular.z = 0.0; // 不控制 yaw

    // 异常保护
    if (!is_twist_valid(twist)) {
        logger::warn(logger::ros2, "x:{},y:{},w:{}", twist.linear.x, twist.linear.y, twist.angular.z);
        abort_command();
        return;
    }

    // 发布前在同一锁内用一次原子快照复核任务代次、轨迹有效性、输入新鲜度与预期 epoch。
    bool publish_allowed = false;
    {
        std::lock_guard<std::mutex> nav_lock(nav_task_mtx_);
        const auto commit_snapshot = input_gate_.snapshot();
        publish_allowed = !goal_poses_.empty() && nav_task_gen_ == task_gen && active_traj_task_gen_ == task_gen
            && collision_epoch_ == collision_epoch && ma_traj_interface_ && ma_traj_interface_->valid()
            && commit_snapshot.fresh && !commit_snapshot.recovery_required && commit_snapshot.stale_epoch == gate_epoch;
        if (publish_allowed) {
            cmd_vel_pub_->publish(twist);
        }
    }
    if (!publish_allowed) {
        revoke_active_trajectory();
        publish_zero_cmd();
    }
}

void GlobalPlanner2d::planner_callback() {
    GlobalPlanner2d::plan_omni();
}
void GlobalPlanner2d::plan_omni() {
    // 在读取位姿与地图前捕获一次原子输入快照（新鲜度/恢复锁存/epoch/回拨补偿时钟）。
    const auto input_snapshot = input_gate_.snapshot();
    const double now = input_snapshot.now_sec;
    std::vector<utils::RobotState> goals_snapshot;
    uint64_t task_gen = 0;
    size_t active_idx_before = 0;
    bool force_replan = false;
    int detour = 0;
    double deadline = 0.0;
    {
        std::lock_guard<std::mutex> lock(nav_task_mtx_);
        if (goal_poses_.empty()) {
            logger::debug(logger::ros2, "no goal");
            return;
        }
        goals_snapshot = goal_poses_;
        force_replan = prediction_replan_;
        detour = std::exchange(detour_request_, 0);
        prediction_replan_ = false;
        task_gen = nav_task_gen_;
        active_idx_before = last_active_goal_idx_;
        if (!plan_start_time_sec_.has_value()) {
            plan_start_time_sec_ = now;
        }
        if (!segment_start_time_sec_.has_value()) {
            segment_start_time_sec_ = now;
        }
        deadline =
            compute_nav_deadline(segment_start_time_sec_.value(), plan_start_time_sec_, goals_snapshot.size(), config);
    }
    if (task_gen != fsm_task_gen_) {
        // 新任务代次：重置 FsmReplan 任务缓存与多点进度；只有同代次恢复才保留进度。
        fsm_replanner.reset_task();
        fsm_task_gen_ = task_gen;
    } else if (force_replan) {
        fsm_replanner.request_replan(detour);
    }
    // 任务计时不因输入超时/缺位姿中断；到截止时间仍按失败收尾。
    if (now >= deadline) {
        logger::warn(logger::ros2, "navigation task exceeded timeout -> nav:failed");
        finish_nav_task(replan::FsmReplan::PathState::FAILED, task_gen);
        return;
    }

    if (!input_snapshot.fresh) {
        // 超时或未收到有效输入：禁止规划与旧轨迹交接；作废 Fsm 缓存，恢复后必须重新规划。
        fsm_replanner.request_replan();
        {
            std::lock_guard<std::mutex> traj_lock(traj_handoff_mtx_);
            clear_pending_handoff_locked();
        }
        return;
    }

    const auto current_pose_snapshot = get_current_pose();
    if (!current_pose_snapshot.has_value()) {
        logger::debug(logger::ros2, "no current_pose");
        return;
    }

    // 本次规划全程使用同一份地图快照（双缓冲），地图线程的更新不会改写它。
    const auto plan_map = ma_map_->get_grid_map();
    if (input_snapshot.recovery_required) {
        // 恢复待新规划：丢弃旧缓存确保本次产生新轨迹，而不是仅监控旧结果。
        fsm_replanner.request_replan();
    }
    const uint64_t expected_epoch = input_snapshot.stale_epoch;
    // 同步碰撞通知与半径内停车兜底可能发生在同一次 plan 中，只撤销一次。
    bool execution_stopped = false;
    const auto stop_execution = [this, task_gen, &execution_stopped]() {
        if (execution_stopped) return;
        std::lock_guard<std::mutex> nav_lock(nav_task_mtx_);
        if (nav_task_gen_ != task_gen || goal_poses_.empty()) {
            return;
        }
        {
            std::lock_guard<std::mutex> traj_lock(traj_handoff_mtx_);
            clear_pending_handoff_locked();
        }
        ++collision_epoch_;
        execution_stopped = true;
        // 与非零指令的最终提交串行；不等搜索返回，也不跨组修改 MPC 和速度历史。
        cmd_vel_pub_->publish(geometry_msgs::msg::Twist {});
    };
    const auto motion =
        crossing_guard_ ? crossing_guard_->snapshot([this]() { return clock_.nowSec(); }) : ma_map::MotionFrame {};
    auto result = fsm_replanner.plan(
        goals_snapshot,
        current_pose_snapshot.value(),
        plan_map,
        stop_execution,
        motion.count ? &motion : nullptr
    );
    if (!is_nav_task_current(task_gen)) {
        return;
    }
    const auto post_snapshot = input_gate_.snapshot();
    const double finished_at = post_snapshot.now_sec;
    if (finished_at >= deadline) {
        logger::warn(logger::ros2, "planning result arrived after timeout -> nav:failed");
        finish_nav_task(replan::FsmReplan::PathState::FAILED, task_gen);
        return;
    }
    // 规划期间发生输入超时/时钟倒退/恢复事件时，此次结果不得交接，恢复后重新规划。
    if (post_snapshot.stale_epoch != expected_epoch || !post_snapshot.fresh) {
        fsm_replanner.request_replan();
        {
            std::lock_guard<std::mutex> traj_lock(traj_handoff_mtx_);
            clear_pending_handoff_locked();
        }
        return;
    }
    auto mark_running_if_current = [&]() {
        std::lock_guard<std::mutex> lock(nav_task_mtx_);
        if (nav_task_gen_ == task_gen) {
            nav_state = replan::FsmReplan::PathState::RUNNING;
        }
    };
    if (!result) {
        mark_running_if_current();
        return;
    }
    auto path_result = result.value();
    // 通过用户中间途径点时刷新单段超时计时（总任务上限不变）。
    if (path_result.active_goal_index > active_idx_before) {
        std::lock_guard<std::mutex> lock(nav_task_mtx_);
        if (nav_task_gen_ == task_gen) {
            last_active_goal_idx_ = path_result.active_goal_index;
            segment_start_time_sec_ = finished_at;
            deadline = compute_nav_deadline(finished_at, plan_start_time_sec_, goals_snapshot.size(), config);
        }
    }

    if (path_result.path_state == replan::FsmReplan::PathState::RUNNING) {
        stop_execution();
        std::lock_guard<std::mutex> lock(nav_task_mtx_);
        if (nav_task_gen_ == task_gen && !goal_poses_.empty()) {
            nav_feedback_pub_->publish(make_nav_feedback_msg(nav_state));
        }
        return;
    }
    if (path_result.path_state != replan::FsmReplan::PathState::SUCCESSED) {
        mark_running_if_current();
        return;
    }
    // 多点或单点最终点已到达：立即收尾，不再下发旧轨迹。
    if (path_result.remaining_goals == 0) {
        finish_nav_task(replan::FsmReplan::PathState::SUCCESSED, task_gen);
        return;
    }

    const bool can_handoff = path_result.is_new_trajectory && path_result.ma_spline_traj.success
        && path_result.ma_spline_traj.trajectory.isValid();
    if (!can_handoff && post_snapshot.recovery_required) {
        // 恢复后必须等新规划轨迹；不得把旧缓存监控结果当作恢复后的新轨迹。
        fsm_replanner.request_replan();
        return;
    }

    std::vector<Eigen::Vector3d> route;
    for (auto point: path_result.planning_traj.optimized_path) {
        route.emplace_back(point.x(), point.y(), 0.0);
    }

    if (can_handoff) {
        auto new_traj = std::make_shared<control::MaSplineTrajectoryInterface>(path_result.ma_spline_traj);
        bool handoff_expired = false;
        bool handoff_rejected = false;
        bool handed_off = false;
        {
            std::lock_guard<std::mutex> nav_lock(nav_task_mtx_);
            if (nav_task_gen_ != task_gen || goal_poses_.empty() || prediction_replan_) {
                return;
            }
            std::lock_guard<std::mutex> traj_lock(traj_handoff_mtx_);
            // 同一临界区内按预期 epoch、新鲜度与截止时间复核，通过后才清除恢复锁存。
            const auto commit_result = input_gate_.commit_new_plan(expected_epoch, deadline);
            if (commit_result == control::PlanCommitResult::Accepted) {
                pending_traj_ = std::move(new_traj);
                pending_traj_task_gen_ = task_gen;
                ++pending_traj_gen_;
                handed_off = true;
            } else if (commit_result == control::PlanCommitResult::Expired) {
                clear_pending_handoff_locked();
                handoff_expired = true;
            } else {
                clear_pending_handoff_locked();
                handoff_rejected = true;
            }
        }
        if (handoff_expired) {
            logger::warn(logger::ros2, "planning result expired before handoff -> nav:failed");
            finish_nav_task(replan::FsmReplan::PathState::FAILED, task_gen);
            return;
        }
        if (handoff_rejected) {
            fsm_replanner.request_replan();
            return;
        }
        if (!handed_off) {
            return;
        }
        visualizer.PubGlobalPath(path_result.planning_traj.raw_path, frame_id);
        visualizer.PubOptPath(path_result.ma_spline_traj.trajectory, frame_id);
        // 可视化（保留隧道段高亮，不再输出旧静态折叠事件点）
        visualizer.visualizeTunnelAndFold(path_result.ma_spline_traj, route, *plan_map, {}, {}, frame_id);
    } else {
        visualizer.PubGlobalPath(path_result.planning_traj.raw_path, frame_id);
        visualizer.PubOptPath(path_result.ma_spline_traj.trajectory, frame_id);
    }
    auto msg = pub_nav_feedback();

    nav_feedback_pub_->publish(msg);
}
auto GlobalPlanner2d::pub_nav_feedback() -> std_msgs::msg::Int16 {
    return make_nav_feedback_msg(copy_locked(nav_task_mtx_, nav_state));
}

void GlobalPlanner2d::odom_callback(const nav_msgs::msg::Odometry::SharedPtr& msg) {
    const bool frame_ok = accepts_frame(odom_frame_warned_, config.odom_topic_name, msg->header.frame_id, frame_id);
    const auto& pos = msg->pose.pose.position;
    const auto& quat = msg->pose.pose.orientation;
    const auto& twist = msg->twist.twist;
    if (!frame_ok || !control::is_valid_odom_pose(pos.x, pos.y, pos.z, quat.x, quat.y, quat.z, quat.w)
        || !control::is_valid_odom_twist(
            twist.linear.x,
            twist.linear.y,
            twist.linear.z,
            twist.angular.x,
            twist.angular.y,
            twist.angular.z
        ))
    {
        const double now_sec = clock_.nowSec();
        if (frame_ok && (now_sec < last_odom_invalid_warn_sec_ || (now_sec - last_odom_invalid_warn_sec_) >= 1.0)) {
            last_odom_invalid_warn_sec_ = now_sec;
            logger::warn(logger::ros2, "Reject invalid control odometry (non-finite pose/twist or invalid quaternion)");
        }
        const auto clock_obs = input_gate_.observe_clock();
        sync_mapping_clock_generation(clock_obs.rollback_epoch);
        if (config.map_odom_topic_name.empty()) {
            // 共享源：同一里程计同时供给建图，必须作废地图侧缓存。
            if (crossing_guard_) crossing_guard_->reset();
            ma_map_->invalidate_odom();
            mapping_odom_ready_ = false;
        }
        return;
    }
    Eigen::Quaterniond q_eigen(quat.w, quat.x, quat.y, quat.z);
    q_eigen.normalize();
    tf2::Quaternion tf_quat(q_eigen.x(), q_eigen.y(), q_eigen.z(), q_eigen.w());
    double roll, pitch, yaw;
    tf2::Matrix3x3(tf_quat).getRPY(roll, pitch, yaw);

    // 在局部构造完整快照后一次性替换，避免控制/规划线程看到半更新的位姿。
    utils::RobotState pose_state {};
    pose_state.p.x() = pos.x;
    pose_state.p.y() = pos.y;
    pose_state.p.z() = pos.z;
    pose_state.v.x() = twist.linear.x;
    pose_state.v.y() = twist.linear.y;
    pose_state.v.z() = twist.linear.z;
    pose_state.rcv = true;
    pose_state.q = q_eigen;
    pose_state.yaw = yaw;
    pose_state.wz = twist.angular.z;
    const Eigen::Vector3d xytheta(pos.x, pos.y, yaw);
    set_current_state(pose_state, xytheta);
    const auto control_clock = input_gate_.on_control_odom();
    sync_mapping_clock_generation(control_clock.rollback_epoch);

    // 建图位姿走独立话题时，控制状态仍由本回调更新，地图改由 map_odom_callback 更新。
    if (config.map_odom_topic_name.empty()) {
        rog_map::Pose pose;
        pose.first = Eigen::Vector3d(pos.x, pos.y, pos.z);
        pose.second = q_eigen;
        ma_map_->update_odom(pose, stamp_to_sec(msg->header.stamp));
        mapping_odom_ready_ = true;
    }
}

void GlobalPlanner2d::map_odom_callback(const nav_msgs::msg::Odometry::SharedPtr& msg) {
    const bool frame_ok =
        accepts_frame(map_odom_frame_warned_, config.map_odom_topic_name, msg->header.frame_id, frame_id);
    const auto clock_obs = input_gate_.observe_clock();
    sync_mapping_clock_generation(clock_obs.rollback_epoch);
    const auto& p = msg->pose.pose.position;
    const auto& quat = msg->pose.pose.orientation;
    const auto& twist = msg->twist.twist;
    if (!frame_ok || !control::is_valid_odom_pose(p.x, p.y, p.z, quat.x, quat.y, quat.z, quat.w)
        || !control::is_valid_odom_twist(
            twist.linear.x,
            twist.linear.y,
            twist.linear.z,
            twist.angular.x,
            twist.angular.y,
            twist.angular.z
        ))
    {
        const double now_sec = clock_.nowSec();
        if (frame_ok
            && (now_sec < last_map_odom_invalid_warn_sec_ || (now_sec - last_map_odom_invalid_warn_sec_) >= 1.0))
        {
            last_map_odom_invalid_warn_sec_ = now_sec;
            logger::warn(logger::ros2, "Reject invalid mapping odometry (non-finite pose/twist or invalid quaternion)");
        }
        if (crossing_guard_) crossing_guard_->reset();
        ma_map_->invalidate_odom();
        mapping_odom_ready_ = false;
        return;
    }
    Eigen::Quaterniond q_eigen(quat.w, quat.x, quat.y, quat.z);
    q_eigen.normalize();
    Eigen::Isometry3d T_w_imu = Eigen::Isometry3d::Identity();
    T_w_imu.translation() = Eigen::Vector3d(p.x, p.y, p.z);
    T_w_imu.linear() = q_eigen.toRotationMatrix();
    const Eigen::Isometry3d T_w_base = T_w_imu * build_T_base_imu(config.map_odom_imu_in_base).inverse();

    rog_map::Pose pose;
    pose.first = T_w_base.translation();
    pose.second = Eigen::Quaterniond(T_w_base.linear());
    ma_map_->update_odom(pose, stamp_to_sec(msg->header.stamp));
    mapping_odom_ready_ = true;
}

void GlobalPlanner2d::map_callback(const sensor_msgs::msg::PointCloud2::SharedPtr& msg) {
    if (!accepts_frame(cloud_frame_warned_, config.map_topic_name, msg->header.frame_id, frame_id)) return;
    const auto clock_obs = input_gate_.observe_clock();
    sync_mapping_clock_generation(clock_obs.rollback_epoch);
    bool observed = false;
    bool overloaded = false;
    if (mapping_odom_ready_) {
        rog_map::PointCloud pc;
        pcl::fromROSMsg(*msg, pc);
        observed = ma_map_->process_cloud(std::move(pc), stamp_to_sec(msg->header.stamp), &overloaded);
    }
    if (crossing_guard_) {
        if (observed && mapping_odom_ready_) {
            const auto pose = get_current_pose();
            Eigen::Vector2d pos = Eigen::Vector2d::Zero(), blind = Eigen::Vector2d::Zero();
            if (pose) {
                pos = pose->p.head<2>();
                blind = Eigen::Rotation2Dd(pose->yaw) * blind_axis_;
            }
            overloaded =
                !crossing_guard_->observe_map(*ma_map_, stamp_to_sec(msg->header.stamp), clock_obs.now_sec, pos, blind);
        } else {
            crossing_guard_->reset();
        }
    }
    if (overloaded) {
        input_gate_.on_capacity_exceeded();
    } else if (observed) {
        const auto cloud_clock = input_gate_.on_cloud();
        sync_mapping_clock_generation(cloud_clock.rollback_epoch);
    }
    if (crossing_guard_ && (observed || overloaded) && tracks_pub_->get_subscription_count()) {
        const auto motion = crossing_guard_->snapshot([this]() { return clock_.nowSec(); });
        tracks_pub_->publish(motion_markers(motion, msg->header));
    }
    const auto grid_map = ma_map_->get_grid_map();
    if (grid_map) {
        visualizer.visualize_occupied_map(*grid_map, frame_id);
    }
    if (config.mapping_model) {
        // 建图模式必须真正获得有效感知帧后才算就绪。
        if (observed) {
            mapInitialized = true;
        }
    } else if (static_map_loaded_) {
        mapInitialized = true;
    } else if (!static_map_missing_warned_) {
        // 导航模式下静态先验图加载失败：不得把地图标记为已初始化，否则目标点会被静默接受。
        static_map_missing_warned_ = true;
        logger::warn(logger::ros2, "Static global map not loaded, keep mapInitialized=false (check global_map_path)");
    }
}
void GlobalPlanner2d::pub_callback() {
    // Use viz_time_rate from map config as publish frequency (Hz)
    if (ma_map_) {
        double viz_rate = ma_map_->get_config().viz_time_rate;
        if (viz_rate > 0) {
            const double now_sec = clock_.nowSec();
            if (last_pub_sec_ >= 0.0 && now_sec >= last_pub_sec_) {
                const double elapsed = now_sec - last_pub_sec_;
                if (elapsed < 1.0 / viz_rate) {
                    return;
                }
            }
            last_pub_sec_ = now_sec;
        }
    }
    if (!ma_map_) return;

    // 纯可视化回调：不包含 cmd_vel/折叠/任务状态等控制关键逻辑。
    // 跟踪直接消费当帧命中；两种模式均按可视化订阅启停调试云采集。
    visualizer.sync_stvl_viz_capture(*ma_map_);
    if (visualizer.map_viz_active()) {
        visualizer.map_viz_callback(*ma_map_, frame_id);
    }
    if (mapInitialized && visualizer.needs_grid_map_snapshot()) {
        // 取当前快照（与地图线程不共享同一个 shared_ptr 变量，避免并发读写指针本身）
        const auto viz_map = ma_map_->get_grid_map();
        if (viz_map) {
            visualizer.visualize_occupied_grid(*viz_map, frame_id);
            visualizer.visualize_esdf_grid(*viz_map, frame_id);
        }
    }
}

void GlobalPlanner2d::acknowledge_locked(uint8_t state) {
    ack_.state = state;
    ack_.stamp = nh->now();
    result_pub_->publish(ack_);
}

void GlobalPlanner2d::task_callback(const Task& request) {
    bool cancelled = false;
    {
        std::lock_guard<std::mutex> lock(nav_task_mtx_);
        if (!request.task_id || request.episode_id != ack_.episode_id || request.task_id < ack_.task_id) return;
        if (request.task_id == ack_.task_id) {
            if (request.target_id != ack_.target_id) return;
            if (!request.cancel || ack_.state != Result::RUNNING) {
                result_pub_->publish(ack_);
                return;
            }
            ++nav_task_gen_;
            goal_poses_.clear();
            old_goal_pose_.reset();
            nav_state = replan::FsmReplan::PathState::IDLE;
            {
                std::lock_guard<std::mutex> traj_lock(traj_handoff_mtx_);
                clear_pending_handoff_locked();
            }
            cmd_vel_pub_->publish(geometry_msgs::msg::Twist {});
            acknowledge_locked(Result::CANCELLED);
            cancelled = true;
        } else if (request.cancel) {
            return;
        }
    }
    if (cancelled) {
        revoke_active_trajectory();
        return;
    }
    if (request.task_id <= last_request_id_) return;
    const auto& header = request.goal.header;
    if (header.stamp.sec < 0 || header.stamp.nanosec >= 1000000000u) return;
    const auto age = (nh->now() - rclcpp::Time(header.stamp)).seconds();
    if (age < -0.05 || age > 0.5) return;
    last_request_id_ = request.task_id;
    const auto& q = request.goal.pose.orientation;
    if (header.frame_id == frame_id && std::abs(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w - 1.0) < 1e-4) {
        target_callback(std::make_shared<geometry_msgs::msg::PoseStamped>(request.goal), &request);
    }
    std::lock_guard<std::mutex> lock(nav_task_mtx_);
    if (ack_.task_id != request.task_id) {
        Result rejected;
        rejected.episode_id = request.episode_id;
        rejected.task_id = request.task_id;
        rejected.target_id = request.target_id;
        rejected.state = Result::REJECTED;
        rejected.stamp = nh->now();
        result_pub_->publish(rejected);
    }
}

void GlobalPlanner2d::target_callback(const geometry_msgs::msg::PoseStamped::SharedPtr& msg, const Task* request) {
    // logger::info(
    //     logger::ros2,
    //     "Received target pose with position ({:2f},{:2f},{:2f})",
    //     msg->pose.position.x,
    //     msg->pose.position.y,
    //     msg->pose.position.z
    // );
    if (!accepts_frame(target_frame_warned_, config.target_topic_name, msg->header.frame_id, frame_id)) return;
    if (!mapInitialized) {
        logger::warn(logger::ros2, "map no init");
        return;
    }
    const Eigen::Vector2d goal_xy(msg->pose.position.x, msg->pose.position.y);
    if (!goal_xy.allFinite()) {
        logger::warn(logger::ros2, "Reject non-finite goal pose");
        return;
    }
    const Eigen::Vector3d goal(goal_xy.x(), goal_xy.y(), 1.0);
    {
        std::lock_guard<std::mutex> lock(nav_task_mtx_);
        if (!request && old_goal_pose_.has_value() && old_goal_pose_.value() == goal) {
            //logger::warn(logger::ros2,"old_goal_pose_==goal");
            return;
        }
    }
    if (!validate_goals_in_map(*ma_map_, config.mapping_model, std::span<const Eigen::Vector2d>(&goal_xy, 1), "goal")) {
        return;
    }
    const utils::RobotState temp_goal_pose = pose_to_goal_state(msg->pose, goal_xy);
    const double now_sec = input_gate_.clock_now_sec();
    // goal_poses_/nav_state/计时字段会被 planner 组并发读取，短临界区内整体更新。
    {
        std::lock_guard<std::mutex> lock(nav_task_mtx_);
        if (!request && old_goal_pose_.has_value() && old_goal_pose_.value() == goal) {
            return;
        }
        if (request) {
            if (ack_.state == Result::RUNNING) acknowledge_locked(Result::CANCELLED);
            ack_.task_id = request->task_id;
            ack_.target_id = request->target_id;
            acknowledge_locked(Result::RUNNING);
        }
        goal_poses_.assign(1, temp_goal_pose);
        nav_state = replan::FsmReplan::PathState::RUNNING;
        //logger::info(logger::ros2, "set goal success");
        plan_start_time_sec_ = now_sec;
        segment_start_time_sec_ = now_sec;
        last_active_goal_idx_ = 0;
        ++nav_task_gen_;
        old_goal_pose_ = goal;
        old_waypoints_.clear();
        {
            std::lock_guard<std::mutex> traj_lock(traj_handoff_mtx_);
            clear_pending_handoff_locked();
        }
    }
    // 抢占旧任务：控制组独占撤销活动旧轨迹；新有效轨迹到达前发零速。
    revoke_active_trajectory();
}

void GlobalPlanner2d::waypoints_callback(const nav_msgs::msg::Path::SharedPtr& msg) {
    if (!accepts_frame(waypoints_frame_warned_, config.waypoints_topic_name, msg->header.frame_id, frame_id)) return;
    if (!mapInitialized) {
        logger::warn(logger::ros2, "map no init");
        return;
    }
    const int max_waypoints = std::max(1, config.planner_config.replan_params.max_waypoints);
    if (msg->poses.empty() || static_cast<int>(msg->poses.size()) > max_waypoints) {
        logger::warn(
            logger::ros2,
            "Reject waypoints path with invalid size {} (allowed 1..{})",
            msg->poses.size(),
            max_waypoints
        );
        return;
    }

    std::vector<Eigen::Vector2d> raw_xy;
    std::vector<utils::RobotState> parsed_goals;
    raw_xy.reserve(msg->poses.size());
    parsed_goals.reserve(msg->poses.size());
    for (size_t i = 0; i < msg->poses.size(); ++i) {
        const auto& ps = msg->poses[i];
        // Path 子点未单列 frame 时继承已经校验的路径头；显式冲突则整条拒收。
        if (!ps.header.frame_id.empty()
            && !accepts_frame(waypoints_frame_warned_, config.waypoints_topic_name, ps.header.frame_id, frame_id))
            return;
        const Eigen::Vector2d xy(ps.pose.position.x, ps.pose.position.y);
        if (!xy.allFinite()) {
            logger::warn(logger::ros2, "Reject waypoints path: non-finite pose at index {}", i);
            return;
        }
        raw_xy.push_back(xy);
        parsed_goals.push_back(pose_to_goal_state(ps.pose, xy));
    }

    // 原始点列去重：避免上层高频重发同一路径反复重置途径点进度与重规划。
    auto is_same_waypoints = [&]() {
        return old_waypoints_.size() == raw_xy.size()
            && std::equal(raw_xy.begin(), raw_xy.end(), old_waypoints_.begin(), [](const auto& a, const auto& b) {
                   return (a - b).squaredNorm() <= 1e-12;
               });
    };
    {
        std::lock_guard<std::mutex> lock(nav_task_mtx_);
        if (is_same_waypoints()) {
            return;
        }
    }

    if (!validate_goals_in_map(*ma_map_, config.mapping_model, raw_xy, "waypoints path")) {
        return;
    }

    const double now_sec = input_gate_.clock_now_sec();
    size_t accepted_count = 0;
    {
        std::lock_guard<std::mutex> lock(nav_task_mtx_);
        if (is_same_waypoints()) {
            return;
        }
        goal_poses_ = std::move(parsed_goals);
        nav_state = replan::FsmReplan::PathState::RUNNING;
        plan_start_time_sec_ = now_sec;
        segment_start_time_sec_ = now_sec;
        last_active_goal_idx_ = 0;
        ++nav_task_gen_;
        old_waypoints_ = std::move(raw_xy);
        old_goal_pose_.reset();
        accepted_count = old_waypoints_.size();
        {
            std::lock_guard<std::mutex> traj_lock(traj_handoff_mtx_);
            clear_pending_handoff_locked();
        }
    }
    // 抢占旧任务：控制组独占撤销活动旧轨迹；新有效轨迹到达前发零速。
    revoke_active_trajectory();
    logger::info(logger::ros2, "Accepted waypoints path with {} poses", accepted_count);
}

void GlobalPlanner2d::publish_clicked_regions() {
    visualization_msgs::msg::MarkerArray regions;
    regions.markers = clicked_regions_;
    clicked_region_pub_->publish(regions);
}
void GlobalPlanner2d::clicked_point_callback(const geometry_msgs::msg::PointStamped::SharedPtr& msg) {
    if (!accepts_frame(clicked_frame_warned_, config.clickedPoint_topic_name, msg->header.frame_id, frame_id)) return;
    clicked_points_.push_back(msg->point);
    logger::info(
        logger::ros2,
        "Received rviz2 clicked point ({:.2f},{:.2f},{:.2f}), accumulated {}/4",
        msg->point.x,
        msg->point.y,
        msg->point.z,
        clicked_points_.size()
    );

    if (clicked_points_.size() < 4) {
        return;
    }

    // 当前 4 个点作为一个区域
    std::vector<geometry_msgs::msg::Point> polygon = clicked_points_;
    std::string region_name = "region_" + std::to_string(clicked_region_polygons_.size());

    // 在地图语义层标记为隧道（写到地图后台缓冲并发布新快照，快照只读）
    {
        std::unique_lock<std::shared_mutex> lock(map_mutex_);
        ma_map_->set_semantics_polygon(to_eigen_polygon(polygon), grid_map::GridMap::Semantics::TUNNEL);
    }

    // 生成可视化 marker
    const auto region = make_region_marker(nh->now(), frame_id, static_cast<int>(clicked_regions_.size()), polygon);

    clicked_region_names_.push_back(region_name);
    clicked_region_polygons_.push_back(polygon);
    clicked_regions_.push_back(region);
    clicked_points_.clear();

    publish_clicked_regions();

    // 每次画完一个区域后自动保存
    save_clicked_regions(config.tunnel_regions_path);

    logger::info(logger::ros2, "Published clicked region #{} name={}", region.id, region_name);
}

void GlobalPlanner2d::load_global_map(const std::string& map_path) {
    auto loaded = ma_map_->load_static_map(map_path);
    if (!loaded) {
        static_map_loaded_ = false;
        logger::error(logger::ros2, "Failed to load global map {}: {}", map_path, loaded.error());
        return;
    }
    static_map_loaded_ = true;
    mapInitialized = true;
    logger::info(
        logger::ros2,
        "Loaded static global map {} ({}x{}, res={:.3f}, origin=({:.2f},{:.2f}), occ={}, free={}, unk={})",
        map_path,
        loaded->geometry.voxel_num.y(),
        loaded->geometry.voxel_num.x(),
        loaded->geometry.resolution,
        loaded->geometry.origin.x(),
        loaded->geometry.origin.y(),
        loaded->occupied_count,
        loaded->free_count,
        loaded->unknown_count
    );
}

void GlobalPlanner2d::save_global_map(const std::string& map_dir) {
    auto saved = ma_map_->save_explored_map(map_dir);
    if (!saved) {
        logger::error(logger::ros2, "Failed to save global map {}: {}", map_dir, saved.error());
        return;
    }
    log_saved_map(*saved);
}

bool GlobalPlanner2d::save_clicked_regions(const std::string& yaml_path, std::string* error_msg) {
    if (yaml_path.empty()) {
        return fail_with_error("Failed to save tunnel regions: empty tunnel_regions_path", error_msg);
    }

    const std::filesystem::path target_path(yaml_path);
    std::error_code abs_ec;
    const std::filesystem::path abs_path = std::filesystem::absolute(target_path, abs_ec);
    const std::string resolved =
        (!abs_ec && !abs_path.empty()) ? abs_path.lexically_normal().string() : target_path.string();

    const std::filesystem::path parent = target_path.parent_path();
    if (!parent.empty()) {
        std::error_code dir_ec;
        std::filesystem::create_directories(parent, dir_ec);
        if (dir_ec) {
            return fail_with_error(
                "Failed to create directory for tunnel regions (" + resolved + "): " + dir_ec.message(),
                error_msg
            );
        }
    }

    YAML::Emitter out;
    out << YAML::BeginMap << YAML::Key << "regions" << YAML::Value << YAML::BeginSeq;
    for (size_t i = 0; i < clicked_region_polygons_.size(); ++i) {
        out << YAML::BeginMap << YAML::Key << "name" << YAML::Value << clicked_region_names_[i] << YAML::Key << "points"
            << YAML::Value << YAML::BeginSeq;
        for (const auto& p: clicked_region_polygons_[i]) {
            out << YAML::Flow << YAML::BeginSeq << p.x << p.y << p.z << YAML::EndSeq;
        }
        out << YAML::EndSeq << YAML::EndMap;
    }
    out << YAML::EndSeq << YAML::EndMap;

    errno = 0;
    std::ofstream f(target_path);
    if (!f.is_open()) {
        const int err_no = errno;
        return fail_with_error(
            "Failed to save tunnel regions (" + resolved
                + "): " + ((err_no != 0) ? std::string(std::strerror(err_no)) : std::string("unable to open file")),
            error_msg
        );
    }

    f << out.c_str();
    f.flush();
    if (!f.good()) {
        const int err_no = errno;
        return fail_with_error(
            "Failed to write tunnel regions (" + resolved
                + "): " + ((err_no != 0) ? std::string(std::strerror(err_no)) : std::string("stream write failed")),
            error_msg
        );
    }
    f.close();

    logger::info(logger::ros2, "Saved {} tunnel regions to {}", clicked_region_polygons_.size(), resolved);
    return true;
}
void GlobalPlanner2d::load_clicked_regions(const std::string& yaml_path) {
    YAML::Node root;

    try {
        root = YAML::LoadFile(yaml_path);
    } catch (const std::exception& e) {
        logger::warn(logger::ros2, "Failed to load tunnel regions {}: {}", yaml_path, e.what());
        return;
    }

    if (!root["regions"]) {
        logger::warn(logger::ros2, "No regions in {}", yaml_path);
        return;
    }

    {
        std::unique_lock<std::shared_mutex> lock(map_mutex_);

        clicked_regions_.clear();
        clicked_region_names_.clear();
        clicked_region_polygons_.clear();

        int index = 0;
        for (const auto& region_node: root["regions"]) {
            std::string name =
                region_node["name"] ? region_node["name"].as<std::string>() : "region_" + std::to_string(index);

            std::vector<geometry_msgs::msg::Point> polygon;
            if (region_node["points"]) {
                for (const auto& pt_node: region_node["points"]) {
                    if (!pt_node.IsSequence() || pt_node.size() < 2) {
                        continue;
                    }
                    geometry_msgs::msg::Point p;
                    p.x = pt_node[0].as<double>();
                    p.y = pt_node[1].as<double>();
                    p.z = pt_node.size() > 2 ? pt_node[2].as<double>() : 0.0;
                    polygon.push_back(p);
                }
            }

            if (polygon.size() < 3) {
                logger::warn(logger::ros2, "Skip invalid region {} with {} points", name, polygon.size());
                continue;
            }

            ma_map_->set_semantics_polygon(to_eigen_polygon(polygon), grid_map::GridMap::Semantics::TUNNEL);
            clicked_region_names_.push_back(name);
            clicked_region_polygons_.push_back(polygon);
            clicked_regions_.push_back(make_region_marker(nh->now(), frame_id, index, polygon));
            ++index;
        }
    }

    publish_clicked_regions();

    logger::info(logger::ros2, "Loaded {} tunnel regions from {}", clicked_region_polygons_.size(), yaml_path);
}
} // namespace planner
