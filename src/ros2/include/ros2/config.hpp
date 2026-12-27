#pragma once
#include "controller/fold_guard.hpp"
#include "controller/mpc.h"
#include "replan/fsm_replanner.h"
#include "utils/logger.hpp"
#include "utils/planner_yaml_config.hpp"

#include <string>

namespace planner {

inline Eigen::Vector3d load_vector3d(const YAML::Node& node) {
    return utils::yaml_config::load_vector<3>(node);
}

inline Eigen::Matrix3d load_matrix3d(const YAML::Node& node) {
    return utils::yaml_config::load_matrix<3>(node);
}

inline Eigen::Matrix<double, 2, 1> load_vector2d(const YAML::Node& node) {
    return utils::yaml_config::load_vector<2>(node);
}

inline Eigen::Matrix<double, 2, 2> load_matrix2d(const YAML::Node& node) {
    return utils::yaml_config::load_matrix<2>(node);
}

inline Eigen::Matrix<double, 4, 1> load_vector4d(const YAML::Node& node) {
    return utils::yaml_config::load_vector<4>(node);
}

// 6 维工具（位姿 [x,y,z,roll,pitch,yaw]）；缺失时为零，存在但格式非法时报错。
inline Eigen::Matrix<double, 6, 1> load_vector6d(const YAML::Node& node, const char* key) {
    const std::string full_key = std::string("ros2.") + key;
    return utils::yaml_config::load_vector_checked<6>(node, full_key.c_str());
}

inline Eigen::Matrix<double, 4, 4> load_matrix4d(const YAML::Node& node) {
    return utils::yaml_config::load_matrix<4>(node);
}

inline void load_stage_config(const YAML::Node& node, ma_spline_opt::StageOptimizerConfig& stage) {
    utils::yaml_config::load_stage_config(node, stage);
}

inline void load_ma_spline_opt_config(const YAML::Node& node, ma_spline_opt::MaSplineOptimizerConfig& param) {
    utils::yaml_config::load_ma_spline_opt_config(node, param);
}

inline void load_replan_param(const YAML::Node& node, replan::FsmReplan::ReplanParam& param) {
    utils::yaml_config::load_replan_param(node, param);
}

inline void load_path_post_processing_params(
    const YAML::Node& node,
    path_planning::PathPostProcessing::PathPostProcessingParams& param
) {
    utils::yaml_config::load_path_post_processing_params(node, param);
}

inline void load_fold_params(const YAML::Node& node, control::FoldParams& param) {
    utils::yaml_config::load_fold_params(node, param);
}

inline void load_planner_config(const YAML::Node& node, replan::FsmReplan::PlannerConfig& config) {
    utils::yaml_config::load_planner_config(node, config);
}

inline void load_mpc_param(const YAML::Node& node, control::MpcParam& param) {
    utils::yaml_config::load_mpc_param(node, param);
}

struct Config {
    std::string map_topic_name;
    std::string target_topic_name;
    std::string waypoints_topic_name = "/goal_poses";
    std::string clickedPoint_topic_name;
    double nav_segment_timeout_sec = 20.0; // 单段（每经过一个途径点刷新）任务超时 (s)，> 0
    double nav_total_timeout_sec = 60.0; // 多点总任务超时上限 (s)，>= 0（0 表示关闭总上限）
    double control_odom_timeout_sec = 0.0; // 可选：控制里程计有效接收超时 (s)，>= 0（0 关闭）
    double cloud_timeout_sec = 0.0; // 可选：点云有效感知帧接收超时 (s)，>= 0（0 关闭）
    std::string odom_topic_name;
    // 建图位姿话题：须与点云同一状态/同一时间戳；为空则沿用 odom_topic_name。
    std::string map_odom_topic_name;
    // /lio/odom 机体（IMU）在 base 系下的位姿 [x,y,z,roll,pitch,yaw]，m/deg。
    Eigen::Matrix<double, 6, 1> map_odom_imu_in_base = Eigen::Matrix<double, 6, 1>::Zero();
    std::string cmd_vel_name;
    std::string fold_cmd_topic_name = "/ma_nav/fold";
    std::string fold_feedback_topic_name = "/ma_nav/fold_state";
    std::string save_global_map_path;
    std::string save_map_srv_topic;
    int num_threads;
    std::string frame_id = "world"; // 全局坐标系，所有发布消息统一使用
    // 点击隧道区域
    std::string tunnel_regions_path;
    std::string save_tunnel_regions_srv_topic;

    bool mapping_model; // true: 建图模式，false: 规划模式
    std::string map_params_path;
    std::string global_map_path;

    replan::FsmReplan::PlannerConfig planner_config;
    control::FoldParams fold_params;
    control::MpcParam mpc_params;

    explicit Config(std::string params_path) {
        namespace yc = utils::yaml_config;
        YAML::Node config = YAML::LoadFile(params_path);

        if (const YAML::Node r = config["ros2"]) {
            num_threads = r["num_threads"].as<int>();
            yc::read_opt(r, "frame_id", frame_id);
            map_topic_name = r["map_topic_name"].as<std::string>();
            target_topic_name = r["target_topic_name"].as<std::string>();
            yc::read_non_empty(r, "waypoints_topic_name", waypoints_topic_name, "ros2.waypoints_topic_name");
            yc::read_pos(r, "nav_segment_timeout_sec", nav_segment_timeout_sec, "ros2.nav_segment_timeout_sec");
            yc::read_non_neg(r, "nav_total_timeout_sec", nav_total_timeout_sec, "ros2.nav_total_timeout_sec");
            yc::read_non_neg(r, "control_odom_timeout_sec", control_odom_timeout_sec, "ros2.control_odom_timeout_sec");
            yc::read_non_neg(r, "cloud_timeout_sec", cloud_timeout_sec, "ros2.cloud_timeout_sec");
            clickedPoint_topic_name = r["clickedPoint_topic_name"].as<std::string>();
            odom_topic_name = r["odom_topic_name"].as<std::string>();
            yc::read_opt(r, "map_odom_topic_name", map_odom_topic_name);
            map_odom_imu_in_base = load_vector6d(r["map_odom_imu_in_base"], "map_odom_imu_in_base");
            cmd_vel_name = r["cmd_vel_name"].as<std::string>();
            yc::read_non_empty(r, "fold_cmd_topic_name", fold_cmd_topic_name, "ros2.fold_cmd_topic_name");
            yc::read_non_empty(
                r,
                "fold_feedback_topic_name",
                fold_feedback_topic_name,
                "ros2.fold_feedback_topic_name"
            );
            map_params_path = r["map_params_path"].as<std::string>();
            global_map_path = r["global_map_path"].as<std::string>();
            save_global_map_path = r["save_global_map_path"].as<std::string>();
            save_map_srv_topic = r["save_map_srv_topic"].as<std::string>();
            tunnel_regions_path = r["tunnel_regions_path"].as<std::string>();
            save_tunnel_regions_srv_topic = r["save_tunnel_regions_srv_topic"].as<std::string>();
        }

        if (config["map"]) {
            mapping_model = config["map"]["mapping_model"].as<bool>();
        }

        if (config["planner_config"]) {
            load_planner_config(config["planner_config"], planner_config);
            if (config["planner_config"]["fold_params"]) {
                load_fold_params(config["planner_config"]["fold_params"], fold_params);
            }
        }

        if (config["mpc_param"]) {
            load_mpc_param(config["mpc_param"], mpc_params);
        }
    }
};

} // namespace planner
