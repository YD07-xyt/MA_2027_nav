#pragma once

#include <Eigen/Core>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <string_view>

namespace utils::yaml_config {

// 纯 C++ YAML 参数读取与校验工具（不依赖 ROS 或上层规划头文件，供 ros2、map 与离线测试共享）。

inline YAML::Node find_path(const YAML::Node& root, std::string_view path) {
    YAML::Node cur = root;
    size_t pos = 0;
    while (pos < path.size()) {
        const size_t slash = path.find('/', pos);
        const std::string_view seg =
            (slash == std::string_view::npos) ? path.substr(pos) : path.substr(pos, slash - pos);
        pos = (slash == std::string_view::npos) ? path.size() : slash + 1;
        if (seg.empty()) continue;
        if (!cur || !cur.IsMap()) return {};
        cur = cur[std::string(seg)];
        if (!cur || cur.IsNull()) return {};
    }
    return cur;
}

inline YAML::Node child_map(const YAML::Node& parent, const char* key) {
    if (!parent || !parent.IsMap()) return {};
    const YAML::Node child = parent[key];
    return (child && child.IsMap()) ? child : YAML::Node {};
}

template<typename T>
inline void read_opt(const YAML::Node& node, const char* key, T& dst) {
    if (!node || !node.IsMap()) return;
    const YAML::Node val = node[key];
    if (val && !val.IsNull()) dst = val.as<T>();
}

inline void read_finite(const YAML::Node& node, const char* key, double& dst, const char* full_key) {
    if (!node || !node[key]) return;
    const double v = node[key].as<double>();
    if (!std::isfinite(v)) throw std::invalid_argument(std::string(full_key) + " must be finite");
    dst = v;
}

inline void read_non_neg(const YAML::Node& node, const char* key, double& dst, const char* full_key) {
    if (!node || !node[key]) return;
    const double v = node[key].as<double>();
    if (!std::isfinite(v) || v < 0.0) throw std::invalid_argument(std::string(full_key) + " must be finite and >= 0");
    dst = v;
}

inline void read_pos(const YAML::Node& node, const char* key, double& dst, const char* full_key) {
    if (!node || !node[key]) return;
    const double v = node[key].as<double>();
    if (!std::isfinite(v) || v <= 0.0) throw std::invalid_argument(std::string(full_key) + " must be finite and > 0");
    dst = v;
}

inline void read_int_min(const YAML::Node& node, const char* key, int& dst, int min_val, const char* err_msg) {
    if (!node || !node[key]) return;
    const int v = node[key].as<int>();
    if (v < min_val) throw std::invalid_argument(err_msg);
    dst = v;
}

inline void read_non_empty(const YAML::Node& node, const char* key, std::string& dst, const char* full_key) {
    if (!node || !node[key]) return;
    const std::string v = node[key].as<std::string>();
    if (v.empty()) throw std::invalid_argument(std::string(full_key) + " must not be empty");
    dst = v;
}

template<int N>
inline Eigen::Matrix<double, N, 1> load_vector(const YAML::Node& node) {
    Eigen::Matrix<double, N, 1> vec = Eigen::Matrix<double, N, 1>::Zero();
    if (!node.IsDefined() || !node.IsSequence() || node.size() != static_cast<size_t>(N)) return vec;
    for (int i = 0; i < N; ++i) {
        vec(i) = node[i].as<double>();
    }
    return vec;
}

template<int N>
inline Eigen::Matrix<double, N, 1> load_vector_checked(const YAML::Node& node, const char* full_key) {
    Eigen::Matrix<double, N, 1> vec = Eigen::Matrix<double, N, 1>::Zero();
    if (!node.IsDefined()) return vec;
    if (!node.IsSequence() || node.size() != static_cast<size_t>(N)) {
        throw std::invalid_argument(std::string(full_key) + " must be a sequence of " + std::to_string(N) + " numbers");
    }
    for (int i = 0; i < N; ++i) {
        const double v = node[i].as<double>();
        if (!std::isfinite(v)) throw std::invalid_argument(std::string(full_key) + " contains a non-finite value");
        vec(i) = v;
    }
    return vec;
}

// 支持行优先 N*N 扁平数组、N×N 嵌套数组或长度 N 对角数组。
template<int N>
inline Eigen::Matrix<double, N, N> load_matrix(const YAML::Node& node) {
    Eigen::Matrix<double, N, N> mat = Eigen::Matrix<double, N, N>::Zero();
    if (!node.IsDefined() || !node.IsSequence()) return mat;
    const size_t sz = node.size();
    if (sz == static_cast<size_t>(N * N)) {
        for (int i = 0; i < N; ++i) {
            for (int j = 0; j < N; ++j) {
                mat(i, j) = node[i * N + j].as<double>();
            }
        }
    } else if (sz == static_cast<size_t>(N)) {
        bool nested = true;
        for (int i = 0; i < N; ++i) {
            if (!node[i].IsSequence() || node[i].size() != static_cast<size_t>(N)) {
                nested = false;
                break;
            }
        }
        if (nested) {
            for (int i = 0; i < N; ++i) {
                for (int j = 0; j < N; ++j) {
                    mat(i, j) = node[i][j].as<double>();
                }
            }
        } else {
            for (int i = 0; i < N; ++i) {
                mat(i, i) = node[i].as<double>();
            }
        }
    }
    return mat;
}

template<typename StageConfig>
inline void load_stage_config(const YAML::Node& node, StageConfig& stage) {
    if (!node) return;
    read_opt(node, "rho_energy", stage.rho_energy);
    read_opt(node, "weight_time", stage.weight_time);
    read_opt(node, "weight_mean_time", stage.weight_mean_time);
    read_opt(node, "mean_lower", stage.mean_lower);
    read_opt(node, "mean_upper", stage.mean_upper);
    read_opt(node, "min_time", stage.min_time);
    read_opt(node, "weight_min_time", stage.weight_min_time);
    read_opt(node, "weight_obstacle", stage.weight_obstacle);
    read_opt(node, "weight_vel", stage.weight_vel);
    read_opt(node, "weight_acc", stage.weight_acc);
    read_opt(node, "max_iterations", stage.max_iterations);
    read_opt(node, "g_epsilon", stage.g_epsilon);
    read_opt(node, "lbfgs_mem_size", stage.lbfgs_mem_size);
    read_opt(node, "lbfgs_delta", stage.lbfgs_delta);
}

template<typename OptConfig>
inline void load_ma_spline_opt_config(const YAML::Node& node, OptConfig& param) {
    if (!node) return;
    read_opt(node, "safe_distance", param.safe_distance);
    read_opt(node, "v_max", param.v_max);
    read_opt(node, "a_max", param.a_max);
    read_opt(node, "integral_num_steps", param.integral_num_steps);
    read_non_neg(
        node,
        "via_point_weight",
        param.via_point_weight,
        "planner_config.ma_spline_opt_params.via_point_weight"
    );
    read_opt(node, "weight_yaw_vel", param.weight_yaw_vel);
    read_opt(node, "weight_yaw_acc", param.weight_yaw_acc);
    read_opt(node, "yaw_rate_max", param.yaw_rate_max);
    read_opt(node, "yaw_acc_max", param.yaw_acc_max);
    if (node["stage1"]) load_stage_config(node["stage1"], param.stage1);
    if (node["stage2"]) load_stage_config(node["stage2"], param.stage2);
}

template<typename ReplanParam>
inline void load_replan_param(const YAML::Node& node, ReplanParam& param) {
    if (!node) return;
    if (node["goal_deviation"]) param.goal_deviation = load_vector<3>(node["goal_deviation"]);
    read_opt(node, "replan_lateral_dev", param.replan_lateral_dev);
    read_opt(node, "goal_reached_radius", param.goal_reached_radius);
    read_pos(node, "hard_clearance", param.hard_clearance, "planner_config.replan_params.hard_clearance");
    read_opt(node, "projection_search_resolution", param.projection_search_resolution);
    read_opt(node, "brake_acc", param.brake_acc);
    read_opt(node, "brake_acc_max", param.brake_acc_max);
    read_non_neg(node, "start_acc", param.start_acc, "planner_config.replan_params.start_acc");
    if (node["start_oob_recover_dist"]) {
        const double v = node["start_oob_recover_dist"].as<double>();
        param.start_oob_recover_dist = (std::isfinite(v) && v >= 0.0) ? v : 0.3;
    }
    read_non_neg(node, "via_pass_radius", param.via_pass_radius, "planner_config.replan_params.via_pass_radius");
    read_non_neg(node, "via_opt_radius", param.via_opt_radius, "planner_config.replan_params.via_opt_radius");
    read_non_neg(
        node,
        "via_time_pass_hysteresis",
        param.via_time_pass_hysteresis,
        "planner_config.replan_params.via_time_pass_hysteresis"
    );
    read_non_neg(node, "via_min_spacing", param.via_min_spacing, "planner_config.replan_params.via_min_spacing");
    read_finite(node, "horizon_length", param.horizon_length, "planner_config.replan_params.horizon_length");
    read_non_neg(
        node,
        "horizon_replan_dist",
        param.horizon_replan_dist,
        "planner_config.replan_params.horizon_replan_dist"
    );
    read_int_min(
        node,
        "max_waypoints",
        param.max_waypoints,
        1,
        "planner_config.replan_params.max_waypoints must be >= 1"
    );
}

template<typename PostParams>
inline void load_path_post_processing_params(const YAML::Node& node, PostParams& param) {
    if (!node) return;
    read_opt(node, "use_jps", param.use_jps);
    read_int_min(
        node,
        "search_timeout_ms",
        param.search_timeout_ms,
        1,
        "planner_config.path_planning_params.search_timeout_ms must be > 0"
    );
    read_non_neg(
        node,
        "jps_start_snap_radius",
        param.jps_start_snap_radius,
        "planner_config.path_planning_params.jps_start_snap_radius"
    );
    read_opt(node, "max_traj_num", param.max_traj_num);
    read_opt(node, "dense_sample_resolution", param.dense_sample_resolution);
    read_opt(node, "rotation_penalty_weight", param.rotation_penalty_weight);
    read_opt(node, "safe_threshold", param.safe_threshold);
    read_opt(node, "max_vel", param.max_vel);
    read_opt(node, "max_acc", param.max_acc);
    read_opt(node, "time_resolution", param.time_resolution);
    read_opt(node, "min_traj_num", param.min_traj_num);
}

template<typename FoldParams>
inline void load_fold_params(const YAML::Node& node, FoldParams& param) {
    if (!node) return;
    read_non_neg(node, "fold_time", param.fold_time, "planner_config.fold_params.fold_time");
    read_non_neg(node, "unfold_time", param.unfold_time, "planner_config.fold_params.unfold_time");
    read_non_neg(node, "fold_margin", param.fold_margin, "planner_config.fold_params.fold_margin");
    read_non_neg(node, "gimbal_radius", param.gimbal_radius, "planner_config.fold_params.gimbal_radius");
    read_non_neg(node, "unfold_hysteresis", param.unfold_hysteresis, "planner_config.fold_params.unfold_hysteresis");
    read_non_neg(
        node,
        "unfold_confirm_time",
        param.unfold_confirm_time,
        "planner_config.fold_params.unfold_confirm_time"
    );
    read_pos(node, "feedback_timeout", param.feedback_timeout, "planner_config.fold_params.feedback_timeout");
    read_non_neg(
        node,
        "fold_timeout_margin",
        param.fold_timeout_margin,
        "planner_config.fold_params.fold_timeout_margin"
    );
    read_pos(node, "gate_brake_acc", param.gate_brake_acc, "planner_config.fold_params.gate_brake_acc");
    read_non_neg(node, "gate_stop_buffer", param.gate_stop_buffer, "planner_config.fold_params.gate_stop_buffer");
    read_pos(node, "lookahead_dt", param.lookahead_dt, "planner_config.fold_params.lookahead_dt");
    read_pos(node, "cmd_pub_rate", param.cmd_pub_rate, "planner_config.fold_params.cmd_pub_rate");
}

template<typename PlannerConfig>
inline void load_planner_config(const YAML::Node& node, PlannerConfig& config) {
    if (!node) return;
    if (node["replan_params"]) load_replan_param(node["replan_params"], config.replan_params);
    if (node["ma_spline_opt_params"])
        load_ma_spline_opt_config(node["ma_spline_opt_params"], config.ma_spline_opt_params);
    if (node["path_planning_params"])
        load_path_post_processing_params(node["path_planning_params"], config.path_planning_params);
}

template<typename MpcParam>
inline void load_mpc_param(const YAML::Node& node, MpcParam& param) {
    if (!node) return;
    read_opt(node, "N", param.N);
    read_opt(node, "dt", param.dt);
    if (node["Q"]) param.Q = load_matrix<4>(node["Q"]);
    if (node["QN"]) param.QN = load_matrix<4>(node["QN"]);
    if (node["R"]) param.R = load_matrix<2>(node["R"]);
    if (node["Rd"]) param.Rd = load_matrix<2>(node["Rd"]);
    if (node["x_min"]) param.x_min = load_vector<4>(node["x_min"]);
    if (node["x_max"]) param.x_max = load_vector<4>(node["x_max"]);
    if (node["u_min"]) param.u_min = load_vector<2>(node["u_min"]);
    if (node["u_max"]) param.u_max = load_vector<2>(node["u_max"]);
}

} // namespace utils::yaml_config
