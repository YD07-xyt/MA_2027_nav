#pragma once

#include "utils/logger.hpp"
#include "utils/planner_yaml_config.hpp"
#include "utils/type_utils.hpp"
#include <pcl/impl/point_types.hpp>
#include <utils/eigen_alias.hpp>

#include <cmath>
#include <stdexcept>
#include <string>

namespace pcl {
template<typename PointT>
class PointCloud;
} // namespace pcl

namespace rog_map {

using utils::Pose;
typedef pcl::PointXYZI PclPoint;
typedef pcl::PointCloud<PclPoint> PointCloud;

class Config {
public:
    Config() = default;

    Config(const std::string& cfg_path, const std::string& name_space = "rog_map") {
        using namespace utils::yaml_config;
        logger::info(logger::Parameter, "Load config file: {}", cfg_path);
        const YAML::Node root = find_path(YAML::LoadFile(cfg_path), name_space);

        // ---------- ROS 回调与可视化参数 ----------
        const YAML::Node ros_cb = child_map(root, "ros_callback");
        read_opt(ros_cb, "enable", ros_callback_en);
        read_opt(ros_cb, "odom_timeout", odom_timeout);

        const YAML::Node viz = child_map(root, "visualization");
        read_opt(viz, "time_rate", viz_time_rate);
        if (viz && viz["range"] && !viz["range"].IsNull()) {
            const YAML::Node r = viz["range"];
            if (!r.IsSequence() || r.size() != 3) {
                throw std::invalid_argument("Visualization range size is not 3!");
            }
            visualization_range = utils::Vec3f(r[0].as<double>(), r[1].as<double>(), r[2].as<double>());
        }

        // ---------- 输入点云预过滤参数 ----------
        read_opt(root, "intensity_thresh", intensity_thresh);
        read_opt(root, "point_filt_num", point_filt_num);
        if (point_filt_num <= 0) {
            logger::warn(
                logger::Parameter,
                "[map]point_filt_num should be larger or equal than 1, it is set to 1 now."
            );
            point_filt_num = 1;
        }

        // ---------- 2D 栅格地图参数 ----------
        // 边界按原点向四个方向的延伸量设置：x ∈ [-x_left, +x_right], y ∈ [-y_left, +y_right]
        const YAML::Node gm = child_map(root, "grid_map");
        read_opt(gm, "x_left", grid_map_x_left);
        read_opt(gm, "x_right", grid_map_x_right);
        read_opt(gm, "y_left", grid_map_y_left);
        read_opt(gm, "y_right", grid_map_y_right);
        read_opt(gm, "resolution", grid_map_resolution);
        read_opt(gm, "expand_chunk_m", grid_map_expand_chunk_m);
        if (!std::isfinite(grid_map_expand_chunk_m) || grid_map_expand_chunk_m <= 0.0) {
            logger::warn(logger::Parameter, "[map] invalid grid_map/expand_chunk_m, fallback to 4.0");
            grid_map_expand_chunk_m = 4.0;
        }
        if (gm && gm["max_map_size"] && !gm["max_map_size"].IsNull()) {
            const YAML::Node sz = gm["max_map_size"];
            bool valid_sz = false;
            if (sz.IsSequence() && sz.size() == 2) {
                try {
                    const double sx = sz[0].as<double>();
                    const double sy = sz[1].as<double>();
                    if (std::isfinite(sx) && std::isfinite(sy) && sx > 0.0 && sy > 0.0) {
                        grid_map_max_size_x = sx;
                        grid_map_max_size_y = sy;
                        valid_sz = true;
                    }
                } catch (const YAML::BadConversion&) {
                }
            }
            if (!valid_sz) {
                logger::warn(logger::Parameter, "[map] invalid grid_map/max_map_size, fallback to [80.0, 80.0]");
                grid_map_max_size_x = 80.0;
                grid_map_max_size_y = 80.0;
            }
        }
        read_opt(gm, "save_margin_cells", grid_map_save_margin_cells);
        if (grid_map_save_margin_cells < 0) grid_map_save_margin_cells = 0;
        read_opt(gm, "unknown_as_occupied", grid_map_unknown_as_occupied);

        // ---------- 感知后端（STVL 动态障碍 + 2.5D 静态先验 + 零先验在线 3D 建图）参数 ----------
        const YAML::Node perc = child_map(root, "perception");
        const YAML::Node robot = child_map(perc, "robot");
        read_opt(robot, "footprint_radius", perception_footprint_radius);
        read_opt(robot, "footprint_ground_offset", perception_footprint_ground_offset);
        read_opt(robot, "robot_height", perception_robot_height);

        const YAML::Node sensor = child_map(perc, "sensor");
        if (sensor && sensor["t_base_lidar"] && !sensor["t_base_lidar"].IsNull()) {
            perception_t_base_lidar =
                load_vector_checked<3>(sensor["t_base_lidar"], "rog_map/perception/sensor/t_base_lidar");
        }
        if (sensor && sensor["rpy_deg"] && !sensor["rpy_deg"].IsNull()) {
            perception_rpy_deg = load_vector_checked<3>(sensor["rpy_deg"], "rog_map/perception/sensor/rpy_deg");
        }
        read_opt(sensor, "fov_min_elev_deg", perception_fov_min_elev_deg);
        read_opt(sensor, "fov_max_elev_deg", perception_fov_max_elev_deg);
        read_opt(sensor, "fov_margin_deg", perception_fov_margin_deg);
        read_opt(sensor, "min_range", perception_sensor_min_range);
        read_opt(sensor, "max_range", perception_sensor_max_range);
        if (sensor && sensor["self_filter_min"] && !sensor["self_filter_min"].IsNull()) {
            perception_self_filter_min =
                load_vector_checked<3>(sensor["self_filter_min"], "rog_map/perception/sensor/self_filter_min");
        }
        if (sensor && sensor["self_filter_max"] && !sensor["self_filter_max"].IsNull()) {
            perception_self_filter_max =
                load_vector_checked<3>(sensor["self_filter_max"], "rog_map/perception/sensor/self_filter_max");
        }

        const YAML::Node mapping = child_map(perc, "mapping");
        read_opt(mapping, "trust_range", perception_map_trust_range);
        read_opt(mapping, "clear_range", perception_map_clear_range);
        read_opt(mapping, "clear_stop_margin", perception_map_clear_stop_margin);
        read_opt(mapping, "min_z", perception_map_min_z);
        read_opt(mapping, "max_z", perception_map_max_z);
        read_opt(mapping, "static_min_hits", perception_map_static_min_hits);
        read_opt(mapping, "static_clear_ratio", perception_map_static_clear_ratio);
        read_opt(mapping, "preview_radius", perception_map_preview_radius);
        read_opt(mapping, "tilt_jump_deg", perception_map_tilt_jump_deg);
        read_opt(mapping, "tilt_hold_frames", perception_map_tilt_hold_frames);
        read_opt(mapping, "max_slope_deg", perception_map_max_slope_deg);
        read_opt(mapping, "step_tol", perception_map_step_tol);
        read_opt(mapping, "plane_rms_max", perception_map_plane_rms_max);
        read_opt(mapping, "max_surface_thickness", perception_map_max_surface_thickness);
        read_opt(mapping, "min_overhang_clearance", perception_map_min_overhang_clearance);
        read_opt(mapping, "overhang_ground_radius", perception_map_overhang_ground_radius);

        const YAML::Node nav = child_map(perc, "navigation");
        read_opt(nav, "max_range", perception_nav_max_range);
        read_opt(nav, "wall_suppress_dist", perception_nav_wall_suppress_dist);
        read_opt(nav, "ground_margin_base", perception_nav_ground_margin_base);
        read_opt(nav, "ground_margin_per_m", perception_nav_ground_margin_per_m);
        read_opt(nav, "dynamic_max_height", perception_nav_dynamic_max_height);
        read_opt(nav, "overhang_margin", perception_nav_overhang_margin);
        read_opt(nav, "tunnel_clearance_z", perception_nav_tunnel_clearance_z);
        read_opt(nav, "ray_clear_margin", perception_nav_ray_clear_margin);
        read_opt(nav, "miss_clear_frames", perception_nav_miss_clear_frames);
        read_opt(nav, "decay_in_fov_sec", perception_nav_decay_in_fov_sec);
        read_opt(nav, "decay_blind_sec", perception_nav_decay_blind_sec);
        read_opt(nav, "confirm_min_frames", perception_nav_confirm_min_frames);
        read_opt(nav, "fast_confirm_with_neighbor", perception_nav_fast_confirm_with_neighbor);
        read_opt(nav, "tilt_jump_deg", perception_nav_tilt_jump_deg);
        read_opt(nav, "tilt_hold_frames", perception_nav_tilt_hold_frames);
        read_opt(nav, "drift_max_abs", perception_nav_drift_max_abs);
        read_opt(nav, "drift_min_samples", perception_nav_drift_min_samples);
    }

    // ---------- ROS 回调、可视化与输入过滤参数 ----------
    bool ros_callback_en {true};
    double odom_timeout {0.05};
    double viz_time_rate {0.0};
    utils::Vec3f visualization_range {100.0, 60.0, 4.0};
    int intensity_thresh {-1};
    int point_filt_num {1};

    // ---------- 2D grid_map 参数 ----------
    double grid_map_x_left {20.5};
    double grid_map_x_right {20.5};
    double grid_map_y_left {8.0};
    double grid_map_y_right {8.0};
    double grid_map_resolution {0.05};
    double grid_map_expand_chunk_m {4.0};
    double grid_map_max_size_x {80.0};
    double grid_map_max_size_y {80.0};
    int grid_map_save_margin_cells {2};
    bool grid_map_unknown_as_occupied {true};

    // ---------- perception (stvl_prior) 参数 ----------
    double perception_footprint_radius {0.20};
    double perception_footprint_ground_offset {0.0};
    float perception_robot_height {0.3f};

    Eigen::Vector3d perception_t_base_lidar {0.0, 0.0, 0.0};
    Eigen::Vector3d perception_rpy_deg {0.0, 0.0, 0.0};
    double perception_fov_min_elev_deg {-7.0};
    double perception_fov_max_elev_deg {52.0};
    double perception_fov_margin_deg {3.0};
    double perception_sensor_min_range {0.20};
    double perception_sensor_max_range {15.0};
    Eigen::Vector3d perception_self_filter_min {-0.30, -0.30, -0.05};
    Eigen::Vector3d perception_self_filter_max {0.30, 0.30, 0.35};

    double perception_map_trust_range {4.0};
    double perception_map_clear_range {8.0};
    double perception_map_clear_stop_margin {0.15};
    double perception_map_min_z {-1.0};
    double perception_map_max_z {2.5};
    int perception_map_static_min_hits {2};
    float perception_map_static_clear_ratio {2.0f};
    double perception_map_preview_radius {4.5};
    double perception_map_tilt_jump_deg {5.0};
    int perception_map_tilt_hold_frames {3};
    float perception_map_max_slope_deg {25.0f};
    float perception_map_step_tol {0.03f};
    float perception_map_plane_rms_max {0.035f};
    float perception_map_max_surface_thickness {0.11f};
    float perception_map_min_overhang_clearance {0.225f};
    int perception_map_overhang_ground_radius {6};

    double perception_nav_max_range {5.0};
    double perception_nav_wall_suppress_dist {0.08};
    float perception_nav_ground_margin_base {0.06f};
    float perception_nav_ground_margin_per_m {0.012f};
    float perception_nav_dynamic_max_height {0.85f};
    float perception_nav_overhang_margin {0.06f};
    float perception_nav_tunnel_clearance_z {0.22f};
    float perception_nav_ray_clear_margin {0.15f};
    int perception_nav_miss_clear_frames {2};
    float perception_nav_decay_in_fov_sec {0.35f};
    float perception_nav_decay_blind_sec {0.45f};
    int perception_nav_confirm_min_frames {2};
    bool perception_nav_fast_confirm_with_neighbor {true};
    double perception_nav_tilt_jump_deg {5.0};
    int perception_nav_tilt_hold_frames {3};
    float perception_nav_drift_max_abs {0.35f};
    int perception_nav_drift_min_samples {30};
};

} // namespace rog_map
