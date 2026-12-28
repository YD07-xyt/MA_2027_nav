#pragma once

#include "map/3d_occ_map/config.hpp"
#include "map/perception/online_terrain_mapper.hpp"
#include "map/perception/sensor_model.hpp"

namespace ma_map::detail {

inline auto makeSensorModelConfig(const rog_map::Config& cfg) -> SensorModel::Config {
    SensorModel::Config scfg;
    scfg.t_base_lidar = cfg.perception_t_base_lidar;
    scfg.rpy_deg = cfg.perception_rpy_deg;
    scfg.fov_min_elev_deg = cfg.perception_fov_min_elev_deg;
    scfg.fov_max_elev_deg = cfg.perception_fov_max_elev_deg;
    scfg.fov_margin_deg = cfg.perception_fov_margin_deg;
    scfg.min_range = cfg.perception_sensor_min_range;
    scfg.max_range = cfg.perception_sensor_max_range;
    scfg.self_filter_min = cfg.perception_self_filter_min;
    scfg.self_filter_max = cfg.perception_self_filter_max;
    return scfg;
}

inline auto
applySharedOnlineTerrainMapperConfig(const rog_map::Config& cfg, OnlineTerrainMapper::Config& mcfg) -> void {
    mcfg.trust_range = cfg.perception_map_trust_range;
    mcfg.clear_range = cfg.perception_map_clear_range;
    mcfg.clear_stop_margin = cfg.perception_map_clear_stop_margin;
    mcfg.min_z = cfg.perception_map_min_z;
    mcfg.max_z = cfg.perception_map_max_z;
    mcfg.static_min_hits = cfg.perception_map_static_min_hits;
    mcfg.static_clear_ratio = cfg.perception_map_static_clear_ratio;
    mcfg.tilt_jump_deg = cfg.perception_map_tilt_jump_deg;
    mcfg.tilt_hold_frames = cfg.perception_map_tilt_hold_frames;
}

inline auto makeOnlineTerrainMapperConfig(const rog_map::Config& cfg) -> OnlineTerrainMapper::Config {
    OnlineTerrainMapper::Config mcfg;
    applySharedOnlineTerrainMapperConfig(cfg, mcfg);
    mcfg.resolution = cfg.grid_map_resolution;
    mcfg.preview_radius = cfg.perception_map_preview_radius;
    mcfg.footprint_radius = cfg.perception_footprint_radius;
    mcfg.footprint_ground_offset = cfg.perception_footprint_ground_offset;
    mcfg.terrain.robot_height = cfg.perception_robot_height;
    mcfg.terrain.min_overhang_clearance = cfg.perception_map_min_overhang_clearance;
    mcfg.terrain.max_slope_deg = cfg.perception_map_max_slope_deg;
    mcfg.terrain.step_tol = cfg.perception_map_step_tol;
    mcfg.terrain.plane_rms_max = cfg.perception_map_plane_rms_max;
    mcfg.terrain.max_surface_thickness = cfg.perception_map_max_surface_thickness;
    mcfg.terrain.overhang_ground_radius = cfg.perception_map_overhang_ground_radius;
    return mcfg;
}

} // namespace ma_map::detail
