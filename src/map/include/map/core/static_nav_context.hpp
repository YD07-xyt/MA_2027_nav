#pragma once

#include "map/core/grid_map.hpp"
#include "map/core/static_terrain_prior.hpp"

#include <memory>

namespace ma_map {

// 导航模式感知所需的只读静态上下文快照：
// - static_esdf      : 仅由 StaticMapLayer 计算的纯静态 ESDF（绝不被动态障碍污染），未加载静态图时为 nullptr。
// - terrain_prior    : 可选 2.5D 静态地面/悬空先验（.terrain.bin），未加载或缺失时为 nullptr。
// - current_snapshot : 当前已发布的 2D 地图快照（用于无锁查询 TUNNEL 等语义层）。
struct StaticNavContext {
    grid_map::GridMap::ConstPtr static_esdf;
    std::shared_ptr<const StaticTerrainPrior> terrain_prior;
    grid_map::GridMap::ConstPtr current_snapshot;
};

} // namespace ma_map
