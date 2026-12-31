#pragma once

#include "map/core/grid_map.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace path_planning::detail {

// 调用方先判定起点越界是否允许。反向从图内落点逐格回溯，只跳过入图前的图外前缀。
inline auto clear_snap_segment(
    const grid_map::GridMap& map,
    const Eigen::Vector2d& start,
    const Eigen::Vector2d& target,
    double threshold
) -> bool {
    const auto& geom = map.geometry();
    if (!start.allFinite() || !geom.isInside(target)) return false;
    const bool inside = geom.isInside(start);
    if (inside && map.isOccupied(geom.posToIndex(start))) return false;

    Eigen::Vector2i cell = geom.posToIndex(target);
    const Eigen::Vector2d delta = start - target;
    const int sx = delta.x() > 0.0 ? 1 : -1;
    const int sy = delta.y() > 0.0 ? 1 : -1;
    const double inf = std::numeric_limits<double>::infinity();
    const double dx = delta.x() == 0.0 ? inf : geom.resolution / std::abs(delta.x());
    const double dy = delta.y() == 0.0 ? inf : geom.resolution / std::abs(delta.y());
    // FSM 外推落点不一定是格心，首次跨格只走到当前格的出边。
    const auto first_edge = [&](int axis, int step) {
        if (delta[axis] == 0.0) return inf;
        const double edge = geom.origin[axis] + (cell[axis] + (step > 0)) * geom.resolution;
        return std::max(0.0, (edge - target[axis]) / delta[axis]);
    };
    double tx = first_edge(0, sx);
    double ty = first_edge(1, sy);
    double t = 0.0;
    double clearance = threshold;
    while (geom.isInside(cell)) {
        if (map.isOccupied(cell)) return false;
        const double next = std::min({tx, ty, 1.0});
        // 正向允许从膨胀带退离，达到安全距离后不能再进入膨胀带。虚拟墙入图处净空可为零。
        for (double sample: {0.5 * (t + next), next}) {
            const Eigen::Vector2d p = target + sample * delta;
            if (!geom.isInside(p)) continue;
            const double d = map.getDistance(p);
            if (!(d >= 0.0) || std::min(d, threshold) > clearance + 1e-9) return false;
            clearance = std::min(clearance, d);
        }
        if (next >= 1.0) return true;
        // 穿角时两侧格也要查，避免短暂穿墙被等距采样漏掉。
        if (std::abs(tx - ty) <= 1e-12) {
            const Eigen::Vector2i side_x(cell.x() + sx, cell.y());
            const Eigen::Vector2i side_y(cell.x(), cell.y() + sy);
            if (geom.isInside(side_x) && map.isOccupied(side_x)) return false;
            if (geom.isInside(side_y) && map.isOccupied(side_y)) return false;
        }
        if (tx == next) {
            cell.x() += sx;
            tx += dx;
        }
        if (ty == next) {
            cell.y() += sy;
            ty += dy;
        }
        t = next;
    }
    return !inside;
}

} // namespace path_planning::detail
