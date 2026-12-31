#include "path_planning/search/jps.h"
#include "path_planning/detail/clear_snap_segment.hpp"
#include "utils/logger.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <limits>
#include <queue>
#include <utility>

namespace path_planning {

namespace {
    constexpr double K_SQRT2 = 1.4142135623730951; // 对角步长(栅格单位)
}

struct JPS::SearchBudget {
    std::chrono::steady_clock::time_point deadline;
    unsigned steps = 0;
    bool timed_out = false;

    auto expired() -> bool {
        if (std::chrono::steady_clock::now() < deadline) return false;
        timed_out = true;
        logger::error(logger::planning, "JPS timeout!");
        return true;
    }

    // 起点恢复枚举和对角主射线共用计数器。
    auto poll() -> bool {
        return ++steps % 256 == 0 && expired();
    }
};

auto JPS::sync_map_cache(const grid_map::GridMap& map) -> bool {
    const Eigen::Vector2i voxel_num = map.getVoxelNum();
    nx_ = voxel_num.x();
    ny_ = voxel_num.y();
    origin_ = map.getOrigin();
    resolution_ = map.getResolution();

    if (nx_ <= 0 || ny_ <= 0 || resolution_ <= 0.0) {
        return false;
    }

    const size_t n = static_cast<size_t>(nx_) * static_cast<size_t>(ny_);
    if (map.esdfData().size() != n) {
        return false;
    }
    if (open_gen_.size() != n) {
        open_gen_.assign(n, 0);
        closed_gen_.assign(n, 0);
        g_score_.assign(n, 0.0);
        f_score_.assign(n, 0.0);
        parent_.assign(n, -1);
        search_gen_ = 0; // 数组刚被整体清零,代际可以安全复位
    }
    // 注意:尺寸不变时不能重置 search_gen_。代际计数器必须保持单调递增:一旦被重置,
    // 下一次搜索会复用 gen=1,上一轮搜索写入的 closed_gen_/open_gen_ 会被误认为
    // 是当前轮的记录,导致起点节点弹出时被当作"过期条目"跳过,搜索立刻以 expanded=0 失败。

    const uint64_t esdf_rev = map.esdf_revision();
    const bool cache_hit = cache_valid_ && esdf_rev != 0 && cached_esdf_revision_ == esdf_rev
        && cached_safe_threshold_ == safe_threshold_ && blocked_cache_.size() == n;
    if (!cache_hit) {
        blocked_cache_.assign(n, 0); // ESDF/阈值/尺寸变化时清空占用缓存
        cached_esdf_revision_ = esdf_rev;
        cached_safe_threshold_ = safe_threshold_;
        cache_valid_ = (esdf_rev != 0);
    }
    return true;
}

auto JPS::cache_blocked(const grid_map::GridMap& map, int x, int y) const -> bool {
    const int a = addr(x, y);

    // 栅格中心求值与 esdfData()[a] 等价；越界策略为 OCCUPIED 时取 min(esdf, d_bound)
    double dist = map.esdfData()[static_cast<size_t>(a)];
    if (map.outOfBoundsPolicy() == grid_map::OutOfBoundsPolicy::OCCUPIED) {
        const int edge_cells = std::min({x, nx_ - 1 - x, y, ny_ - 1 - y});
        const double d_bound = (static_cast<double>(edge_cells) + 0.5) * resolution_;
        dist = std::min(dist, d_bound);
    }
    blocked_cache_[a] = (dist < safe_threshold_) ? -1 : 1;
    return blocked_cache_[a] < 0;
}

auto JPS::heuristic_cells(int dx, int dy) -> double {
    dx = std::abs(dx);
    dy = std::abs(dy);
    const int mn = std::min(dx, dy);
    const int mx = std::max(dx, dy);
    return static_cast<double>(mx) + (K_SQRT2 - 1.0) * static_cast<double>(mn);
}

inline auto JPS::has_forced_neighbor(const grid_map::GridMap& map, int x, int y, int dx, int dy) const -> bool {
    if (dx != 0 && dy != 0) {
        // 对角来向:强制邻居为 (x-dx, y+dy) 或 (x+dx, y-dy)
        if (blocked(map, x - dx, y) && !blocked(map, x - dx, y + dy)) return true;
        if (blocked(map, x, y - dy) && !blocked(map, x + dx, y - dy)) return true;
    } else if (dx != 0) {
        // 水平来向:强制邻居为 (x+dx, y+1) 或 (x+dx, y-1)
        if (blocked(map, x, y + 1) && !blocked(map, x + dx, y + 1)) return true;
        if (blocked(map, x, y - 1) && !blocked(map, x + dx, y - 1)) return true;
    } else {
        // 垂直来向:强制邻居为 (x+1, y+dy) 或 (x-1, y+dy)
        if (blocked(map, x + 1, y) && !blocked(map, x + 1, y + dy)) return true;
        if (blocked(map, x - 1, y) && !blocked(map, x - 1, y + dy)) return true;
    }
    return false;
}

auto JPS::jump_ray(
    const grid_map::GridMap& map,
    int x,
    int y,
    int dx,
    int dy,
    Eigen::Vector2i& jp,
    SearchBudget& budget
) const -> bool {
    // 正交扫描没有子射线。局部计数避免每格写共享预算，也让编译器消去固定轴的分支。
    const auto straight = [&](int sx, int sy, int ix, int iy) {
        for (unsigned step = 1;; ++step) {
            if (step % 256 == 0 && budget.expired()) return false;
            sx += ix;
            sy += iy;
            if (sx != goal_x_ || sy != goal_y_) {
                if (blocked(map, sx, sy)) return false;
                if (!has_forced_neighbor(map, sx, sy, ix, iy)) continue;
            }
            jp << sx, sy;
            return true;
        }
    };
    if (dy == 0) return straight(x, y, dx, 0);
    if (dx == 0) return straight(x, y, 0, dy);
    int cx = x;
    int cy = y;
    while (true) {
        if (++budget.steps % 16 == 0 && budget.expired()) return false;
        const int nx = cx + dx;
        const int ny = cy + dy;

        // 终点所在栅格可以直接终止射线,即使其栅格中心落在膨胀区内
        // (精确终点坐标已在入口处校验为无碰撞)。
        if (nx == goal_x_ && ny == goal_y_) {
            jp << nx, ny;
            return true;
        }
        if (blocked(map, nx, ny)) return false; // 撞到障碍物或地图边界

        cx = nx;
        cy = ny;

        // 存在强制邻居 -> (cx, cy) 是跳点。
        if (has_forced_neighbor(map, cx, cy, dx, dy)) {
            jp << cx, cy;
            return true;
        }
        // 对角移动:若两个正交分量射线中任意一条能找到跳点
        // (前方存在必然转向),则 (cx, cy) 是跳点。
        if (straight(cx, cy, dx, 0) || (!budget.timed_out && straight(cx, cy, 0, dy))) {
            jp << cx, cy;
            return true;
        }
        if (budget.timed_out) return false;
    }
}

auto JPS::neighbor_directions(const grid_map::GridMap& map, int x, int y, int in_dx, int in_dy, int dirs[8][2]) const
    -> int {
    int n = 0;
    const auto add = [&](int dx, int dy) {
        for (int i = 0; i < n; ++i) {
            if (dirs[i][0] == dx && dirs[i][1] == dy) return;
        }
        dirs[n][0] = dx;
        dirs[n][1] = dy;
        ++n;
    };

    if (in_dx == 0 && in_dy == 0) {
        // 起点节点:没有父节点,扫描全部 8 个方向。
        for (int dx = -1; dx <= 1; ++dx) {
            for (int dy = -1; dy <= 1; ++dy) {
                if (dx == 0 && dy == 0) continue;
                add(dx, dy);
            }
        }
        return n;
    }

    if (in_dx != 0 && in_dy != 0) {
        // 对角来向:自然方向 = 继续沿对角 + 两个正交分量,
        // 再加上两个强制邻居方向。
        add(in_dx, in_dy);
        add(in_dx, 0);
        add(0, in_dy);
        if (blocked(map, x - in_dx, y) && !blocked(map, x - in_dx, y + in_dy)) add(-in_dx, in_dy);
        if (blocked(map, x, y - in_dy) && !blocked(map, x + in_dx, y - in_dy)) add(in_dx, -in_dy);
    } else if (in_dx != 0) {
        // 水平来向。
        add(in_dx, 0);
        add(in_dx, 1);
        add(in_dx, -1);
        if (blocked(map, x, y + 1) && !blocked(map, x + in_dx, y + 1)) add(in_dx, 1);
        if (blocked(map, x, y - 1) && !blocked(map, x + in_dx, y - 1)) add(in_dx, -1);
    } else {
        // 垂直来向。
        add(0, in_dy);
        add(1, in_dy);
        add(-1, in_dy);
        if (blocked(map, x + 1, y) && !blocked(map, x + 1, y + in_dy)) add(1, in_dy);
        if (blocked(map, x - 1, y) && !blocked(map, x - 1, y + in_dy)) add(-1, in_dy);
    }
    return n;
}

auto JPS::check_collision(const grid_map::GridMap& map, const Eigen::Vector2d& pos) const -> bool {
    return map.isCollision(pos, safe_threshold_);
}

auto JPS::reconstruct_path(int goal_lin) const -> std::vector<Eigen::Vector2d> {
    std::vector<Eigen::Vector2d> path;
    int cur = goal_lin;
    while (cur >= 0) {
        const int x = cur / ny_;
        const int y = cur % ny_;
        path.emplace_back(
            (x + 0.5) * resolution_ + origin_.x(),
            (y + 0.5) * resolution_ + origin_.y());
        cur = parent_[cur];
    }
    std::reverse(path.begin(), path.end());
    return path;
}

auto JPS::jps_search(
    const grid_map::GridMap& map,
    const Eigen::Vector2d& start,
    const Eigen::Vector2d& goal,
    int timeout_ms
) -> std::vector<Eigen::Vector2d> {
    if (timeout_ms <= 0) return {};
    SearchBudget budget {std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms)};

    if (!sync_map_cache(map)) {
        logger::error(logger::planning, "JPS: map is not set!");
        return {};
    }

    // 起点可在安全距离内退离，但不能从实体障碍内部起步。
    const bool start_too_close = check_collision(map, start);
    if (start_too_close && map.isCollision(start)) {
        logger::error(logger::planning, "JPS: start point in collision!");
        return {};
    }
    if (check_collision(map, goal)) {
        logger::error(logger::planning, "JPS: goal point in collision!");
        return {};
    }

    // 图外起点不能先截断到边界，否则会少算恢复距离。
    Eigen::Vector2i root_idx;
    Eigen::Vector2i goal_idx;
    const bool inside = map.isInsideMap(start);
    if (inside) map.posToIndex(start, root_idx);
    map.posToIndex(goal, goal_idx);
    goal_idx.x() = std::clamp(goal_idx.x(), 0, nx_ - 1);
    goal_idx.y() = std::clamp(goal_idx.y(), 0, ny_ - 1);

    const bool start_snapped = !inside || start_too_close || blocked(map, root_idx.x(), root_idx.y())
        || !has_free_neighbor(map, root_idx.x(), root_idx.y());
    if (start_snapped && !find_navigable_cell(map, start, root_idx, budget)) {
        if (budget.timed_out || budget.expired()) return {};
        logger::error(
            logger::planning,
            "JPS: no navigable cell within {:.2f} m of start=({:.3f},{:.3f})",
            max_snap_radius_,
            start.x(),
            start.y()
        );
        return {};
    }
    if (start_snapped) {
        if (budget.expired()) return {};
        logger::warn(
            logger::planning,
            "JPS: start not navigable, snapped ({:.3f},{:.3f}) -> ({:.3f},{:.3f})",
            start.x(),
            start.y(),
            (root_idx.x() + 0.5) * resolution_ + origin_.x(),
            (root_idx.y() + 0.5) * resolution_ + origin_.y()
        );
    }

    // ---- 单次搜索的状态 ----
    if (++search_gen_ <= 0) { // int32 溢出保护
        std::fill(open_gen_.begin(), open_gen_.end(), 0);
        std::fill(closed_gen_.begin(), closed_gen_.end(), 0);
        search_gen_ = 1;
    }
    const int32_t gen = search_gen_;

    goal_x_ = goal_idx.x();
    goal_y_ = goal_idx.y();

    const int start_lin = addr(root_idx.x(), root_idx.y());
    const int goal_lin = addr(goal_idx.x(), goal_idx.y());

    using HeapEntry = std::pair<double, int>;
    std::priority_queue<HeapEntry, std::vector<HeapEntry>, std::greater<HeapEntry>> open;

    g_score_[start_lin] = 0.0;
    f_score_[start_lin] = heuristic_cells(goal_idx.x() - root_idx.x(), goal_idx.y() - root_idx.y());
    parent_[start_lin] = -1;
    open_gen_[start_lin] = gen;
    open.emplace(f_score_[start_lin], start_lin);

    int expanded = 0;

    while (!open.empty()) {
        if (budget.expired()) return {};

        const auto [f, lin] = open.top();
        open.pop();

        // 跳过过期堆条目(已展开,或被更小的 f 取代)。
        if (closed_gen_[lin] == gen || f_score_[lin] != f) continue;

        if (lin == goal_lin) {
            auto path = reconstruct_path(goal_lin);
            // 恢复格与终点同格时，避免精确终点覆盖刚验证过的恢复格心。
            if (!start_snapped) path.front() = start;
            if (path.size() == 1 && path.front() != goal) path.push_back(goal);
            path.back() = goal;
            if (budget.expired()) return {};
            return path;
        }

        closed_gen_[lin] = gen;
        ++expanded;

        const int x = lin / ny_;
        const int y = lin % ny_;

        // 来向(父节点 -> 当前节点的方向),用于剪枝。
        int in_dx = 0;
        int in_dy = 0;
        const int p_lin = parent_[lin];
        if (p_lin >= 0) {
            in_dx = std::clamp(x - p_lin / ny_, -1, 1);
            in_dy = std::clamp(y - p_lin % ny_, -1, 1);
        }

        int dirs[8][2];
        const int ndirs = neighbor_directions(map, x, y, in_dx, in_dy, dirs);

        for (int i = 0; i < ndirs; ++i) {
            const int dx = dirs[i][0];
            const int dy = dirs[i][1];

            Eigen::Vector2i jp;
            if (!jump_ray(map, x, y, dx, dy, jp, budget)) {
                if (budget.timed_out) return {};
                continue;
            }

            const int jlin = addr(jp.x(), jp.y());
            if (closed_gen_[jlin] == gen) continue; // 一致启发 -> 已展开节点不可能再被改进

            const int steps = std::max(std::abs(jp.x() - x), std::abs(jp.y() - y));
            const double step_cost = (dx != 0 && dy != 0) ? K_SQRT2 : 1.0;
            const double tentative_g = g_score_[lin] + static_cast<double>(steps) * step_cost;

            const double old_g = (open_gen_[jlin] == gen)
                                     ? g_score_[jlin]
                                     : std::numeric_limits<double>::infinity();
            if (tentative_g < old_g) {
                g_score_[jlin] = tentative_g;
                f_score_[jlin] = tentative_g + heuristic_cells(goal_idx.x() - jp.x(), goal_idx.y() - jp.y());
                parent_[jlin] = lin;
                open_gen_[jlin] = gen;
                open.emplace(f_score_[jlin], jlin);
            }
        }
    }

    if (budget.expired()) return {};
    // open set 耗尽 -> 无路径。记录足够的上下文以便诊断失败原因
    // (例如起点被 clamp 到地图边界且其邻居全部被占用)。
    logger::error(
        logger::planning,
        "JPS: no path! start=({:.3f},{:.3f}) goal=({:.3f},{:.3f}) root_cell=({},{}) goal_cell=({},{}) "
        "map={}x{} res={:.3f} snapped={} root_blocked={} n_blocked_neighbors={} expanded={}",
        start.x(),
        start.y(),
        goal.x(),
        goal.y(),
        root_idx.x(),
        root_idx.y(),
        goal_idx.x(),
        goal_idx.y(),
        nx_,
        ny_,
        resolution_,
        start_snapped,
        blocked(map, root_idx.x(), root_idx.y()),
        blocked_neighbor_count(map, root_idx.x(), root_idx.y()),
        expanded
    );
    return {};
}

// 8 个邻居中是否至少有一个自由栅格。
auto JPS::has_free_neighbor(const grid_map::GridMap& map, int x, int y) const -> bool {
    for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
            if (dx == 0 && dy == 0) continue;
            if (!blocked(map, x + dx, y + dy)) return true;
        }
    }
    return false;
}

// 8 个邻居中被占用栅格的个数(用于诊断日志)。
auto JPS::blocked_neighbor_count(const grid_map::GridMap& map, int x, int y) const -> int {
    int cnt = 0;
    for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
            if (dx == 0 && dy == 0) continue;
            if (blocked(map, x + dx, y + dy)) ++cnt;
        }
    }
    return cnt;
}

// 矩形仅限枚举范围；用精确起点到格心的距离筛选并择近。
auto JPS::find_navigable_cell(
    const grid_map::GridMap& map,
    const Eigen::Vector2d& start,
    Eigen::Vector2i& out,
    SearchBudget& budget
) const -> bool {
    if (max_snap_radius_ <= 0.0 || budget.expired()) return false;
    const auto bound = [&](int axis, double offset, int size) {
        const double index = (start[axis] + offset - origin_[axis]) / resolution_;
        return static_cast<int>(std::clamp(index, 0.0, static_cast<double>(size - 1)));
    };
    const int xmin = bound(0, -max_snap_radius_, nx_);
    const int xmax = bound(0, max_snap_radius_, nx_);
    const int ymin = bound(1, -max_snap_radius_, ny_);
    const int ymax = bound(1, max_snap_radius_, ny_);
    double best = max_snap_radius_;
    bool found = false;
    for (int x = xmin; x <= xmax; ++x) {
        for (int y = ymin; y <= ymax; ++y) {
            if (budget.poll()) return false;
            const Eigen::Vector2i cell(x, y);
            Eigen::Vector2d center;
            map.indexToPos(cell, center);
            const double distance = (center - start).norm();
            if (distance > best || (found && distance == best)) continue;
            if (blocked(map, x, y) || !has_free_neighbor(map, x, y)) continue;
            if (!detail::clear_snap_segment(map, start, center, safe_threshold_)) continue;
            out = cell;
            best = distance;
            found = true;
        }
    }
    return found;
}

} // namespace path_planning
