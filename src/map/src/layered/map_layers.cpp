#include "map/layered/map_layers.hpp"

#include "../core/map_internal_utils.hpp"
#include "utils/logger.hpp"

#include <algorithm>
#include <cmath>

namespace ma_map {

namespace {

    // 把 terrain 格中心映射到 2D 细格：向内收缩 1/4 细格避免边界浮点截断跳格，
    // 并直接跳过完全落在地图外的格，防止 OOB 点被 clamp 到边界产生幽灵障碍或误清边界。
    template<typename F>
    auto forEachTerrainCell(
        const grid_map::GridGeometry& geom,
        const utils::vec_E<utils::Vec3f>& cells,
        double terrain_res,
        F&& fn
    ) -> void {
        if (!geom.isValid() || cells.empty()) return;
        const double half_span = std::max(0.0, 0.5 * terrain_res - 0.25 * geom.resolution);
        const Eigen::Vector2d half_vec(half_span, half_span);
        for (const auto& c: cells) {
            if (!std::isfinite(c.x()) || !std::isfinite(c.y())) continue;
            const Eigen::Vector2d center(c.x(), c.y());
            const detail::GridWindow w = detail::worldBoxToGridWindow(geom, center - half_vec, center + half_vec);
            if (w.empty()) continue;
            for (int x = w.x_lo; x <= w.x_hi; ++x) {
                for (int y = w.y_lo; y <= w.y_hi; ++y) {
                    fn(x, y);
                }
            }
        }
    }

} // namespace

// ==================== StaticMapLayer ====================

auto StaticMapLayer::resize(const grid_map::GridGeometry& new_geom, const Eigen::Vector2i& shift, bool preserve_data)
    -> void {
    if (!new_geom.isValid()) {
        geom_ = grid_map::GridGeometry {};
        occ_.clear();
        cells_.clear();
        terrain_prior_.reset();
        has_loaded_cells_ = false;
        from_binary_matrix_ = false;
        return;
    }

    detail::resizeGridBuffer<uint8_t>(occ_, geom_, new_geom, shift, preserve_data, 0);
    detail::resizeGridBuffer<CellState>(cells_, geom_, new_geom, shift, preserve_data, CellState::UNKNOWN);
    terrain_prior_.reset();
    from_binary_matrix_ = false;
    if (!preserve_data || !geom_.isValid()) has_loaded_cells_ = false;
    geom_ = new_geom;
}

auto StaticMapLayer::reset() -> void {
    std::fill(occ_.begin(), occ_.end(), 0);
    std::fill(cells_.begin(), cells_.end(), CellState::UNKNOWN);
    terrain_prior_.reset();
    has_loaded_cells_ = false;
    from_binary_matrix_ = false;
}

auto StaticMapLayer::load(const LoadedMap& loaded) -> void {
    geom_ = loaded.geometry;
    occ_ = loaded.occupancy;
    cells_ = loaded.cells;
    if (loaded.terrain_prior.has_value() && loaded.terrain_prior->isValid()
        && loaded.terrain_prior->geometry == loaded.geometry)
    {
        terrain_prior_ = std::make_shared<StaticTerrainPrior>(*loaded.terrain_prior);
    } else {
        terrain_prior_.reset();
    }
    has_loaded_cells_ = geom_.isValid();
    from_binary_matrix_ = false;
}

auto StaticMapLayer::setOccupancyMatrix(const grid_map::RowMatrixXi& mat, bool* changed) -> bool {
    if (!geom_.isValid() || mat.rows() != geom_.voxel_num.x() || mat.cols() != geom_.voxel_num.y()) {
        logger::error(
            logger::MaMap,
            "StaticMapLayer::setOccupancyMatrix size mismatch: got {}x{}, expected {}x{}",
            mat.rows(),
            mat.cols(),
            geom_.voxel_num.x(),
            geom_.voxel_num.y()
        );
        return false;
    }
    const size_t n = geom_.cellCount();
    const int* src = mat.data();

    if (has_loaded_cells_ && from_binary_matrix_ && occ_.size() == n && cells_.size() == n) {
        const uint8_t* dst = occ_.data();
        size_t i = 0;
        bool equal = true;
        for (; i + 64 <= n; i += 64) {
            uint8_t diff = 0;
            for (size_t k = 0; k < 64; ++k) {
                diff |= static_cast<uint8_t>((src[i + k] != 0) != (dst[i + k] != 0));
            }
            if (diff != 0) {
                equal = false;
                break;
            }
        }
        if (equal) {
            for (; i < n; ++i) {
                if ((src[i] != 0) != (dst[i] != 0)) {
                    equal = false;
                    break;
                }
            }
        }
        if (equal) {
            if (changed) {
                *changed = false;
            }
            return true;
        }
        for (; i < n; ++i) {
            const uint8_t v = src[i] != 0 ? 1 : 0;
            occ_[i] = v;
            cells_[i] = v != 0 ? CellState::OCCUPIED : CellState::FREE;
        }
        if (changed) {
            *changed = true;
        }
        return true;
    }

    occ_.resize(n);
    cells_.resize(n);
    for (size_t i = 0; i < n; ++i) {
        const uint8_t v = src[i] != 0 ? 1 : 0;
        occ_[i] = v;
        cells_[i] = v != 0 ? CellState::OCCUPIED : CellState::FREE;
    }
    terrain_prior_.reset();
    has_loaded_cells_ = true;
    from_binary_matrix_ = true;
    if (changed) {
        *changed = true;
    }
    return true;
}

auto StaticMapLayer::toOccupancyMatrix() const -> grid_map::RowMatrixXi {
    return detail::occupancyToMatrix(geom_, occ_);
}

// ==================== PersistentMapLayer ====================

auto PersistentMapLayer::resize(
    const grid_map::GridGeometry& new_geom,
    const Eigen::Vector2i& shift,
    bool preserve_data
) -> void {
    if (!new_geom.isValid()) {
        geom_ = grid_map::GridGeometry {};
        cells_.clear();
        occ_.clear();
        free_streak_.clear();
        free_last_frame_.clear();
        frame_id_ = 0;
        return;
    }

    detail::resizeGridBuffer<CellState>(cells_, geom_, new_geom, shift, preserve_data, CellState::UNKNOWN);
    detail::resizeGridBuffer<uint8_t>(occ_, geom_, new_geom, shift, preserve_data, 0);
    detail::resizeGridBuffer<int>(free_streak_, geom_, new_geom, shift, preserve_data, 0);
    detail::resizeGridBuffer<int>(free_last_frame_, geom_, new_geom, shift, preserve_data, -10);
    if (!preserve_data || !geom_.isValid()) frame_id_ = 0;
    geom_ = new_geom;
}

auto PersistentMapLayer::reset() -> void {
    std::fill(cells_.begin(), cells_.end(), CellState::UNKNOWN);
    std::fill(occ_.begin(), occ_.end(), 0);
    std::fill(free_streak_.begin(), free_streak_.end(), 0);
    std::fill(free_last_frame_.begin(), free_last_frame_.end(), -10);
    frame_id_ = 0;
}

auto PersistentMapLayer::update(const LocalTerrainFrame& frame) -> void {
    if (!geom_.isValid()) {
        return;
    }
    ++frame_id_;

    // 1. 障碍格优先：立即写 OCCUPIED，清零空闲连击并用 -frame_id_ 标记本帧已被障碍命中，
    //    防止同一帧内 obstacle_cells 与 free_cells 重叠映射时误累加空闲计数。
    forEachTerrainCell(geom_, frame.obstacle_cells, frame.terrain_resolution, [&](int x, int y) {
        const size_t idx = static_cast<size_t>(geom_.toAddress(x, y));
        cells_[idx] = CellState::OCCUPIED;
        occ_[idx] = 1;
        free_streak_[idx] = 0;
        free_last_frame_[idx] = -frame_id_;
    });

    // 2. 空闲证据：
    //    - UNKNOWN  -> 立即标记 FREE（已探索）
    //    - OCCUPIED -> authoritative_free 时单帧清为 FREE（3D 静态建图器已完成跨帧累计）；
    //                  否则连续 kFreeFramesToClear 帧空闲证据才清为 FREE（防细杆/网格单帧漏检）
    //    - FREE     -> 保持 FREE
    forEachTerrainCell(geom_, frame.free_cells, frame.terrain_resolution, [&](int x, int y) {
        const size_t idx = static_cast<size_t>(geom_.toAddress(x, y));
        const CellState st = cells_[idx];
        if (st == CellState::UNKNOWN) {
            cells_[idx] = CellState::FREE;
            occ_[idx] = 0;
            return;
        }
        if (st == CellState::FREE) {
            return;
        }
        if (free_last_frame_[idx] == -frame_id_ || free_last_frame_[idx] == frame_id_) {
            return;
        }
        if (frame.authoritative_free) {
            cells_[idx] = CellState::FREE;
            occ_[idx] = 0;
            free_streak_[idx] = 0;
            free_last_frame_[idx] = frame_id_;
            return;
        }
        free_streak_[idx] = (free_last_frame_[idx] == frame_id_ - 1) ? (free_streak_[idx] + 1) : 1;
        free_last_frame_[idx] = frame_id_;
        if (free_streak_[idx] >= kFreeFramesToClear) {
            cells_[idx] = CellState::FREE;
            occ_[idx] = 0;
            free_streak_[idx] = 0;
        }
    });

    // 2.5. 3D 静态擦除同步：当某列已无任何有效静态占据且本帧未被 obstacle_cells 命中时，
    //      将旧 OCCUPIED 退回 UNKNOWN（不覆盖 FREE，避免抹除已探索地面）。
    if (!frame.cleared_cells.empty()) {
        forEachTerrainCell(geom_, frame.cleared_cells, frame.terrain_resolution, [&](int x, int y) {
            const size_t idx = static_cast<size_t>(geom_.toAddress(x, y));
            if (cells_[idx] == CellState::OCCUPIED && free_last_frame_[idx] != -frame_id_) {
                cells_[idx] = CellState::UNKNOWN;
                occ_[idx] = 0;
                free_streak_[idx] = 0;
                free_last_frame_[idx] = frame_id_;
            }
        });
    }

    // 3. 机器人足迹覆盖：仅把车底盲区 UNKNOWN 标为 FREE，绝不擦除已确认 OCCUPIED。
    if (frame.has_robot_pos && frame.robot_footprint_radius > 0.0 && frame.robot_pos.allFinite()) {
        const double r = frame.robot_footprint_radius;
        const Eigen::Vector2d r_vec(r, r);
        const detail::GridWindow w =
            detail::worldBoxToGridWindow(geom_, frame.robot_pos - r_vec, frame.robot_pos + r_vec);
        if (!w.empty()) {
            const double r2 = r * r;
            for (int x = w.x_lo; x <= w.x_hi; ++x) {
                for (int y = w.y_lo; y <= w.y_hi; ++y) {
                    const Eigen::Vector2d center = geom_.indexToPos(Eigen::Vector2i(x, y));
                    if ((center - frame.robot_pos).squaredNorm() <= r2) {
                        const size_t idx = static_cast<size_t>(geom_.toAddress(x, y));
                        if (cells_[idx] == CellState::UNKNOWN) {
                            cells_[idx] = CellState::FREE;
                            occ_[idx] = 0;
                        }
                    }
                }
            }
        }
    }
}

// ==================== DynamicObstacleLayer ====================

auto DynamicObstacleLayer::resize(
    const grid_map::GridGeometry& new_geom,
    const Eigen::Vector2i& shift,
    bool preserve_data
) -> void {
    // 仅搬运真实投影；余量依赖分辨率和位姿，由下一帧重新生成。
    for (size_t i = observed_count_; i < occupied_.size(); ++i)
        occ_[occupied_[i]] = 0;
    observed_count_ = 0;
    occupied_.clear();
    if (!new_geom.isValid()) {
        geom_ = grid_map::GridGeometry {};
        occ_.clear();
        return;
    }
    detail::resizeGridBuffer<uint8_t>(occ_, geom_, new_geom, shift, preserve_data, 0);
    geom_ = new_geom;
    if (preserve_data) {
        for (size_t i = 0; i < occ_.size(); ++i) {
            if (occ_[i]) occupied_.push_back(i);
        }
        observed_count_ = occupied_.size();
    }
}

auto DynamicObstacleLayer::reset() -> void {
    observed_count_ = 0;
    for (size_t i: occupied_)
        occ_[i] = 0;
    occupied_.clear();
}

auto DynamicObstacleLayer::update(const LocalTerrainFrame& frame) -> void {
    updateChanged(frame);
}

auto DynamicObstacleLayer::updateChanged(const LocalTerrainFrame& frame) -> bool {
    if (!geom_.isValid()) {
        return false;
    }
    next_.clear();
    bool added = false;
    // 临时值 2 为本帧 STVL，3 为近场观测余量；后者不能参与邻域计数或跨帧传播。
    auto mark = [&](int x, int y, uint8_t value) {
        const size_t i = static_cast<size_t>(geom_.toAddress(x, y));
        if (occ_[i] >= 2) return;
        added |= occ_[i] == 0;
        next_.push_back(i);
        occ_[i] = value;
    };
    forEachTerrainCell(geom_, frame.obstacle_cells, frame.terrain_resolution, [&](int x, int y) { mark(x, y, 2); });
    // 近车可能只剩远侧表面回波。仅对有局部成片证据的前景留余量，不膨胀静态墙、孤点或原始跟踪输入。
    observed_count_ = next_.size();
    if (frame.has_robot_pos && observed_count_ >= 2) {
        const int ny = geom_.voxel_num.y();
        for (size_t j = 0; j < observed_count_; ++j) {
            const Eigen::Vector2i cell(next_[j] / ny, next_[j] % ny);
            // 在 1 m 内保留完整缺面余量，向 3 m 渐退，避免远处横穿引起左右路线反复切换。
            const double range = (geom_.indexToPos(cell) - frame.robot_pos).norm();
            // 贴身时可能看不见最近车角；额外预留最多 10 cm，不扩大远端预警带。
            double padding = .28 * std::clamp((3. - range) * .5, 0., 1.) + .10 * std::clamp((1.2 - range) * 2., 0., 1.);
            if (padding < geom_.resolution || (observed_count_ < 5 && range >= 1.)) continue;
            int support = 0;
            for (int dx = -2; dx <= 2 && support < 5; ++dx) {
                for (int dy = -2; dy <= 2; ++dy) {
                    const Eigen::Vector2i p(cell.x() + dx, cell.y() + dy);
                    if (geom_.isInside(p) && occ_[geom_.toAddress(p)] == 2) ++support;
                }
            }
            // 贴身时可能仅见两个已确认投影格。只补一个底盘半径，孤格、远端稀疏回波不扩张。
            if (support < 2) continue;
            if (support < 5) padding = frame.robot_footprint_radius * std::clamp((1. - range) / .3, 0., 1.);
            // 近车的两维轮廓已显露时，不能再从每个边缘补一整块缺面，否则墙边通路会反复开闭。
            // 只读本帧实际投影；稀疏、单线切面沿用原余量。扫描有固定上限且只在贴近时执行。
            if (padding > .25 && support >= 5 && observed_count_ >= 16) {
                const int cells = static_cast<int>(std::min(10., .5 / geom_.resolution));
                int count = 0;
                Eigen::Vector2i lo = cell, hi = cell;
                for (int dx = -cells; dx <= cells; ++dx) {
                    for (int dy = -cells; dy <= cells; ++dy) {
                        const Eigen::Vector2i p(cell.x() + dx, cell.y() + dy);
                        if (!geom_.isInside(p) || occ_[geom_.toAddress(p)] != 2) continue;
                        ++count;
                        lo = lo.cwiseMin(p);
                        hi = hi.cwiseMax(p);
                    }
                }
                if (count >= 16 && (hi - lo).minCoeff() * geom_.resolution >= .30) padding = .25;
            }
            if (!(padding >= geom_.resolution)) continue;
            const int radius = static_cast<int>(std::min(16., std::floor(padding / geom_.resolution)));
            for (int dx = -radius; dx <= radius; ++dx) {
                for (int dy = -radius; dy <= radius; ++dy) {
                    if ((dx * dx + dy * dy) * geom_.resolution * geom_.resolution > padding * padding) continue;
                    const Eigen::Vector2i p(cell.x() + dx, cell.y() + dy);
                    if (geom_.isInside(p)) mark(p.x(), p.y(), 3);
                }
            }
        }
    }
    const bool changed = added || occupied_.size() != next_.size();
    for (size_t i: occupied_)
        occ_[i] = 0;
    for (size_t i: next_)
        occ_[i] = 1;
    occupied_.swap(next_);
    return changed;
}

// ==================== SemanticsLayer ====================

auto SemanticsLayer::computeAabb(
    const std::vector<Eigen::Vector2d>& polygon,
    Eigen::Vector2d& min_p,
    Eigen::Vector2d& max_p
) -> void {
    min_p = polygon.front();
    max_p = polygon.front();
    for (const auto& pt: polygon) {
        min_p.x() = std::min(min_p.x(), pt.x());
        min_p.y() = std::min(min_p.y(), pt.y());
        max_p.x() = std::max(max_p.x(), pt.x());
        max_p.y() = std::max(max_p.y(), pt.y());
    }
}

auto SemanticsLayer::pointInPolygon(const Eigen::Vector2d& p, const std::vector<Eigen::Vector2d>& polygon) -> bool {
    bool inside = false;
    const int n = static_cast<int>(polygon.size());
    for (int i = 0, j = n - 1; i < n; j = i++) {
        const Eigen::Vector2d& pi = polygon[static_cast<size_t>(i)];
        const Eigen::Vector2d& pj = polygon[static_cast<size_t>(j)];
        const bool intersect = ((pi.y() > p.y()) != (pj.y() > p.y()))
            && (p.x() < (pj.x() - pi.x()) * (p.y() - pi.y()) / (pj.y() - pi.y()) + pi.x());
        if (intersect) {
            inside = !inside;
        }
    }
    return inside;
}

auto SemanticsLayer::polygonsEqual(const std::vector<Eigen::Vector2d>& a, const std::vector<Eigen::Vector2d>& b)
    -> bool {
    if (a.size() != b.size()) {
        return false;
    }
    for (size_t i = 0; i < a.size(); ++i) {
        if ((a[i] - b[i]).squaredNorm() > 1e-18) {
            return false;
        }
    }
    return true;
}

auto SemanticsLayer::rasterizeEntry(
    const std::vector<Eigen::Vector2d>& polygon,
    const Eigen::Vector2d& min_p,
    const Eigen::Vector2d& max_p,
    uint8_t value,
    const Eigen::Vector2i& clip_lo,
    const Eigen::Vector2i& clip_hi
) -> bool {
    if (polygon.size() < 3) return false;
    const detail::GridWindow w = detail::worldBoxToGridWindow(geom_, min_p, max_p, clip_lo, clip_hi, 1);
    if (w.empty()) return false;

    bool changed = false;
    for (int x = w.x_lo; x <= w.x_hi; ++x) {
        for (int y = w.y_lo; y <= w.y_hi; ++y) {
            const Eigen::Vector2d pos = geom_.indexToPos(Eigen::Vector2i(x, y));
            if (pointInPolygon(pos, polygon)) {
                const size_t idx = static_cast<size_t>(geom_.toAddress(x, y));
                if (buffer_[idx] != value) {
                    buffer_[idx] = value;
                    changed = true;
                }
            }
        }
    }
    return changed;
}

auto SemanticsLayer::resize(
    const grid_map::GridGeometry& new_geom,
    const Eigen::Vector2i& /*shift*/,
    bool /*preserve_data*/
) -> void {
    geom_ = new_geom;
    if (!geom_.isValid()) {
        buffer_.clear();
        ++version_;
        return;
    }
    buffer_.assign(geom_.cellCount(), static_cast<uint8_t>(grid_map::GridMap::Semantics::NONE));
    const Eigen::Vector2i clip_lo = Eigen::Vector2i::Zero();
    const Eigen::Vector2i clip_hi(geom_.voxel_num.x() - 1, geom_.voxel_num.y() - 1);
    for (const auto& entry: polygons_) {
        rasterizeEntry(
            entry.polygon,
            entry.min_p,
            entry.max_p,
            static_cast<uint8_t>(entry.semantics),
            clip_lo,
            clip_hi
        );
    }
    ++version_;
}

auto SemanticsLayer::reset() -> void {
    polygons_.clear();
    std::fill(buffer_.begin(), buffer_.end(), static_cast<uint8_t>(grid_map::GridMap::Semantics::NONE));
    ++version_;
}

auto SemanticsLayer::setPolygon(const std::vector<Eigen::Vector2d>& polygon, grid_map::GridMap::Semantics semantics)
    -> bool {
    if (polygon.size() < 3) {
        return false;
    }
    for (const auto& pt: polygon) {
        if (!pt.allFinite()) {
            return false;
        }
    }

    Eigen::Vector2d min_p = Eigen::Vector2d::Zero();
    Eigen::Vector2d max_p = Eigen::Vector2d::Zero();
    computeAabb(polygon, min_p, max_p);

    // 对世界系多边形列表去重维护：写 NONE 移除对应记录，非 NONE 原地更新或追加。
    auto it = std::find_if(polygons_.begin(), polygons_.end(), [&](const PolygonEntry& e) {
        return polygonsEqual(e.polygon, polygon);
    });
    if (semantics == grid_map::GridMap::Semantics::NONE) {
        if (it != polygons_.end()) {
            polygons_.erase(it);
        }
    } else if (it != polygons_.end()) {
        it->semantics = semantics;
    } else {
        polygons_.push_back(PolygonEntry {polygon, semantics, min_p, max_p});
    }

    const detail::GridWindow aabb = detail::worldBoxToGridWindow(geom_, min_p, max_p, 1);
    if (aabb.empty()) return false;
    const Eigen::Vector2i aabb_lo(aabb.x_lo, aabb.y_lo);
    const Eigen::Vector2i aabb_hi(aabb.x_hi, aabb.y_hi);

    bool changed = false;
    if (semantics == grid_map::GridMap::Semantics::NONE && !polygons_.empty()) {
        // 清除多边形且仍存在其他多边形时，先记录 AABB 旧值再在局部重栅格重叠多边形，保证交集不被误清。
        const int sx = aabb.x_hi - aabb.x_lo + 1;
        const int sy = aabb.y_hi - aabb.y_lo + 1;
        const std::vector<uint8_t> before =
            detail::cropGrid2D<uint8_t>(buffer_, geom_.voxel_num.y(), aabb.x_lo, aabb.x_hi, aabb.y_lo, aabb.y_hi);

        rasterizeEntry(polygon, min_p, max_p, static_cast<uint8_t>(semantics), aabb_lo, aabb_hi);
        for (const auto& entry: polygons_) {
            if (entry.max_p.x() < min_p.x() || entry.min_p.x() > max_p.x() || entry.max_p.y() < min_p.y()
                || entry.min_p.y() > max_p.y())
            {
                continue;
            }
            rasterizeEntry(
                entry.polygon,
                entry.min_p,
                entry.max_p,
                static_cast<uint8_t>(entry.semantics),
                aabb_lo,
                aabb_hi
            );
        }

        for (int dx = 0; dx < sx && !changed; ++dx) {
            const size_t src = static_cast<size_t>(aabb_lo.x() + dx) * static_cast<size_t>(geom_.voxel_num.y())
                + static_cast<size_t>(aabb_lo.y());
            for (int dy = 0; dy < sy; ++dy) {
                if (buffer_[src + static_cast<size_t>(dy)] != before[static_cast<size_t>(dx * sy + dy)]) {
                    changed = true;
                    break;
                }
            }
        }
    } else {
        changed = rasterizeEntry(polygon, min_p, max_p, static_cast<uint8_t>(semantics), aabb_lo, aabb_hi);
    }

    if (changed) {
        ++version_;
    }
    return changed;
}

} // namespace ma_map
