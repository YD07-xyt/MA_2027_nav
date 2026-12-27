#include "map/perception/online_terrain_mapper.hpp"

#include "utils/logger.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <limits>

namespace ma_map {

namespace {

    constexpr int32_t kTileSize = 16;
    constexpr int kWallBleedMinClears = 3;
    constexpr float kWallBleedClearRatio = 0.8f;
    constexpr int kWallBleedMinNeighborHits = 10;
    constexpr float kWallBleedNeighborClearRatio = 0.25f;
    constexpr int32_t kWallBleedMinNeighborVertSpanMm = 65; // 邻格垂向延续 >= 6.5 cm 才认定为竖墙，保护斜坡/平地边界
    constexpr int kPreviewEmitHalo = 6; // 预览边界内缩 halo（格），与 overhang_ground_radius=6 对齐
    constexpr int32_t kZMinQuantileStepDownMm = 9; // ~10% 分位下移步长 (mm)
    constexpr int32_t kZMinQuantileStepUpMm = 1; // ~10% 分位上移步长 (mm)

    inline auto floorDiv16(int32_t v) noexcept -> int32_t {
        return v >> 4;
    }

    inline auto mod16(int32_t v) noexcept -> int32_t {
        return v & 15;
    }

    inline auto localColIndex(int32_t lx, int32_t ly) -> size_t {
        return (static_cast<size_t>(lx) << 4U) | static_cast<size_t>(ly);
    }

    inline auto packXY(int32_t vx, int32_t vy) -> uint64_t {
        return (static_cast<uint64_t>(static_cast<uint32_t>(vx)) << 32U)
            | static_cast<uint64_t>(static_cast<uint32_t>(vy));
    }

    inline auto unpackX(uint64_t key) -> int32_t {
        return static_cast<int32_t>(key >> 32U);
    }

    inline auto unpackY(uint64_t key) -> int32_t {
        return static_cast<int32_t>(key & 0xffffffffULL);
    }

    inline auto packXYZ21(int32_t vx, int32_t vy, int32_t vz, uint64_t& out) -> bool {
        constexpr int32_t kMin21 = -(1 << 20);
        constexpr int32_t kMax21 = (1 << 20) - 1;
        if (vx < kMin21 || vx > kMax21 || vy < kMin21 || vy > kMax21 || vz < kMin21 || vz > kMax21) {
            return false;
        }
        constexpr uint64_t kMask21 = (1ULL << 21U) - 1ULL;
        out = ((static_cast<uint64_t>(static_cast<uint32_t>(vx)) & kMask21) << 42U)
            | ((static_cast<uint64_t>(static_cast<uint32_t>(vy)) & kMask21) << 21U)
            | (static_cast<uint64_t>(static_cast<uint32_t>(vz)) & kMask21);
        return true;
    }

    inline auto hashU64(uint64_t k) noexcept -> uint64_t {
        k ^= (k >> 33U);
        k *= 0xff51afd7ed558ccdULL;
        k ^= (k >> 33U);
        k *= 0xc4ceb9fe1a85ec53ULL;
        k ^= (k >> 33U);
        return k;
    }

    inline auto
    tileOverlapsWindow(int32_t tx, int32_t ty, int32_t min_vx, int32_t max_vx, int32_t min_vy, int32_t max_vy) noexcept
        -> bool {
        const int32_t base_x = tx * kTileSize;
        const int32_t base_y = ty * kTileSize;
        return !(
            base_x + kTileSize - 1 < min_vx || base_x > max_vx || base_y + kTileSize - 1 < min_vy || base_y > max_vy
        );
    }

    template<typename TileT, typename Fn>
    inline auto forEachTileColInWindow(
        int32_t tx,
        int32_t ty,
        const TileT& tile,
        int32_t min_vx,
        int32_t max_vx,
        int32_t min_vy,
        int32_t max_vy,
        Fn&& fn
    ) -> bool {
        const int32_t base_x = tx * kTileSize;
        const int32_t base_y = ty * kTileSize;
        const int32_t x_lo = std::max(base_x, min_vx);
        const int32_t x_hi = std::min(base_x + kTileSize - 1, max_vx);
        const int32_t y_lo = std::max(base_y, min_vy);
        const int32_t y_hi = std::min(base_y + kTileSize - 1, max_vy);

        const uint32_t ly_lo = static_cast<uint32_t>(y_lo - base_y);
        const uint32_t ly_hi = static_cast<uint32_t>(y_hi - base_y);
        const uint32_t y_clip_mask = (((1U << (ly_hi - ly_lo + 1U)) - 1U) << ly_lo) & 0xFFFFU;

        for (int32_t vx = x_lo; vx <= x_hi; ++vx) {
            const int32_t lx = vx - base_x;
            uint32_t row_mask =
                static_cast<uint32_t>((tile.non_empty_mask[lx >> 2] >> ((lx & 3) << 4)) & 0xFFFFU) & y_clip_mask;
            while (row_mask != 0U) {
                const int32_t ly = static_cast<int32_t>(std::countr_zero(row_mask));
                row_mask &= (row_mask - 1U);
                if (!fn(vx, base_y + ly, tile.cols[localColIndex(lx, ly)])) return false;
            }
        }
        return true;
    }

    inline auto toMillimeters(double z) -> int16_t {
        const long mm = std::lround(z * 1000.0);
        return static_cast<int16_t>(std::clamp(mm, -32000L, 32000L));
    }

    inline auto setBit(std::vector<uint64_t>& bits, size_t idx) noexcept -> void {
        bits[idx >> 6U] |= (1ULL << (idx & 63U));
    }

    inline auto testBit(const std::vector<uint64_t>& bits, size_t idx) noexcept -> bool {
        const size_t w = idx >> 6U;
        return w < bits.size() && ((bits[w] >> (idx & 63U)) & 1ULL) != 0ULL;
    }

} // namespace

auto OnlineTerrainMapper::ZColumn::findIndex(int32_t vz) const noexcept -> int32_t {
    if (size == 0U) {
        return -1;
    }
    if (cap == 1U) {
        return (store.inline_entry.vz == vz) ? 0 : -1;
    }
    const int32_t min_v = store.meta.min_vz;
    const int32_t max_v = store.meta.max_vz;
    if (vz < min_v || vz > max_v) {
        return -1;
    }
    const uint64_t span = static_cast<uint64_t>(static_cast<int64_t>(max_v) - static_cast<int64_t>(min_v));
    if (span < 64ULL) {
        const uint32_t dz = static_cast<uint32_t>(vz - min_v);
        const uint64_t m = store.meta.mask64();
        if (((m >> dz) & 1ULL) == 0ULL) {
            return -1;
        }
        return static_cast<int32_t>(std::popcount(m & ((1ULL << dz) - 1ULL)));
    }
    const ZEntry* p = heap.get();
    uint16_t lo = 0;
    uint16_t hi = size;
    while (lo < hi) {
        const uint16_t mid = static_cast<uint16_t>(lo + ((hi - lo) >> 1U));
        if (p[mid].vz < vz) {
            lo = static_cast<uint16_t>(mid + 1U);
        } else {
            hi = mid;
        }
    }
    return (lo < size && p[lo].vz == vz) ? static_cast<int32_t>(lo) : -1;
}

auto OnlineTerrainMapper::ZColumn::find(int32_t vz) noexcept -> ZEntry* {
    const int32_t idx = findIndex(vz);
    return (idx >= 0) ? (data() + idx) : nullptr;
}

auto OnlineTerrainMapper::ZColumn::find(int32_t vz) const noexcept -> const ZEntry* {
    const int32_t idx = findIndex(vz);
    return (idx >= 0) ? (data() + idx) : nullptr;
}

auto OnlineTerrainMapper::ZColumn::findOrInsert(int32_t vz) -> ZEntry* {
    if (size == 0U) {
        store.inline_entry = ZEntry {};
        store.inline_entry.vz = vz;
        size = 1U;
        return &store.inline_entry;
    }
    if (cap == 1U) {
        if (store.inline_entry.vz == vz) {
            return &store.inline_entry;
        }
        const ZEntry prev = store.inline_entry;
        auto next_buf = std::make_unique<ZEntry[]>(4U);
        uint16_t pos = 0;
        if (vz < prev.vz) {
            next_buf[0] = ZEntry {};
            next_buf[0].vz = vz;
            next_buf[1] = prev;
            pos = 0;
        } else {
            next_buf[0] = prev;
            next_buf[1] = ZEntry {};
            next_buf[1].vz = vz;
            pos = 1;
        }
        const int32_t min_v = next_buf[0].vz;
        const int32_t max_v = next_buf[1].vz;
        store.meta = HeapMeta {};
        store.meta.min_vz = min_v;
        store.meta.max_vz = max_v;
        const uint64_t span = static_cast<uint64_t>(static_cast<int64_t>(max_v) - static_cast<int64_t>(min_v));
        if (span < 64ULL) {
            store.meta.setMask64(1ULL | (1ULL << span));
        }
        heap = std::move(next_buf);
        cap = 4U;
        size = 2U;
        return heap.get() + pos;
    }

    ZEntry* p = heap.get();
    const int32_t min_v = store.meta.min_vz;
    const int32_t max_v = store.meta.max_vz;
    const uint64_t cur_span = static_cast<uint64_t>(static_cast<int64_t>(max_v) - static_cast<int64_t>(min_v));

    uint16_t pos = 0;
    if (cur_span < 64ULL && vz >= min_v && vz <= max_v) {
        const uint32_t dz = static_cast<uint32_t>(vz - min_v);
        const uint64_t m = store.meta.mask64();
        pos = static_cast<uint16_t>(std::popcount(m & ((1ULL << dz) - 1ULL)));
        if (((m >> dz) & 1ULL) != 0ULL) {
            return p + pos;
        }
    } else if (vz < min_v) {
        pos = 0;
    } else if (vz > max_v) {
        pos = size;
    } else {
        uint16_t lo = 0;
        uint16_t hi = size;
        while (lo < hi) {
            const uint16_t mid = static_cast<uint16_t>(lo + ((hi - lo) >> 1U));
            if (p[mid].vz < vz) {
                lo = static_cast<uint16_t>(mid + 1U);
            } else {
                hi = mid;
            }
        }
        pos = lo;
        if (pos < size && p[pos].vz == vz) {
            return p + pos;
        }
    }

    if (size == std::numeric_limits<uint16_t>::max()) {
        return nullptr;
    }
    if (size == cap) {
        const uint16_t next_cap = static_cast<uint16_t>(
            std::min<uint32_t>(static_cast<uint32_t>(cap) * 2U, std::numeric_limits<uint16_t>::max())
        );
        auto next_buf = std::make_unique<ZEntry[]>(next_cap);
        for (uint16_t i = 0; i < pos; ++i) {
            next_buf[i] = p[i];
        }
        next_buf[pos] = ZEntry {};
        next_buf[pos].vz = vz;
        for (uint16_t i = pos; i < size; ++i) {
            next_buf[i + 1U] = p[i];
        }
        heap = std::move(next_buf);
        cap = next_cap;
        p = heap.get();
    } else {
        for (uint16_t i = size; i > pos; --i) {
            p[i] = p[i - 1U];
        }
        p[pos] = ZEntry {};
        p[pos].vz = vz;
    }
    ++size;

    const int32_t next_min = std::min(min_v, vz);
    const int32_t next_max = std::max(max_v, vz);
    const uint64_t next_span = static_cast<uint64_t>(static_cast<int64_t>(next_max) - static_cast<int64_t>(next_min));
    if (next_span < 64ULL) {
        uint64_t m = store.meta.mask64();
        if (cur_span < 64ULL) {
            if (next_min < min_v) {
                m <<= static_cast<uint32_t>(min_v - next_min);
            }
            m |= (1ULL << static_cast<uint32_t>(vz - next_min));
        } else {
            m = 0ULL;
            for (uint16_t i = 0; i < size; ++i) {
                m |= (1ULL << static_cast<uint32_t>(p[i].vz - next_min));
            }
        }
        store.meta.setMask64(m);
    } else {
        store.meta.setMask64(0ULL);
    }
    store.meta.min_vz = next_min;
    store.meta.max_vz = next_max;
    return p + pos;
}

auto OnlineTerrainMapper::FrameDedupTable::init(size_t min_pow2_cap) -> void {
    size_t cap = 64;
    while (cap < min_pow2_cap) {
        cap <<= 1U;
    }
    slots.assign(cap, Slot {});
    mask = static_cast<uint32_t>(cap - 1U);
    count = 0;
    cur_stamp = 0;
}

auto OnlineTerrainMapper::FrameDedupTable::clearStamps() -> void {
    for (auto& s: slots) {
        s.stamp = 0;
    }
    count = 0;
    cur_stamp = 0;
}

auto OnlineTerrainMapper::FrameDedupTable::beginFrame() -> void {
    if (slots.empty()) {
        init(256);
    }
    ++cur_stamp;
    if (cur_stamp == 0U) {
        clearStamps();
        cur_stamp = 1U;
    }
    count = 0;
}

auto OnlineTerrainMapper::FrameDedupTable::rehash(size_t new_cap) -> void {
    std::vector<Slot> next(new_cap, Slot {});
    const uint32_t next_mask = static_cast<uint32_t>(new_cap - 1U);
    for (const auto& s: slots) {
        if (s.stamp != cur_stamp) {
            continue;
        }
        uint32_t idx = static_cast<uint32_t>(hashU64(s.key)) & next_mask;
        while (next[idx].stamp == cur_stamp) {
            idx = (idx + 1U) & next_mask;
        }
        next[idx] = s;
    }
    slots.swap(next);
    mask = next_mask;
}

auto OnlineTerrainMapper::FrameDedupTable::insertOrGet(uint64_t key, uint32_t init_val) -> std::pair<bool, uint32_t*> {
    if ((static_cast<size_t>(count) + 1U) * 4U >= slots.size() * 3U) {
        rehash(slots.size() * 2U);
    }
    uint32_t idx = static_cast<uint32_t>(hashU64(key)) & mask;
    while (true) {
        Slot& s = slots[idx];
        if (s.stamp != cur_stamp) {
            s.key = key;
            s.stamp = cur_stamp;
            s.value = init_val;
            ++count;
            return {true, &s.value};
        }
        if (s.key == key) {
            return {false, &s.value};
        }
        idx = (idx + 1U) & mask;
    }
}

OnlineTerrainMapper::OnlineTerrainMapper() {
    setConfig(Config {});
}

OnlineTerrainMapper::OnlineTerrainMapper(const Config& cfg) {
    setConfig(cfg);
}

auto OnlineTerrainMapper::setConfig(const Config& cfg) -> void {
    std::lock_guard<std::mutex> lock(mtx_);
    cfg_ = cfg;
    if (!std::isfinite(cfg_.resolution) || cfg_.resolution <= 0.0) {
        cfg_.resolution = 0.05;
    }
    inv_res_ = 1.0 / cfg_.resolution;
    builder_.setConfig(cfg_.terrain);
    if (cfg_.max_clear_rays_per_frame > 0) {
        const size_t reserve_n = std::min<size_t>(static_cast<size_t>(cfg_.max_clear_rays_per_frame), 4096);
        clear_targets_scratch_.reserve(reserve_n);
        clear_target_r_sq_scratch_.reserve(reserve_n);
        if (ray_target_dedup_.slots.size() < reserve_n * 2U) {
            ray_target_dedup_.init(reserve_n * 2U);
        }
    }
    if (erased_col_dedup_.slots.empty()) {
        erased_col_dedup_.init(256);
    }
    pending_preview_dirty_ = true;
}

auto OnlineTerrainMapper::reset() -> void {
    std::lock_guard<std::mutex> lock(mtx_);
    tiles_.clear();
    has_tiles_ = false;
    min_tile_tx_ = 0;
    max_tile_tx_ = 0;
    min_tile_ty_ = 0;
    max_tile_ty_ = 0;
    footprint_ground_.clear();
    clear_targets_scratch_.clear();
    clear_target_r_sq_scratch_.clear();
    erased_cols_scratch_.clear();
    z_check_scratch_.clear();
    ray_target_dedup_.clearStamps();
    erased_col_dedup_.clearStamps();
    frame_seq_ = 0;
    pending_preview_dirty_ = true;
    has_prev_pose_ = false;
    prev_q_base_w_ = Eigen::Quaterniond::Identity();
    tilt_hold_left_ = 0;
    chunk_limit_warned_ = false;
    revision_.fetch_add(1, std::memory_order_release);
}

auto OnlineTerrainMapper::getOrCreateTileLocked(int32_t tx, int32_t ty) -> Tile* {
    const uint64_t key = packXY(tx, ty);
    const auto it = tiles_.find(key);
    if (it != tiles_.end()) {
        return it->second.get();
    }
    if (tiles_.size() >= cfg_.max_chunks) {
        if (!chunk_limit_warned_) {
            chunk_limit_warned_ = true;
            logger::warn(
                logger::MaMap,
                "[OnlineTerrainMapper] Sparse 2D tile limit reached ({} tiles); refusing new tiles to bound memory.",
                cfg_.max_chunks
            );
        }
        return nullptr;
    }
    auto tile = std::make_unique<Tile>();
    Tile* raw = tile.get();
    tiles_.emplace(key, std::move(tile));
    if (!has_tiles_) {
        has_tiles_ = true;
        min_tile_tx_ = max_tile_tx_ = tx;
        min_tile_ty_ = max_tile_ty_ = ty;
    } else {
        min_tile_tx_ = std::min(min_tile_tx_, tx);
        max_tile_tx_ = std::max(max_tile_tx_, tx);
        min_tile_ty_ = std::min(min_tile_ty_, ty);
        max_tile_ty_ = std::max(max_tile_ty_, ty);
    }
    return raw;
}

auto OnlineTerrainMapper::findTileLocked(int32_t tx, int32_t ty) const -> const Tile* {
    const auto it = tiles_.find(packXY(tx, ty));
    return (it != tiles_.end()) ? it->second.get() : nullptr;
}

auto OnlineTerrainMapper::findTileMutableLocked(int32_t tx, int32_t ty) -> Tile* {
    const auto it = tiles_.find(packXY(tx, ty));
    return (it != tiles_.end()) ? it->second.get() : nullptr;
}

auto OnlineTerrainMapper::tileHasBleedCandidateLocked(int32_t tx, int32_t ty) const -> bool {
    const Tile* tile = findTileLocked(tx, ty);
    return tile != nullptr && tile->has_bleed_candidate;
}

auto OnlineTerrainMapper::isRawStaticOccupied(const ZEntry& cell) const -> bool {
    return static_cast<int>(cell.hits) >= cfg_.static_min_hits
        && static_cast<float>(cell.clears) <= cfg_.static_clear_ratio * static_cast<float>(cell.hits)
        && cell.z_min_mm <= cell.z_max_mm;
}

auto OnlineTerrainMapper::findColumnLocked(int32_t vx, int32_t vy) const -> const ZColumn* {
    const Tile* tile = findTileLocked(floorDiv16(vx), floorDiv16(vy));
    if (tile == nullptr) {
        return nullptr;
    }
    const ZColumn& col = tile->cols[localColIndex(mod16(vx), mod16(vy))];
    return col.empty() ? nullptr : &col;
}

auto OnlineTerrainMapper::isWallBleedLocked(
    int32_t vx,
    int32_t vy,
    int32_t vz,
    const ZEntry& cell,
    int32_t tx,
    int32_t ty,
    const Tile& tile
) const -> bool {
    if (static_cast<int>(cell.clears) < kWallBleedMinClears
        || static_cast<float>(cell.clears) < kWallBleedClearRatio * static_cast<float>(cell.hits))
    {
        return false;
    }

    const int min_nb_hits = std::max(kWallBleedMinNeighborHits, (3 * static_cast<int>(cell.hits) + 1) / 2);
    const int32_t base_x = tx * kTileSize;
    const int32_t base_y = ty * kTileSize;

    constexpr int32_t kDirs[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
    for (const auto& d: kDirs) {
        const int32_t nvx = vx + d[0];
        const int32_t nvy = vy + d[1];
        const int32_t nlx = nvx - base_x;
        const int32_t nly = nvy - base_y;
        const ZColumn* nb_col = nullptr;
        if (nlx >= 0 && nlx < kTileSize && nly >= 0 && nly < kTileSize) {
            const ZColumn& local_col = tile.cols[localColIndex(nlx, nly)];
            nb_col = local_col.empty() ? nullptr : &local_col;
        } else {
            nb_col = findColumnLocked(nvx, nvy);
        }
        if (nb_col == nullptr) {
            continue;
        }
        const int32_t nb_idx = nb_col->findIndex(vz);
        if (nb_idx < 0) {
            continue;
        }
        const ZEntry* entries = nb_col->data();
        const ZEntry& nb = entries[nb_idx];
        if (static_cast<int>(nb.hits) < min_nb_hits
            || static_cast<float>(nb.clears) > kWallBleedNeighborClearRatio * static_cast<float>(nb.hits)
            || nb.z_min_mm > nb.z_max_mm)
        {
            continue;
        }
        // 有序 Z 列中 vz+1 与 vz-1 必然紧邻 nb_idx，无需额外哈希查找
        // 要求邻格沿竖直方向延续至少 6.5 cm，确认真实竖墙而非跨体素 Z 边界的平地/斜坡
        if (nb_idx + 1 < static_cast<int32_t>(nb_col->size)) {
            const ZEntry& nb_up = entries[nb_idx + 1];
            if (nb_up.vz == vz + 1 && isRawStaticOccupied(nb_up)
                && (static_cast<int32_t>(nb_up.z_max_mm) - static_cast<int32_t>(nb.z_min_mm))
                    >= kWallBleedMinNeighborVertSpanMm)
            {
                return true;
            }
        }
        if (nb_idx > 0) {
            const ZEntry& nb_dn = entries[nb_idx - 1];
            if (nb_dn.vz == vz - 1 && isRawStaticOccupied(nb_dn)
                && (static_cast<int32_t>(nb.z_max_mm) - static_cast<int32_t>(nb_dn.z_min_mm))
                    >= kWallBleedMinNeighborVertSpanMm)
            {
                return true;
            }
        }
    }
    return false;
}

auto OnlineTerrainMapper::isStaticOccupiedLocked(
    int32_t vx,
    int32_t vy,
    int32_t vz,
    const ZEntry& cell,
    int32_t tx,
    int32_t ty,
    const Tile& tile
) const -> bool {
    if (!isRawStaticOccupied(cell)) {
        return false;
    }
    return !isWallBleedLocked(vx, vy, vz, cell, tx, ty, tile);
}

auto OnlineTerrainMapper::columnHasStaticOccupiedLocked(int32_t vx, int32_t vy) const -> bool {
    const int32_t tx = floorDiv16(vx);
    const int32_t ty = floorDiv16(vy);
    const Tile* tile = findTileLocked(tx, ty);
    if (tile == nullptr) {
        return false;
    }
    const ZColumn& col = tile->cols[localColIndex(mod16(vx), mod16(vy))];
    const ZEntry* entries = col.data();
    for (uint16_t i = 0; i < col.size; ++i) {
        if (isStaticOccupiedLocked(vx, vy, entries[i].vz, entries[i], tx, ty, *tile)) {
            return true;
        }
    }
    return false;
}

auto OnlineTerrainMapper::castClearRayLocked(
    const Eigen::Vector3d& origin,
    const Eigen::Vector3d& target,
    uint32_t frame_seq,
    bool track_erased,
    bool& state_changed
) -> void {
    if (!origin.allFinite() || !target.allFinite() || !std::isfinite(cfg_.clear_range)
        || !std::isfinite(cfg_.clear_stop_margin) || !std::isfinite(cfg_.resolution))
    {
        return;
    }
    const Eigen::Vector3d delta = target - origin;
    const double dist = delta.norm();
    if (dist <= 1e-6) {
        return;
    }
    const double max_dist = std::min(dist - cfg_.clear_stop_margin, cfg_.clear_range);
    const double start_dist = std::max(0.25, cfg_.resolution);
    if (!std::isfinite(max_dist) || max_dist <= start_dist) {
        return;
    }

    const Eigen::Vector3d dir = delta / dist;
    // 任何向下倾斜的射线（含高台顶面浅掠射）在接近落点上方 3 cm 时停止扫空，
    // 避免在首次命中前后误擦除高台/地面薄表面；严格水平射线（dir.z() == 0）仍允许穿透清除动态障碍。
    const bool downward_ray = (dir.z() < -1e-6);
    const double min_clear_z = target.z() + 0.03;
    const double trust_r_sq = cfg_.trust_range * cfg_.trust_range;
    const double min_ground_h = static_cast<double>(cfg_.terrain.min_ground_height);

    const Eigen::Vector3d p_start = origin + dir * start_dist;
    int32_t vx = static_cast<int32_t>(std::floor(p_start.x() * inv_res_));
    int32_t vy = static_cast<int32_t>(std::floor(p_start.y() * inv_res_));
    int32_t vz = static_cast<int32_t>(std::floor(p_start.z() * inv_res_));

    const double kInf = std::numeric_limits<double>::infinity();
    const int32_t step_x = (dir.x() > 0.0) ? 1 : ((dir.x() < 0.0) ? -1 : 0);
    const int32_t step_y = (dir.y() > 0.0) ? 1 : ((dir.y() < 0.0) ? -1 : 0);
    const int32_t step_z = (dir.z() > 0.0) ? 1 : ((dir.z() < 0.0) ? -1 : 0);

    const double t_delta_x = (step_x != 0) ? (cfg_.resolution / std::abs(dir.x())) : kInf;
    const double t_delta_y = (step_y != 0) ? (cfg_.resolution / std::abs(dir.y())) : kInf;
    const double t_delta_z = (step_z != 0) ? (cfg_.resolution / std::abs(dir.z())) : kInf;

    auto nextBoundary = [&](int32_t v, int32_t step, double p_coord, double d_coord) -> double {
        if (step == 0) {
            return kInf;
        }
        const double border = static_cast<double>(step > 0 ? (v + 1) : v) * cfg_.resolution;
        return (border - p_coord) / d_coord;
    };

    double t_max_x = nextBoundary(vx, step_x, p_start.x(), dir.x());
    double t_max_y = nextBoundary(vy, step_y, p_start.y(), dir.y());
    double t_max_z = nextBoundary(vz, step_z, p_start.z(), dir.z());

    const double travel_budget = max_dist - start_dist;
    const double t_z_limit = downward_ray ? ((min_clear_z - p_start.z()) / dir.z()) : kInf;
    if (t_z_limit <= 0.0 || !has_tiles_) {
        return;
    }
    double t_curr = 0.0;

    bool has_cached = false;
    int32_t cached_tx = 0;
    int32_t cached_ty = 0;
    Tile* cached_tile = nullptr;

    const int max_steps = static_cast<int>(travel_budget * inv_res_ * 3.0) + 8;
    for (int step = 0; step < max_steps && t_curr <= travel_budget; ++step) {
        const double t_next = std::min({t_max_x, t_max_y, t_max_z, travel_budget});
        const double t_mid = 0.5 * (t_curr + t_next);

        if (t_mid > t_z_limit) {
            break;
        }

        const int32_t tx = floorDiv16(vx);
        const int32_t ty = floorDiv16(vy);
        if (!has_cached || tx != cached_tx || ty != cached_ty) {
            cached_tx = tx;
            cached_ty = ty;
            if (tx < min_tile_tx_ || tx > max_tile_tx_ || ty < min_tile_ty_ || ty > max_tile_ty_) {
                cached_tile = nullptr;
            } else {
                cached_tile = findTileMutableLocked(tx, ty);
            }
            has_cached = true;
        }

        if (cached_tile != nullptr) {
            const int32_t lx = mod16(vx);
            const int32_t ly = mod16(vy);
            ZColumn& col = cached_tile->cols[localColIndex(lx, ly)];
            // 仅当该列存在体素且 vz 不高于列顶（L1 直接读 maxVz，零 heap 解引用）时才继续
            if (!col.empty() && vz <= col.maxVz()) {
                ZEntry* cell = col.find(vz);
                if (cell == nullptr && vz < col.maxVz() && static_cast<double>(vz + 1) * cfg_.resolution > min_ground_h)
                {
                    const double rx = p_start.x() + dir.x() * t_mid - origin.x();
                    const double ry = p_start.y() + dir.y() * t_mid - origin.y();
                    if (rx * rx + ry * ry <= trust_r_sq) {
                        // 该列正上方已有命中（悬空结构）且在信任半径与地面下限内，按需插入净空槽位
                        cell = col.findOrInsert(vz);
                    }
                }
                if (cell != nullptr && cell->last_hit_frame != frame_seq && cell->last_clear_frame != frame_seq) {
                    bool allow_clear = true;
                    if (cell->hits > 0) {
                        const double z_ray = p_start.z() + dir.z() * t_mid;
                        const double cell_z_lo = static_cast<double>(cell->z_min_mm) * 0.001;
                        const double cell_z_hi = static_cast<double>(cell->z_max_mm) * 0.001;
                        // 若射线完全从已建表面上方或下方掠过，不误伤表面体素
                        if (z_ray < cell_z_lo - 0.015 || z_ray > cell_z_hi + 0.015) {
                            allow_clear = false;
                        }
                    }
                    if (allow_clear) {
                        const uint16_t prev_clears = cell->clears;
                        if (cell->clears < std::numeric_limits<uint16_t>::max()) {
                            ++cell->clears;
                        }
                        cell->last_clear_frame = frame_seq;

                        if (static_cast<int>(prev_clears) < cfg_.ray_clear_min_clears
                            && static_cast<int>(cell->clears) >= cfg_.ray_clear_min_clears)
                        {
                            state_changed = true;
                        }
                        if (static_cast<int>(cell->hits) >= cfg_.static_min_hits && cell->z_min_mm <= cell->z_max_mm) {
                            if (static_cast<int>(cell->clears) >= kWallBleedMinClears) {
                                cached_tile->has_bleed_candidate = true;
                            }
                            const float max_clr = cfg_.static_clear_ratio * static_cast<float>(cell->hits);
                            const bool crossed_ratio = (static_cast<float>(prev_clears) <= max_clr)
                                && (static_cast<float>(cell->clears) > max_clr);
                            bool crossed_wall_bleed = false;
                            if (!crossed_ratio && static_cast<float>(cell->clears) <= max_clr) {
                                const float wb_thr = kWallBleedClearRatio * static_cast<float>(cell->hits);
                                const bool was_wb_cand = (static_cast<int>(prev_clears) >= kWallBleedMinClears)
                                    && (static_cast<float>(prev_clears) >= wb_thr);
                                const bool now_wb_cand = (static_cast<int>(cell->clears) >= kWallBleedMinClears)
                                    && (static_cast<float>(cell->clears) >= wb_thr);
                                if (!was_wb_cand && now_wb_cand
                                    && isWallBleedLocked(vx, vy, vz, *cell, cached_tx, cached_ty, *cached_tile))
                                {
                                    crossed_wall_bleed = true;
                                }
                            }
                            if (!crossed_ratio && !crossed_wall_bleed && !state_changed) {
                                const float nb_thr = kWallBleedNeighborClearRatio * static_cast<float>(cell->hits);
                                if (static_cast<float>(prev_clears) <= nb_thr
                                    && static_cast<float>(cell->clears) > nb_thr)
                                {
                                    if (cached_tile->has_bleed_candidate
                                        || (lx == 0 && tileHasBleedCandidateLocked(cached_tx - 1, cached_ty))
                                        || (lx == kTileSize - 1 && tileHasBleedCandidateLocked(cached_tx + 1, cached_ty)
                                        )
                                        || (ly == 0 && tileHasBleedCandidateLocked(cached_tx, cached_ty - 1))
                                        || (ly == kTileSize - 1 && tileHasBleedCandidateLocked(cached_tx, cached_ty + 1)
                                        ))
                                    {
                                        state_changed = true;
                                    }
                                }
                            }
                            if (crossed_ratio || crossed_wall_bleed) {
                                state_changed = true;
                                if (track_erased) {
                                    const uint64_t col_key = packXY(vx, vy);
                                    if (erased_col_dedup_.insertOrGet(col_key, 1U).first) {
                                        erased_cols_scratch_.push_back(col_key);
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        if (t_max_x <= t_max_y && t_max_x <= t_max_z) {
            t_curr = t_max_x;
            t_max_x += t_delta_x;
            vx += step_x;
        } else if (t_max_y <= t_max_z) {
            t_curr = t_max_y;
            t_max_y += t_delta_y;
            vy += step_y;
        } else {
            t_curr = t_max_z;
            t_max_z += t_delta_z;
            vz += step_z;
        }
    }
}

auto OnlineTerrainMapper::extractColumnGridLocked(
    int32_t min_vx,
    int32_t max_vx,
    int32_t min_vy,
    int32_t max_vy,
    std::vector<uint64_t>* erased_bits
) const -> StaticTerrainBuilder::VoxelColumnGrid {
    if (erased_bits != nullptr) {
        erased_bits->clear();
    }
    if (max_vx < min_vx || max_vy < min_vy) {
        return {};
    }

    const int nx = static_cast<int>(max_vx - min_vx + 1);
    const int ny = static_cast<int>(max_vy - min_vy + 1);
    const Eigen::Vector2d origin(
        static_cast<double>(min_vx) * cfg_.resolution,
        static_cast<double>(min_vy) * cfg_.resolution
    );
    const grid_map::GridGeometry geom =
        grid_map::GridGeometry::fromOriginAndSize(origin, Eigen::Vector2i(nx, ny), cfg_.resolution);
    if (!geom.isValid()) {
        return {};
    }

    auto grid = StaticTerrainBuilder::VoxelColumnGrid::create(geom, /*solid_mesh=*/false, /*ray_clearing=*/true);
    const size_t total_cols = static_cast<size_t>(nx) * static_cast<size_t>(ny);
    if (erased_bits != nullptr) {
        erased_bits->assign((total_cols + 63U) >> 6U, 0ULL);
    }
    const float res_f = static_cast<float>(cfg_.resolution);

    auto processTile = [&](int32_t tx, int32_t ty, const Tile& tile) {
        forEachTileColInWindow(
            tx,
            ty,
            tile,
            min_vx,
            max_vx,
            min_vy,
            max_vy,
            [&](int32_t vx, int32_t vy, const ZColumn& col) {
                const size_t col_idx =
                    static_cast<size_t>(vx - min_vx) * static_cast<size_t>(ny) + static_cast<size_t>(vy - min_vy);
                const ZEntry* entries = col.data();
                auto& occ_vec = grid.occ_spans[col_idx];
                auto& clr_vec = grid.cleared_spans[col_idx];
                for (uint16_t i = 0; i < col.size; ++i) {
                    const ZEntry& cell = entries[i];
                    if (isStaticOccupiedLocked(vx, vy, cell.vz, cell, tx, ty, tile)) {
                        occ_vec.push_back(StaticTerrainBuilder::ZSpan {
                            static_cast<float>(cell.z_min_mm) * 0.001f,
                            static_cast<float>(cell.z_max_mm) * 0.001f,
                        });
                    } else {
                        if (erased_bits != nullptr && static_cast<int>(cell.hits) >= cfg_.static_min_hits) {
                            setBit(*erased_bits, col_idx);
                        }
                        if (static_cast<int>(cell.clears) >= cfg_.ray_clear_min_clears) {
                            const float vz_lo = static_cast<float>(cell.vz) * res_f;
                            clr_vec.push_back(StaticTerrainBuilder::ZSpan {vz_lo, vz_lo + res_f});
                        }
                    }
                }
                return true;
            }
        );
    };

    const int32_t min_tx = floorDiv16(min_vx);
    const int32_t max_tx = floorDiv16(max_vx);
    const int32_t min_ty = floorDiv16(min_vy);
    const int32_t max_ty = floorDiv16(max_vy);
    const int64_t tile_span = static_cast<int64_t>(max_tx - min_tx + 1) * static_cast<int64_t>(max_ty - min_ty + 1);

    // 窗口内 2D 瓦片数小于已分配总数时直接按坐标定向探测，否则线性遍历瓦片做 AABB 裁剪
    if (tile_span <= static_cast<int64_t>(tiles_.size())) {
        for (int32_t tx = min_tx; tx <= max_tx; ++tx) {
            for (int32_t ty = min_ty; ty <= max_ty; ++ty) {
                const Tile* tile = findTileLocked(tx, ty);
                if (tile != nullptr) {
                    processTile(tx, ty, *tile);
                }
            }
        }
    } else {
        for (const auto& kv: tiles_) {
            const int32_t tx = unpackX(kv.first);
            const int32_t ty = unpackY(kv.first);
            if (!tileOverlapsWindow(tx, ty, min_vx, max_vx, min_vy, max_vy)) continue;
            processTile(tx, ty, *kv.second);
        }
    }

    if (total_cols <= 256 && footprint_ground_.size() > total_cols) {
        for (int32_t vx = min_vx; vx <= max_vx; ++vx) {
            const size_t row_off = static_cast<size_t>(vx - min_vx) * static_cast<size_t>(ny);
            for (int32_t vy = min_vy; vy <= max_vy; ++vy) {
                const auto it = footprint_ground_.find(packXY(vx, vy));
                if (it != footprint_ground_.end()) {
                    grid.footprint_ground_z[row_off + static_cast<size_t>(vy - min_vy)] = it->second;
                }
            }
        }
    } else {
        for (const auto& kv: footprint_ground_) {
            const int32_t vx = unpackX(kv.first);
            const int32_t vy = unpackY(kv.first);
            if (vx < min_vx || vx > max_vx || vy < min_vy || vy > max_vy) {
                continue;
            }
            const size_t col_idx =
                static_cast<size_t>(vx - min_vx) * static_cast<size_t>(ny) + static_cast<size_t>(vy - min_vy);
            grid.footprint_ground_z[col_idx] = kv.second;
        }
    }

    return grid;
}

auto OnlineTerrainMapper::integrateFrame(
    std::span<const Eigen::Vector3d> pts_world,
    const SensorPose& pose,
    const Eigen::Quaterniond& q_base_w,
    const SensorModel& sensor,
    bool build_local_preview,
    std::vector<Eigen::Vector3f>* preview_cloud,
    std::vector<Eigen::Vector3f>* filtered_cloud,
    bool* observed
) -> std::optional<LocalTerrainFrame> {
    if (observed != nullptr) {
        *observed = false;
    }
    if (filtered_cloud != nullptr) {
        filtered_cloud->clear();
    }
    if (!pose.p_base_w.allFinite() || !pose.p_lidar_w.allFinite()) {
        return std::nullopt;
    }

    sensor.checkExtrinsicsOnce(pts_world, pose);

    StaticTerrainBuilder::VoxelColumnGrid local_grid;
    bool run_preview = false;
    struct OutsidePatch {
        StaticTerrainBuilder::VoxelColumnGrid grid;
        int32_t vx = 0;
        int32_t vy = 0;
        int center_ix = 0;
        int center_iy = 0;
    };
    std::vector<uint64_t> local_erased_bits;
    std::vector<std::pair<int32_t, int32_t>> outside_cleared_cols;
    std::vector<OutsidePatch> outside_patches;
    int emit_halo = 0;

    {
        std::lock_guard<std::mutex> lock(mtx_);

        // 1. 机身倾角跳变门控（防上下坡撞坎或配准抖动向 3D 静态图写入歪斜重影）
        if (has_prev_pose_) {
            const double tilt_deg = SensorModel::tiltAngleDeg(prev_q_base_w_, q_base_w);
            if (tilt_deg > cfg_.tilt_jump_deg) {
                tilt_hold_left_ = std::max(tilt_hold_left_, cfg_.tilt_hold_frames);
            }
        }
        prev_q_base_w_ = (q_base_w.squaredNorm() > 1e-12) ? q_base_w.normalized() : Eigen::Quaterniond::Identity();
        has_prev_pose_ = true;

        if (tilt_hold_left_ > 0) {
            --tilt_hold_left_;
            return std::nullopt;
        }

        ++frame_seq_;
        if (frame_seq_ == 0) {
            frame_seq_ = 1;
        }
        const uint32_t cur_frame = frame_seq_;
        bool terrain_state_changed = false;
        bool has_observation = false;

        // 2. 写入静态占据命中（严格截断在 trust_range 内）并收集按目标体素去重后的扫空射线端点（最远到 clear_range）
        const double trust_r_sq = cfg_.trust_range * cfg_.trust_range;
        const double min_r_sq = sensor.config().min_range * sensor.config().min_range;
        const double clear_r_sq = cfg_.clear_range * cfg_.clear_range;
        const size_t ray_stride = (cfg_.max_clear_rays_per_frame > 0)
            ? std::max<size_t>(1, pts_world.size() / static_cast<size_t>(cfg_.max_clear_rays_per_frame))
            : pts_world.size() + 1;

        clear_targets_scratch_.clear();
        clear_target_r_sq_scratch_.clear();
        z_check_scratch_.clear();
        std::vector<Eigen::Vector3d>& clear_targets = clear_targets_scratch_;
        if (cfg_.max_clear_rays_per_frame > 0) {
            const size_t desired =
                std::min<size_t>(pts_world.size(), static_cast<size_t>(cfg_.max_clear_rays_per_frame) + 1);
            if (desired > clear_targets.capacity()) {
                clear_targets.reserve(desired);
                clear_target_r_sq_scratch_.reserve(desired);
            }
            ray_target_dedup_.beginFrame();
        }

        const bool collect_filtered = (filtered_cloud != nullptr);
        if (collect_filtered && filtered_cloud->capacity() < pts_world.size()) {
            filtered_cloud->reserve(pts_world.size());
        }

        bool has_cached = false;
        int32_t cached_tx = 0;
        int32_t cached_ty = 0;
        Tile* cached_tile = nullptr;

        for (size_t i = 0; i < pts_world.size(); ++i) {
            const Eigen::Vector3d& pw = pts_world[i];
            if (!pw.allFinite() || pw.z() < cfg_.min_z || pw.z() > cfg_.max_z) {
                continue;
            }
            if (sensor.isSelfHit(pw, pose)) {
                continue;
            }
            const Eigen::Vector3d d = pw - pose.p_lidar_w;
            const double r_sq = d.squaredNorm();
            if (r_sq < min_r_sq) {
                continue;
            }

            const bool want_ray = (ray_stride <= pts_world.size() && (i % ray_stride == 0) && r_sq <= clear_r_sq);
            const double r_xy_sq = d.x() * d.x() + d.y() * d.y();
            const bool want_hit = (r_xy_sq <= trust_r_sq);
            if (!want_ray && !want_hit) {
                continue;
            }
            has_observation = true;

            const int32_t vx = static_cast<int32_t>(std::floor(pw.x() * inv_res_));
            const int32_t vy = static_cast<int32_t>(std::floor(pw.y() * inv_res_));
            const int32_t vz = static_cast<int32_t>(std::floor(pw.z() * inv_res_));

            if (want_ray) {
                uint64_t ray_key = 0;
                if (packXYZ21(vx, vy, vz, ray_key)) {
                    const auto [inserted, slot_idx_ptr] =
                        ray_target_dedup_.insertOrGet(ray_key, static_cast<uint32_t>(clear_targets.size()));
                    if (inserted) {
                        clear_targets.push_back(pw);
                        clear_target_r_sq_scratch_.push_back(r_sq);
                    } else {
                        const size_t tidx = static_cast<size_t>(*slot_idx_ptr);
                        const bool prefer_new = (d.z() < -1e-6) ? (pw.z() < clear_targets[tidx].z())
                                                                : (r_sq > clear_target_r_sq_scratch_[tidx]);
                        if (prefer_new) {
                            clear_targets[tidx] = pw;
                            clear_target_r_sq_scratch_[tidx] = r_sq;
                        }
                    }
                } else {
                    clear_targets.push_back(pw);
                    clear_target_r_sq_scratch_.push_back(r_sq);
                }
            }

            if (!want_hit) {
                continue;
            }

            if (collect_filtered) {
                filtered_cloud
                    ->emplace_back(static_cast<float>(pw.x()), static_cast<float>(pw.y()), static_cast<float>(pw.z()));
            }

            const int32_t tx = floorDiv16(vx);
            const int32_t ty = floorDiv16(vy);
            if (!has_cached || tx != cached_tx || ty != cached_ty) {
                cached_tx = tx;
                cached_ty = ty;
                cached_tile = getOrCreateTileLocked(tx, ty);
                has_cached = true;
            }
            if (cached_tile == nullptr) {
                continue;
            }

            const int32_t lx = mod16(vx);
            const int32_t ly = mod16(vy);
            const size_t lcol = localColIndex(lx, ly);
            ZColumn& col = cached_tile->cols[lcol];
            const bool was_empty_col = col.empty();
            ZEntry* cell_ptr = col.findOrInsert(vz);
            if (cell_ptr == nullptr) {
                continue;
            }
            if (was_empty_col) {
                cached_tile->non_empty_mask[lcol >> 6U] |= (1ULL << (lcol & 63U));
            }
            ZEntry& cell = *cell_ptr;

            const bool first_hit_this_frame = (cell.last_hit_frame != cur_frame);
            const bool was_raw_occ = isRawStaticOccupied(cell);
            const int16_t prev_z_min = cell.z_min_mm;
            const int16_t prev_z_max = cell.z_max_mm;

            const int16_t z_mm = toMillimeters(pw.z());
            if (cell.hits == 0) {
                cell.z_min_mm = z_mm;
                cell.z_max_mm = z_mm;
            } else {
                // 非对称分位追踪（~10% 分位下界）：防止偶发向下漂移/墙沿漏点永久拉低体素 z_min_mm，
                // 同时保留精确 z_max_mm（确保台阶/高台顶面高度零偏差）。
                if (z_mm < cell.z_min_mm) {
                    const int32_t next_min = std::max<int32_t>(
                        static_cast<int32_t>(z_mm),
                        static_cast<int32_t>(cell.z_min_mm) - kZMinQuantileStepDownMm
                    );
                    cell.z_min_mm = static_cast<int16_t>(next_min);
                } else if (z_mm > cell.z_min_mm) {
                    const int32_t next_min = std::min<int32_t>(
                        static_cast<int32_t>(z_mm),
                        static_cast<int32_t>(cell.z_min_mm) + kZMinQuantileStepUpMm
                    );
                    cell.z_min_mm = static_cast<int16_t>(next_min);
                }
                cell.z_max_mm = std::max(cell.z_max_mm, z_mm);
            }

            bool hit_incremented = false;
            if (first_hit_this_frame) {
                if (cell.hits < std::numeric_limits<uint16_t>::max()) {
                    ++cell.hits;
                    hit_incremented = true;
                }
                cell.last_hit_frame = cur_frame;
            }

            if (!terrain_state_changed) {
                const bool now_raw_occ = isRawStaticOccupied(cell);
                if (now_raw_occ != was_raw_occ) {
                    terrain_state_changed = true;
                } else if (now_raw_occ) {
                    if (first_hit_this_frame) {
                        z_check_scratch_.push_back(
                            ZRangeCheck {cached_tile, static_cast<uint16_t>(lcol), vz, prev_z_min, prev_z_max}
                        );
                    }
                    if (hit_incremented) {
                        if (static_cast<int>(cell.clears) >= kWallBleedMinClears || cached_tile->has_bleed_candidate) {
                            terrain_state_changed = true;
                        } else if (lx == 0 || lx == kTileSize - 1 || ly == 0 || ly == kTileSize - 1) {
                            if ((lx == 0 && tileHasBleedCandidateLocked(tx - 1, ty))
                                || (lx == kTileSize - 1 && tileHasBleedCandidateLocked(tx + 1, ty))
                                || (ly == 0 && tileHasBleedCandidateLocked(tx, ty - 1))
                                || (ly == kTileSize - 1 && tileHasBleedCandidateLocked(tx, ty + 1)))
                            {
                                terrain_state_changed = true;
                            }
                        }
                    }
                }
            }
        }

        if (observed != nullptr) {
            *observed = has_observation;
            if (!has_observation) {
                --frame_seq_;
                return std::nullopt;
            }
        }

        // 3. 更新车底脚印地面高度（弥合 Mid-360 上仰安装导致的车底盲区；仅真实观测帧写入）
        const float fp_z = static_cast<float>(pose.p_base_w.z() - cfg_.footprint_ground_offset);
        if (std::isfinite(fp_z) && cfg_.footprint_radius > 0.0) {
            const int r_cells = std::max(0, static_cast<int>(std::ceil(cfg_.footprint_radius * inv_res_)));
            const double r_sq = cfg_.footprint_radius * cfg_.footprint_radius;
            const int32_t cx = static_cast<int32_t>(std::floor(pose.p_base_w.x() * inv_res_));
            const int32_t cy = static_cast<int32_t>(std::floor(pose.p_base_w.y() * inv_res_));
            for (int dx = -r_cells; dx <= r_cells; ++dx) {
                for (int dy = -r_cells; dy <= r_cells; ++dy) {
                    const int32_t vx = cx + dx;
                    const int32_t vy = cy + dy;
                    const double wx = (static_cast<double>(vx) + 0.5) * cfg_.resolution;
                    const double wy = (static_cast<double>(vy) + 0.5) * cfg_.resolution;
                    const double ddx = wx - pose.p_base_w.x();
                    const double ddy = wy - pose.p_base_w.y();
                    if (ddx * ddx + ddy * ddy > r_sq) {
                        continue;
                    }
                    const uint64_t key = packXY(vx, vy);
                    const auto it = footprint_ground_.find(key);
                    if (it == footprint_ground_.end()) {
                        footprint_ground_.emplace(key, fp_z);
                        terrain_state_changed = true;
                    } else {
                        const float prev_fp = it->second;
                        const float next_fp =
                            (std::abs(fp_z - prev_fp) > 0.15f) ? fp_z : (0.7f * prev_fp + 0.3f * fp_z);
                        it->second = next_fp;
                        if (std::abs(next_fp - prev_fp) > 1e-4f) {
                            terrain_state_changed = true;
                        }
                    }
                }
            }
        }

        // 延迟核验已静态体素在整帧结束后的 z_min_mm / z_max_mm 净变化（屏蔽帧内多点分位往复震荡的伪脏触发）
        if (!terrain_state_changed && !z_check_scratch_.empty()) {
            for (const auto& zc: z_check_scratch_) {
                const ZEntry* cur = zc.tile->cols[zc.lcol].find(zc.vz);
                if (cur != nullptr && (cur->z_min_mm != zc.prev_z_min || cur->z_max_mm != zc.prev_z_max)) {
                    terrain_state_changed = true;
                    break;
                }
            }
        }

        // 4. 3D DDA 射线扫空（Hit 覆盖 Miss：同帧命中的体素自动豁免扫空；仅访问存在命中列的瓦片与列顶以下槽位）
        const bool track_erased = build_local_preview && cfg_.preview_radius > 0.0;
        if (track_erased) {
            erased_cols_scratch_.clear();
            erased_col_dedup_.beginFrame();
        }
        for (const auto& target: clear_targets) {
            castClearRayLocked(pose.p_lidar_w, target, cur_frame, track_erased, terrain_state_changed);
        }

        if (terrain_state_changed) {
            pending_preview_dirty_ = true;
        }
        revision_.fetch_add(1, std::memory_order_release);

        // 5. 若存在尚未反映到 2D 预览的状态跳变（或调用方显式请求 preview_cloud），短锁提取车周预览列后在锁外运行 StaticTerrainBuilder
        const bool need_preview =
            build_local_preview && cfg_.preview_radius > 0.0 && (pending_preview_dirty_ || preview_cloud != nullptr);
        if (need_preview) {
            const int32_t min_vx =
                static_cast<int32_t>(std::floor((pose.p_base_w.x() - cfg_.preview_radius) * inv_res_));
            const int32_t max_vx =
                static_cast<int32_t>(std::floor((pose.p_base_w.x() + cfg_.preview_radius) * inv_res_));
            const int32_t min_vy =
                static_cast<int32_t>(std::floor((pose.p_base_w.y() - cfg_.preview_radius) * inv_res_));
            const int32_t max_vy =
                static_cast<int32_t>(std::floor((pose.p_base_w.y() + cfg_.preview_radius) * inv_res_));
            local_grid = extractColumnGridLocked(min_vx, max_vx, min_vy, max_vy, &local_erased_bits);
            run_preview = local_grid.geometry.isValid();
            if (run_preview) {
                pending_preview_dirty_ = false;
                const int nx = local_grid.geometry.voxel_num.x();
                const int ny = local_grid.geometry.voxel_num.y();
                const double margin_m = cfg_.preview_radius - cfg_.trust_range;
                if (margin_m > 0.0 && nx > 2 && ny > 2) {
                    const int max_halo_by_margin =
                        std::max(0, static_cast<int>(std::floor(margin_m * inv_res_ + 1e-6)));
                    const int max_halo_by_size = std::min((nx - 1) / 2, (ny - 1) / 2);
                    emit_halo = std::min({kPreviewEmitHalo, max_halo_by_margin, max_halo_by_size});
                }

                // 将本帧被射线擦除且落在发射窗口之外（含 halo 外缘与 preview_radius..clear_range）的去重列同步到 2D
                if (!erased_cols_scratch_.empty()) {
                    const int32_t emit_min_vx = min_vx + emit_halo;
                    const int32_t emit_max_vx = max_vx - emit_halo;
                    const int32_t emit_min_vy = min_vy + emit_halo;
                    const int32_t emit_max_vy = max_vy - emit_halo;
                    constexpr size_t kMaxOutsidePatchesPerFrame = 32;
                    const int32_t patch_r = std::max(kPreviewEmitHalo, cfg_.terrain.overhang_ground_radius);
                    for (const uint64_t key: erased_cols_scratch_) {
                        const int32_t evx = unpackX(key);
                        const int32_t evy = unpackY(key);
                        if (evx >= emit_min_vx && evx <= emit_max_vx && evy >= emit_min_vy && evy <= emit_max_vy) {
                            continue;
                        }
                        if (!columnHasStaticOccupiedLocked(evx, evy)) {
                            outside_cleared_cols.emplace_back(evx, evy);
                        } else if (outside_patches.size() < kMaxOutsidePatchesPerFrame) {
                            OutsidePatch patch;
                            patch.vx = evx;
                            patch.vy = evy;
                            patch.grid =
                                extractColumnGridLocked(evx - patch_r, evx + patch_r, evy - patch_r, evy + patch_r);
                            if (patch.grid.geometry.isValid()) {
                                patch.center_ix = static_cast<int>(patch_r);
                                patch.center_iy = static_cast<int>(patch_r);
                                outside_patches.push_back(std::move(patch));
                            }
                        }
                    }
                }
            }
        }
    }

    if (!run_preview) {
        return std::nullopt;
    }

    const StaticTerrainBuilder::BuildResult built = builder_.build(local_grid);
    LocalTerrainFrame frame;
    frame.terrain_resolution = cfg_.resolution;
    frame.robot_pos = Eigen::Vector2d(pose.p_base_w.x(), pose.p_base_w.y());
    frame.robot_footprint_radius = cfg_.footprint_radius;
    frame.has_robot_pos = true;
    frame.authoritative_free = true;

    const int nx = built.geometry.voxel_num.x();
    const int ny = built.geometry.voxel_num.y();
    frame.obstacle_cells.reserve(static_cast<size_t>(built.occupied_count));
    frame.free_cells.reserve(static_cast<size_t>(built.free_count));
    if (!outside_cleared_cols.empty()) {
        frame.cleared_cells.reserve(outside_cleared_cols.size() + 32);
    }
    if (preview_cloud != nullptr) {
        preview_cloud->clear();
        preview_cloud->reserve(static_cast<size_t>(built.occupied_count));
    }

    const int ix_lo = emit_halo;
    const int ix_hi = nx - emit_halo;
    const int iy_lo = emit_halo;
    const int iy_hi = ny - emit_halo;
    for (int ix = ix_lo; ix < ix_hi; ++ix) {
        const size_t row_off = static_cast<size_t>(ix) * static_cast<size_t>(ny);
        for (int iy = iy_lo; iy < iy_hi; ++iy) {
            const size_t idx = row_off + static_cast<size_t>(iy);
            const CellState st = built.cells[idx];
            if (st == CellState::UNKNOWN) {
                if (testBit(local_erased_bits, idx)) {
                    const Eigen::Vector2d wp = built.geometry.indexToPos(Eigen::Vector2i(ix, iy));
                    frame.cleared_cells.emplace_back(
                        static_cast<float>(wp.x()),
                        static_cast<float>(wp.y()),
                        static_cast<float>(pose.p_base_w.z())
                    );
                }
                continue;
            }
            const Eigen::Vector2d wp = built.geometry.indexToPos(Eigen::Vector2i(ix, iy));
            const float gz = built.terrain_prior.ground_z[idx];
            const double z_vis = std::isfinite(gz) ? static_cast<double>(gz) : (pose.p_base_w.z() + 0.30);
            if (st == CellState::OCCUPIED) {
                frame.obstacle_cells.emplace_back(wp.x(), wp.y(), z_vis);
                if (preview_cloud != nullptr) {
                    preview_cloud->emplace_back(
                        static_cast<float>(wp.x()),
                        static_cast<float>(wp.y()),
                        static_cast<float>(z_vis)
                    );
                }
            } else {
                frame.free_cells.emplace_back(wp.x(), wp.y(), z_vis);
            }
        }
    }

    for (const auto& [evx, evy]: outside_cleared_cols) {
        const float wx = static_cast<float>((static_cast<double>(evx) + 0.5) * cfg_.resolution);
        const float wy = static_cast<float>((static_cast<double>(evy) + 0.5) * cfg_.resolution);
        frame.cleared_cells.emplace_back(wx, wy, static_cast<float>(pose.p_base_w.z()));
    }

    for (const auto& patch: outside_patches) {
        const StaticTerrainBuilder::BuildResult pb = builder_.build(patch.grid);
        if (!pb.geometry.isValid()) {
            continue;
        }
        const size_t cidx = static_cast<size_t>(patch.center_ix) * static_cast<size_t>(pb.geometry.voxel_num.y())
            + static_cast<size_t>(patch.center_iy);
        if (cidx >= pb.cells.size()) {
            continue;
        }
        const CellState st = pb.cells[cidx];
        const float wx = static_cast<float>((static_cast<double>(patch.vx) + 0.5) * cfg_.resolution);
        const float wy = static_cast<float>((static_cast<double>(patch.vy) + 0.5) * cfg_.resolution);
        if (st == CellState::FREE) {
            const float gz = pb.terrain_prior.ground_z[cidx];
            const float wz = std::isfinite(gz) ? gz : static_cast<float>(pose.p_base_w.z());
            frame.free_cells.emplace_back(wx, wy, wz);
        } else if (st == CellState::UNKNOWN) {
            frame.cleared_cells.emplace_back(wx, wy, static_cast<float>(pose.p_base_w.z()));
        }
    }

    return frame;
}

auto OnlineTerrainMapper::extractStaticVoxelCloud(
    const Eigen::Vector3d& box_min,
    const Eigen::Vector3d& box_max,
    std::vector<Eigen::Vector3f>& out,
    size_t max_points
) const -> uint64_t {
    out.clear();
    if (!box_min.allFinite() || !box_max.allFinite() || box_max.x() < box_min.x() || box_max.y() < box_min.y()
        || box_max.z() < box_min.z())
    {
        return revision_.load(std::memory_order_acquire);
    }

    std::lock_guard<std::mutex> lock(mtx_);
    const uint64_t rev = revision_.load(std::memory_order_acquire);
    if (tiles_.empty()) {
        return rev;
    }

    const int32_t min_vx = static_cast<int32_t>(std::floor(box_min.x() * inv_res_));
    const int32_t max_vx = static_cast<int32_t>(std::floor(box_max.x() * inv_res_));
    const int32_t min_vy = static_cast<int32_t>(std::floor(box_min.y() * inv_res_));
    const int32_t max_vy = static_cast<int32_t>(std::floor(box_max.y() * inv_res_));
    const int32_t min_vz = static_cast<int32_t>(std::floor(box_min.z() * inv_res_));
    const int32_t max_vz = static_cast<int32_t>(std::floor(box_max.z() * inv_res_));

    for (const auto& kv: tiles_) {
        const int32_t tx = unpackX(kv.first);
        const int32_t ty = unpackY(kv.first);
        if (!tileOverlapsWindow(tx, ty, min_vx, max_vx, min_vy, max_vy)) continue;

        const Tile& tile = *kv.second;
        const bool keep_going = forEachTileColInWindow(
            tx,
            ty,
            tile,
            min_vx,
            max_vx,
            min_vy,
            max_vy,
            [&](int32_t vx, int32_t vy, const ZColumn& col) {
                const float wx = static_cast<float>((static_cast<double>(vx) + 0.5) * cfg_.resolution);
                const float wy = static_cast<float>((static_cast<double>(vy) + 0.5) * cfg_.resolution);
                const ZEntry* entries = col.data();
                for (uint16_t i = 0; i < col.size; ++i) {
                    const ZEntry& cell = entries[i];
                    if (cell.vz < min_vz) continue;
                    if (cell.vz > max_vz) break;
                    if (!isStaticOccupiedLocked(vx, vy, cell.vz, cell, tx, ty, tile)) continue;
                    const float wz = 0.0005f
                        * static_cast<float>(static_cast<int32_t>(cell.z_min_mm) + static_cast<int32_t>(cell.z_max_mm));
                    out.emplace_back(wx, wy, wz);
                    if (max_points > 0 && out.size() >= max_points) return false;
                }
                return true;
            }
        );
        if (!keep_going) return rev;
    }

    return rev;
}

auto OnlineTerrainMapper::buildStaticMapImpl(bool enforce_bounds, double max_size_x, double max_size_y) const
    -> tl::expected<std::optional<StaticTerrainBuilder::BuildResult>, std::string> {
    StaticTerrainBuilder::VoxelColumnGrid global_grid;
    {
        std::lock_guard<std::mutex> lock(mtx_);
        int32_t min_vx = std::numeric_limits<int32_t>::max();
        int32_t max_vx = std::numeric_limits<int32_t>::min();
        int32_t min_vy = std::numeric_limits<int32_t>::max();
        int32_t max_vy = std::numeric_limits<int32_t>::min();
        bool has_any = false;

        for (const auto& kv: tiles_) {
            const int32_t tx = unpackX(kv.first);
            const int32_t ty = unpackY(kv.first);
            const int32_t base_x = tx * kTileSize;
            const int32_t base_y = ty * kTileSize;
            const Tile& tile = *kv.second;
            for (size_t w = 0; w < 4U; ++w) {
                uint64_t mask = tile.non_empty_mask[w];
                while (mask != 0ULL) {
                    const size_t bit = static_cast<size_t>(std::countr_zero(mask));
                    mask &= (mask - 1ULL);
                    const size_t lcol = (w << 6U) | bit;
                    const int32_t lx = static_cast<int32_t>(lcol >> 4U);
                    const int32_t ly = static_cast<int32_t>(lcol & 15U);
                    const int32_t vx = base_x + lx;
                    const int32_t vy = base_y + ly;
                    const ZColumn& col = tile.cols[lcol];
                    const ZEntry* entries = col.data();
                    bool col_static = false;
                    for (uint16_t i = 0; i < col.size; ++i) {
                        if (isStaticOccupiedLocked(vx, vy, entries[i].vz, entries[i], tx, ty, tile)) {
                            col_static = true;
                            break;
                        }
                    }
                    if (col_static) {
                        min_vx = std::min(min_vx, vx);
                        max_vx = std::max(max_vx, vx);
                        min_vy = std::min(min_vy, vy);
                        max_vy = std::max(max_vy, vy);
                        has_any = true;
                    }
                }
            }
        }

        for (const auto& kv: footprint_ground_) {
            const int32_t vx = unpackX(kv.first);
            const int32_t vy = unpackY(kv.first);
            min_vx = std::min(min_vx, vx);
            max_vx = std::max(max_vx, vx);
            min_vy = std::min(min_vy, vy);
            max_vy = std::max(max_vy, vy);
            has_any = true;
        }

        if (!has_any) {
            return std::optional<StaticTerrainBuilder::BuildResult> {};
        }

        const int64_t nx64 = static_cast<int64_t>(max_vx) - static_cast<int64_t>(min_vx) + 1;
        const int64_t ny64 = static_cast<int64_t>(max_vy) - static_cast<int64_t>(min_vy) + 1;
        if (nx64 <= 0 || ny64 <= 0 || nx64 > std::numeric_limits<int>::max() || ny64 > std::numeric_limits<int>::max())
        {
            return tl::make_unexpected("Static map export size overflows grid geometry");
        }
        if (enforce_bounds) {
            if (!std::isfinite(max_size_x) || !std::isfinite(max_size_y) || max_size_x <= 0.0 || max_size_y <= 0.0) {
                return tl::make_unexpected("Static map export rejected: invalid grid_map max_map_size");
            }
            const double max_cells_x = std::floor(max_size_x * inv_res_ + 1e-9);
            const double max_cells_y = std::floor(max_size_y * inv_res_ + 1e-9);
            if (static_cast<double>(nx64) > max_cells_x || static_cast<double>(ny64) > max_cells_y) {
                return tl::make_unexpected(
                    "Static map export exceeds grid_map max_map_size: extent " + std::to_string(nx64) + "x"
                    + std::to_string(ny64) + " cells (" + std::to_string(static_cast<double>(nx64) * cfg_.resolution)
                    + "x" + std::to_string(static_cast<double>(ny64) * cfg_.resolution) + " m) > limit "
                    + std::to_string(max_size_x) + "x" + std::to_string(max_size_y) + " m"
                );
            }
        }
        const uint64_t total_cols = static_cast<uint64_t>(nx64) * static_cast<uint64_t>(ny64);
        if (total_cols > static_cast<uint64_t>(std::numeric_limits<int>::max())) {
            return tl::make_unexpected("Static map export cell count exceeds INT_MAX");
        }
        constexpr uint64_t kMinBytesPerColumn =
            sizeof(StaticTerrainBuilder::SpanList) * 2U + sizeof(float) + sizeof(CellState) + sizeof(float) * 2U;
        if (total_cols > std::numeric_limits<size_t>::max() / kMinBytesPerColumn) {
            return tl::make_unexpected("Static map export size overflows dense allocation");
        }

        global_grid = extractColumnGridLocked(min_vx, max_vx, min_vy, max_vy);
    }

    if (!global_grid.geometry.isValid()) {
        return std::optional<StaticTerrainBuilder::BuildResult> {};
    }
    return std::optional<StaticTerrainBuilder::BuildResult> {builder_.build(global_grid)};
}

auto OnlineTerrainMapper::buildGlobalStaticMap() const -> std::optional<StaticTerrainBuilder::BuildResult> {
    auto result = buildStaticMapImpl(false, 0.0, 0.0);
    if (!result || !result->has_value()) {
        return std::nullopt;
    }
    return std::move(**result);
}

auto OnlineTerrainMapper::buildBoundedStaticMap(double max_size_x, double max_size_y) const
    -> tl::expected<std::optional<StaticTerrainBuilder::BuildResult>, std::string> {
    return buildStaticMapImpl(true, max_size_x, max_size_y);
}

auto OnlineTerrainMapper::hasData() const -> bool {
    std::lock_guard<std::mutex> lock(mtx_);
    return !tiles_.empty() || !footprint_ground_.empty();
}

auto OnlineTerrainMapper::stats() const -> Stats {
    std::lock_guard<std::mutex> lock(mtx_);
    Stats s;
    s.chunk_count = tiles_.size();
    s.footprint_cells = footprint_ground_.size();
    s.frame_count = frame_seq_;
    s.chunk_limit_reached = chunk_limit_warned_;
    return s;
}

} // namespace ma_map
