#pragma once

#include "map/perception/local_terrain_frame.hpp"
#include "map/perception/sensor_model.hpp"
#include "map/perception/static_terrain_builder.hpp"

#include <Eigen/Core>

#include <ankerl/unordered_dense.h>

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <vector>

namespace ma_map {

// 建图模式专用：零先验（不依赖任何静态图或地形先验）稀疏分块 3D 静态建图器。
// 坐标系：严格对齐输入点云世界系（/lio/cloud_world，单位 m）；导出 2D 图原点与体素中心逐格对齐，无半格偏移。
// 线程契约：
// - integrateFrame / reset 由建图线程调用；
// - buildGlobalStaticMap / hasData / stats 内部使用短锁拷贝稀疏列后在锁外运行地形提取，支持服务线程并发保存。
class OnlineTerrainMapper {
public:
    struct Config {
        double resolution = 0.05; // 3D 体素与导出 2D 栅格分辨率 (m)
        double trust_range = 4.0; // 允许写入静态占据命中的最大水平距离 (m)，抑制远距稀疏噪点
        double clear_range = 8.0; // 允许发射 3D 射线扫空动态鬼影的最大距离 (m)
        double clear_stop_margin = 0.15; // 射线在端点前提前停止的距离 (m)，防侵蚀静态墙面
        double min_z = -1.0; // 参与建图的最小世界系 Z (m)
        double max_z = 2.5; // 参与建图的最大世界系 Z (m)
        int static_min_hits = 2; // 判定体素为静态占据的最少跨帧命中数
        float static_clear_ratio = 2.0f; // clears > static_clear_ratio * hits 视为动态过客并剔除
        int ray_clear_min_clears = 2; // 判定体素为射线扫空净空的最少跨帧穿透次数
        int max_clear_rays_per_frame = 4096; // 单帧最大去重扫空射线数（控制每帧耗时上限）
        double preview_radius = 4.5; // 在线局部 2D 预览提取半径 (m)
        double footprint_radius = 0.20; // 机器人底盘脚印地面记录半径 (m)
        double footprint_ground_offset = 0.0; // base_odom Z 相对真实地面的高度偏置 (m)
        double tilt_jump_deg = 5.0; // 帧间机身倾角跳变阈值 (deg)，超过触发暂停写入
        int tilt_hold_frames = 3; // 倾角跳变后的暂停帧数
        size_t max_chunks =
            4096; // 2D 16x16 稀疏瓦片容量上限（每瓦片 ~8 KB 基础槽 + 有序 Z 列，超限停止分配新瓦片并告警一次）
        StaticTerrainBuilder::Config terrain; // 3D -> 2.5D 静态地形提取参数
    };

    struct Stats {
        size_t chunk_count = 0;
        size_t footprint_cells = 0;
        uint32_t frame_count = 0;
        bool chunk_limit_reached = false;
    };

    OnlineTerrainMapper();
    explicit OnlineTerrainMapper(const Config& cfg);

    auto setConfig(const Config& cfg) -> void;
    auto config() const -> const Config& {
        return cfg_;
    }

    auto reset() -> void;

    // 融入一帧世界系点云与 6-DoF 位姿：
    // - 仅对水平距离 <= trust_range 的点写入命中（每体素每帧最多计 1 次命中，记录连续 [z_min, z_max]）；
    // - 对距离 <= clear_range 的有效回波执行 3D DDA 扫空（优先遍历已分配 chunk；当下方 chunk 正上方已有静态命中块
    //   且位于 trust_range 与 min_ground_height 之上时，按需分配以记录无地面悬空结构的下沿净空）；
    // - 当 build_local_preview=true 时，同步提取车周 preview_radius 内的 LocalTerrainFrame 用于实时 2D 预览；
    // - 当 filtered_cloud != nullptr 时，输出本帧通过前端过滤（finite/Z/自滤/min_range/trust_range）后写入体素的 3D 点云；
    // - 当 observed != nullptr 时按本帧真实 hit(<=trust_range)/clear(<=clear_range) 判据输出是否有效观测；
    //   无有效观测时不写脚印、不递增 revision 并返回 nullopt；observed==nullptr 保持离线脚印建图兼容行为。
    auto integrateFrame(
        std::span<const Eigen::Vector3d> pts_world,
        const SensorPose& pose,
        const Eigen::Quaterniond& q_base_w,
        const SensorModel& sensor,
        bool build_local_preview = true,
        std::vector<Eigen::Vector3f>* preview_cloud = nullptr,
        std::vector<Eigen::Vector3f>* filtered_cloud = nullptr,
        bool* observed = nullptr
    ) -> std::optional<LocalTerrainFrame>;

    // 在世界系 AABB [box_min, box_max] 内提取满足静态判据（hits >= static_min_hits 且未被射线扫空）的 3D 体素点云。
    // 线程安全（内部持有 mtx_）；max_points > 0 时截断上限以限制可视化带宽；返回当前单调版本号。
    auto extractStaticVoxelCloud(
        const Eigen::Vector3d& box_min,
        const Eigen::Vector3d& box_max,
        std::vector<Eigen::Vector3f>& out,
        size_t max_points = 300000
    ) const -> uint64_t;

    // 建图稀疏块单调版本号（integrateFrame 有效写入或 reset 后递增），无锁原子读取。
    auto revision() const -> uint64_t {
        return revision_.load(std::memory_order_acquire);
    }

    // 全量扫描所有已累积 3D 稀疏块与脚印地面，统一通过 StaticTerrainBuilder 构建全局三态 2D 图 + 2.5D 地形先验。
    // 无任何有效静态数据时返回 std::nullopt。
    auto buildGlobalStaticMap() const -> std::optional<StaticTerrainBuilder::BuildResult>;

    // 与 buildGlobalStaticMap 相同，但在全局稠密分配前按 max_size_x/max_size_y（米）限制导出范围；
    // 无静态数据时返回 nullopt；超限、尺寸溢出或非法上限时返回错误字符串（不进行稠密分配）。
    auto buildBoundedStaticMap(double max_size_x, double max_size_y) const
        -> tl::expected<std::optional<StaticTerrainBuilder::BuildResult>, std::string>;

    auto hasData() const -> bool;
    auto stats() const -> Stats;

private:
    static constexpr int32_t kTileShift = 4;
    static constexpr int32_t kTileSize = 16;
    static constexpr int32_t kTileMask = kTileSize - 1;
    static constexpr size_t kTileCols = 16U * 16U;

    struct ZEntry {
        int32_t vz = 0;
        uint32_t last_hit_frame = 0;
        uint32_t last_clear_frame = 0;
        uint16_t hits = 0;
        uint16_t clears = 0;
        int16_t z_min_mm = 32767;
        int16_t z_max_mm = -32768;
    };
    static_assert(sizeof(ZEntry) == 20, "ZEntry must stay compact (20 bytes)");

    // 紧凑有序 Z 列（按 vz 严格升序）：
    // - size <= 1 时直接内联存放在 inline_entry 中（覆盖绝大多数单层地面列，零堆分配、零指针跳转）；
    // - size > 1 时复用原 20B 内联槽位保存 min_vz/max_vz 与 64-bit 位图：
    //   无需解引用 heap 即可在 L1 中 O(1) 判定越界，且垂直跨度 < 64 格（3.2 m）时通过 popcount O(1) 直接定位。
    struct ZColumn {
        struct HeapMeta {
            uint32_t mask_lo = 0;
            uint32_t mask_hi = 0;
            int32_t min_vz = 0;
            int32_t max_vz = 0;
            uint32_t reserved = 0;

            auto mask64() const noexcept -> uint64_t {
                return (static_cast<uint64_t>(mask_hi) << 32U) | static_cast<uint64_t>(mask_lo);
            }
            auto setMask64(uint64_t m) noexcept -> void {
                mask_lo = static_cast<uint32_t>(m & 0xffffffffULL);
                mask_hi = static_cast<uint32_t>(m >> 32U);
            }
        };
        static_assert(sizeof(HeapMeta) == 20, "HeapMeta must fit inside inline_entry (20 bytes)");

        union Storage {
            ZEntry inline_entry;
            HeapMeta meta;
            Storage() noexcept: inline_entry {} {}
        } store;
        uint16_t size = 0;
        uint16_t cap = 1;
        std::unique_ptr<ZEntry[]> heap;

        auto data() noexcept -> ZEntry* {
            return (cap == 1U) ? &store.inline_entry : heap.get();
        }
        auto data() const noexcept -> const ZEntry* {
            return (cap == 1U) ? &store.inline_entry : heap.get();
        }
        auto empty() const noexcept -> bool {
            return size == 0U;
        }
        auto minVz() const noexcept -> int32_t {
            return (cap == 1U) ? store.inline_entry.vz : store.meta.min_vz;
        }
        auto maxVz() const noexcept -> int32_t {
            return (cap == 1U) ? store.inline_entry.vz : store.meta.max_vz;
        }
        auto findIndex(int32_t vz) const noexcept -> int32_t;
        auto find(int32_t vz) noexcept -> ZEntry*;
        auto find(int32_t vz) const noexcept -> const ZEntry*;
        auto findOrInsert(int32_t vz) -> ZEntry*;
    };
    static_assert(sizeof(ZColumn) == 32, "ZColumn must stay compact (32 bytes)");

    struct Tile {
        uint64_t non_empty_mask[4] {0, 0, 0, 0}; // 256-bit 列非空位图，O(1) 跳过空列
        bool has_bleed_candidate = false; // 瓦片内存在 hits>=static_min_hits 且 clears>=kWallBleedMinClears 体素
        ZColumn cols[kTileCols];
    };

    // O(1) 零分配帧级去重表（stamp 递增重置，避免每帧 memset 或 std::sort+unique）
    struct FrameDedupTable {
        struct Slot {
            uint64_t key = 0;
            uint32_t stamp = 0;
            uint32_t value = 0;
        };
        std::vector<Slot> slots;
        uint32_t mask = 0;
        uint32_t count = 0;
        uint32_t cur_stamp = 0;

        auto init(size_t min_pow2_cap) -> void;
        auto clearStamps() -> void;
        auto beginFrame() -> void;
        auto insertOrGet(uint64_t key, uint32_t init_val) -> std::pair<bool, uint32_t*>;
        auto rehash(size_t new_cap) -> void;
    };

    auto getOrCreateTileLocked(int32_t tx, int32_t ty) -> Tile*;
    auto findTileLocked(int32_t tx, int32_t ty) const -> const Tile*;
    auto findTileMutableLocked(int32_t tx, int32_t ty) -> Tile*;
    auto tileHasBleedCandidateLocked(int32_t tx, int32_t ty) const -> bool;
    auto hasBleedCandidateNearLocked(const Tile& tile, int32_t tx, int32_t ty, int32_t lx, int32_t ly) const -> bool;
    auto isRawStaticOccupied(const ZEntry& cell) const -> bool;
    auto findColumnLocked(int32_t vx, int32_t vy) const -> const ZColumn*;
    auto
    isWallBleedLocked(int32_t vx, int32_t vy, int32_t vz, const ZEntry& cell, int32_t tx, int32_t ty, const Tile& tile)
        const -> bool;
    auto isStaticOccupiedLocked(
        int32_t vx,
        int32_t vy,
        int32_t vz,
        const ZEntry& cell,
        int32_t tx,
        int32_t ty,
        const Tile& tile
    ) const -> bool;
    auto columnHasStaticOccupiedLocked(int32_t vx, int32_t vy) const -> bool;

    auto buildStaticMapImpl(bool enforce_bounds, double max_size_x, double max_size_y) const
        -> tl::expected<std::optional<StaticTerrainBuilder::BuildResult>, std::string>;

    auto castClearRayLocked(
        const Eigen::Vector3d& origin,
        const Eigen::Vector3d& target,
        uint32_t frame_seq,
        bool track_erased,
        bool& state_changed
    ) -> void;

    auto extractColumnGridLocked(
        int32_t min_vx,
        int32_t max_vx,
        int32_t min_vy,
        int32_t max_vy,
        std::vector<uint64_t>* erased_bits = nullptr
    ) const -> StaticTerrainBuilder::VoxelColumnGrid;

    struct ZRangeCheck {
        const Tile* tile = nullptr;
        uint16_t lcol = 0;
        int32_t vz = 0;
        int16_t prev_z_min = 0;
        int16_t prev_z_max = 0;
    };

    Config cfg_;
    double inv_res_ = 20.0;
    StaticTerrainBuilder builder_;

    mutable std::mutex mtx_;
    ankerl::unordered_dense::map<uint64_t, std::unique_ptr<Tile>> tiles_;
    int32_t min_tile_tx_ = 0;
    int32_t max_tile_tx_ = 0;
    int32_t min_tile_ty_ = 0;
    int32_t max_tile_ty_ = 0;
    ankerl::unordered_dense::map<uint64_t, float> footprint_ground_;
    std::vector<Eigen::Vector3d> clear_targets_scratch_; // 每帧复用，避免 3D DDA 目标列表重复分配
    std::vector<double> clear_target_r_sq_scratch_; // 与 clear_targets_scratch_ 对齐，同体素保留更深/更低射线端点
    std::vector<uint64_t> erased_cols_scratch_; // 本帧因射线扫空失去静态占据的去重 (vx, vy) 列表，供跨预览边界 2D 同步
    std::vector<ZRangeCheck> z_check_scratch_; // 仅在帧内尚未检测到状态跳变时延迟核验 z_min/z_max 净变化
    FrameDedupTable ray_target_dedup_; // 单帧 3D 扫空射线目标体素 O(1) 去重表
    FrameDedupTable erased_col_dedup_; // 单帧被擦除静态列 O(1) 去重表
    uint32_t frame_seq_ = 0;
    bool pending_preview_dirty_ = true; // 是否存在尚未反映到 2D 预览的可观察地形状态跳变
    bool has_prev_pose_ = false;
    Eigen::Quaterniond prev_q_base_w_ = Eigen::Quaterniond::Identity();
    int tilt_hold_left_ = 0;
    bool chunk_limit_warned_ = false;
    std::atomic<uint64_t> revision_ {0};
};

} // namespace ma_map
