#include "map/ma_map.hpp"

#include "map/core/static_nav_context.hpp"
#include "perception/local_perception_pipeline.hpp"

#include <utility>

namespace ma_map {

struct MaMap::Impl {
    explicit Impl(const std::string& cfg_path):
        perception(rog_map::Config(cfg_path)),
        layered_map(makeLayeredConfig(perception.getConfig())) {}

    static auto makeLayeredConfig(const rog_map::Config& c) -> LayeredMap::Config {
        LayeredMap::Config lc;
        lc.x_left = c.grid_map_x_left;
        lc.x_right = c.grid_map_x_right;
        lc.y_left = c.grid_map_y_left;
        lc.y_right = c.grid_map_y_right;
        lc.resolution = c.grid_map_resolution;
        lc.expand_chunk_m = c.grid_map_expand_chunk_m;
        lc.max_map_size_x = c.grid_map_max_size_x;
        lc.max_map_size_y = c.grid_map_max_size_y;
        lc.save_margin_cells = c.grid_map_save_margin_cells;
        lc.unknown_as_occupied = c.grid_map_unknown_as_occupied;
        return lc;
    }

    LocalPerceptionPipeline perception;
    LayeredMap layered_map;
};

MaMap::MaMap(const std::string& cfg_path): impl_(std::make_unique<Impl>(cfg_path)) {}

MaMap::~MaMap() = default;
MaMap::MaMap(MaMap&&) noexcept = default;
MaMap& MaMap::operator=(MaMap&&) noexcept = default;

auto MaMap::set_mode(MapMode mode) -> void {
    impl_->layered_map.setModeImpl(mode, [this, mode] { impl_->perception.setMode(mode); });
}

auto MaMap::mode() const -> MapMode {
    return impl_->layered_map.mode();
}

auto MaMap::set_mapping_model(bool mapping_model) -> void {
    set_mode(mapping_model ? MapMode::MAPPING : MapMode::NAVIGATION);
}

auto MaMap::set_clock(utils::Clock clock) -> void {
    impl_->perception.setClock(clock);
}

auto MaMap::update_odom(const rog_map::Pose& pose, double stamp_sec) -> void {
    impl_->perception.updateOdom(pose, stamp_sec);
}

auto MaMap::invalidate_odom() -> void {
    impl_->perception.invalidateOdom();
}

auto MaMap::update_cloud(const rog_map::PointCloud& cloud, double stamp_sec) -> void {
    impl_->perception.updateCloud(cloud, stamp_sec);
}

auto MaMap::update_map() -> void {
    consume_frame();
}

auto MaMap::process_cloud(rog_map::PointCloud&& cloud, double stamp_sec, bool* capacity_exceeded) -> bool {
    if (capacity_exceeded) *capacity_exceeded = false;
    return impl_->perception.updateCloud(std::move(cloud), stamp_sec) && consume_frame(capacity_exceeded);
}

auto MaMap::consume_frame(bool* capacity_exceeded) -> bool {
    const MapMode mode = impl_->layered_map.mode();
    const StaticNavContext static_ctx =
        (mode == MapMode::NAVIGATION) ? impl_->layered_map.getStaticNavContext() : StaticNavContext {};
    bool observed = false;
    auto frame = impl_->perception.processPendingFrame(static_ctx, observed);
    if (frame && frame->capacity_exceeded) {
        if (capacity_exceeded) *capacity_exceeded = true;
        return false;
    }
    if (frame) {
        impl_->layered_map.updateFromPerception(*frame);
    }
    return observed;
}

auto MaMap::ensure_covers(const Eigen::Vector2d& world_pt) -> bool {
    return impl_->layered_map.ensureCovers(world_pt);
}

auto MaMap::load_static_map(std::string_view map_path) -> tl::expected<LoadReport, std::string> {
    auto res = impl_->layered_map.loadStaticMap(map_path);
    if (res.has_value()) {
        impl_->perception.resetDynamic();
    }
    return res;
}

auto MaMap::save_explored_map(std::string_view output_path, const std::optional<SaveOptions>& options) const
    -> tl::expected<SaveReport, std::string> {
    if (impl_->layered_map.mode() == MapMode::MAPPING && impl_->perception.hasOnlineMappingData()) {
        auto result = impl_->perception.buildGlobalStaticMap();
        if (!result) return tl::make_unexpected(result.error());
        const auto& built = *result;
        if (built.has_value() && built->geometry.isValid()) {
            const SaveOptions effective_opts = options.value_or(impl_->layered_map.defaultSaveOptions());
            return MapIO::save(output_path, built->geometry, built->cells, effective_opts, &built->terrain_prior);
        }
    }
    return impl_->layered_map.saveExploredMap(output_path, options);
}

auto MaMap::set_global_map(grid_map::RowMatrixXi global_map) -> void {
    impl_->layered_map.setGlobalOccupancy(global_map);
}

auto MaMap::set_semantics_polygon(const std::vector<Eigen::Vector2d>& polygon, grid_map::GridMap::Semantics semantics)
    -> void {
    impl_->layered_map.setSemanticsPolygon(polygon, semantics);
}

auto MaMap::get_grid_map() const -> grid_map::GridMap::ConstPtr {
    return impl_->layered_map.getSnapshot();
}

auto MaMap::get_occupancy_2d() const -> grid_map::RowMatrixXi {
    return impl_->layered_map.getOccupancyMatrix();
}

auto MaMap::get_global_occ() const -> grid_map::RowMatrixXi {
    return impl_->layered_map.getStaticOccupancyMatrix();
}

auto MaMap::set_viz_capture(VizCaptureFlags flags) -> void {
    impl_->perception.setVizCapture(flags.filtered_cloud, flags.dynamic_3d);
}

auto MaMap::filtered_cloud_revision() const -> uint64_t {
    return impl_->perception.filteredCloudRevision();
}

auto MaMap::copy_filtered_cloud(std::vector<Eigen::Vector3f>& out) const -> uint64_t {
    return impl_->perception.copyFilteredCloud(out);
}

auto MaMap::dynamic_3d_revision() const -> uint64_t {
    return impl_->perception.dynamic3dRevision();
}

auto MaMap::copy_dynamic_3d_cloud(std::vector<Eigen::Vector3f>& out) const -> uint64_t {
    return impl_->perception.copyDynamic3dCloud(out);
}

auto MaMap::copy_dynamic_hits(std::vector<Eigen::Vector3f>& out) const -> uint64_t {
    return impl_->perception.copyDynamicHits(out);
}

auto MaMap::static_3d_revision() const -> uint64_t {
    return impl_->perception.static3dRevision();
}

auto MaMap::extract_static_3d_cloud(
    const Eigen::Vector3d& box_min,
    const Eigen::Vector3d& box_max,
    std::vector<Eigen::Vector3f>& out,
    size_t max_points
) const -> uint64_t {
    return impl_->perception.extractStatic3dCloud(box_min, box_max, out, max_points);
}

auto MaMap::get_static_terrain_prior(uint64_t* revision) const -> std::shared_ptr<const StaticTerrainPrior> {
    return impl_->layered_map.getStaticTerrainPrior(revision);
}

auto MaMap::get_robot_position() const -> std::optional<Eigen::Vector3d> {
    return impl_->perception.getRobotPosition();
}

auto MaMap::get_config() const -> rog_map::Config {
    return impl_->perception.getConfig();
}

} // namespace ma_map
