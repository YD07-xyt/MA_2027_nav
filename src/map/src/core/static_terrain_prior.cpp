#include "map/core/static_terrain_prior.hpp"

#include "map_internal_utils.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <vector>

namespace ma_map {

namespace {

    namespace fs = std::filesystem;

    struct TerrainBinHeader {
        char magic[4];
        uint32_t version;
        int32_t nx;
        int32_t ny;
        double resolution;
        double origin_x;
        double origin_y;
        uint64_t reserved;
    };

    static_assert(sizeof(TerrainBinHeader) == 48, "TerrainBinHeader must be 48 bytes");

} // namespace

auto StaticTerrainPrior::createEmpty(const grid_map::GridGeometry& geom) -> StaticTerrainPrior {
    StaticTerrainPrior prior;
    if (!geom.isValid()) {
        return prior;
    }
    prior.geometry = geom;
    const size_t n = geom.cellCount();
    prior.ground_z.assign(n, std::numeric_limits<float>::quiet_NaN());
    prior.overhang_min_z.assign(n, std::numeric_limits<float>::infinity());
    return prior;
}

auto StaticTerrainPrior::sampleGroundZ(const Eigen::Vector2d& world_xy, int fallback_radius_cells) const -> float {
    if (!isValid() || !world_xy.allFinite() || !geometry.isInside(world_xy)) {
        return std::numeric_limits<float>::quiet_NaN();
    }
    const Eigen::Vector2i id = geometry.posToIndex(world_xy);
    const int nx = geometry.voxel_num.x();
    const int ny = geometry.voxel_num.y();
    const float exact = ground_z[static_cast<size_t>(geometry.toAddress(id.x(), id.y()))];
    if (std::isfinite(exact)) {
        return exact;
    }
    if (fallback_radius_cells <= 0) {
        return std::numeric_limits<float>::quiet_NaN();
    }

    std::vector<float> ring_vals;
    ring_vals.reserve(static_cast<size_t>(8 * fallback_radius_cells));
    return detail::ringMedianFinite(ground_z, nx, ny, id.x(), id.y(), fallback_radius_cells, ring_vals);
}

auto StaticTerrainPrior::sampleOverhangMinZ(const Eigen::Vector2d& world_xy, int radius_cells) const -> float {
    if (!isValid() || !world_xy.allFinite() || !geometry.isInside(world_xy)) {
        return std::numeric_limits<float>::infinity();
    }
    const Eigen::Vector2i id = geometry.posToIndex(world_xy);
    float min_z = std::numeric_limits<float>::infinity();
    detail::forEachNeighbor(
        id.x(),
        id.y(),
        std::max(0, radius_cells),
        geometry.voxel_num.x(),
        geometry.voxel_num.y(),
        true,
        [&](int /*ix*/, int /*iy*/, size_t idx) {
            const float oz = overhang_min_z[idx];
            if (std::isfinite(oz) && oz < min_z) min_z = oz;
        }
    );
    return min_z;
}

auto StaticTerrainPrior::crop(int x_min, int x_max, int y_min, int y_max) const -> StaticTerrainPrior {
    if (!isValid()) return {};
    const int nx = geometry.voxel_num.x();
    const int ny = geometry.voxel_num.y();
    if (x_min < 0 || y_min < 0 || x_max >= nx || y_max >= ny || x_min > x_max || y_min > y_max) {
        return {};
    }

    const int crop_nx = x_max - x_min + 1;
    const int crop_ny = y_max - y_min + 1;
    const Eigen::Vector2d new_origin(
        geometry.origin.x() + static_cast<double>(x_min) * geometry.resolution,
        geometry.origin.y() + static_cast<double>(y_min) * geometry.resolution
    );
    StaticTerrainPrior out;
    out.geometry =
        grid_map::GridGeometry::fromOriginAndSize(new_origin, Eigen::Vector2i(crop_nx, crop_ny), geometry.resolution);
    out.ground_z = detail::cropGrid2D<float>(ground_z, ny, x_min, x_max, y_min, y_max);
    out.overhang_min_z = detail::cropGrid2D<float>(overhang_min_z, ny, x_min, x_max, y_min, y_max);
    return out;
}

auto StaticTerrainPrior::interpolateMissingGround(std::span<const uint8_t> target_mask, int search_radius) -> int {
    if (!isValid() || target_mask.size() != geometry.cellCount() || search_radius <= 0) {
        return 0;
    }
    const int nx = geometry.voxel_num.x();
    const int ny = geometry.voxel_num.y();
    const std::vector<float> src_ground = ground_z;
    std::vector<float> ring_vals;
    ring_vals.reserve(static_cast<size_t>(8 * search_radius));

    int filled = 0;
    for (int ix = 0; ix < nx; ++ix) {
        const size_t row_off = static_cast<size_t>(ix) * static_cast<size_t>(ny);
        for (int iy = 0; iy < ny; ++iy) {
            const size_t idx = row_off + static_cast<size_t>(iy);
            if (target_mask[idx] == 0 || std::isfinite(src_ground[idx])) continue;
            const float gz = detail::ringMedianFinite(src_ground, nx, ny, ix, iy, search_radius, ring_vals);
            if (std::isfinite(gz)) {
                ground_z[idx] = gz;
                ++filled;
            }
        }
    }
    return filled;
}

auto StaticTerrainPrior::companionPath(std::string_view map_path) -> std::string {
    if (map_path.empty()) return {};
    if (detail::hasSuffix(map_path, ".terrain.bin")) return std::string(map_path);
    if (detail::hasSuffix(map_path, ".pgm"))
        return std::string(map_path.substr(0, map_path.size() - 4)) + ".terrain.bin";
    if (detail::hasSuffix(map_path, ".yaml"))
        return std::string(map_path.substr(0, map_path.size() - 5)) + ".terrain.bin";
    if (detail::hasSuffix(map_path, ".yml"))
        return std::string(map_path.substr(0, map_path.size() - 4)) + ".terrain.bin";
    fs::path p(map_path);
    p.replace_extension(".terrain.bin");
    return p.string();
}

auto StaticTerrainPrior::save(std::string_view path, const StaticTerrainPrior& prior)
    -> tl::expected<void, std::string> {
    if (path.empty()) return tl::make_unexpected("Empty terrain prior output path");
    if (!prior.isValid()) return tl::make_unexpected("Cannot save invalid StaticTerrainPrior");

    const fs::path dst(path);
    if (auto dir_res = detail::ensureParentDir(dst, "terrain prior"); !dir_res) return dir_res;

    TerrainBinHeader hdr {};
    std::memcpy(hdr.magic, kMagic, sizeof(kMagic));
    hdr.version = kFormatVersion;
    hdr.nx = prior.geometry.voxel_num.x();
    hdr.ny = prior.geometry.voxel_num.y();
    hdr.resolution = prior.geometry.resolution;
    hdr.origin_x = prior.geometry.origin.x();
    hdr.origin_y = prior.geometry.origin.y();
    hdr.reserved = 0;

    return detail::writeFileAtomically(dst, std::ios::binary, [&](std::ofstream& out) {
        detail::writePod(out, hdr);
        detail::writeSpan<float>(out, prior.ground_z);
        detail::writeSpan<float>(out, prior.overhang_min_z);
    });
}

auto StaticTerrainPrior::load(std::string_view path) -> tl::expected<StaticTerrainPrior, std::string> {
    if (path.empty()) return tl::make_unexpected("Empty terrain prior path");
    const fs::path src(path);
    std::error_code ec;
    if (!fs::exists(src, ec) || ec) return tl::make_unexpected("Terrain prior file not found: " + src.string());
    const uintmax_t file_size = fs::file_size(src, ec);
    if (ec || file_size < sizeof(TerrainBinHeader)) {
        return tl::make_unexpected("Terrain prior file too small or unreadable: " + src.string());
    }

    std::ifstream in(src, std::ios::binary);
    if (!in.is_open()) return tl::make_unexpected("Failed to open terrain prior file: " + src.string());

    TerrainBinHeader hdr {};
    if (!detail::readPod(in, hdr)) {
        return tl::make_unexpected("Failed to read terrain prior header: " + src.string());
    }
    if (std::memcmp(hdr.magic, kMagic, sizeof(kMagic)) != 0) {
        return tl::make_unexpected("Invalid terrain prior magic header: " + src.string());
    }
    if (hdr.version != kFormatVersion) {
        return tl::make_unexpected(
            "Unsupported terrain prior version " + std::to_string(hdr.version) + " in " + src.string()
        );
    }

    const grid_map::GridGeometry geom = grid_map::GridGeometry::fromOriginAndSize(
        Eigen::Vector2d(hdr.origin_x, hdr.origin_y),
        Eigen::Vector2i(hdr.nx, hdr.ny),
        hdr.resolution
    );
    if (!geom.isValid()) return tl::make_unexpected("Invalid geometry in terrain prior file: " + src.string());

    const uint64_t expected_size = static_cast<uint64_t>(sizeof(TerrainBinHeader))
        + 2ULL * static_cast<uint64_t>(geom.cellCount()) * sizeof(float);
    if (file_size != expected_size) {
        return tl::make_unexpected(
            "Terrain prior payload size mismatch in " + src.string() + ": expected " + std::to_string(expected_size)
            + " bytes, got " + std::to_string(file_size)
        );
    }

    StaticTerrainPrior out = createEmpty(geom);
    if (!detail::readSpan<float>(in, out.ground_z) || !detail::readSpan<float>(in, out.overhang_min_z)) {
        return tl::make_unexpected("Failed reading terrain prior payload: " + src.string());
    }
    return out;
}

auto StaticTerrainPrior::load(std::string_view path, const grid_map::GridGeometry& expected_geom)
    -> tl::expected<StaticTerrainPrior, std::string> {
    if (!expected_geom.isValid()) {
        return tl::make_unexpected("Cannot validate terrain prior against invalid expected geometry");
    }
    auto loaded = load(path);
    if (!loaded) {
        return loaded;
    }
    const auto& g = loaded->geometry;
    if (g.voxel_num != expected_geom.voxel_num || std::abs(g.resolution - expected_geom.resolution) > 1e-6
        || (g.origin - expected_geom.origin).cwiseAbs().maxCoeff() > 1e-4)
    {
        return tl::make_unexpected(
            "Terrain prior geometry mismatch with static PGM/YAML: prior=(" + std::to_string(g.voxel_num.x()) + "x"
            + std::to_string(g.voxel_num.y()) + ", res=" + std::to_string(g.resolution) + ") vs map=("
            + std::to_string(expected_geom.voxel_num.x()) + "x" + std::to_string(expected_geom.voxel_num.y())
            + ", res=" + std::to_string(expected_geom.resolution) + ")"
        );
    }
    // 消除微米级浮点舍入差异，与静态图几何保持逐位一致
    loaded->geometry = expected_geom;
    return loaded;
}

} // namespace ma_map
