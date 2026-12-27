#include "map/core/map_io.hpp"

#include "map_internal_utils.hpp"
#include "map_io_test_hook.hpp"
#include "utils/logger.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <mutex>
#include <queue>
#include <sstream>

namespace ma_map {

namespace detail {
    namespace {
        thread_local MapIOSaveFaultHook g_map_io_fault_hook = nullptr;
    }

    auto setMapIOSaveFaultHookForTest(MapIOSaveFaultHook hook) -> MapIOSaveFaultHook {
        const MapIOSaveFaultHook prev = g_map_io_fault_hook;
        g_map_io_fault_hook = hook;
        return prev;
    }

    auto mapIOSaveFaultHook() -> MapIOSaveFaultHook {
        return g_map_io_fault_hook;
    }
} // namespace detail

namespace {

    namespace fs = std::filesystem;
    using detail::hasSuffix;

    constexpr uint8_t kPgmOccupied = 0;
    constexpr uint8_t kPgmUnknown = 205;
    constexpr uint8_t kPgmFree = 254;

    auto mapIoMutex() -> std::mutex& {
        static std::mutex mtx;
        return mtx;
    }

    // 返回目标是否存在；缺失(ENOENT/not_found)视为新建，符号链接/目录/非普通文件/查询错误返回错误。
    auto inspectTarget(const fs::path& target) -> tl::expected<bool, std::string> {
        std::error_code ec;
        const fs::file_status st = fs::symlink_status(target, ec);
        if (ec) {
            if (ec == std::make_error_code(std::errc::no_such_file_or_directory)) {
                return false;
            }
            return tl::make_unexpected(
                "Cannot save map: failed to inspect target " + target.string() + ": " + ec.message()
            );
        }
        if (st.type() == fs::file_type::not_found) {
            return false;
        }
        if (fs::is_symlink(st)) {
            return tl::make_unexpected("Cannot save map: target path is a symlink: " + target.string());
        }
        if (fs::is_directory(st)) {
            return tl::make_unexpected("Cannot save map: target path is a directory: " + target.string());
        }
        if (!fs::is_regular_file(st)) {
            return tl::make_unexpected("Cannot save map: target path is not a regular file: " + target.string());
        }
        return true;
    }

    // 在目标同目录独占创建临时工作子目录，避免遗留文件或其他进程文件重名碰撞。
    auto createStageDir(const fs::path& base_dir) -> tl::expected<fs::path, std::string> {
        static std::atomic<uint64_t> seq {0};
        const uint64_t seed = static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count());
        for (int attempt = 0; attempt < 100; ++attempt) {
            const uint64_t id = seed + seq.fetch_add(1, std::memory_order_relaxed);
            const fs::path dir = base_dir / (".ma_map_save_" + std::to_string(id));
            std::error_code ec;
            const bool created = fs::create_directory(dir, ec);
            if (created) {
                return dir;
            }
            if (ec && ec != std::make_error_code(std::errc::file_exists)) {
                return tl::make_unexpected(
                    "Failed to create temp directory in " + base_dir.string() + ": " + ec.message()
                );
            }
        }
        return tl::make_unexpected("Failed to create unique temp directory in " + base_dir.string());
    }

    auto skipPgmHeaderSpace(std::ifstream& f) -> void {
        while (true) {
            const int c = f.peek();
            if (c == '#') {
                f.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
            } else if (c == ' ' || c == '\t' || c == '\r' || c == '\n') {
                f.get();
            } else {
                break;
            }
        }
    }

    auto writeStagedContent(const fs::path& dst, const std::string& content, bool binary)
        -> tl::expected<void, std::string> {
        std::ofstream out(dst, (binary ? std::ios::binary : std::ios::openmode {}) | std::ios::trunc);
        if (!out.is_open()) {
            return tl::make_unexpected("Failed to open temp file for writing: " + dst.string());
        }
        out.write(content.data(), static_cast<std::streamsize>(content.size()));
        out.flush();
        if (!out.good()) {
            out.close();
            std::error_code ec;
            fs::remove(dst, ec);
            return tl::make_unexpected("Failed while writing file: " + dst.string());
        }
        out.close();
        if (out.fail()) {
            std::error_code ec;
            fs::remove(dst, ec);
            return tl::make_unexpected("Failed while closing file: " + dst.string());
        }
        return {};
    }

    // 清理完全被 FREE 包围的内部孤立小 UNKNOWN 洞（4 连通，面积 <= max_pinhole_cells，
    // 不接触裁剪图边界，且不与任何 OCCUPIED 格相邻），避免单帧射线漏扫在重载后变成孤立障碍点。
    auto cleanupFreePinholes(std::vector<CellState>& grid, int nx, int ny, int max_pinhole_cells) -> int {
        if (nx <= 2 || ny <= 2 || max_pinhole_cells <= 0) {
            return 0;
        }

        std::vector<uint8_t> visited(static_cast<size_t>(nx) * static_cast<size_t>(ny), 0);
        std::vector<int> component;
        component.reserve(static_cast<size_t>(max_pinhole_cells) + 4);
        std::queue<int> q;

        constexpr int kDx[4] = {-1, 1, 0, 0};
        constexpr int kDy[4] = {0, 0, -1, 1};

        int cleaned_cells = 0;
        for (int x = 0; x < nx; ++x) {
            for (int y = 0; y < ny; ++y) {
                const int start = x * ny + y;
                if (grid[static_cast<size_t>(start)] != CellState::UNKNOWN || visited[static_cast<size_t>(start)] != 0)
                {
                    continue;
                }

                component.clear();
                bool valid_pinhole = true;
                visited[static_cast<size_t>(start)] = 1;
                q.push(start);

                while (!q.empty()) {
                    const int cur = q.front();
                    q.pop();
                    component.push_back(cur);

                    const int cx = cur / ny;
                    const int cy = cur % ny;
                    if (cx == 0 || cy == 0 || cx == nx - 1 || cy == ny - 1) {
                        valid_pinhole = false;
                    }
                    if (static_cast<int>(component.size()) > max_pinhole_cells) {
                        valid_pinhole = false;
                    }

                    for (int k = 0; k < 4; ++k) {
                        const int nx_i = cx + kDx[k];
                        const int ny_i = cy + kDy[k];
                        if (nx_i < 0 || ny_i < 0 || nx_i >= nx || ny_i >= ny) {
                            continue;
                        }
                        const int nidx = nx_i * ny + ny_i;
                        const CellState st = grid[static_cast<size_t>(nidx)];
                        if (st == CellState::OCCUPIED) {
                            valid_pinhole = false;
                        } else if (st == CellState::UNKNOWN && visited[static_cast<size_t>(nidx)] == 0) {
                            visited[static_cast<size_t>(nidx)] = 1;
                            q.push(nidx);
                        }
                    }
                }

                if (valid_pinhole) {
                    for (const int idx: component) {
                        grid[static_cast<size_t>(idx)] = CellState::FREE;
                    }
                    cleaned_cells += static_cast<int>(component.size());
                }
            }
        }
        return cleaned_cells;
    }

} // namespace

auto MapIO::load(std::string_view map_path, const LoadOptions& options) -> tl::expected<LoadedMap, std::string> {
    std::lock_guard<std::mutex> io_lock(mapIoMutex());
    if (map_path.empty()) {
        return tl::make_unexpected("Empty map path");
    }

    fs::path pgm_path;
    fs::path yaml_path;
    if (hasSuffix(map_path, ".yaml") || hasSuffix(map_path, ".yml")) {
        yaml_path = fs::path(map_path);
    } else if (hasSuffix(map_path, ".pgm")) {
        pgm_path = fs::path(map_path);
        yaml_path = pgm_path;
        yaml_path.replace_extension(".yaml");
    } else {
        return tl::make_unexpected("Unsupported map path (expected .pgm or .yaml): " + std::string(map_path));
    }

    // 1. 解析 YAML 元数据（分辨率、原点、阈值）
    double resolution = 0.0;
    Eigen::Vector2d origin = Eigen::Vector2d::Zero();
    int negate = 0;
    double occupied_thresh = 0.65;
    double free_thresh = 0.196;

    try {
        const YAML::Node root = YAML::LoadFile(yaml_path.string());
        if (!root["resolution"] || !root["origin"]) {
            return tl::make_unexpected("Map yaml missing resolution or origin: " + yaml_path.string());
        }
        resolution = root["resolution"].as<double>();
        const auto origin_vec = root["origin"].as<std::vector<double>>();
        if (origin_vec.size() < 2 || !std::isfinite(resolution) || resolution <= 0.0 || !std::isfinite(origin_vec[0])
            || !std::isfinite(origin_vec[1]))
        {
            return tl::make_unexpected("Map yaml has invalid resolution/origin: " + yaml_path.string());
        }
        origin = Eigen::Vector2d(origin_vec[0], origin_vec[1]);

        if (root["negate"]) {
            negate = root["negate"].as<int>();
        }
        if (root["occupied_thresh"]) {
            occupied_thresh = root["occupied_thresh"].as<double>();
        }
        if (root["free_thresh"]) {
            free_thresh = root["free_thresh"].as<double>();
        }
        if (!std::isfinite(occupied_thresh) || !std::isfinite(free_thresh) || occupied_thresh < free_thresh) {
            return tl::make_unexpected("Map yaml has invalid occupied_thresh/free_thresh: " + yaml_path.string());
        }

        if (pgm_path.empty()) {
            if (root["image"]) {
                const fs::path img(root["image"].as<std::string>());
                pgm_path = img.is_absolute() ? img : (yaml_path.parent_path() / img);
            } else {
                pgm_path = yaml_path;
                pgm_path.replace_extension(".pgm");
            }
        }
    } catch (const std::exception& e) {
        return tl::make_unexpected("Failed to parse map yaml " + yaml_path.string() + ": " + e.what());
    }

    // 2. 读取 P5 二进制 PGM
    std::ifstream f(pgm_path, std::ios::binary);
    if (!f.is_open()) {
        return tl::make_unexpected("Failed to open PGM file: " + pgm_path.string());
    }
    std::string magic;
    if (!(f >> magic) || magic != "P5") {
        return tl::make_unexpected("Only P5 binary PGM is supported: " + pgm_path.string());
    }

    int w = 0;
    int h = 0;
    int maxval = 0;
    skipPgmHeaderSpace(f);
    if (!(f >> w)) {
        return tl::make_unexpected("Invalid PGM width: " + pgm_path.string());
    }
    skipPgmHeaderSpace(f);
    if (!(f >> h)) {
        return tl::make_unexpected("Invalid PGM height: " + pgm_path.string());
    }
    skipPgmHeaderSpace(f);
    if (!(f >> maxval)) {
        return tl::make_unexpected("Invalid PGM maxval: " + pgm_path.string());
    }
    if (maxval != 255 || w <= 0 || h <= 0) {
        return tl::make_unexpected("Only P5 binary PGM (maxval=255, positive size) supported: " + pgm_path.string());
    }

    // PGM 规范：maxval 后仅消耗一个空白字符（兼容 CRLF），避免吞掉二进制像素首字节。
    const int sep = f.get();
    if (sep == '\r' && f.peek() == '\n') {
        f.get();
    }

    const size_t pixel_count = static_cast<size_t>(w) * static_cast<size_t>(h);
    std::vector<uint8_t> pixels(pixel_count);
    if (!detail::readSpan<uint8_t>(f, pixels)) {
        return tl::make_unexpected("PGM pixel data truncated: " + pgm_path.string());
    }

    // 3. 按既有轴约定组装严格匹配尺寸的 LoadedMap：
    //    nx = h（世界 X），ny = w（世界 Y），pgm_row = h - 1 - ix，pgm_col = iy。
    LoadedMap out;
    out.geometry = grid_map::GridGeometry::fromOriginAndSize(origin, Eigen::Vector2i(h, w), resolution);
    if (!out.geometry.isValid()) {
        return tl::make_unexpected("Loaded map produced invalid GridGeometry: " + pgm_path.string());
    }

    out.cells.resize(pixel_count, CellState::UNKNOWN);
    out.occupancy.resize(pixel_count, 0);

    for (int ix = 0; ix < h; ++ix) {
        const int pgm_row = h - 1 - ix;
        const size_t pgm_row_off = static_cast<size_t>(pgm_row) * static_cast<size_t>(w);
        const size_t grid_row_off = static_cast<size_t>(ix) * static_cast<size_t>(w);
        for (int iy = 0; iy < w; ++iy) {
            const uint8_t px = pixels[pgm_row_off + static_cast<size_t>(iy)];
            const double occ_prob =
                (negate != 0) ? (static_cast<double>(px) / 255.0) : (static_cast<double>(255 - px) / 255.0);
            const size_t dst = grid_row_off + static_cast<size_t>(iy);
            if (occ_prob > occupied_thresh) {
                out.cells[dst] = CellState::OCCUPIED;
                out.occupancy[dst] = 1;
                ++out.occupied_count;
            } else if (occ_prob < free_thresh) {
                out.cells[dst] = CellState::FREE;
                out.occupancy[dst] = 0;
                ++out.free_count;
            } else {
                out.cells[dst] = CellState::UNKNOWN;
                out.occupancy[dst] = options.unknown_as_occupied ? 1 : 0;
                ++out.unknown_count;
            }
        }
    }

    // 4. 自动查找并加载伴随 2.5D 静态地形先验（<stem>.terrain.bin）；缺失或失配时优雅降级，不阻塞加载。
    std::string terrain_candidate = StaticTerrainPrior::companionPath(pgm_path.string());
    std::error_code terrain_ec;
    if (!fs::exists(terrain_candidate, terrain_ec) || terrain_ec) {
        const std::string yaml_candidate = StaticTerrainPrior::companionPath(yaml_path.string());
        terrain_ec.clear();
        if (yaml_candidate != terrain_candidate && fs::exists(yaml_candidate, terrain_ec) && !terrain_ec) {
            terrain_candidate = yaml_candidate;
        } else {
            terrain_candidate.clear();
        }
    }
    if (!terrain_candidate.empty()) {
        auto prior_res = StaticTerrainPrior::load(terrain_candidate, out.geometry);
        if (prior_res) {
            out.terrain_prior = std::move(*prior_res);
            out.terrain_prior_path = terrain_candidate;
        } else {
            logger::warn(
                logger::MaMap,
                "Companion terrain prior ignored ({}): {}; falling back to 2D static map without 2.5D prior",
                terrain_candidate,
                prior_res.error()
            );
        }
    }

    return out;
}

auto MapIO::save(
    std::string_view output_path,
    const grid_map::GridGeometry& geometry,
    std::span<const CellState> cells,
    const SaveOptions& options,
    const StaticTerrainPrior* terrain_prior
) -> tl::expected<SaveReport, std::string> {
    std::lock_guard<std::mutex> io_lock(mapIoMutex());
    if (output_path.empty()) {
        return tl::make_unexpected("Empty output path");
    }
    if (!geometry.isValid()) {
        return tl::make_unexpected("Cannot save map: invalid GridGeometry");
    }
    if (cells.size() != geometry.cellCount()) {
        return tl::make_unexpected("Cannot save map: cell buffer size does not match GridGeometry");
    }
    const bool write_prior = (terrain_prior != nullptr) && options.save_terrain_prior;
    if (write_prior && (!terrain_prior->isValid() || terrain_prior->geometry != geometry)) {
        return tl::make_unexpected("Cannot save map: StaticTerrainPrior geometry does not match GridGeometry");
    }

    fs::path pgm_path;
    fs::path yaml_path;
    if (hasSuffix(output_path, ".pgm")) {
        pgm_path = fs::path(output_path);
        yaml_path = pgm_path;
        yaml_path.replace_extension(".yaml");
    } else if (hasSuffix(output_path, ".yaml") || hasSuffix(output_path, ".yml")) {
        yaml_path = fs::path(output_path);
        pgm_path = yaml_path;
        pgm_path.replace_extension(".pgm");
    } else {
        const fs::path dir(output_path);
        pgm_path = dir / "global_map.pgm";
        yaml_path = dir / "global_map.yaml";
    }

    if (auto dir_res = detail::ensureParentDir(pgm_path, "output"); !dir_res) {
        return tl::make_unexpected(dir_res.error());
    }
    if (auto dir_res = detail::ensureParentDir(yaml_path, "output"); !dir_res) {
        return tl::make_unexpected(dir_res.error());
    }
    const fs::path prior_path(StaticTerrainPrior::companionPath(pgm_path.string()));
    if (auto res = inspectTarget(pgm_path); !res) {
        return tl::make_unexpected(res.error());
    }
    if (auto res = inspectTarget(yaml_path); !res) {
        return tl::make_unexpected(res.error());
    }
    if (auto res = inspectTarget(prior_path); !res) {
        return tl::make_unexpected(res.error());
    }

    const int nx = geometry.voxel_num.x();
    const int ny = geometry.voxel_num.y();

    int x_min = 0;
    int x_max = nx - 1;
    int y_min = 0;
    int y_max = ny - 1;

    if (options.crop_to_explored) {
        x_min = nx;
        x_max = -1;
        y_min = ny;
        y_max = -1;
        for (int x = 0; x < nx; ++x) {
            const size_t row_off = static_cast<size_t>(x) * static_cast<size_t>(ny);
            for (int y = 0; y < ny; ++y) {
                if (cells[row_off + static_cast<size_t>(y)] != CellState::UNKNOWN) {
                    x_min = std::min(x_min, x);
                    x_max = std::max(x_max, x);
                    y_min = std::min(y_min, y);
                    y_max = std::max(y_max, y);
                }
            }
        }
        if (x_max < x_min || y_max < y_min) {
            return tl::make_unexpected("Cannot save map: no explored cells");
        }
        const int margin = std::max(0, options.margin_cells);
        x_min = std::max(0, x_min - margin);
        x_max = std::min(nx - 1, x_max + margin);
        y_min = std::max(0, y_min - margin);
        y_max = std::min(ny - 1, y_max + margin);
    }

    const int crop_nx = x_max - x_min + 1;
    const int crop_ny = y_max - y_min + 1;
    std::vector<CellState> cropped = detail::cropGrid2D<CellState>(cells, ny, x_min, x_max, y_min, y_max);

    std::vector<CellState> pre_cleanup_cropped;
    if (write_prior && options.cleanup_free_pinholes && options.max_pinhole_cells > 0) {
        pre_cleanup_cropped = cropped;
    }

    int cleaned_pinholes = 0;
    if (options.cleanup_free_pinholes && options.max_pinhole_cells > 0) {
        cleaned_pinholes = cleanupFreePinholes(cropped, crop_nx, crop_ny, options.max_pinhole_cells);
    }

    const Eigen::Vector2d saved_origin(
        geometry.origin.x() + static_cast<double>(x_min) * geometry.resolution,
        geometry.origin.y() + static_cast<double>(y_min) * geometry.resolution
    );
    const grid_map::GridGeometry saved_geom =
        grid_map::GridGeometry::fromOriginAndSize(saved_origin, Eigen::Vector2i(crop_nx, crop_ny), geometry.resolution);

    // 编码 P5 PGM：pgm_w = crop_ny, pgm_h = crop_nx, pgm_row = crop_nx - 1 - ix, pgm_col = iy
    const int pgm_w = crop_ny;
    const int pgm_h = crop_nx;
    std::ostringstream header;
    header << "P5\n" << pgm_w << " " << pgm_h << "\n255\n";
    const std::string header_str = header.str();

    std::string pgm_bytes;
    pgm_bytes.resize(header_str.size() + static_cast<size_t>(pgm_w) * static_cast<size_t>(pgm_h));
    std::copy(header_str.begin(), header_str.end(), pgm_bytes.begin());

    int occ_cnt = 0;
    int free_cnt = 0;
    int unk_cnt = 0;
    char* pixel_dst = pgm_bytes.data() + header_str.size();
    for (int pgm_row = 0; pgm_row < pgm_h; ++pgm_row) {
        const int ix = crop_nx - 1 - pgm_row;
        const size_t src_row = static_cast<size_t>(ix) * static_cast<size_t>(crop_ny);
        const size_t dst_row = static_cast<size_t>(pgm_row) * static_cast<size_t>(pgm_w);
        for (int iy = 0; iy < pgm_w; ++iy) {
            const CellState st = cropped[src_row + static_cast<size_t>(iy)];
            uint8_t px = kPgmUnknown;
            if (st == CellState::OCCUPIED) {
                px = kPgmOccupied;
                ++occ_cnt;
            } else if (st == CellState::FREE) {
                px = kPgmFree;
                ++free_cnt;
            } else {
                px = kPgmUnknown;
                ++unk_cnt;
            }
            pixel_dst[dst_row + static_cast<size_t>(iy)] = static_cast<char>(px);
        }
    }

    std::ostringstream yaml_out;
    yaml_out << std::setprecision(12);
    yaml_out << "image: " << pgm_path.filename().string() << "\n";
    yaml_out << "resolution: " << saved_geom.resolution << "\n";
    yaml_out << "origin: [" << saved_geom.origin.x() << ", " << saved_geom.origin.y() << ", 0.0]\n";
    yaml_out << "negate: 0\n";
    yaml_out << "occupied_thresh: 0.65\n";
    yaml_out << "free_thresh: 0.196\n";
    yaml_out << "mode: trinary\n";
    const std::string yaml_bytes = yaml_out.str();

    StaticTerrainPrior cropped_prior;
    if (write_prior) {
        cropped_prior = terrain_prior->crop(x_min, x_max, y_min, y_max);
        if (!pre_cleanup_cropped.empty() && cleaned_pinholes > 0) {
            std::vector<uint8_t> filled_mask(cropped.size(), 0);
            for (size_t i = 0; i < cropped.size(); ++i) {
                if (pre_cleanup_cropped[i] == CellState::UNKNOWN && cropped[i] == CellState::FREE) {
                    filled_mask[i] = 1;
                }
            }
            cropped_prior.interpolateMissingGround(filled_mask, 2);
        }
        if (!cropped_prior.isValid()) {
            return tl::make_unexpected("Cannot save map: cropped terrain prior is invalid");
        }
    }

    // 同目录独占临时子目录暂存全部产物，全部成功后统一提交；失败回滚并清理，回滚异常保留备份。
    auto removeStageDir = [](const fs::path& dir) -> std::error_code {
        std::error_code ec;
        fs::remove_all(dir, ec);
        return ec;
    };
    const fs::path stage_base = pgm_path.parent_path().empty() ? fs::path(".") : pgm_path.parent_path();
    auto stage_dir_res = createStageDir(stage_base);
    if (!stage_dir_res) {
        return tl::make_unexpected(stage_dir_res.error());
    }
    const fs::path stage_dir = *stage_dir_res;
    auto stage_failure = [&](const std::string& msg) -> tl::expected<SaveReport, std::string> {
        const std::error_code ec = removeStageDir(stage_dir);
        if (ec) {
            return tl::make_unexpected(msg + "; temp cleanup failed: " + ec.message());
        }
        return tl::make_unexpected(msg);
    };

    const fs::path pgm_tmp = stage_dir / "new.pgm";
    if (auto res = writeStagedContent(pgm_tmp, pgm_bytes, true); !res) {
        return stage_failure(res.error());
    }

    const fs::path yaml_tmp = stage_dir / "new.yaml";
    if (auto res = writeStagedContent(yaml_tmp, yaml_bytes, false); !res) {
        return stage_failure(res.error());
    }

    fs::path prior_tmp;
    if (write_prior) {
        prior_tmp = stage_dir / "new.terrain.bin";
        auto prior_res = StaticTerrainPrior::save(prior_tmp.string(), cropped_prior);
        if (!prior_res) {
            return stage_failure(prior_res.error());
        }
    }

    struct FileOp {
        fs::path target;
        fs::path staged;
        fs::path backup;
        bool remove_only = false;
        bool had_target = false;
        bool published = false;
    };
    std::vector<FileOp> ops;
    ops.push_back(FileOp {pgm_path, pgm_tmp, {}, false, false, false});
    ops.push_back(FileOp {yaml_path, yaml_tmp, {}, false, false, false});
    if (write_prior) {
        ops.push_back(FileOp {prior_path, prior_tmp, {}, false, false, false});
    } else {
        // 无先验重存：同步移除同名旧 .terrain.bin，避免后续加载误用陈旧先验。
        auto exists_res = inspectTarget(prior_path);
        if (!exists_res) {
            return stage_failure(exists_res.error());
        }
        if (*exists_res) {
            ops.push_back(FileOp {prior_path, {}, {}, true, false, false});
        }
    }

    auto rollback = [&]() -> std::string {
        std::string errors;
        for (auto& op: ops) {
            if (op.published && !op.remove_only) {
                std::error_code ec;
                fs::remove(op.target, ec);
                if (ec) {
                    errors += "; remove new target " + op.target.string() + ": " + ec.message();
                }
            }
            op.published = false;
        }
        const auto hook = detail::mapIOSaveFaultHook();
        for (auto it = ops.rbegin(); it != ops.rend(); ++it) {
            if (!it->had_target) {
                continue;
            }
            std::error_code ec;
            if (hook && hook("rollback", it->target.string())) {
                errors += "; injected rollback failure for " + it->target.string();
                continue;
            }
            fs::rename(it->backup, it->target, ec);
            if (ec) {
                errors +=
                    "; restore backup " + it->backup.string() + " -> " + it->target.string() + ": " + ec.message();
            }
        }
        if (errors.empty()) {
            if (const std::error_code ec = removeStageDir(stage_dir); ec) {
                logger::warn(
                    logger::MaMap,
                    "MapIO rollback temp cleanup failed for {}: {}",
                    stage_dir.string(),
                    ec.message()
                );
            }
        }
        return errors;
    };
    auto rollback_failure = [&](const std::string& op_err) -> tl::expected<SaveReport, std::string> {
        const std::string rb_err = rollback();
        if (rb_err.empty()) {
            return tl::make_unexpected(op_err);
        }
        return tl::make_unexpected(op_err + "; rollback failed, backups kept in " + stage_dir.string() + ": " + rb_err);
    };

    for (size_t i = 0; i < ops.size(); ++i) {
        auto exists_res = inspectTarget(ops[i].target);
        if (!exists_res) {
            return rollback_failure(exists_res.error());
        }
        if (!*exists_res) {
            continue;
        }
        ops[i].backup = stage_dir / ("backup_" + std::to_string(i));
        std::error_code ec;
        fs::rename(ops[i].target, ops[i].backup, ec);
        if (ec) {
            return rollback_failure("Failed to backup existing file " + ops[i].target.string() + ": " + ec.message());
        }
        ops[i].had_target = true;
    }

    const auto commit_hook = detail::mapIOSaveFaultHook();
    for (auto& op: ops) {
        if (op.remove_only) {
            op.published = true;
            continue;
        }
        std::string op_err;
        if (commit_hook && commit_hook("commit", op.target.string())) {
            op_err = "Injected commit failure for " + op.target.string();
        } else {
            std::error_code ec;
            fs::rename(op.staged, op.target, ec);
            if (ec) {
                op_err = "Failed to move temp file to " + op.target.string() + ": " + ec.message();
            }
        }
        if (!op_err.empty()) {
            return rollback_failure(op_err);
        }
        op.published = true;
    }
    if (const std::error_code ec = removeStageDir(stage_dir); ec) {
        logger::warn(logger::MaMap, "MapIO temp cleanup failed for {}: {}", stage_dir.string(), ec.message());
    }

    SaveReport report;
    report.pgm_path = pgm_path.string();
    report.yaml_path = yaml_path.string();
    report.saved_geometry = saved_geom;
    report.occupied_count = occ_cnt;
    report.free_count = free_cnt;
    report.unknown_count = unk_cnt;
    report.cleaned_pinholes = cleaned_pinholes;
    if (write_prior) {
        report.terrain_prior_path = prior_path.string();
        report.saved_terrain_prior = true;
    }

    return report;
}

} // namespace ma_map
