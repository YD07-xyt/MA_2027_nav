#pragma once

#include "map/core/grid_map.hpp"
#include "utils/expected.hpp"

#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <ios>
#include <limits>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

namespace ma_map::detail {

inline auto hasSuffix(std::string_view s, std::string_view suffix) -> bool {
    return s.size() >= suffix.size() && s.substr(s.size() - suffix.size()) == suffix;
}

inline auto
ensureParentDir(const std::filesystem::path& dst, std::string_view label) -> tl::expected<void, std::string> {
    const std::filesystem::path parent = dst.parent_path();
    if (parent.empty()) return {};
    std::error_code ec;
    std::filesystem::create_directories(parent, ec);
    if (ec) {
        return tl::make_unexpected(
            "Failed to create " + std::string(label) + " directory " + parent.string() + ": " + ec.message()
        );
    }
    return {};
}

template<typename T>
inline auto writePod(std::ostream& out, const T& val) -> bool {
    static_assert(std::is_trivially_copyable_v<T>);
    out.write(reinterpret_cast<const char*>(&val), static_cast<std::streamsize>(sizeof(T)));
    return out.good();
}

template<typename T>
inline auto readPod(std::istream& in, T& val) -> bool {
    static_assert(std::is_trivially_copyable_v<T>);
    in.read(reinterpret_cast<char*>(&val), static_cast<std::streamsize>(sizeof(T)));
    return in.good();
}

template<typename T>
inline auto writeSpan(std::ostream& out, std::span<const T> data) -> bool {
    static_assert(std::is_trivially_copyable_v<T>);
    out.write(reinterpret_cast<const char*>(data.data()), static_cast<std::streamsize>(data.size_bytes()));
    return out.good();
}

template<typename T>
inline auto readSpan(std::istream& in, std::span<T> data) -> bool {
    static_assert(std::is_trivially_copyable_v<T>);
    const auto n = static_cast<std::streamsize>(data.size_bytes());
    in.read(reinterpret_cast<char*>(data.data()), n);
    return !in.fail() && in.gcount() == n;
}

template<typename WriteFn>
inline auto writeFileAtomically(const std::filesystem::path& dst, std::ios::openmode mode, WriteFn&& write_fn)
    -> tl::expected<void, std::string> {
    const std::filesystem::path tmp(dst.string() + ".tmp");
    {
        std::ofstream out(tmp, mode | std::ios::trunc);
        if (!out.is_open()) {
            return tl::make_unexpected("Failed to open temp file for writing: " + tmp.string());
        }
        write_fn(out);
        out.flush();
        if (!out.good()) {
            std::error_code ec;
            std::filesystem::remove(tmp, ec);
            return tl::make_unexpected("Failed while writing file: " + tmp.string());
        }
    }
    std::error_code ec;
    std::filesystem::rename(tmp, dst, ec);
    if (ec) {
        std::error_code rm_ec;
        std::filesystem::remove(tmp, rm_ec);
        return tl::make_unexpected("Failed to move temp file to " + dst.string() + ": " + ec.message());
    }
    return {};
}

struct GridWindow {
    int x_lo = 1;
    int x_hi = 0;
    int y_lo = 1;
    int y_hi = 0;

    [[nodiscard]] constexpr auto empty() const noexcept -> bool {
        return x_lo > x_hi || y_lo > y_hi;
    }
};

inline auto clampWindow(int cx, int cy, int r, int nx, int ny) noexcept -> GridWindow {
    return GridWindow {
        std::max(0, cx - r),
        std::min(nx - 1, cx + r),
        std::max(0, cy - r),
        std::min(ny - 1, cy + r),
    };
}

inline auto worldBoxToGridWindow(
    const grid_map::GridGeometry& geom,
    const Eigen::Vector2d& min_p,
    const Eigen::Vector2d& max_p,
    const Eigen::Vector2i& clip_lo,
    const Eigen::Vector2i& clip_hi,
    int pad_cells = 0
) -> GridWindow {
    if (!geom.isValid() || max_p.x() < geom.min_boundary.x() || max_p.y() < geom.min_boundary.y()
        || min_p.x() >= geom.max_boundary.x() || min_p.y() >= geom.max_boundary.y())
    {
        return {};
    }
    const Eigen::Vector2d clamped_min = min_p.cwiseMax(geom.min_boundary);
    const Eigen::Vector2d clamped_max = max_p.cwiseMin(geom.max_boundary);
    const Eigen::Vector2i pad(pad_cells, pad_cells);
    const Eigen::Vector2i lo = (geom.posToIndex(clamped_min) - pad).cwiseMax(clip_lo);
    const Eigen::Vector2i hi = (geom.posToIndex(clamped_max) + pad).cwiseMin(clip_hi);
    return GridWindow {lo.x(), hi.x(), lo.y(), hi.y()};
}

inline auto worldBoxToGridWindow(
    const grid_map::GridGeometry& geom,
    const Eigen::Vector2d& min_p,
    const Eigen::Vector2d& max_p,
    int pad_cells = 0
) -> GridWindow {
    return worldBoxToGridWindow(
        geom,
        min_p,
        max_p,
        Eigen::Vector2i::Zero(),
        Eigen::Vector2i(geom.voxel_num.x() - 1, geom.voxel_num.y() - 1),
        pad_cells
    );
}

template<typename F>
inline auto forEachNeighbor(int cx, int cy, int r, int nx, int ny, bool include_center, F&& fn) -> void {
    const GridWindow w = clampWindow(cx, cy, r, nx, ny);
    for (int jx = w.x_lo; jx <= w.x_hi; ++jx) {
        const size_t jrow = static_cast<size_t>(jx) * static_cast<size_t>(ny);
        for (int jy = w.y_lo; jy <= w.y_hi; ++jy) {
            if (!include_center && jx == cx && jy == cy) continue;
            fn(jx, jy, jrow + static_cast<size_t>(jy));
        }
    }
}

template<typename F>
inline auto forEachRingCell(int cx, int cy, int r, int nx, int ny, F&& fn) -> void {
    const GridWindow w = clampWindow(cx, cy, r, nx, ny);
    for (int jx = w.x_lo; jx <= w.x_hi; ++jx) {
        const int adx = std::abs(jx - cx);
        const size_t jrow = static_cast<size_t>(jx) * static_cast<size_t>(ny);
        for (int jy = w.y_lo; jy <= w.y_hi; ++jy) {
            if (std::max(adx, std::abs(jy - cy)) != r) continue;
            fn(jx, jy, jrow + static_cast<size_t>(jy));
        }
    }
}

template<typename T>
inline auto cropGrid2D(std::span<const T> src, int ny, int x_min, int x_max, int y_min, int y_max) -> std::vector<T> {
    const int crop_nx = x_max - x_min + 1;
    const int crop_ny = y_max - y_min + 1;
    std::vector<T> out(static_cast<size_t>(crop_nx) * static_cast<size_t>(crop_ny));
    for (int ix = 0; ix < crop_nx; ++ix) {
        const size_t src_off = static_cast<size_t>(x_min + ix) * static_cast<size_t>(ny) + static_cast<size_t>(y_min);
        const size_t dst_off = static_cast<size_t>(ix) * static_cast<size_t>(crop_ny);
        std::copy_n(src.data() + src_off, static_cast<size_t>(crop_ny), out.data() + dst_off);
    }
    return out;
}

template<typename T>
inline auto shiftGridBuffer(
    const std::vector<T>& src,
    int old_nx,
    int old_ny,
    int new_nx,
    int new_ny,
    const Eigen::Vector2i& shift,
    const T& fill_val
) -> std::vector<T> {
    std::vector<T> dst(static_cast<size_t>(new_nx) * static_cast<size_t>(new_ny), fill_val);
    if (old_nx <= 0 || old_ny <= 0 || new_nx <= 0 || new_ny <= 0
        || src.size() != static_cast<size_t>(old_nx) * static_cast<size_t>(old_ny))
    {
        return dst;
    }

    const int x_begin = std::max(0, -shift.x());
    const int x_end = std::min(old_nx, new_nx - shift.x());
    const int y_begin = std::max(0, -shift.y());
    const int y_end = std::min(old_ny, new_ny - shift.y());
    if (x_begin >= x_end || y_begin >= y_end) return dst;

    const size_t copy_len = static_cast<size_t>(y_end - y_begin);
    for (int ox = x_begin; ox < x_end; ++ox) {
        const size_t src_off = static_cast<size_t>(ox) * static_cast<size_t>(old_ny) + static_cast<size_t>(y_begin);
        const size_t dst_off = static_cast<size_t>(ox + shift.x()) * static_cast<size_t>(new_ny)
            + static_cast<size_t>(y_begin + shift.y());
        std::copy_n(src.data() + src_off, copy_len, dst.data() + dst_off);
    }
    return dst;
}

template<typename T>
inline auto resizeGridBuffer(
    std::vector<T>& buf,
    const grid_map::GridGeometry& old_geom,
    const grid_map::GridGeometry& new_geom,
    const Eigen::Vector2i& shift,
    bool preserve_data,
    const T& fill_val
) -> void {
    if (preserve_data && old_geom.isValid()) {
        buf = shiftGridBuffer<T>(
            buf,
            old_geom.voxel_num.x(),
            old_geom.voxel_num.y(),
            new_geom.voxel_num.x(),
            new_geom.voxel_num.y(),
            shift,
            fill_val
        );
    } else {
        buf.assign(new_geom.cellCount(), fill_val);
    }
}

inline auto
occupancyToMatrix(const grid_map::GridGeometry& geom, std::span<const uint8_t> occ) -> grid_map::RowMatrixXi {
    if (!geom.isValid()) return {};
    grid_map::RowMatrixXi out(geom.voxel_num.x(), geom.voxel_num.y());
    int* dst = out.data();
    const size_t n = occ.size();
    for (size_t i = 0; i < n; ++i) {
        dst[i] = static_cast<int>(occ[i]);
    }
    return out;
}

inline auto medianOf(std::vector<float>& vals) -> float {
    const size_t n = vals.size();
    const size_t mid = n / 2;
    std::nth_element(vals.begin(), vals.begin() + static_cast<std::ptrdiff_t>(mid), vals.end());
    const float hi = vals[mid];
    if ((n & 1U) != 0U) return hi;
    const float lo = *std::max_element(vals.begin(), vals.begin() + static_cast<std::ptrdiff_t>(mid));
    return 0.5f * (lo + hi);
}

inline auto ringMedianFinite(
    std::span<const float> field,
    int nx,
    int ny,
    int cx,
    int cy,
    int max_radius,
    std::vector<float>& scratch
) -> float {
    for (int r = 1; r <= max_radius; ++r) {
        scratch.clear();
        forEachRingCell(cx, cy, r, nx, ny, [&](int /*jx*/, int /*jy*/, size_t jidx) {
            const float v = field[jidx];
            if (std::isfinite(v)) scratch.push_back(v);
        });
        if (!scratch.empty()) return medianOf(scratch);
    }
    return std::numeric_limits<float>::quiet_NaN();
}

} // namespace ma_map::detail
