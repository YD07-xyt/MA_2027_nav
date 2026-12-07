// 离线规划/优化测试公共工具（查询采样、计时统计、通用面板与拼图流程），供 test_* 共享。
#pragma once

#include "cv2map.hpp"
#include "cv_show.hpp"
#include "utils/logger.hpp"

#include <Eigen/Core>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <numeric>
#include <random>
#include <string>
#include <utility>
#include <vector>

namespace test_utils {

struct Query {
    Eigen::Vector2d start;
    Eigen::Vector2d goal;
};

struct QuerySampleConfig {
    double safe_threshold = 0.05;
    double resolution = 0.05;
    int num_queries = 20;
    double min_dist = 8.0;
    int timeout_ms = 2000;
    size_t min_path_pts = 1;
};

inline auto ms_since(std::chrono::steady_clock::time_point t0) -> double {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

inline auto median(std::vector<double> v) -> double {
    if (v.empty()) {
        return NAN;
    }
    std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2), v.end());
    return v[v.size() / 2];
}

inline auto path_length(const std::vector<Eigen::Vector2d>& p) -> double {
    double len = 0.0;
    for (size_t i = 1; i < p.size(); ++i) {
        len += (p[i] - p[i - 1]).norm();
    }
    return len;
}

template<typename TrajT>
inline auto timed_points(const TrajT& traj) -> std::vector<Eigen::Vector2d> {
    std::vector<Eigen::Vector2d> pts;
    pts.reserve(traj.timed_trajectory.size());
    for (const auto& tp: traj.timed_trajectory) {
        pts.emplace_back(tp.state.x(), tp.state.y());
    }
    return pts;
}

template<typename T, typename Pred, typename Getter>
inline auto mean_where(const std::vector<T>& items, Pred&& ok_pred, Getter&& get_val) -> double {
    double sum = 0.0;
    int n = 0;
    for (const auto& item: items) {
        if (!ok_pred(item)) {
            continue;
        }
        sum += get_val(item);
        ++n;
    }
    return n > 0 ? sum / n : NAN;
}

template<typename T, typename Pred, typename Getter>
inline auto to_series(const std::vector<T>& items, Pred&& ok_pred, Getter&& get_val) -> std::vector<double> {
    std::vector<double> out;
    out.reserve(items.size());
    for (const auto& item: items) {
        out.push_back(ok_pred(item) ? get_val(item) : NAN);
    }
    return out;
}

inline auto query_labels(size_t count) -> std::vector<std::string> {
    std::vector<std::string> labels;
    labels.reserve(count);
    for (size_t i = 0; i < count; ++i) {
        labels.push_back(std::to_string(i));
    }
    return labels;
}

inline auto collect_free_cells(const Cv2Map& map, const grid_map::GridMap& gm, double min_clearance)
    -> std::vector<Eigen::Vector2d> {
    std::vector<Eigen::Vector2d> free_cells;
    for (int row = 0; row < map.height(); ++row) {
        for (int col = 0; col < map.width(); ++col) {
            const Eigen::Vector2d p = map.pixel_to_world(col, row);
            if (gm.getDistance(p) >= min_clearance) {
                free_cells.push_back(p);
            }
        }
    }
    return free_cells;
}

inline auto
load_map_or_skip(const std::string& image_dir, const std::string& name, double resolution) -> std::unique_ptr<Cv2Map> {
    try {
        Cv2Map::Options opt;
        opt.resolution = resolution;
        return std::make_unique<Cv2Map>(image_dir + name + ".png", opt);
    } catch (const std::exception& e) {
        std::printf("skip %s: %s\n", name.c_str(), e.what());
        return nullptr;
    }
}

template<typename CaseT, typename InitFn>
inline auto load_map_cases(
    const std::string& image_dir,
    const std::vector<std::string>& map_names,
    double resolution,
    InitFn&& init_case
) -> std::vector<std::unique_ptr<CaseT>> {
    std::vector<std::unique_ptr<CaseT>> cases;
    for (const auto& name: map_names) {
        auto map = load_map_or_skip(image_dir, name, resolution);
        if (!map) {
            continue;
        }
        auto c = std::make_unique<CaseT>();
        c->name = name;
        c->map = std::move(map);
        init_case(*c);
        if (c->queries.empty()) {
            std::printf("skip %s: no valid queries\n", name.c_str());
            continue;
        }
        cases.push_back(std::move(c));
    }
    if (cases.empty()) {
        std::printf("no map loaded from %s\n", image_dir.c_str());
    }
    return cases;
}

// 采样起终点：自由栅格（ESDF 留出一格余量）、直线距离足够远、JPS 可达；采样期间自动静音 planning 日志。
template<typename JpsT>
inline auto sample_queries(
    const Cv2Map& map,
    const grid_map::GridMap& gm,
    JpsT& jps,
    const QuerySampleConfig& cfg,
    std::mt19937& rng,
    std::vector<Query>& out_queries,
    std::vector<std::vector<Eigen::Vector2d>>* out_raw_paths = nullptr
) -> void {
    out_queries.clear();
    if (out_raw_paths) {
        out_raw_paths->clear();
    }

    const auto free_cells = collect_free_cells(map, gm, cfg.safe_threshold + cfg.resolution);
    if (free_cells.empty()) {
        return;
    }

    const auto prev_level = logger::planning->level();
    logger::planning->set_level(spdlog::level::off);

    std::uniform_int_distribution<size_t> pick(0, free_cells.size() - 1);
    for (int attempt = 0; attempt < cfg.num_queries * 200 && static_cast<int>(out_queries.size()) < cfg.num_queries;
         ++attempt)
    {
        const Query q {free_cells[pick(rng)], free_cells[pick(rng)]};
        if ((q.goal - q.start).norm() < cfg.min_dist) {
            continue;
        }
        auto path = jps.jps_search(gm, q.start, q.goal, cfg.timeout_ms);
        if (path.size() < cfg.min_path_pts) {
            continue;
        }
        out_queries.push_back(q);
        if (out_raw_paths) {
            out_raw_paths->push_back(std::move(path));
        }
    }

    logger::planning->set_level(prev_level);
}

// 按线上顺序执行路径后处理四阶段，可选返回各阶段耗时（ms）。
template<typename PostProcT>
inline auto run_post_process_pipeline(
    PostProcT& post,
    const grid_map::GridMap& gm,
    const Query& q,
    const std::vector<Eigen::Vector2d>& raw,
    std::array<double, 4>* stage_ms = nullptr
) -> typename PostProcT::Trajectory {
    typename PostProcT::Trajectory traj;
    traj.raw_path = raw;

    auto t0 = std::chrono::steady_clock::now();
    traj.optimized_path = post.optimize_path(gm, traj.raw_path);
    if (stage_ms) {
        (*stage_ms)[0] = ms_since(t0);
    }

    t0 = std::chrono::steady_clock::now();
    traj.path_states = post.sample_path_states(traj.optimized_path);
    if (stage_ms) {
        (*stage_ms)[1] = ms_since(t0);
    }

    t0 = std::chrono::steady_clock::now();
    post.assign_trajectory_timing(traj);
    if (stage_ms) {
        (*stage_ms)[2] = ms_since(t0);
    }

    t0 = std::chrono::steady_clock::now();
    post.fill_additional_trajectory_info(traj, q.start, q.goal, 0.0, 0.0);
    if (stage_ms) {
        (*stage_ms)[3] = ms_since(t0);
    }
    return traj;
}

inline auto longest_query_indices(const std::vector<Query>& queries, size_t max_count = 4) -> std::vector<size_t> {
    std::vector<size_t> idx(queries.size());
    std::iota(idx.begin(), idx.end(), 0);
    std::sort(idx.begin(), idx.end(), [&](size_t l, size_t r) {
        return (queries[l].goal - queries[l].start).norm() > (queries[r].goal - queries[r].start).norm();
    });
    idx.resize(std::min(max_count, idx.size()));
    return idx;
}

template<typename DrawPanelFn>
inline auto
draw_longest_mosaic(const std::vector<Query>& queries, DrawPanelFn&& draw_panel, size_t max_count = 4) -> cv::Mat {
    std::vector<cv::Mat> panels;
    for (size_t i: longest_query_indices(queries, max_count)) {
        panels.push_back(draw_panel(i));
    }
    return viz::mosaic_2x2(std::move(panels));
}

inline auto finish_panel(cv::Mat& img, const std::vector<std::pair<std::string, cv::Scalar>>& labels) -> void {
    int y = 20;
    for (const auto& [text, color]: labels) {
        viz::draw_label(img, text, {8, y}, color);
        y += 22;
    }
    viz::draw_frame(img);
}

inline auto save_query_time_bars(
    const std::string& out_dir,
    const std::string& filename,
    const std::string& title,
    size_t num_queries,
    const std::vector<viz::Series>& series,
    int width = 1400
) -> void {
    viz::save(
        out_dir,
        filename,
        viz::draw_grouped_bars(title, query_labels(num_queries), series, true, "ms", width, 520, false)
    );
}

} // namespace test_utils
