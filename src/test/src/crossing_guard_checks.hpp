#pragma once

#include "../../ros2/src/crossing_guard.hpp"

#include <Eigen/Core>

#include <cstdint>
#include <cstdio>
#include <optional>
#include <vector>

inline auto check_crossing_guard() -> bool {
    struct CloudFixture {
        struct Config {
            double grid_map_resolution = 0.05;
        };
        std::vector<Eigen::Vector3f> dynamic, filtered;
        std::uint64_t revision = 0;

        auto get_config() const -> Config {
            return {};
        }
        auto get_robot_position() const -> std::optional<Eigen::Vector3d> {
            return Eigen::Vector3d::Zero();
        }
        auto dynamic_3d_revision() const -> std::uint64_t {
            return revision;
        }
        auto copy_dynamic_3d_cloud(std::vector<Eigen::Vector3f>& out) const -> std::uint64_t {
            out = dynamic;
            return revision;
        }
        auto copy_filtered_cloud(std::vector<Eigen::Vector3f>& out) const -> std::uint64_t {
            out = filtered;
            return revision;
        }
    } cloud;

    bool ok = true;
    auto check = [&](bool passed, const char* scenario) {
        if (!passed) {
            std::fprintf(stderr, "CrossingGuard failed: %s\n", scenario);
            ok = false;
        }
    };
    struct TestGuard: planner::CrossingGuard {
        bool crosses(std::span<const Eigen::Vector4d> states, double dt, double now, double margin) {
            return CrossingGuard::crosses(states, dt, [now]() { return now; }, margin);
        }
    } guard;
    auto frame = [&](double sec, float y, bool hit = true) {
        ++cloud.revision;
        // 确认云为体素中心，过滤云为格内偏心回波；同 XY 的地面回波不能替代障碍命中。
        cloud.dynamic = {{0.775f, y, 0.225f}, {0.825f, y, 0.225f}, {0.875f, y, 0.225f}, {0.825f, y, 0.275f}};
        cloud.filtered = {{0.775f, y, 0.025f}, {0.825f, y, 0.025f}, {0.875f, y, 0.025f}};
        if (hit) {
            for (const auto& p: cloud.dynamic) {
                cloud.filtered.emplace_back(p.x() + 0.01f, p.y() - 0.01f, p.z() + 0.01f);
            }
        }
        guard.observe_map(cloud, sec, sec + 10.0);
    };

    // 自车沿 +X、障碍沿 -Y，各以 2 m/s 行驶，0.4 s 后在段内相遇。
    const std::vector<Eigen::Vector4d> path {{0.025, 0.025, 2, 0}, {1.625, 0.025, 2, 0}};
    frame(1.0, 1.225f);
    frame(1.1, 1.025f);
    check(!guard.crosses(path, 0.8, 11.1, 0.2), "two frames insufficient");
    frame(1.2, 0.825f);
    check(guard.crosses(path, 0.8, 11.2, 0.2), "simultaneous encounter inside segment");
    check(!guard.crosses(path, 0.2, 11.2, 0.2), "same geometry, different time");
    check(!guard.crosses(path, 0.8, 11.5, 0.2), "expired observation");

    frame(2.0, 2.025f);
    frame(2.1, 1.825f);
    frame(2.2, 1.625f);
    check(!guard.crosses(path, 1.6, 12.2, 0.2), "encounter beyond horizon");
    frame(3.0, 0.025f);
    frame(3.1, 0.025f);
    frame(3.2, 0.025f);
    check(!guard.crosses(path, 0.8, 13.2, 0.2), "static obstacles remain occupancy only");
    frame(4.0, 1.225f);
    frame(4.1, 1.025f);
    frame(4.2, 0.825f, false);
    check(!guard.crosses(path, 0.8, 14.2, 0.2), "STVL residual with ground returns only");
    frame(5.0, 1.225f);
    frame(5.1, 1.025f);
    frame(5.1, 0.825f);
    check(!guard.crosses(path, 0.8, 15.1, 0.2), "duplicate stamp");

    frame(6.0, 1.225f);
    frame(6.1, 1.025f);
    frame(6.2, 0.825f);
    check(guard.crosses(path, 0.8, 16.2, 0.2), "reacquired");
    check(!guard.crosses(path, 0.8, 16.1, 0.2) && !guard.crosses(path, 0.8, 16.2, 0.2), "clock rollback");
    frame(7.0, 1.225f);
    frame(7.1, 1.025f);
    frame(7.2, 0.825f);
    ++cloud.revision;
    cloud.dynamic.resize(4097, Eigen::Vector3f::Zero());
    guard.observe_map(cloud, 7.3, 17.3);
    check(!guard.crosses(path, 0.8, 17.3, 0.2), "overflow invalidates prediction");

    // 每帧恰好移动一格，0.5 m/s；距交点 0.20 m，仍应在 0.4 s 时相遇。
    frame(8.0, 0.325f);
    frame(8.1, 0.275f);
    frame(8.2, 0.225f);
    check(guard.crosses(path, 0.8, 18.2, 0.2), "one voxel per frame after float rounding");
    guard.observe_map(cloud, 8.3, 18.3);
    check(!guard.crosses(path, 0.8, 18.3, 0.2), "duplicate revision invalidates prediction");
    return ok;
}
