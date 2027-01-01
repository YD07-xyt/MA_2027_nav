#pragma once

#include "../../ros2/src/crossing_guard.hpp"

#include <Eigen/Core>

#include <cstdint>
#include <cstdio>
#include <vector>

inline auto check_crossing_guard() -> bool {
    struct CloudFixture {
        struct Config {
            double grid_map_resolution = 0.05;
        };
        std::vector<Eigen::Vector3f> dynamic;
        std::uint64_t revision = 0;

        auto get_config() const -> Config {
            return {};
        }
        auto copy_dynamic_hits(std::vector<Eigen::Vector3f>& out) const -> std::uint64_t {
            out = dynamic;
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
            return minimum_gap(snapshot([now]() { return now; }), states, dt, now, margin) <= 0;
        }
    } guard;
    auto frame = [&](double sec, float y, bool hit = true) {
        ++cloud.revision;
        // 只交接本帧实际命中的确认体素；地面和残影均不属于该集合。
        cloud.dynamic = {{0.775f, y, 0.225f}, {0.825f, y, 0.225f}, {0.875f, y, 0.225f}, {0.825f, y, 0.275f}};
        if (!hit) cloud.dynamic.clear();
        guard.observe_map(cloud, sec, sec + 10.0);
    };

    // 自车沿 +X、障碍沿 -Y，各以 2 m/s 行驶，0.4 s 后在段内相遇。
    const std::vector<Eigen::Vector4d> path {{0.025, 0.025, 2, 0}, {1.625, 0.025, 2, 0}};
    frame(1.0, 1.225f);
    frame(1.1, 1.025f);
    check(!guard.crosses(path, 0.8, 11.1, 0.2), "two frames insufficient");
    frame(1.2, 0.825f);
    check(guard.crosses(path, 0.8, 11.2, 0.2), "simultaneous encounter inside segment");
    check(
        guard.braking_conflict(
            guard.snapshot([]() { return 11.2; }),
            {.025, .025},
            {2., 0.},
            {0., 0.},
            .05,
            3.,
            11.2,
            .2
        ),
        "zero command still has physical braking exposure"
    );
    check(!guard.crosses(path, 0.2, 11.2, 0.2), "same geometry, different time");
    check(!guard.crosses(path, 0.8, 11.5, 0.2), "expired observation");

    frame(2.0, 2.025f);
    frame(2.1, 1.825f);
    frame(2.2, 1.625f);
    check(guard.crosses(path, 1.6, 12.2, 0.2), "0.8 second encounter within 1s horizon");
    frame(2.5, 3.425f);
    frame(2.6, 3.225f);
    frame(2.7, 3.025f);
    check(!guard.crosses(path, 3.0, 12.7, 0.2), "encounter beyond horizon");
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
    ma_map::DynamicTracker tracker;
    auto pair = [&](int k, bool merged) {
        std::vector<Eigen::Vector3f> hits;
        const float x = 0.2f * (k - 3);
        for (float center: {x, -x}) {
            for (float y: {-0.05f, 0.f, 0.05f})
                hits.emplace_back(center, y, 0.25f);
            if (merged) break;
        }
        hits.emplace_back(4.f, 4.f, 0.25f);
        return tracker.update(hits, 0.05, 1 + 0.1 * k, 20 + 0.1 * k);
    };
    pair(0, false);
    pair(1, false);
    const auto before = pair(2, false);
    const auto joined = pair(3, true);
    const auto after = pair(4, false);
    check(
        before.count == 2 && before.targets[0].moving && std::abs(before.targets[0].velocity.x() - 2.) < 0.2,
        "two moving clusters, isolated noise excluded, known 2m/s"
    );
    check(
        joined.count == 2 && joined.targets[0].missed > 0 && joined.targets[1].missed > 0,
        "merged return must not correct either track"
    );
    check(
        after.count == 2 && after.targets[0].id == before.targets[0].id && after.targets[0].center.x() > 0.1
            && after.targets[1].id == before.targets[1].id && after.targets[1].center.x() < -0.1,
        "identity survives merge, split and reversed spatial order"
    );
    tracker.update({}, 0.05, 1.5, 20.5);
    tracker.update({}, 0.05, 1.6, 20.6);
    check(tracker.update({}, 0.05, 1.7, 20.7).count == 0, "bounded coasting");
    std::vector<Eigen::Vector3f> dense;
    for (int i = 0; i < 33; ++i)
        for (float y: {0.f, .05f, .10f})
            dense.emplace_back(.3f * i, y, .3f);
    check(tracker.update(dense, .05, 2., 21.).count == 0, "33 targets reject whole frame");
    return ok;
}
