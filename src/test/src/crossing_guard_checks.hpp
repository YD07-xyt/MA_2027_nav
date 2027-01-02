#pragma once

#include "../../ros2/src/crossing_guard.hpp"
#include "controller/execution_safety.hpp"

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
            return control::minimum_gap(snapshot([now]() { return now; }), states, dt, now, margin) <= 0;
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
        control::braking_conflict(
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
    frame(3.5, .225f);
    frame(3.6, .175f);
    frame(3.7, .125f);
    frame(3.8, .125f);
    frame(3.9, .125f);
    check(guard.crosses(path, .8, 13.9, .2), "confirmed vehicle stays protected while braking to a stop");
    frame(4.0, 1.225f);
    frame(4.1, 1.025f);
    frame(4.2, 0.825f, false);
    check(!guard.crosses(path, 0.8, 14.2, 0.2), "STVL residual with ground returns only");
    for (int k = 0; k < 5; ++k)
        frame(4.5 + .1 * k, .225f - .02f * k);
    check(guard.crosses(path, .8, 14.9, .2), "sustained 0.2 m/s motion is protected even without a fast approach");
    guard.reset();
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
    check(!guard.observe_map(cloud, 7.3, 17.3), "hit overflow reaches input gate");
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
    const auto overloaded = tracker.update(dense, .05, 2., 21.);
    check(!overloaded.count && overloaded.overloaded, "33 targets reject whole frame");
    check(!tracker.update({}, .05, 2.1, 21.1).overloaded, "healthy empty view differs from overload");
    // 初始整条横边，后续只见中间三点。历史右端在漏面期间保留，过期后不再占用。
    ma_map::MotionFrame shape;
    for (int k = 0; k <= 6; ++k) {
        std::vector<Eigen::Vector3f> line;
        const int half = k < 3 ? 4 : 1;
        for (int j = -half; j <= half; ++j)
            line.emplace_back(.05f * j, .1f * k, .25f);
        shape = tracker.update(line, .05, 3. + .1 * k, 30. + .1 * k);
        const bool edge = shape.targets[0].footprint[12] & (1u << 16);
        if (k == 4) check(shape.count == 1 && edge, "missing edge retained in translating frame");
        if (k == 6) check(shape.count == 1 && !edge, "stale edge expires independently of track");
    }
    const auto stable = shape.targets[0].velocity;
    const std::array<Eigen::Vector3f, 3> jump {{{0.f, .32f, .25f}, {.05f, .32f, .25f}, {-.05f, .32f, .25f}}};
    const auto clipped = tracker.update(jump, .05, 3.7, 30.7);
    check(
        clipped.count == 1 && clipped.targets[0].id == shape.targets[0].id
            && (clipped.targets[0].velocity - stable).norm() < .76 && clipped.targets[0].velocity.y() > 0.,
        "one bad association cannot reverse established 1m/s motion"
    );
    ma_map::MotionFrame forecast;
    forecast.count = 1;
    auto& car = forecast.targets[0];
    car.moving = true;
    car.velocity = {2., 0.};
    car.radius = .2;
    const auto soft = forecast.nearest({2., 0.}, 1., 0., .2);
    check(
        std::abs(soft[0].gap - .01284) < .001 && soft[0].normal.x() > .99 && std::isinf(soft[1].gap)
            && forecast.gap({2., 0.}, {2., 0.}, 0., 1., 0., .2) < -.49,
        "decay soft prediction must not replace constant-speed hard conflict"
    );
    check(std::isinf(forecast.nearest({2., 0.}, .1, .21, .2)[0].gap), "expired soft prediction excluded");
    car.footprint[12] = 1u << 20;
    check(
        forecast.nearest({1., 0.}, 0., 0., .2)[0].gap < .37 && forecast.nearest({-1., 0.}, 0., 0., .2)[0].gap > .59,
        "footprint expands only the observed side"
    );
    // 软优化的两个近邻在速度衰减模型下更近；第三辆持续高速通过，硬检查仍须命中。
    forecast.count = 3;
    car.footprint = {};
    car.id = 1;
    for (int i = 1; i <= 2; ++i) {
        auto& other = forecast.targets[i];
        other.id = i + 1;
        other.moving = true;
        other.center = {2., -.01 * i};
        other.velocity = {0., .5};
        other.radius = .1;
    }
    const auto closest = forecast.nearest({2., 0.}, 1., 0., .2);
    check(
        closest[0].id == 3 && closest[1].id == 2 && forecast.gap({2., 0.}, {2., 0.}, .9, 1., 0., .2) < -.49,
        "hard check includes third vehicle outside soft shortlist"
    );
    control::ProgressGuard progress;
    Eigen::Vector2d oblique(.6, -.85);
    control::limit_blind_approach(oblique, {.6, -.82}, {0., -1.68}, 3., .2);
    check(
        std::abs(oblique.y() * oblique.y() / 6. - .1 * oblique.y() - .2) < 1e-6 && oblique.x() == .6,
        "keep lateral blind-side escape and reserve one observation before braking"
    );
    Eigen::Vector2d visible(.6, 1.12);
    control::limit_blind_approach(visible, {.6, 1.09}, {0., -1.68}, 3., .2);
    check(visible.y() == 1.12, "no speed limit toward visible side");
    Eigen::Vector2d narrow(.1, -.73);
    control::limit_blind_approach(narrow, {.1, -.70}, {0., -1.68}, 3., .3, true);
    check(
        std::abs(narrow.y() * narrow.y() / 6. - .3 * narrow.y() - .3) < 1e-6 && narrow.x() == .1,
        "confined blind approach keeps three frames for association before braking"
    );
    Eigen::Vector2d rotating(0., -1.6);
    control::limit_blind_approach(rotating, {0., -1.58}, {0., -1.68}, 3., .2);
    check(rotating.y() == -1.58, "entering blind sector does not command a speed step");
    Eigen::Vector2d unseen(.25, -.65);
    control::limit_blind_approach(unseen, {.23, -.65}, {0., -1.68}, 3., .3, true, true);
    check(
        unseen.x() >= .23 && unseen.x() < .24 && unseen.y() == -.65,
        "limit unseen lateral drift without slowing travel"
    );
    ma_map::MotionFrame corner;
    corner.count = 1;
    corner.targets[0].center = {.72, -.45};
    corner.targets[0].radius = .1;
    const auto approach = [&](double vx, double now) {
        Eigen::Vector2d u(.2, -.4);
        control::limit_corner_closing(u, {vx, -.72}, {0., 0.}, {0., -1.68}, corner, now, .01, 3., .3);
        return u;
    };
    check(approach(.23, 0.) == Eigen::Vector2d(-3., -.4), "brake corner closing before motion confirmation");
    check(approach(-.23, 0.).x() == .2 && approach(.23, .21).x() == .2, "keep escape or expired observation");
    corner.targets[0].center = {1., -.78};
    corner.targets[0].moving = true;
    corner.targets[0].velocity = {-.95, 0.};
    check(approach(.23, 0.).x() == -3., "oncoming corner accounts for relative lateral travel");
    corner.targets[0].velocity = {.95, 0.};
    check(approach(.23, 0.).x() == .2, "departing traffic does not extend the corner guard");
    corner.targets[0].center = {.94, -.36};
    corner.targets[0].velocity = {-.37, -.13};
    check(approach(.2, 0.).x() < 0., "partial flank return brakes before the other chassis disappears");
    corner.targets[0].center = {.65, -.45};
    check(approach(0., 0.).x() == 0., "no renewed corner closing while the flank remains occupied");
    corner.targets[0].missed = .1;
    check(approach(.23, 0.).x() == .2, "coasting track cannot trigger corner correction");
    {
        planner::CrossingGuard sparse;
        ++cloud.revision;
        cloud.dynamic = {{1.10f, -.80f, .19f}};
        sparse.observe_map(cloud, 1., 5., {0., 0.}, {0., -1.68});
        const auto lateral = [&](double now, double vx) {
            std::array<Eigen::Vector2d, 2> points;
            const auto shot = sparse.snapshot([now]() { return now; }, &points);
            check(!shot.count, "single confirmed voxel must not create a track");
            Eigen::Vector2d u(.3, -.6);
            control::limit_corner_closing(u, {vx, -.72}, {0., 0.}, {0., -1.68}, shot, now, .01, 3., .3, points);
            return u;
        };
        check(lateral(5.1, .2) == Eigen::Vector2d(-3., -.6), "blind flank guards before DBSCAN");
        check(lateral(5.1, -.2).x() == .3 && lateral(5.21, .2).x() == .3, "preserve escape and expire flank hit");
        ++cloud.revision;
        cloud.dynamic = {{.36f, -.58f, .19f}};
        sparse.observe_map(cloud, 1.2, 5.2, {0., 0.}, {0., -1.68});
        check(lateral(5.22, -.2) == Eigen::Vector2d(.3, 3.), "late blind return brakes approach but keeps steering");
        ++cloud.revision;
        cloud.dynamic.clear();
        sparse.observe_map(cloud, 1.3, 5.3, {0., 0.}, {0., -1.68});
        check(lateral(5.31, .2).x() == .3, "empty observation drops old flank hit");
    }
    for (int retry = 1; retry <= 3; ++retry) {
        int request = 0;
        for (int i = 0; i < 160 && !request; ++i)
            request = progress.update(1, {.1, .1}, .12, .01);
        check(request == retry, "immobile chassis: two retries then hold");
    }
    check(progress.update(1, {.1, .1}, 0., .01) == 3, "command pause cannot restart exhausted retries");
    check(progress.update(1, {.21, .1}, .2, .01) == 3, "short slope drift cannot renew exhausted retries");
    check(!progress.update(1, {.41, .1}, .2, .01), "leaving stalled region restores progress monitoring");
    check(!progress.update(2, {.1, .1}, .1, .01), "new task clears stalled state");
    for (int i = 0; i < 300; ++i) {
        check(!progress.update(2, {.1 + .002 * i, .1}, .2, .01), "moving robot does not trigger recovery");
    }
    int interrupted = 0;
    for (int i = 0; i < 190 && !interrupted; ++i) {
        interrupted = progress.update(3, {.01 * (i % 2), .0}, i % 30 < 25 ? .23 : 0., .01);
    }
    check(interrupted == 1, "short zero commands cannot hide a stalled drive");
    int second = 0;
    for (int i = 0; i < 150 && !second; ++i)
        second = progress.update(3, {.11, 0.}, .23, .01);
    check(second == 2, "slope drift must not repeat the first side");
    for (int i = 0; i < 400; ++i) {
        check(!progress.update(4, {0., 0.}, i % 60 < 20 ? .23 : 0., .01), "long waits reset drive evidence");
    }
    return ok;
}
