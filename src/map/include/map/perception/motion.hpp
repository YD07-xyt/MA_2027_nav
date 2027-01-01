#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

namespace ma_map {

// 值快照，坐标与地图一致。center 是最近一帧事件时刻的位置 (m)，velocity 为 m/s。
// 事件时间只用于估速；received 和查询 now 仅使用调用方同一接收时钟 (s)。
struct MotionFrame {
    static constexpr int capacity = 32;
    static constexpr double fresh = 0.20;
    static constexpr double horizon = 1.0;
    struct Target {
        Eigen::Vector2d center = Eigen::Vector2d::Zero();
        Eigen::Vector2d velocity = Eigen::Vector2d::Zero();
        double radius = 0;
        double missed = 0;
        int id = 0;
        bool moving = false;

        auto envelope(double t) const -> double {
            // t 从本帧起算；漏测时中心已经推进，包络再计入漏测时长。
            return radius + 0.10 * (missed + t);
        }
    };
    std::array<Target, capacity> targets;
    int count = 0;
    double received = 0;
    double stamp = 0;

    auto valid(double now) const -> bool {
        return count > 0 && count <= capacity && now >= received && now - received <= fresh;
    }

    // 两车在同一时间段线性运动，解析求相对线段最近点。begin/end 是自查询起的秒数。
    // 返回带符号间距 (m)，正值安全，无可信运动证据时返回 +inf。
    auto
    gap(const Eigen::Vector2d& a, const Eigen::Vector2d& b, double begin, double end, double now, double clearance
    ) const -> double {
        double best = std::numeric_limits<double>::infinity();
        if (!valid(now) || !(end > begin) || begin < 0) return best;
        const double start = now - received + begin;
        for (int i = 0; i < count; ++i) {
            const auto& t = targets[i];
            if (!t.moving || start + t.missed >= horizon || now - received + t.missed > fresh) continue;
            const double dt = end - begin;
            const double span = std::min(dt, horizon - start - t.missed);
            const Eigen::Vector2d rel = a - t.center - start * t.velocity;
            const Eigen::Vector2d d = b - a - dt * t.velocity;
            const double u = d.squaredNorm() > 0 ? std::clamp(-rel.dot(d) / d.squaredNorm(), 0., span / dt) : 0.;
            best = std::min(best, (rel + u * d).norm() - clearance - t.envelope(start + span));
        }
        return best;
    }
};

} // namespace ma_map
