#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <bit>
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
    // 目标中心相对坐标，轴与地图一致；只复制有效位，帧龄由 tracker 单写。
    static constexpr int width = 25;
    static constexpr double cell = .05;
    struct Target {
        Eigen::Vector2d center = Eigen::Vector2d::Zero();
        Eigen::Vector2d velocity = Eigen::Vector2d::Zero();
        double radius = 0;
        double missed = 0;
        int id = 0;
        bool moving = false;
        std::array<uint32_t, width> footprint {};

        auto envelope(double t) const -> double {
            // t 从本帧起算；漏测时中心已经推进，包络再计入漏测时长。
            return radius + 0.10 * (missed + t);
        }
    };
    std::array<Target, capacity> targets;
    int count = 0;
    double received = 0;
    double stamp = 0;
    bool overloaded = false; // 命中或轨迹容量不足：无部分结果，不能按「视野内无车」处理。

    auto valid(double now) const -> bool {
        return !overloaded && count > 0 && count <= capacity && now >= received && now - received <= fresh;
    }

    struct Sample {
        double gap = std::numeric_limits<double>::infinity();
        Eigen::Vector2d normal = Eigen::Vector2d::Zero(); // 障碍指向查询点
        int id = 0;
    };

    // 软优化只取最近两个运动包络。p 为地图系 m，future 为自 now 起的秒数。
    // 无有效样本返回 +inf；仅未来位移衰减，接收帧龄仍按恒速补偿。硬复核用下方 gap。
    auto nearest(const Eigen::Vector2d& p, double future, double now, double clearance) const -> std::array<Sample, 2> {
        std::array<Sample, 2> result;
        if (!valid(now) || !(future >= 0 && future <= horizon)) return result;
        const double age = now - received;
        constexpr double tau = 1.6;
        const double dt = age - tau * std::expm1(-future / tau);
        for (int i = 0; i < count; ++i) {
            const auto& t = targets[i];
            if (!t.moving || age + t.missed > fresh || age + t.missed + future > horizon) continue;
            const Eigen::Vector2d delta = p - t.center - dt * t.velocity;
            const double d = delta.norm();
            const Eigen::Vector2d n = d > 1e-6 ? Eigen::Vector2d(delta / d) : Eigen::Vector2d(1., 0.);
            double extent = t.radius;
            // 投影支撑只需逐行取朝向查询点的一端；与圆取并集，不能重复叠加膨胀。
            for (int y = 0; y < width; ++y) {
                const auto row = t.footprint[y];
                if (!row) continue;
                const int x = n.x() < 0 ? std::countr_zero(row) : std::bit_width(row) - 1;
                extent = std::max(extent, cell * ((x - width / 2) * n.x() + (y - width / 2) * n.y() + .71));
            }
            const double gap = d - clearance - extent - .10 * (t.missed + age + future);
            if (gap >= result[1].gap) continue;
            if (gap < result[0].gap) result[1] = result[0];
            result[gap < result[0].gap ? 0 : 1] = {gap, n, t.id};
        }
        return result;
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
