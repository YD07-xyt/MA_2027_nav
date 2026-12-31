#pragma once

#include "map/core/grid_map.hpp"
#include "map/ma_map.hpp"
#include "SplineTrajectory/SplineTrajectory.hpp"
#include "traj_optimize/ma_spline_opt/optimizer_config.h"

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

// Visualizer for the planner
class Visualizer {
private:
    struct PubTrack {
        std::optional<uint64_t> last_rev;
        size_t last_subs = 0;

        void reset() {
            last_rev.reset();
            last_subs = 0;
        }
    };

    rclcpp::Node::SharedPtr node;

    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr routePub;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr yaw_profile_pub;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr wayPointsPub;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr trajectoryPub;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr Mappub;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_occ_pub;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_esdf_pub;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr GlobalPathPub;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr OptPathPub;
    // stvl_prior 独立 3D 可视化话题（全部按订阅者按需发布）
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr filtered_cloud_pub;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr stvl_dynamic_pub;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr static_3d_pub;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr prior_ground_pub;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr prior_overhang_pub;

    // 以下订阅缓存、节流时间和点云缓冲由地图互斥组独占，规划组发布路径时不得复用。
    // 2D 地图/ESDF 与 stvl_prior 3D 调试图层的 revision 缓存：无订阅者或数据未变化时跳过扫描与消息分配。
    PubTrack occ_map_track_;
    PubTrack occ_grid_track_;
    PubTrack esdf_grid_track_;
    PubTrack filtered_cloud_track_;
    PubTrack stvl_dynamic_track_;
    PubTrack static_3d_track_;
    double static_3d_last_pub_sec_ = -1.0;
    PubTrack prior_ground_track_;
    PubTrack prior_overhang_track_;
    std::vector<Eigen::Vector3f> viz_cloud_scratch_;

    static constexpr double kStatic3dMinIntervalSec = 0.5; // 建图静态 3D 体素最高 2 Hz 限频
    static constexpr size_t kStatic3dMaxPoints = 300000;

    template<typename PublisherT>
    static bool hasSubscribers(const PublisherT& pub) {
        return pub && pub->get_subscription_count() > 0;
    }

    template<typename PublisherT>
    static void resetIfUnsubscribed(const PublisherT& pub, PubTrack& track) {
        if (!hasSubscribers(pub)) track.reset();
    }

    template<typename PublisherT>
    static bool shouldPublish(const PublisherT& pub, uint64_t revision, PubTrack& track) {
        if (!pub) {
            track.reset();
            return false;
        }
        const size_t subs = pub->get_subscription_count();
        if (subs == 0) {
            track.reset();
            return false;
        }
        if (track.last_rev.has_value() && track.last_rev.value() == revision && subs <= track.last_subs) {
            track.last_subs = subs;
            return false;
        }
        track.last_rev = revision;
        track.last_subs = subs;
        return true;
    }

    static geometry_msgs::msg::Point makePoint(double x, double y, double z = 0.0) {
        geometry_msgs::msg::Point p;
        p.x = x;
        p.y = y;
        p.z = z;
        return p;
    }

    static visualization_msgs::msg::Marker makeMarker(
        const rclcpp::Time& stamp,
        const std::string& frame_id,
        const std::string& ns,
        int32_t id,
        int32_t type,
        int32_t action,
        const std::array<double, 3>& scale,
        const std::array<float, 4>& rgba
    ) {
        visualization_msgs::msg::Marker m;
        m.header.stamp = stamp;
        m.header.frame_id = frame_id;
        m.ns = ns;
        m.id = id;
        m.type = type;
        m.action = action;
        m.pose.orientation.w = 1.0;
        m.scale.x = scale[0];
        m.scale.y = scale[1];
        m.scale.z = scale[2];
        m.color.r = rgba[0];
        m.color.g = rgba[1];
        m.color.b = rgba[2];
        m.color.a = rgba[3];
        return m;
    }

    void publishPointCloud(
        const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& pub,
        const std::vector<Eigen::Vector3f>& points,
        const std::string& frame_id
    ) const {
        if (!pub) return;
        static_assert(sizeof(Eigen::Vector3f) == 12, "Eigen::Vector3f must be tightly packed 3 floats");
        sensor_msgs::msg::PointCloud2 pcl_msg;
        pcl_msg.header.stamp = node->get_clock()->now();
        pcl_msg.header.frame_id = frame_id;
        pcl_msg.height = 1;
        pcl_msg.width = static_cast<uint32_t>(points.size());
        pcl_msg.is_dense = true;
        pcl_msg.is_bigendian = false;
        pcl_msg.fields.resize(3);
        const char* names[3] = {"x", "y", "z"};
        for (uint32_t i = 0; i < 3; ++i) {
            pcl_msg.fields[i].name = names[i];
            pcl_msg.fields[i].offset = i * 4u;
            pcl_msg.fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
            pcl_msg.fields[i].count = 1;
        }
        pcl_msg.point_step = 12;
        pcl_msg.row_step = pcl_msg.point_step * pcl_msg.width;
        if (!points.empty()) {
            pcl_msg.data.resize(static_cast<size_t>(pcl_msg.row_step));
            std::memcpy(pcl_msg.data.data(), points.data(), pcl_msg.data.size());
        }
        pub->publish(pcl_msg);
    }

    template<typename CellFn>
    void publishOccupancyGrid(
        const rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr& pub,
        PubTrack& track,
        uint64_t revision,
        const grid_map::GridMap& grid_map,
        const std::string& frame_id,
        CellFn&& cell_fn
    ) {
        if (!shouldPublish(pub, revision, track)) return;
        const Eigen::Vector2i voxel_num = grid_map.getVoxelNum();
        if (voxel_num.x() <= 0 || voxel_num.y() <= 0) return;

        const Eigen::Vector2d origin = grid_map.getOrigin();
        nav_msgs::msg::OccupancyGrid grid_msg;
        grid_msg.header.stamp = node->now();
        grid_msg.header.frame_id = frame_id;
        grid_msg.info.resolution = grid_map.getResolution();
        grid_msg.info.width = static_cast<uint32_t>(voxel_num.x());
        grid_msg.info.height = static_cast<uint32_t>(voxel_num.y());
        grid_msg.info.origin.position.x = origin.x();
        grid_msg.info.origin.position.y = origin.y();
        grid_msg.info.origin.position.z = 0.0;
        grid_msg.info.origin.orientation.w = 1.0;
        grid_msg.data.resize(static_cast<size_t>(voxel_num.x()) * static_cast<size_t>(voxel_num.y()), 0);

        // OccupancyGrid 数据为行主序：data[y * width + x]，(0, 0) 位于 origin 角点
        for (int x = 0; x < voxel_num.x(); ++x) {
            for (int y = 0; y < voxel_num.y(); ++y) {
                grid_msg.data[static_cast<size_t>(y) * voxel_num.x() + x] = cell_fn(x, y);
            }
        }
        pub->publish(grid_msg);
    }

    void publishPriorLayerCloud(
        const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& pub,
        PubTrack& track,
        const std::shared_ptr<const ma_map::StaticTerrainPrior>& prior,
        const std::vector<float>* layer,
        uint64_t prior_rev,
        const std::string& frame_id
    ) {
        if (!shouldPublish(pub, prior_rev, track)) return;
        viz_cloud_scratch_.clear();
        if (prior && prior->isValid() && layer) {
            const auto& geom = prior->geometry;
            const int nx = geom.voxel_num.x();
            const int ny = geom.voxel_num.y();
            for (int ix = 0; ix < nx; ++ix) {
                const float wx =
                    static_cast<float>(geom.origin.x() + (static_cast<double>(ix) + 0.5) * geom.resolution);
                const size_t row_off = static_cast<size_t>(ix) * static_cast<size_t>(ny);
                for (int iy = 0; iy < ny; ++iy) {
                    const float z = (*layer)[row_off + static_cast<size_t>(iy)];
                    if (std::isfinite(z)) {
                        const float wy =
                            static_cast<float>(geom.origin.y() + (static_cast<double>(iy) + 0.5) * geom.resolution);
                        viz_cloud_scratch_.emplace_back(wx, wy, z);
                    }
                }
            }
        }
        publishPointCloud(pub, viz_cloud_scratch_, frame_id);
    }

public:
    explicit Visualizer(rclcpp::Node::SharedPtr node): node(std::move(node)) {
        routePub = this->node->create_publisher<visualization_msgs::msg::Marker>("/ma_nav/route", 10);
        yaw_profile_pub = this->node->create_publisher<visualization_msgs::msg::MarkerArray>("/ma_nav/yaw_profile", 10);
        wayPointsPub = this->node->create_publisher<visualization_msgs::msg::Marker>("/ma_nav/waypoints", 10);
        trajectoryPub = this->node->create_publisher<visualization_msgs::msg::Marker>("/ma_nav/trajectory", 10);
        Mappub = this->node->create_publisher<sensor_msgs::msg::PointCloud2>("/ma_nav/grid_map", 10);
        grid_occ_pub = this->node->create_publisher<nav_msgs::msg::OccupancyGrid>("/ma_nav/grid_map_occ", 10);
        grid_esdf_pub = this->node->create_publisher<nav_msgs::msg::OccupancyGrid>("/ma_nav/grid_map_esdf", 10);
        GlobalPathPub = this->node->create_publisher<nav_msgs::msg::Path>("/ma_nav/global_path", 10);
        OptPathPub = this->node->create_publisher<nav_msgs::msg::Path>("/ma_nav/opt_path", 10);
        filtered_cloud_pub =
            this->node->create_publisher<sensor_msgs::msg::PointCloud2>("/ma_nav/map/filtered_cloud", 10);
        stvl_dynamic_pub = this->node->create_publisher<sensor_msgs::msg::PointCloud2>("/ma_nav/map/stvl_dynamic", 10);
        static_3d_pub = this->node->create_publisher<sensor_msgs::msg::PointCloud2>("/ma_nav/map/static_3d", 10);
        prior_ground_pub = this->node->create_publisher<sensor_msgs::msg::PointCloud2>("/ma_nav/map/prior_ground", 10);
        prior_overhang_pub =
            this->node->create_publisher<sensor_msgs::msg::PointCloud2>("/ma_nav/map/prior_overhang", 10);
    }

    // 根据订阅者数量同步 stvl_prior 3D 调试点云采集开关，并在退订时重置 revision 缓存，
    // 确保无订阅时感知主路径零拷贝、再次订阅时立即可见。
    void sync_stvl_viz_capture(ma_map::MaMap& ma_map) {
        ma_map.set_viz_capture(
            ma_map::MaMap::VizCaptureFlags {hasSubscribers(filtered_cloud_pub), hasSubscribers(stvl_dynamic_pub)}
        );
        resetIfUnsubscribed(filtered_cloud_pub, filtered_cloud_track_);
        resetIfUnsubscribed(stvl_dynamic_pub, stvl_dynamic_track_);
        if (!hasSubscribers(static_3d_pub)) {
            static_3d_track_.reset();
            static_3d_last_pub_sec_ = -1.0;
        }
        resetIfUnsubscribed(prior_ground_pub, prior_ground_track_);
        resetIfUnsubscribed(prior_overhang_pub, prior_overhang_track_);
    }

    bool map_viz_active() const {
        return hasSubscribers(filtered_cloud_pub) || hasSubscribers(stvl_dynamic_pub) || hasSubscribers(static_3d_pub)
            || hasSubscribers(prior_ground_pub) || hasSubscribers(prior_overhang_pub);
    }

    bool needs_grid_map_snapshot() const {
        return hasSubscribers(grid_occ_pub) || hasSubscribers(grid_esdf_pub);
    }

    inline void visualizeYaw(const SplineTrajectory::PPolyND<3, 6>& trajectory, const std::string& frame_id = "world") {
        if (!trajectory.isValid() || trajectory.numSegments() <= 0) return;

        using Marker = visualization_msgs::msg::Marker;
        visualization_msgs::msg::MarkerArray marker_array;
        const auto stamp = node->now();
        marker_array.markers.push_back(makeMarker(
            stamp,
            frame_id,
            "",
            0,
            Marker::ARROW,
            Marker::DELETEALL,
            {0.0, 0.0, 0.0},
            {0.0f, 0.0f, 0.0f, 0.0f}
        ));

        const auto& breakpoints = trajectory.breakpoints();
        for (size_t i = 0; i < breakpoints.size(); ++i) {
            const Eigen::Vector3d pt = trajectory.evaluate(breakpoints[i], 0);
            if (!pt.allFinite()) continue;

            auto arrow = makeMarker(
                stamp,
                frame_id,
                "yaw_waypoints",
                static_cast<int32_t>(i),
                Marker::ARROW,
                Marker::ADD,
                {0.6, 0.12, 0.12},
                {1.0f, 0.65f, 0.0f, 1.0f}
            );
            arrow.pose.position = makePoint(pt(0), pt(1), 0.08);
            arrow.pose.orientation.z = std::sin(0.5 * pt(2));
            arrow.pose.orientation.w = std::cos(0.5 * pt(2));
            marker_array.markers.push_back(std::move(arrow));
        }

        yaw_profile_pub->publish(marker_array);
    }

    // 可视化 SplineTrajectory::PPolyND<D, 6>（D=3 时只画前两维 (x, y)）
    template<int D>
    inline void visualizeSpline(
        const SplineTrajectory::PPolyND<D, 6>& traj,
        const std::vector<Eigen::Vector3d>& route,
        const std::string& frame_id = "world",
        const grid_map::GridMap* tunnel_map = nullptr
    ) {
        using Marker = visualization_msgs::msg::Marker;
        const auto stamp = node->now();

        if (!route.empty()) {
            auto routeMarker = makeMarker(
                stamp,
                frame_id,
                "route",
                0,
                Marker::LINE_LIST,
                Marker::ADD,
                {0.1, 0.0, 0.0},
                {1.0f, 0.0f, 0.0f, 1.0f}
            );
            for (size_t i = 1; i < route.size(); ++i) {
                routeMarker.points.push_back(makePoint(route[i - 1](0), route[i - 1](1), route[i - 1](2)));
                routeMarker.points.push_back(makePoint(route[i](0), route[i](1), route[i](2)));
            }
            routePub->publish(routeMarker);
        }

        if (traj.isValid()) {
            auto wayPointsMarker = makeMarker(
                stamp,
                frame_id,
                "waypoints",
                -1,
                Marker::SPHERE_LIST,
                Marker::ADD,
                {0.35, 0.35, 0.35},
                {1.0f, 0.0f, 0.0f, 1.0f}
            );
            for (double t: traj.breakpoints()) {
                const Eigen::Matrix<double, D, 1> wp = traj.evaluate(t, 0);
                wayPointsMarker.points.push_back(makePoint(wp(0), wp(1), 0.0));
            }
            wayPointsPub->publish(wayPointsMarker);
        }

        if (traj.isValid() && traj.numSegments() > 0) {
            auto trajMarker = makeMarker(
                stamp,
                frame_id,
                "trajectory",
                0,
                Marker::LINE_LIST,
                Marker::ADD,
                {0.3, 0.0, 0.0},
                {0.0f, 0.5f, 1.0f, 1.0f}
            );
            auto tunnelMarker = makeMarker(
                stamp,
                frame_id,
                "trajectory_tunnel",
                0,
                Marker::LINE_LIST,
                Marker::ADD,
                {0.3, 0.0, 0.0},
                {0.0f, 1.0f, 0.0f, 1.0f}
            );

            const double start_time = traj.startTime();
            const double end_time = traj.endTime();
            constexpr double dt = 0.05;
            Eigen::Matrix<double, D, 1> last_pos = traj.evaluate(start_time, 0);
            for (double t = start_time + dt; t <= end_time + 1e-6; t += dt) {
                const Eigen::Matrix<double, D, 1> pos = traj.evaluate(t, 0);
                const Eigen::Vector2d mid(0.5 * (last_pos(0) + pos(0)), 0.5 * (last_pos(1) + pos(1)));
                auto& line_marker = (tunnel_map && tunnel_map->is_tunnel(mid)) ? tunnelMarker : trajMarker;
                line_marker.points.push_back(makePoint(last_pos(0), last_pos(1), 0.0));
                line_marker.points.push_back(makePoint(pos(0), pos(1), 0.0));
                last_pos = pos;
            }

            if (!trajMarker.points.empty()) trajectoryPub->publish(trajMarker);
            if (tunnel_map) {
                if (tunnelMarker.points.empty()) tunnelMarker.action = Marker::DELETE;
                trajectoryPub->publish(tunnelMarker);
            }
        }
    }

    inline void visualizeFoldMarkers(
        const std::vector<Eigen::Vector3d>& fold_pts,
        const std::vector<Eigen::Vector3d>& unfold_pts,
        const std::string& frame_id = "world"
    ) {
        using Marker = visualization_msgs::msg::Marker;
        auto publish = [&](const std::string& ns, const std::vector<Eigen::Vector3d>& pts, std::array<float, 4> rgba) {
            auto m = makeMarker(
                node->now(),
                frame_id,
                ns,
                0,
                Marker::SPHERE_LIST,
                pts.empty() ? Marker::DELETE : Marker::ADD,
                {0.5, 0.5, 0.5},
                rgba
            );
            for (const auto& p: pts) {
                m.points.push_back(makePoint(p.x(), p.y(), p.z()));
            }
            wayPointsPub->publish(m);
        };
        publish("fold_event", fold_pts, {1.0f, 0.55f, 0.0f, 1.0f});
        publish("unfold_event", unfold_pts, {0.7f, 0.0f, 1.0f, 1.0f});
    }

    inline void visualizeTunnelAndFold(
        const ma_spline_opt::MAsplineOutput& output,
        const std::vector<Eigen::Vector3d>& route,
        const grid_map::GridMap& map,
        const std::vector<Eigen::Vector3d>& fold_pts,
        const std::vector<Eigen::Vector3d>& unfold_pts,
        const std::string& frame_id = "world"
    ) {
        if (!output.success || !output.trajectory.isValid()) return;
        visualizeSpline(output.trajectory, route, frame_id, &map);
        visualizeYaw(output.trajectory, frame_id);
        visualizeFoldMarkers(fold_pts, unfold_pts, frame_id);
    }

    inline void visualize(
        const ma_spline_opt::MAsplineOutput& output,
        const std::vector<Eigen::Vector3d>& route,
        const std::string& frame_id = "world"
    ) {
        if (!output.success || !output.trajectory.isValid()) return;
        visualizeSpline(output.trajectory, route, frame_id);
        visualizeYaw(output.trajectory, frame_id);
    }

    // 将 SplineTrajectory::PPolyND<D, 6> 按固定步长采样后作为 nav_msgs::Path 发布（D=3 时只取前两维）
    template<int D>
    void PubOptPath(const SplineTrajectory::PPolyND<D, 6>& traj, const std::string& frame_id = "world") {
        if (!OptPathPub || !traj.isValid() || traj.numSegments() <= 0) return;
        const double t_start = traj.startTime();
        const double t_end = traj.endTime();
        if (!(t_end > t_start)) return;

        constexpr double dt = 0.05;
        nav_msgs::msg::Path nav_path;
        nav_path.header.frame_id = frame_id;
        nav_path.header.stamp = node->now();

        auto push_pose = [&](const Eigen::Matrix<double, D, 1>& pos) {
            geometry_msgs::msg::PoseStamped pose_stamped;
            pose_stamped.header = nav_path.header;
            pose_stamped.pose.position = makePoint(pos(0), pos(1), 0.0);
            pose_stamped.pose.orientation.w = 1.0;
            nav_path.poses.push_back(std::move(pose_stamped));
        };

        for (double t = t_start; t <= t_end + 1e-6; t += dt) {
            push_pose(traj.evaluate(t, 0));
        }
        push_pose(traj.evaluate(t_end, 0));
        OptPathPub->publish(nav_path);
    }

    void PubGlobalPath(const std::vector<Eigen::Vector2d>& path, const std::string& frame_id = "world") {
        nav_msgs::msg::Path nav_path;
        nav_path.header.frame_id = frame_id;
        nav_path.header.stamp = node->get_clock()->now();
        nav_path.poses.reserve(path.size());
        for (const auto& pt: path) {
            geometry_msgs::msg::PoseStamped pose_stamped;
            pose_stamped.header = nav_path.header;
            pose_stamped.pose.position = makePoint(pt.x(), pt.y(), 0.0);
            pose_stamped.pose.orientation.w = 1.0;
            nav_path.poses.push_back(std::move(pose_stamped));
        }
        GlobalPathPub->publish(nav_path);
    }

    inline void visualize_occupied_map(const grid_map::GridMap& grid_map, const std::string& frame_id = "world") {
        if (!shouldPublish(Mappub, grid_map.revision(), occ_map_track_)) return;

        const Eigen::Vector2i voxel_num = grid_map.getVoxelNum();
        viz_cloud_scratch_.clear();
        for (int x = 0; x < voxel_num.x(); ++x) {
            for (int y = 0; y < voxel_num.y(); ++y) {
                if (!grid_map.isOccupied(Eigen::Vector2i(x, y))) continue;
                Eigen::Vector2d pos;
                grid_map.indexToPos(Eigen::Vector2i(x, y), pos);
                viz_cloud_scratch_.emplace_back(static_cast<float>(pos.x()), static_cast<float>(pos.y()), 0.0f);
            }
        }
        publishPointCloud(Mappub, viz_cloud_scratch_, frame_id);
    }

    // 将 GridMap 占用栅格发布为 nav_msgs/OccupancyGrid（rviz2 直接显示二维地图）
    inline void visualize_occupied_grid(const grid_map::GridMap& grid_map, const std::string& frame_id = "world") {
        publishOccupancyGrid(
            grid_occ_pub,
            occ_grid_track_,
            grid_map.revision(),
            grid_map,
            frame_id,
            [&](int x, int y) -> int8_t { return grid_map.isOccupied(Eigen::Vector2i(x, y)) ? 100 : 0; }
        );
    }

    // 将 GridMap 内部 2D ESDF 距离场发布为 nav_msgs/OccupancyGrid（灰度=距离，障碍内部为 0）
    inline void visualize_esdf_grid(const grid_map::GridMap& grid_map, const std::string& frame_id = "world") {
        const Eigen::Vector2i voxel_num = grid_map.getVoxelNum();
        const auto esdf = grid_map.esdfData();
        const size_t expected_size =
            (voxel_num.x() > 0 && voxel_num.y() > 0) ? static_cast<size_t>(voxel_num.x()) * voxel_num.y() : 0;
        if (expected_size == 0 || esdf.size() != expected_size) return;

        publishOccupancyGrid(
            grid_esdf_pub,
            esdf_grid_track_,
            grid_map.esdf_revision(),
            grid_map,
            frame_id,
            [&](int x, int y) -> int8_t {
                const double d = esdf[static_cast<size_t>(x) * voxel_num.y() + y];
                const double scaled = (d < 0.0) ? 0.0 : std::min(100.0, d * 30.0);
                return static_cast<int8_t>(scaled);
            }
        );
    }

    void map_viz_callback(ma_map::MaMap& ma_map, std::string frame_id = "world") {
        const auto cfg = ma_map.get_config();

        // 1. 前端过滤后的当帧 3D 点云（建图/导航通用）
        if (shouldPublish(filtered_cloud_pub, ma_map.filtered_cloud_revision(), filtered_cloud_track_)) {
            filtered_cloud_track_.last_rev = ma_map.copy_filtered_cloud(viz_cloud_scratch_);
            publishPointCloud(filtered_cloud_pub, viz_cloud_scratch_, frame_id);
        }

        // 2. 导航模式 STVL 已确认动态障碍 3D 体素中心点云
        if (shouldPublish(stvl_dynamic_pub, ma_map.dynamic_3d_revision(), stvl_dynamic_track_)) {
            stvl_dynamic_track_.last_rev = ma_map.copy_dynamic_3d_cloud(viz_cloud_scratch_);
            publishPointCloud(stvl_dynamic_pub, viz_cloud_scratch_, frame_id);
        }

        // 3. 建图模式 OnlineTerrainMapper 累积静态 3D 体素点云（最高 2 Hz 限频，新订阅立即发一帧）
        if (hasSubscribers(static_3d_pub)) {
            const uint64_t static_rev = ma_map.static_3d_revision();
            const size_t static_subs = static_3d_pub->get_subscription_count();
            const bool new_sub = !static_3d_track_.last_rev.has_value() || static_subs > static_3d_track_.last_subs;
            const double now_sec = node->get_clock()->now().seconds();
            const bool throttled = !new_sub && static_3d_last_pub_sec_ >= 0.0 && now_sec >= static_3d_last_pub_sec_
                && (now_sec - static_3d_last_pub_sec_) < kStatic3dMinIntervalSec;
            if (!throttled && shouldPublish(static_3d_pub, static_rev, static_3d_track_)) {
                const Eigen::Vector3d center = ma_map.get_robot_position().value_or(Eigen::Vector3d::Zero());
                const Eigen::Vector3d half_range = cfg.visualization_range.allFinite()
                    ? Eigen::Vector3d(0.5 * cfg.visualization_range.cwiseAbs())
                    : Eigen::Vector3d(50.0, 30.0, 2.0);
                const Eigen::Vector3d stvl_min(
                    center.x() - half_range.x(),
                    center.y() - half_range.y(),
                    std::min(center.z() - half_range.z(), cfg.perception_map_min_z)
                );
                const Eigen::Vector3d stvl_max(
                    center.x() + half_range.x(),
                    center.y() + half_range.y(),
                    std::max(center.z() + half_range.z(), cfg.perception_map_max_z)
                );
                static_3d_track_.last_rev =
                    ma_map.extract_static_3d_cloud(stvl_min, stvl_max, viz_cloud_scratch_, kStatic3dMaxPoints);
                publishPointCloud(static_3d_pub, viz_cloud_scratch_, frame_id);
                static_3d_last_pub_sec_ = now_sec;
            }
        }

        // 4. 导航模式 .terrain.bin 2.5D 静态先验（地面高度层与悬空结构下沿层，按先验 revision/新订阅按需发一次）
        const bool want_ground = hasSubscribers(prior_ground_pub);
        const bool want_overhang = hasSubscribers(prior_overhang_pub);
        if (want_ground || want_overhang) {
            uint64_t prior_rev = 0;
            const auto prior = ma_map.get_static_terrain_prior(&prior_rev);
            if (want_ground) {
                publishPriorLayerCloud(
                    prior_ground_pub,
                    prior_ground_track_,
                    prior,
                    prior ? &prior->ground_z : nullptr,
                    prior_rev,
                    frame_id
                );
            }
            if (want_overhang) {
                publishPriorLayerCloud(
                    prior_overhang_pub,
                    prior_overhang_track_,
                    prior,
                    prior ? &prior->overhang_min_z : nullptr,
                    prior_rev,
                    frame_id
                );
            }
        }
    }
};
