#include "ros2/ros2_node.h"
#include "utils/logger.hpp"
#include <string>
#include <memory>

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);

    auto nh = std::make_shared<rclcpp::Node>("ma_nav_node");

    nh->declare_parameter<std::string>("planner_params_path");
    std::string params_path;
    nh->get_parameter("planner_params_path", params_path);

    const auto log_options = logger::load_file_log_options(params_path);
    const bool file_log_ok = logger::init_file_logging(log_options);
    struct LogShutdownGuard {
        ~LogShutdownGuard() {
            logger::shutdown_logging();
        }
    } log_shutdown_guard;
    if (file_log_ok) {
        logger::info(
            logger::ros2,
            "File logging enabled: dir={}, file_level={}",
            logger::current_log_dir(),
            spdlog::level::to_string_view(log_options.file_level)
        );
    }

    planner::GlobalPlanner2d global_planner_2d(nh, params_path);

    // 创建多线程执行器，线程数可自定义，0 表示使用 CPU 核心数
    rclcpp::executors::MultiThreadedExecutor executor(
        rclcpp::ExecutorOptions(), global_planner_2d.get_num_threads() /* 线程数 */);
    executor.add_node(nh);

    // 由执行器调度各互斥回调组；spin 返回时工作线程已退出，回调借用的规划器仍存活。
    executor.spin();

    rclcpp::shutdown();
    return 0;
}
