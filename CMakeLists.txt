cmake_minimum_required(VERSION 3.16)
project(ma_nav)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(MA_NAV_WITH_ROS2 "Build ROS 2 targets and package" ON)
option(MA_NAV_ENABLE_LTO "Enable LTO for Release builds when supported" ON)

#########################################################
###################     LTO     #########################
#########################################################
if(MA_NAV_ENABLE_LTO)
    include(CheckIPOSupported)
    check_ipo_supported(RESULT ipo_supported OUTPUT ipo_error)

    if(ipo_supported)
        set(CMAKE_INTERPROCEDURAL_OPTIMIZATION_RELEASE TRUE)
        message(STATUS "全局 LTO 已启用")
    else()
        message(WARNING "LTO 不被支持: ${ipo_error}")
    endif()
endif()
#########################################################

#rog_map need
add_definitions( -DROOT_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/\" )
add_definitions(-DORIGIN_AT_CORNER)

include(CTest)

# 查找核心依赖
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(spdlog REQUIRED)
find_package(osqp REQUIRED)
find_package(OsqpEigen REQUIRED)
find_package(PCL REQUIRED)

if(MA_NAV_WITH_ROS2)
    # 查找依赖
    find_package(ament_cmake_auto REQUIRED)

    # ---- ROS 2 显式 find_package，创建 std_msgs::std_msgs 等target ----

    find_package(rclcpp REQUIRED)
    find_package(std_msgs REQUIRED)
    find_package(geometry_msgs REQUIRED)
    find_package(nav_msgs REQUIRED)
    find_package(sensor_msgs REQUIRED)
    find_package(visualization_msgs REQUIRED)
    find_package(std_srvs REQUIRED)
    find_package(rosgraph_msgs REQUIRED)
    find_package(pcl_conversions REQUIRED)
    find_package(tf2 REQUIRED)
    find_package(tf2_ros REQUIRED)
    find_package(behaviortree_cpp REQUIRED)
    find_package(ompl REQUIRED)
endif()

# find_package(nlohmann_json REQUIRED)
# find_package(behaviortree_cpp REQUIRED)

# find_package(Boost REQUIRED COMPONENTS system filesystem thread)

#include_directories(/usr/local/include/osqp)

add_subdirectory(src/utils)
add_subdirectory(src/map)
add_subdirectory(src/planner/path_planning)
add_subdirectory(src/planner/traj_optimize)
add_subdirectory(src/planner/controller)
add_subdirectory(src/planner/replan)
if(BUILD_TESTING)
    add_subdirectory(src/test)
endif()

if(MA_NAV_WITH_ROS2)
    add_subdirectory(src/ros2)

    # 添加可执行文件
    ament_auto_add_executable(ma_nav src/ma_nav.cpp)
    set_target_properties(ma_nav PROPERTIES
        INSTALL_RPATH "$ORIGIN"
        BUILD_WITH_INSTALL_RPATH TRUE
    )

    target_link_libraries(ma_nav PUBLIC
      ${OMPL_LIBRARIES}
      spdlog::spdlog
      osqp::osqp
      OsqpEigen::OsqpEigen
      yaml-cpp
      utils
      3d_occ_map
      path_planning
      controller
      traj_optimize
      replan
      ros2
    )
    install(PROGRAMS scripts/nav2_rviz_waypoint_bridge.py DESTINATION lib/${PROJECT_NAME})
    # 导出包
    ament_auto_package(
      USE_SCOPED_HEADER_INSTALL_DIR
      INSTALL_TO_SHARE
      launch
      config
    )
endif()
