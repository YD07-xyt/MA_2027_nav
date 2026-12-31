# 16｜MuJoCo 用 Z-Localization 定位，RViz 显示多点任务和 3D 地图

**联合入口**是上级工作区的 `bringup/mujoco_nav.launch.py`。`mode:=navigation` 加载已有导航图，`mode:=mapping` 从观测建图，`mode:=lio` 只运行仿真和定位。前两种模式在开启 RViz 时自动启动多点桥接。单独运行 `ma_nav sim.launch.py` 仍需外部时钟、定位、执行端和多点桥接。

## 原来的问题

旧仿真使用 Super-LIO 的 `world`、控制里程计和 IMU 位姿。换成 Z-Localization 后，车体里程计已经补偿了 IMU 安装偏移。继续套用独立 IMU 位姿转换会让感知和控制对车体原点的理解不一致。原仿真 RViz 只显示二维栅格、动态障碍和扫描点云；仅加一个 Nav2 工具也不能让 MA_Nav 收到多点任务，因为面板调用 action，NAV 订阅的是 `nav_msgs/Path`。

## 定位与导航图分别负责什么

仿真发布 `/livox/lidar`、`/livox/imu` 和 `/clock`。联合入口等仿真时间达到 1 s 后启动 `frontend/zlio_node` 和 `backend/backend_node`。IMU 的加速度单位已是 m/s²，倍率取 1。入口从 `sentry.yaml` 合成雷达和 IMU 的刚体变换，当前 IMU 相对 `big_yaw_link` 约为 `(0.024, 0.23137, 0.064)` m，滚转 −17°。后端使用相反的平移抵消杆臂，纯里程计原点加回水平安装偏移。前后端均使用临时配置。

Z 后端关闭 UWB、定位先验图、回环和启动提示。`/localization/body_odometry` 给出 `map` 系车体位姿和线速度，[仿真配置](../../config/planner_sim.yaml) 将 `map_odom_topic_name` 留空，建图共享同一位姿。`/localization/lio_world_cloud` 是实时世界点云。[感知外参](../../config/map_sim.yaml) 仍需描述雷达相对车体的安装位置和朝向，用于视场和地面判断。

MA_Nav 仍按 `<map_root>/<场地小写>/<车号>` 读取二维占据图、地形和隧道区域。纯里程计依赖相同出生位置与航向，无法用这张 NAV 地图自动重定位。仿真真值和定位虽都标记 `map`，原点不同；定位和 RViz 的 `/tf` 重映射到 `/sim/lio/tf`，真值只用于独立核对相对位移和速度。

## RViz 图层和任务通路

| 图层 | 数据来源 | 读图方式 |
| --- | --- | --- |
| `MaMap` | `/ma_nav/grid_map_occ` | NAV 的二维栅格 |
| `Z-Localization`、车体轴 | 世界点云、车体里程计 | 当前扫描与车体参考点，不依赖真值 TF |
| `3D Map / static_3d` | `/ma_nav/map/static_3d` | 建图积累的静态体素；导航时可为空 |
| `prior_ground`、`prior_overhang` | `/ma_nav/map/prior_ground`、`/ma_nav/map/prior_overhang` | 导航地形先验中的地面与悬空结构，需对应的 `.terrain.bin` |
| `stvl_dynamic`、`filtered_cloud` | `/ma_nav/map/` 下同名话题 | 已确认的动态体素和可选的单帧过滤云 |
| `Nav2 waypoints`、`Requested waypoints` | `/waypoints`、`/goal_poses` | 面板选点标记和下发的航点序列，连线不代表避障路径 |
| `Global path`、`Optimized trajectory` | `/ma_nav/global_path`、`/ma_nav/opt_path` | 规划结果与优化轨迹 |

[多点桥接](../../scripts/nav2_rviz_waypoint_bridge.py) 随 `ma_nav` 安装，解析业务参数前剔除 ROS 参数。`NavigateThroughPoses` 和 `FollowWaypoints` 都转为一条 `/goal_poses`，中间点允许通过，末点才要求停稳。单点转为 `/goal_pose`。桥接通过 `/ma_nav/nav_feedback` 判定结果，面板的 `active` 表示桥接服务可用，不代表定位可信。暂停、重置和取消没有向 NAV 发送制动请求，不能当作停车接口。

## 退出异常与工程取舍

本机 Humble 的 `RosTimer` 注册 ROS 适配器关闭回调。Ctrl+C 后多个必要进程又发 `Shutdown`，日志出现 `Cannot shutdown a ROS adapter that is not running`。改用一次性 `ros2 topic echo --once` 等 `/clock`，失败时阻止定位启动，保留仿真时间门控和必要进程退出联动。代价是依赖 `ros2topic` 和一次进程启动。

另一个问题可独立于 MuJoCo 复现：带 Nav2 面板的 RViz 在退出时崩溃，去掉面板后退出正常。桥接已就绪时，调用栈落在 ROS 回调组析构；仅在 Humble 的仿真 RViz 子进程中预加载已安装的 Nav2 插件，使其保持加载至进程结束。纯定位没有桥接，使用去除面板和 NAV 图层的临时视图，避免面板等待不存在的服务。未修改系统库。

## 本机验收与边界

2026-12-31，Ubuntu 22.04.5、i7-14650HX、Humble、MuJoCo 3.3.7，RMUC2027 red1 单车。域 91 仅本机，仿真无窗口、RViz 有窗口，地图使用副本。通过面板使用的 `/navigate_through_poses` action 发送 `(0.8, 0.10)`、`(1.7, 0.15)` m，独立检查航点消息、途经速度、反馈、物理位移、停止和 RViz 窗口。未自动操作鼠标。

| 场景 | 本次证据 | 结果 |
| --- | --- | --- |
| 导航 | 565×306 栅格，161,276 个地面点、2,211 个悬空点；面板 `reached`，停车检查时定位 `(1.6892, 0.1498)` m，真值速度 0.0497 m/s | PASS |
| 建图 | 680×440 栅格，静态体素从 796 增至 5,048；面板 `reached`，停车检查时定位 `(1.6915, 0.1500)` m，真值速度 0.0460 m/s | PASS |
| 纯定位、关闭 RViz 的导航 | 前者有定位点云、无 NAV 和速度发布端；后者有 NAV、无面板桥接。四个场景均正常退出，Z 状态就绪时为 `NORMAL`，无 UWB 订阅 | PASS |

**未解决的边界**：另跑域 89 的往返与反向抢占夹具，三次到达和稳定后停车成功，严格反向时序断言失败。首次反向命令观测于 13.698 s，最近定位速度 0.0972 m/s；相邻物理真值在 13.690、13.700 s 分别为 0.1088、0.0964 m/s。指令没有源时间戳，2 ms 的观测差不能证明真实越限。此项 `NEEDS_FIX`，原断言保留。多车、长时漂移、实车和 UWB 未验证。详见[反向抢占](03_reverse_preemption.md)和[地图模式](12_map_modes.md)。
