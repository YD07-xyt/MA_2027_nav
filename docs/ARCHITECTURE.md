# NAV 架构索引

本文件记录当前源码事实；接口概览见 [interface.md](interface.md)，历史设计材料见 [report](report/)，测试与验证要求见 [rules/testing.md](rules/testing.md)，当前未验收项见 [STANDARD_GAPS.md](STANDARD_GAPS.md)。

## 当前启动与配置

实车入口 [real.launch.py](../launch/real.launch.py) 默认使用包 share 中的 `config/planner.yaml` 和 `use_sim_time=false`。仿真入口 [sim.launch.py](../launch/sim.launch.py) 先声明 `config/planner_sim.yaml` 和 `use_sim_time=true`，再包含实车入口以复用 `ma_nav` 和 RViz 节点定义。两个入口都支持显式覆盖 `planner_params_path`、`use_sim_time` 和 `rviz`（默认 `true`）。[src/ma_nav.cpp](../src/ma_nav.cpp) 读取必填参数 `planner_params_path`，先加载该 YAML 的 `logger` 配置，再构造 `GlobalPlanner2d`；其 `planner::Config` 通过 yaml-cpp 读取配置，并构造地图、控制及重规划对象。

`use_sim_time` 是独立的 ROS 节点参数，不从 planner YAML 读取，也不随 `planner_params_path` 或嵌套路径改变：`true` 时订阅 `/clock`（`rosgraph_msgs/Clock`）并让地图/重规划跟随该时钟，`false` 使用 `steady_clock`；launch 同时把该参数传给 `ma_nav` 与 RViz。YAML 中的嵌套路径（如 `ros2.map_params_path`、`ros2.global_map_path`、`ros2.save_global_map_path`、`ros2.tunnel_regions_path`、`logger.dir`）按进程工作目录解析，不相对 YAML 文件或包 share 目录。

[MuJoCo 联合入口与 RViz](nav_safety/16_mujoco_zlio_rviz.md)：上级 `bringup/mujoco_nav.launch.py` 默认建图，仿真使用 Z-Localization 纯里程计，`map` 系车体位姿 `/localization/body_odometry` 同时用于建图和控制，点云为 `/localization/lio_world_cloud`。建图或导航时随 RViz 启动[多点桥接](../scripts/nav2_rviz_waypoint_bridge.py)，由它将 Nav2 action 转换成现有 NAV 目标消息。

`GlobalPlanner2d` 在 [src/ros2](../src/ros2/) 中承担地图更新、规划/控制回调、状态与通信编排；这不是已完成的薄壳隔离。

联合仿真可指定 `task_episode`（ROS 参数，默认 0，正 uint32 仅允许 `use_sim_time=true`）。正值时单写者用 `ma_task_interfaces/Task` → `/ma_nav/task` 替代单点和多点输入，`/ma_nav/result` 返回 `Result`，均 reliable 深度 10；旧 `Int16` 仅供观察。单点坐标为配置 frame 的米、单位四元数，时间为 ROS 时钟，新请求允许提前 50 ms、迟到 500 ms。局号随进程重建；任务号从 1 递增，同号同目标为重传，重发最近确认，不重新规划。`target_id=0` 表示非巡逻。控制组同步借用请求，接受时在 `nav_task_mtx_` 内关联规划代次，旧任务被替换或显式取消发 CANCELLED，拒绝非法目标发 REJECTED；成功为 SUCCESS，超时等为 FAILED，不推断 BLOCKED。只有当前代次可发布终态。该接口依赖上层工作区 `ma_task_interfaces`，不进入离线核心。

## 当前 CMake 结构与直接依赖

箭头为调用/链接方 → 依赖；这里只列一方 `target_link_libraries` 声明，不声称已验证完整传递依赖。各库还直接链接 spdlog、Eigen3、yaml-cpp、PCL、OSQP/OsqpEigen 或 qpOASES 等第三方库，完整声明见各 `CMakeLists.txt`。

```text
ma_nav → ros2 + replan + controller + traj_optimize + path_planning + 3d_occ_map + utils
ros2 → replan + controller + traj_optimize + path_planning + 3d_occ_map + utils
replan → controller + traj_optimize + path_planning + utils
controller → traj_optimize + path_planning + utils
traj_optimize → path_planning + utils
path_planning → 3d_occ_map + utils
3d_occ_map → utils
```

根 `CMakeLists.txt` 提供 `MA_NAV_WITH_ROS2`（默认 `ON`；`OFF` 时跳过 ROS 目标和包导出；只有同时关闭 `BUILD_TESTING` 才不构建离线程序）和 `MA_NAV_ENABLE_LTO`（默认 `ON`），`include(CTest)` 使 `BUILD_TESTING` 默认 `ON` 并加入 `src/test/`。`MA_NAV_WITH_ROS2=OFF` 且未关闭测试时仍会构建 `src/test/` 的离线程序（含 `bench_nav_pipeline`）；`-DBUILD_TESTING=OFF` 才不构建测试/离线工具。`src/test/` 构建离线比较、优化、地图转换、地形回放与核心管线基准程序；CTest 仅注册单项 `nav_pipeline_sanity`（运行 `bench_nav_pipeline --sanity-only`）。选项默认与构建命令见 [TOOLCHAIN.md](TOOLCHAIN.md)，验证状态见 [STANDARD_GAPS.md](STANDARD_GAPS.md)。

## 通信与执行边界

所有输入坐标均按配置的 `ros2.frame_id` 解释，节点不执行 TF 转换。点云、两路里程计、目标、路径头和点选消息的空或错误 frame 逐帧拒收；`Path` 子点可继承路径头，显式冲突则整条拒收。拒收不刷新输入时效、不开新任务。独立建图位姿无效时，后续点云需等有效位姿。

节点 main 创建 `MultiThreadedExecutor`（线程数来自 YAML `ros2.num_threads`，`0` 表示交由 rclcpp 选择），使用 [`executor.spin()`](nav_safety/07_executor.md) 调度各回调组。

| 数据/任务 | 当前入口与归属 |
| :--- | :--- |
| 点云、里程计 | `map_callback` / `odom_callback`；可选建图专用位姿 `map_odom_topic_name` 也在地图回调组 |
| 目标 | `target_callback`（单点 `/goal_pose`，`PoseStamped`）与 `waypoints_callback`（多点 `/goal_poses`，`nav_msgs/Path`），control callback group |
| 规划 | planner callback group，33 ms timer |
| 控制 | control callback group，10 ms timer |
| 可视化与地图快照发布 | 100 ms timer，map callback group（与点云/里程计在该组内串行） |
| 隧道点选 | `/clicked_point` 订阅与保存/加载服务未显式绑定上述回调组，使用节点默认回调组 |
| 速度 | GlobalPlanner2d 发布到 YAML 的 `ros2.cmd_vel_name` |
| 折叠闭环与导航反馈 | GlobalPlanner2d 发布 `ros2.fold_cmd_topic_name`（默认 `/ma_nav/fold`）、`/ma_nav/nav_feedback`；在 control callback group 订阅 `ros2.fold_feedback_topic_name`（默认 `/ma_nav/fold_state`，`std_msgs/Bool`）驱动 `control::FoldGuard` 闭环门禁 |
| 地图/隧道保存 | 配置命名的 Trigger 服务，输出路径来自 YAML（相对进程工作目录） |

回调组划分只限制同一 MutuallyExclusive 组内并发，不证明跨组数据安全，也不能保证控制回调不受阻（受线程调度及共享状态影响）；地图快照、目标/轨迹等共享状态的锁与生命周期按实际成员读写核查。现有 topic、frame、QoS、频率和比赛状态优先级变更均按根规范确认。

## 地图与输入安全契约

- [碰撞撤销与任务重试](nav_safety/01_collision_stop.md)：同任务剩余轨迹碰撞时，`FsmReplan` 在搜索前同步通知 ROS。规划组清除待交接轨迹，推进碰撞代次并立即发零速。控制组按代次撤销旧轨迹，发速前再次核对；仅新轨迹验收和交接后恢复。安全窗口延伸失败仍可执行安全旧轨迹，重试也复查碰撞。

- 感知帧与动态层：`MaMap::process_cloud` 仅对有效里程计（有限位置、有限非零四元数）、时间同步通过、存在有效观测点且未处于倾角暂停的帧返回 `true`，不以占据是否变化为判据；无里程计、不同步、空或全无效观测不写静态地图、不污染原点。导航模式同步空/全无效帧仅推进 STVL 时间衰减并打断穿透计数（可清除过期动态障碍，不新增障碍、不刷新有效帧）；倾角暂停帧冻结衰减与写入。建图有效帧直接复用 `OnlineTerrainMapper` 的真实 hit（`<=trust_range`）/clear（`<=clear_range`）判据：无有效 hit/clear 的回波不写脚印、不递增版本也不视为有效帧；离线直接调用 `integrateFrame` 保留脚印建图兼容行为。`MaMap::invalidate_odom()` 使旧里程计与待处理帧立即失效。STVL 快速确认保持到清除或过期，射线清除要求连续穿透；无事件时间使用注入时钟并隔离事件/本地时钟域。旧分步更新 API 保持兼容。
- 地图保存事务：三维建图全局导出在稠密分配前复用 `grid_map.max_map_size` 限幅并做 64 位尺寸/分配检查（含 `nx*ny > INT_MAX` 拒绝），超限返回错误且不回退二维保存或覆盖旧文件。`MapIO::save` 在目标同目录独占创建临时子目录存放 `.pgm`/`.yaml`/可选 `.terrain.bin` 暂存与备份，全部成功后提交，失败回滚并清理本次临时产物，回滚异常会报告并保留可恢复备份；无先验重存会事务性移除同名旧 `.terrain.bin`，不删除无关产物；同进程 MapIO 读写串行化，不保证跨进程事务或断电/落盘持久性。导航保存仍输出静态层叠加动态占据的融合图，并保留地形先验与净空阈值语义。
- [ROS 输入门控](nav_safety/06_input_timeout.md)：实车和仿真 YAML 分别为 `ros2.control_odom_timeout_sec` 和 `ros2.cloud_timeout_sec` 配置 0.2 s、0.5 s，历史配置缺省或显式 `0` 时独立关闭，跟随节点注入时钟（`use_sim_time` 时 `/clock`，否则 `steady_clock`）。无效 odom 不刷新有效接收时间，地图位姿源失效会清除旧位姿/待处理帧；点云仅在 `process_cloud` 返回 `true` 后记为有效接收。任一启用项未收到、超时或时钟倒退时，控制撤销活动轨迹并持续发零速，恢复后须重新生成并交接新有效轨迹；规划任务 deadline 不因输入失联暂停。
- 任务结束与失败重试：任务成功、失败、超时或目标/航点抢占时清除待交接轨迹并撤销活动轨迹（新有效轨迹前发零速）；失败结束清除同目标去重缓存以允许重试。新任务代次调用 `FsmReplan::reset_task()` 清空轨迹/目标缓存与多点进度并回到 IDLE；同代次超时恢复/重试调用 `FsmReplan::request_replan()` 丢弃已提交轨迹缓存并强制完整重规划，保留已确认目标与多点当前进度。
- 地图内存与配置：`LayeredMap` 按模式持有图层缓冲，MAPPING 使用持久层并保留跨 `MAPPING -> NAVIGATION -> MAPPING` 的建图数据，NAVIGATION 按固定几何分配动态层；NAV 加载静态图会释放已重置的持久层，切回 MAPPING 时按需恢复，MAPPING 扩图不分配动态层。线上感知与离线建图工具共享 `src/map/src/perception/perception_config.hpp` 中的配置字段映射，同时保留离线 CLI 覆盖与原有默认值。

## 导航安全行为与问题记录

- 主动避障 28–35：[拒绝反馈](nav_safety/28_rejection.md)、[足迹](nav_safety/29_footprint.md)、[速度估计](nav_safety/30_velocity.md)、[时序查询](nav_safety/31_dynamic_cost.md)、[动态 QP](nav_safety/32_active_mpc.md)、[绕行保持](nav_safety/33_pass.md)、[候选评分](nav_safety/34_score.md)、[二次参考](nav_safety/35_refine.md)和[本轮验证](nav_safety/35_validation.md)。地图组独占足迹帧龄，`MotionFrame` 按值传递二值掩码。规划器和控制器共享软距离查询，控制侧 `solve_tracking` 在求解前取快照，求解后重新取图和运动快照做独立硬复核。
- [低速起步](nav_safety/17_start_acc.md)：`planner_config.replan_params.start_acc` 用于长直冷启动、绕行转直时的样条加速度边界及控制侧起步补偿。缺省关闭，仿真模板取 2.0 m/s²。MPC 和 FoldGuard 继续使用原投影进度。
- [平地地图与点位](nav_safety/38_flat_map.md)：RMUC2027 red1 的普通坡面禁行由独立 PGM 提供，限高区和地形先验沿用测绘原件。规划组直接传递任务点，不再生成坡沿临时点。切换地图不会切换决策目标。
- [交会、受阻与隧道](nav_safety/40_flat_execution.md)：控制组按雷达安装方向和相对接近速度保护盲侧车角。折叠期间限制巡航速度，FoldGuard 保留最终停车权。验证见[六车实测](nav_safety/43_flat_validation.md)。
- 感知与输入：[地图模式](nav_safety/12_map_modes.md)、[断流保护](nav_safety/06_input_timeout.md)、[原交叉预警](nav_safety/13_crossing_guard.md)。导航模式地图组把当帧确认命中交给 `DynamicTracker`；`CrossingGuard` 锁内复制 `MotionFrame`，规划与控制分别复核。调试云按订阅采集，预测不写占据图。实车与仿真走同一实现。
- 动态感知：[六车基准与 RViz](nav_safety/18_dynamic_benchmark.md)、[命中与占据](nav_safety/19_current_hits.md)、[遮挡与清除](nav_safety/20_visibility.md)、[悬空结构](nav_safety/21_overhang.md)、[体素聚类](nav_safety/22_dbscan.md)。
- 动态规划：[CV 与关联](nav_safety/23_tracking.md)、[合并与重关联](nav_safety/24_occlusion.md)、[时序距离](nav_safety/25_dynamic_risk.md)、[样条候选](nav_safety/26_dynamic_spline.md)、[制动与实测](nav_safety/27_dynamic_validation.md)。
- 交互避障更新：`DynamicObstacleLayer` 仅在导航融合层为近场成片前景增加距离递减的缺面余量。保存用 `observedCells()` 取实际投影；跟踪仍只读当帧确认命中。`DynamicTracker` 支持慢速起步和减速滞回。STVL 新体素被拒收时 `MaMap::process_cloud` 不提交该帧，跟踪命中超过 4096 或簇/轨迹超过 32 时 `MotionFrame::overloaded` 置位。两者均经 `InputGate` 撤销执行权，健康观测后需新规划才能恢复。
- `FsmReplan` 对近场绕行保留临时通过点，直达恢复时尝试缩短绕路。动态预警区可提前比较侧向样条，制动窗口外的预测交叉优先连续换轨；旧轨迹触犯地图硬净空、近端冲突或必要替换失败仍撤销。最终目标受阻先在到达圆内找停车点，无解等待；持续互等时检查横移让行空间。临时引导和让行均不推进任务点，解除后重规划到原目标，原截止时间有效。
- [执行安全](../src/planner/controller/include/controller/execution_safety.hpp)负责 MPC 分段净空、动态间距、制动包络和无进展判断；盲侧斜向接近时先依据当帧前景检查向车角靠拢的分量，再由[控制限幅](../src/planner/controller/include/controller/mpc.h)按实际周期积分。控制组在折叠限速后分别按实测速度与最终指令复查融合地图到刹停的整段，再核对动态风险和任务代次。持续有驱动指令却无位移时停车，重试两侧绕行，耗尽后保持零速。局部进度计时与受阻区域的重试次数分开重置。`GlobalPlanner2d` 保有跨组交接、任务计时、反馈和实际发布权。
- 搜索与任务：[起点恢复](nav_safety/09_start_snap.md)、[搜索预算](nav_safety/15_search_budget.md)、[目标外推](nav_safety/10_goal_adjustment.md)、[碰撞撤销](nav_safety/01_collision_stop.md)、[最终停车](nav_safety/11_stop_at_goal.md)。
- [终点平滑减速](nav_safety/11b_final_approach.md)：进入最终半径后，仍向规划停车点接近的安全末段继续由 MPC 跟踪。`plan()` 返回可用轨迹不代表任务完成；只有 `remaining_goals == 0` 才按到达收尾。
- 运动控制：[实际周期](nav_safety/02_control_period.md)、[速度反馈](nav_safety/04_velocity_feedback.md)、[合量限制](nav_safety/14_vector_limits.md)、[反向抢占](nav_safety/03_reverse_preemption.md)、[制动上限](nav_safety/05_braking.md)、[预测净空](nav_safety/08_prediction_check.md)。[执行器](nav_safety/07_executor.md)允许规划和控制并行。控制拒绝预测轨迹后禁止旧规划提交，由规划组消费重规划请求。

## 当前验证能力

静态工具面向本仓库；ROS 入口例外为 `src/ma_nav.cpp` 与 `src/ros2/`。离线核心由 `bench_nav_pipeline` 提供正确性自检、基准与只读对比。本机首次离线 Release 自检及未验收范围见 [STANDARD_GAPS.md](STANDARD_GAPS.md)。
