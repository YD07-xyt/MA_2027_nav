# 12｜实车默认建图、仿真默认导航：如何辨别地图已就绪

**结论：保留两份 NAV 配置的默认值。** 域 104 的隔离测试通过了导航加载、导航缺图和在线建图三个场景。输入地图来自 MuJoCo，时钟、里程计和点云由测试合成；本次没有运行物理仿真或 Super-LIO。

## 实际问题与根因

仅看仿真启动成功，无法判断节点是在利用静态先验，还是在从零建图。三个入口对模式的选择不同：

| 入口 | 实际选择 |
| --- | --- |
| `launch/real.launch.py` | `config/planner.yaml`，`map.mapping_model: true`，默认建图 |
| `launch/sim.launch.py` | `config/planner_sim.yaml`，`false`，默认导航 |
| 上级已安装的 `bringup/launch/mujoco_nav.launch.py` | `_nav_config` 从仿真模板生成临时 YAML，按 `mode == 'mapping'` 写入模式；该 launch 自身默认 `mapping`，`navigation` 要求已有 PGM 和 YAML，`lio` 不启动 NAV |

`src/ma_nav.cpp` 接受 `planner_params_path`，算法配置由 yaml-cpp 读取。`use_sim_time` 只选时钟。切换 planner 文件不会把内部相对路径改成相对 YAML 所在目录。直接从 NAV 目录运行时，模板中的 `src/navigation/...` 路径可能指错，容易把缺图误判为模式错误。

`src/ros2/src/ros2_node.cpp` 中，`GlobalPlanner2d` 在导航模式加载静态图，成功后立即允许检查目标；加载失败时，后续点云不能代替静态图。建图模式则要求 `MaMap::process_cloud` 返回有效观测。配置了独立建图位姿后，只有控制里程计和点云还不够。两种模式均可调用保存服务，保存成功本身不能辨别模式。

## 隔离验证与设计取舍

在 NAV 根目录、ROS 2 Humble 环境中，经授权运行 `python3 -B scripts/test_nav_modes.py`。脚本直接调用已有的 `build/nav-ros-p012/ma_nav`，每个场景启动独立进程。它核对两份默认值，再以 `planner_sim.yaml` 和 `map_sim.yaml` 为模板，在 `.cache/modes_*` 下生成配置。所有保存、日志和临时配置随测试目录清理。原图只读，目录为 `/home/xyt/MA_2027_Sentry/map/mujoco/rmuc2027/red1`，文件为 `global_map.pgm`、`global_map.yaml` 和 `global_map.terrain.bin`。

脚本固定本机域 104，给时钟、输入、目标、服务和被观察的栅格加场景前缀。切换到 [Z-Localization](16_mujoco_zlio_rviz.md) 后，脚本先核对共享车体位姿的默认配置，再显式启用独立建图位姿，以保留缺失与恢复测试。两条里程计与点云使用同一时间戳，坐标系从历史的 `world` 更新为 `map`；合成 IMU 与底盘重合，外参设为零。沿用上级配置的 `x_right=28 m`、`y_left=12 m` 和足迹离地偏移 `0.095 m`，不引入底盘运动、真实外参或云台控制。测试用单调墙钟限制等待时间，避免仿真时钟停住时无限等待。

**同一目标分辨不同拒绝原因。** 在 `x=100 m, y=0 m` 发送目标。缺图或建图尚未就绪时应报 `map no init`；就绪后，导航按静态图边界拒绝，建图按最大扩图尺寸拒绝。脚本同时观察 `grid_map_occ`、服务响应和实际文件，避免只凭日志判定。`src/map/src/core/map_io.cpp` 的 PGM 行沿 −X、列沿 +Y，不能直接按 ROS 的 `y × width + x` 顺序比较；脚本独立解码原始像素并换算索引。

## 本轮证据（2026-12-30）

| 场景 | 观测与断言 | 结果 |
| --- | --- | --- |
| 导航，有图 | 无传感器时已发布 565×306 栅格，原点 (−3.35, −9.25) m，分辨率 0.05 m；10,930 个占用格位置与原图完全一致。输入后拒绝图外目标，保存图几何一致 | PASS |
| 导航，隔离缺图 | 指向临时目录内不存在的图；补齐双路里程计和点云前后均无就绪栅格，目标均因未初始化拒绝，日志明确指出缺少静态图 | PASS |
| 建图，原图路径可用 | 先只发控制位姿和点云，未就绪；补发独立建图位姿后出现栅格，目标因超出最大尺寸拒绝。保存图 59×24，原点 (−0.2, −0.6) m，1,012 个自由格，车体足迹采样点为空闲 | PASS |

两次保存都检查了 Trigger 成功、P5 数据长度、YAML 图名与分辨率、非空地形文件。最终脚本每场景执行一次，三个进程均正常退出 0；超时、断言失败或进程异常均使脚本非零退出。主机 YD07，Intel i7-14650HX，Ubuntu 22.04.5，ROS 2 Humble；工作区基于 `d51fbe3` 且有并行修改，CMake 缓存为 Release、ROS2/LTO 选项 ON。现成二进制 SHA-256 为 `adcb1e9adc65ffed0f3d35c0404e36953d8f702cc292cb379673eb95293001b2`，未核验与并行修改后源码的一致性。

## 验证边界与域 87

集成后的 ROS 二进制 `8883855e896a292f` 再次通过以上三项。域 87 **NOT_VERIFIED**：本机发现时仅有 `/parameter_events` 与 `/rosout`，未收到 `/clock`、`/lio/base_odom`、`/lio/odom`、`/lio/cloud_world`。域 104 脚本主动发布合成输入，不能直接改域复用。

本轮未覆盖真实传感器、物理闭环、实车、遮挡避障、地形文件逐体素正确性或完整上级 launch。新增文件仅为本文和 `scripts/test_nav_modes.py`；配置及运行逻辑保持原样。核心基准对比 **N/A**。
