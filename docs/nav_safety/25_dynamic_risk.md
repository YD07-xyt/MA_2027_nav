# 25｜同一路口，同一时刻才算动态冲突

本页解释恒速硬检查。用于候选评分和 MPC 求解的衰减软距离见[时序查询](31_dynamic_cost.md)。

把未来一秒所有预测位置写到融合 ESDF，会把错时通过也视为冲突。当前静态和融合 ESDF 继续表示空间占据，[MotionFrame::gap](../../src/map/include/map/perception/motion.hpp) 单独回答某段运动与其他车在同一时间的最小间距。参考 [哨兵导航 V2](https://www.bilibili.com/video/BV1CBCizNEUz/) 和 [纯点云 Tracker](https://www.bilibili.com/video/BV1zX1Xz2Eq5/) 公开简介中的动态速度场思路，采用解析查询，不假定视频内部实现。

## 时钟和距离

地图回调入口捕获接收时间 `received`，观测 `stamp` 只在跟踪器内比较。控制和规划用相同的注入时钟计算帧龄 `age = now - received`，仿真为 `/clock`，实车为单调时钟。输入使用 ROS 世界系点云；定位、传输到回调入口前的延迟不包含在 `age` 里。

对于查询起点后 `[t₀,t₁]` 的自车线段 `A→B`、目标中心 `C` 和速度 `v`，相对起点为 `r = A − C − (age + t₀)v`，相对增量为 `d = B − A − (t₁ − t₀)v`。把 `−r·d / |d|²` 截到有效区间内，`d=0` 时取起点。这样能检查离散采样点之间的相遇。最小距离减去己车净空、目标半径和线性余量，非正即冲突。余量按段末预测年龄每秒增加 0.10 m，含漏测时间，不是概率置信区间。

从最近观测起最多预测 1 s；查询时帧龄与漏测累计超过 0.20 s 的车不再参与。无可用预测返回正无穷，只表示没有附加的动态限制。[控制](../../src/ros2/src/crossing_guard.hpp) 用 MPC 状态分段，[规划](26_dynamic_spline.md) 按 25 ms 采样。与 [TU Delft MPC Planner](https://github.com/tud-amr/mpc_planner) 一样考虑不同到达时刻，但没有引入其求解器。

离线检查覆盖同时与错时通过、0.8 s 窗口内相遇、1.5 s 窗口外相遇、静止和时钟回拨。快照每次最多 32 个目标，预测层不负责清除 STVL 障碍。高速急转、定位异常及一秒之外的风险仍需结合[物理验证](27_dynamic_validation.md)判断。
