# 30｜为什么估速用恒速，避障偏好用衰减速度

上一轮遮挡场景 `occlusion_f9kwgtss` 在 6.53–6.73 s 期间，近车箭头从约 (−1.1, 0.1) 跳到 (0.7, 0.2) m/s。箭头匹配依赖空间近邻，不能据此认定是同一 ID 的滤波问题。可见面变化、合并和换 ID 都会使单帧外推失真。

## 先限制速度校正，再区分两种预测用途

1. [滤波器](../../src/map/include/map/perception/dynamic_tracker.hpp)用点云事件时间推进位置。新轨迹的前两次校正按原增益收敛。已有至少三次命中的轨迹把速度创新向量的模长限制在 `0.15 + 6 × Δt` m/s，Δt 是距上次校正的累计事件秒数。100 ms 时上限为 0.75 m/s。位置和协方差沿用原更新；这是抑制异常创新的工程近似，不是严格的最优卡尔曼估计。急反向也会被延迟。
2. [硬冲突](25_dynamic_risk.md)继续恒速外推，避免高速横穿时因衰减缩短保护范围。已有运动状态降至 0.12 m/s 以下时，对外速度置零，最近一次满足运动条件后最多保持 0.4 s 的静止包络；超过漏测时限更早退出。
3. [规划评分](34_score.md)和[动态 MPC](32_active_mpc.md)对未来时间 `t` 使用有效外推时长 `1.6 × (1 − exp(−t/1.6))` 秒。当前帧龄另按恒速补偿。以 2 m/s 为例，一秒后的软预测位移约 1.487 m，硬检查仍按 2 m。漏测期间已经推进的位置不再加一次。

参考浙大[预测模型](https://github.com/Polyacetone/HWSentryNav26/blob/f5f941288197e14c867d711a4c4cd85bfd7a3194/map_server/src/object_tracker.cpp#L432-L468)及[配置](https://github.com/Polyacetone/HWSentryNav26/blob/f5f941288197e14c867d711a4c4cd85bfd7a3194/map_server/config/params.yaml#L63-L66)。本项目采用其 1.6 s 时间常数，保留一秒时域，未把其 2.4 m/s 渲染上限用于硬保护。时间常数尚未在实车标定。[离线检查](../../src/test/src/crossing_guard_checks.hpp)覆盖单帧反向异常、恒速硬冲突和衰减软间距同时成立；[实测](35_validation.md)报告通行表现。
