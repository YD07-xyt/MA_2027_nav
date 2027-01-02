# 18｜怎样复现多车动态感知问题

下表七场用于固定回归。要测 RMUC2027 的开局支援、巡逻、途中回家、补给和多车交会，见 [36｜比赛任务场景](36_match_scenarios.md)。两套结果分开统计。

以前的单车跑点能测终点误差，无法区分「对方主动礼让」「自己提前绕行」和「两车发生接触后仍到达」。[六车夹具](../../scripts/test_dynamic_mujoco.py)读取上级工作区的 MuJoCo、Z-Localization、折叠桥和 red1 地图，在 NAV `.cache/nav-safety/` 下为每次运行创建独立目录。只改副本中的巡逻路线和测试话题；不把真值或其他车里程计送进导航。

## 复现一次横穿

环境：本轮为 i7-14650HX、Ubuntu 22.04、ROS 2 Humble、Release。需已有上级工作区安装的仿真器、前后端和桥，以及本仓库已构建的 `ma_nav`。在 NAV 根目录、确认授权和域空闲后执行：

```zsh
source ../../install/setup.zsh
python3 -B scripts/test_dynamic_mujoco.py cross --domain 93 --binary build/nav-ros-p012/ma_nav --rviz
```

`--rviz` 可省略。脚本检查域内已有节点、控制链路和定位就绪；二进制路径须明确给出。`--baseline` 仅用于不含跟踪话题的历史二进制，不用于新算法验收。依次换用以下场景，每次冷启动；某个场景失败返回非零，保留过程文件。

| 场景 | 主要刺激 | 解释限制 |
|---|---|---|
| `cross` | red3 由下向上穿越，red2 在第二个路口往返 | 横穿时间由真值触发发目标，之后 NAV 独立运行 |
| `diagonal` | 1.35 m/s 巡逻设定、斜穿后折返 | 设定速度不等于实际速度 |
| `headon` | 等对方朝自车方向行驶时启动 | 巡逻车带礼让，可能停车 |
| `occlusion` | 前车定点遮挡，后车横穿 | 几何布置不能证明某帧完全不可见 |
| `follow` | 慢车沿目标线前进，掉头返回 | 目标附近可能形成长期阻塞 |
| `brake` | 5 m 远目标，自然减速 | 不能当作紧急制动距离 |
| `emergency` | 真值达 2 m/s 后停止转发给 NAV 的点云 | 定位继续运行；检查断流停车，不要求到达 |

## 看哪些证据

`processes.jsonl` 保存进程参数和二进制摘要，`trace.jsonl` 按仿真时钟记录真值、定位、STVL、跟踪、指令和反馈。`report.json` 给出判据；启动或超时时可能只有日志与原始轨迹。`/ma_nav/dynamic_tracks` 为世界系 `MarkerArray`，有订阅才构造。青色圆柱是观测包围，漏测转蓝紫；箭头表示速度矢量，文字为 ID，橙色薄圆是未来 0.3、0.6、1.0 s 目标包络，不含己车半径。过期时间 0.2 s。使用 [NAV RViz 配置](../../config/nav.rviz)；独立的 bringup 视图可手动添加此话题。对比 `/ma_nav/map/stvl_dynamic` 可观察仍保留在占据层的残影。

巡逻车真值约 10 Hz，自车约 100 Hz；按时间戳插值。跟踪评价对 red3 速度 ≥0.35 m/s、相距 ≤4.5 m 的帧，在 0.45 m 内取最近速度箭头。`matched/eligible` 是这一口径下的匹配数，含遮挡；ID 变化包括重新建轨。`velocity_mae` 是匹配帧速度矢量误差模长均值。真值坐标减初始车体平移，仅适用于本夹具 red1 零航向。`event_to_probe_p99_s` 包含传输与调度，区别于 [22 的离线处理耗时](22_dbscan.md)。

背景占比、首次命中和拖影均是代理量，定义见 [20](20_visibility.md)。几何判据、失败样本和本轮结果见 [27](27_dynamic_validation.md)。仿真使用 [MuJoCo](https://github.com/google-deepmind/mujoco) 物理引擎；[RViz](https://github.com/ros2/rviz) 只消费调试输出。
