# 22｜用局部密度聚类代替包围盒扩张

旧聚类按点到已合并包围盒的距离扩张。两个 L 形点集之间没有真实桥接点，外包矩形仍可能重叠。现在 [DynamicTracker::cluster](../../src/map/include/map/perception/dynamic_tracker.hpp) 只对[当帧确认体素](19_current_hits.md)的 XY 投影做 DBSCAN。每个 3D 体素投一票，保留同一平面位置不同高度的支持，不把原始回波密度当成整车大小。

## 计算和取舍

邻域半径 0.16 m，最少 3 票含自身。按半径大小分桶并排序，只搜索相邻九桶，最终用真实欧氏距离判断。核心点向外扩展，边界点可被吸收但不继续扩展；确定排序可复现边界归属。输出中心为水平包围盒中点，半径为半对角线加 0.71 个体素。水平直径不足半格或超过 0.8 m 的簇只保留原始占据。第 33 个有效簇使整帧跟踪失效。密集桶仍可能退化为平方开销，4096 点上限也不保证硬实时。

参考 [scikit-learn DBSCAN](https://scikit-learn.org/stable/modules/generated/sklearn.cluster.DBSCAN.html) 的核心点与噪声语义。没有引入 sklearn；二维投影无法区分垂直重叠目标，近车合并交给 [24](24_occlusion.md) 处理。

## 处理耗时

[离线基准](../../src/test/src/bench_nav_pipeline.cpp) 新增 `Perception/ForegroundAndTracking_15kPts`，每轮 1000 帧，14600 个地面点、4 个各 100 点的移动簇。每帧要求能输出四簇和非空占据。计时从 STVL 更新到跟踪完成，不含造点、ROS、ESDF 发布和规划。固定 CPU 4，5 轮单帧 P99 为 836.587、833.259、825.262、826.509、834.301 µs，中位数 **0.833 ms**。本用例无静态先验，不能与有先验的旧 STVL 用例相减估算 Tracker 时间。报告位于 `.cache/bench/perception-v2/tracking.json`。
