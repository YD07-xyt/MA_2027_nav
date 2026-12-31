# 15 前端栅格搜索预算

## 问题与目标（User Intent）

现场 `planner_config.path_planning_params.search_timeout_ms` 从 5000 ms 收紧至 100 ms。JPS 和 A* 到期都应丢弃本次结果，让原状态机处理失败。100 ms 约束一次前端栅格搜索，不是规划回调的最坏耗时。

## 模块与范围（Scope / Out of Scope）

修改前端 `src/search/{jps,astar}.cpp`、对应头文件、两份 planner YAML 及离线自检。搜索器从调用方接收预算，不硬编码 100 ms。保留第 09 项恢复连线检查。

## 真实情况与根因（Explorer Findings）

- `config/planner.yaml` 选择 `use_jps: true`。`src/utils/include/utils/planner_yaml_config.hpp` 读取正整数预算；`src/planner/replan/src/fsm_replanner.cpp` 至少传 1 ms。`path_planning.cpp` 按开关选择算法，多途经点按已耗整毫秒扣减，逐段传剩余预算。直接调用搜索器时原默认值仍是 1000 ms。
- 原 JPS 只在出堆前查时间。一次展开里，长对角射线还会逐格派生水平、垂直子射线；起点恢复枚举甚至发生在首次出堆之前。仅缩小 YAML 值无法打断这些循环。
- 原 A* 每 256 次出堆才查一次，短路径可能完全不查。两者原来都将耗时截为整毫秒后判断 `> timeout_ms`，正好达到预算时仍可继续，回溯后也未复核。

## 解法与工程取舍（Modifier Changes）

两种搜索都从入口按 `steady_clock` 建立绝对截止时间，计入缓存初始化。直接传非正预算立即返回空路径；正预算按 `now >= deadline` 判断，路径回溯完成后、报告无路前再查一次。

- JPS 保留每次出堆检查，吸附候选每 256 格检查一次。第一版在所有射线上逐格累加共享计数，严格比较中缓存命中耗时增加 25.41%。改为正交方向单独扫描、局部计数每 256 格检查，对角主射线每 16 步检查，避免大量短子射线绕开检查。到期不会采用未枚举完的候选或返回部分路径。
- A* 首次出堆即检查，此后每 256 次检查，过期堆条目也计数。这样不必对每个邻居或每个射线格读时钟。保留 `(f,h,index)` 优先级及邻居顺序；对本次已入堆的格子复用通行结论。
- 超时沿用空路径 → `PathPlanning` 返回 `std::nullopt` → `FsmReplan` 的 `fail(PathError::PLANNING_FAILED)` → `PLAN_FAILED` / `RETRY_PENDING`。搜索器不自行重试或切换算法。

## 后续问题和约束

检查是协作式的。检查间隔内的工作、单次 `clear_snap_segment`、缓存分配、回溯、日志及线程调度都可能让实际返回晚于预算。多段扣减有整毫秒取整误差；反向刹停后再次调用前端会另起预算。后处理、样条优化和后续重试不在单次搜索预算内。现场应观察复杂地图下连续失败与重试频率。

## 验证边界（Auditor Review）

- [离线自检](../../src/test/src/bench_nav_pipeline.cpp)使用已知可达点对检查零预算失败和同对象正常预算重试。零预算检查不证明循环内退出时延。严格性能比较使用相同 YAML 输入，现场预算变化单独检查。
- 单独拆分正交扫描仍有回退。把高频的格子缓存命中和未命中计算分开后，JPS 缓存命中用例从 10.310 ms 降至 6.329 ms，A* 从 78.953 ms 到 79.299 ms。这里是 16 个查询的批耗时，不能据此承诺所有地图上单次搜索的最大耗时。
