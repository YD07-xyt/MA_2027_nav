# 内存分配器评估记录：mimalloc vs glibc（ptmalloc2）

本文记录在 `ma_nav` 导航核心管线中评估系统 `mimalloc` 与默认 `glibc`（`ptmalloc2`）分配器的实测数据、根因分析、工程踩坑点及使用结论。

## 1. 结论摘要

- **当前决策**：**保持默认使用 `glibc`（`ptmalloc2`），不把 `mimalloc` 写入 CMake 默认构建链路。**
- **原因**：在完成 `SnapshotPool`、`EsdfWorkspace`、`ankerl::unordered_dense`、`ankerl::svector<ZSpan, 2>` 与 `ZColumn` 内联优化后，主路径小对象高频堆分配已大幅消除；剩余单帧分配以数百 KiB ~ 1.5 MiB 的连续 `std::vector` 为主。Ubuntu 22.04 系统包 `libmimalloc2.0`（`2.0.5+ds-2`）在此负载下对大块反复申请/释放出现真实性能回退（`OnlineMapper_Integrate_15kPts_Moving +8.55%`、`MaMap/PublishUnchanged +55.50%`）。
- **后续如需在多线程实车节点对比**：无需改 CMake 或源码，直接使用 `LD_PRELOAD` 对单个进程做 A/B 实测即可（见第 5 节）。

---

## 2. 测试环境与方法

- **系统与编译器**：Ubuntu 22.04（Jammy），GCC 11.4.0，`-O3 -DNDEBUG -flto=auto`
- **被测分配器**：
  - `glibc`（系统默认 `ptmalloc2`）
  - `libmimalloc2.0`（apt 包 `libmimalloc-dev 2.0.5+ds-2`，`/lib/x86_64-linux-gnu/libmimalloc.so.2`）
- **控变量方法**：
  - 测试机为混合架构 P/E 核 CPU；为消除 P/E 核迁移与睿频抖动，使用 `taskset -c 8` 将两组基准全部绑定到同一颗 5.2 GHz P-core。
  - 每项基准运行 5 次重复（`--benchmark_repetitions=5`），中位数 CV 稳定在 `0.10% ~ 0.64%`。
- **接管确认**：
  - 链接时使用 `-Wl,--no-as-needed /usr/lib/x86_64-linux-gnu/libmimalloc.so -Wl,--as-needed`，`ldd` 确认 `libmimalloc.so.2` 位于 `libc.so.6` 之前。
  - 运行 `MIMALLOC_SHOW_STATS=1 ./build/ma_nav/src/test/bench_nav_pipeline --sanity-only`，确认输出真实 `mimalloc` 堆统计（`normal: 486.2 K` 次分配、`large: 225` 次分配、总计 `336.4 MiB`），全模块自检通过且正常退出。

---

## 3. 同核严格 A/B 基准对比（`taskset -c 8`，median）

对比脚本：`python3 scripts/compare_bench.py .cache/bench/mimalloc_cpu8_off.json .cache/bench/mimalloc_cpu8_on.json`（判定阈值 `±5.0%`）

| Benchmark | `glibc` | `mimalloc 2.0.5` | Delta | Speedup | 判定 |
| :--- | ---: | ---: | ---: | ---: | :--- |
| `GridMap/UpdateESDF_NoWorkspace` | 4.196 ms | **3.561 ms** | **-15.13%** | **1.18x** | IMPROVED |
| `GridMap/UpdateESDF_WithWorkspace` | 3.349 ms | 3.364 ms | +0.48% | 1.00x | NEUTRAL |
| `GridMap/CopyOccAndEsdf` | 44.113 us | 44.359 us | +0.56% | 0.99x | NEUTRAL |
| `MaMap/PublishChanged` | 3.517 ms | 3.573 ms | +1.60% | 0.98x | NEUTRAL |
| `MaMap/SetSemanticsPolygon` | 112.101 us | 108.813 us | -2.93% | 1.03x | NEUTRAL |
| `FsmReplan/FullReplan` | 1.450 ms | 1.480 ms | +2.08% | 0.98x | NEUTRAL |
| `Perception/OnlineMapper_Integrate_15kPts` | 2.409 ms | 2.396 ms | -0.51% | 1.01x | NEUTRAL |
| `Perception/OnlineMapper_BuildGlobalMap` | 18.855 ms | 19.717 ms | +4.57% | 0.96x | NEUTRAL |
| **`Perception/OnlineMapper_Integrate_15kPts_Moving`** | **11.857 ms** | **12.871 ms** | **+8.55%** | **0.92x** | **REGRESSED** |
| **`MaMap/PublishUnchanged`** | **41.804 us** | **65.008 us** | **+55.50%** | **0.64x** | **REGRESSED** |

- 汇总：`improved=1, regressed=2, neutral=7, geomean_speedup=0.96x`（`REGRESSION_DETECTED`）。
- 额外尝试调参 `MIMALLOC_PAGE_RESET=0 MIMALLOC_EAGER_COMMIT=1` 复测同一组基准，各项相对默认 `mimalloc 2.0.5` 变化均在 `±0.6%` 以内，无法消除上述两项回归。

---

## 4. 现象与根因分析

### 4.1 为什么 `GridMap/UpdateESDF_NoWorkspace` 快了 15%，但主路径没变快甚至变慢？
1. **`UpdateESDF_NoWorkspace` 属于无复用的高频中小块分配**：每次调用反复创建/释放若干临时缓冲，`mimalloc` 的线程本地自由链表确实比 `glibc` 快；但生产路径走的是 `UpdateESDF_WithWorkspace`（复用 `EsdfWorkspace` 成员缓冲），几乎零分配，因此生产路径无收益（`+0.48%`）。
2. **`OnlineMapper_Integrate_15kPts_Moving`（+8.55%）与 `MaMap/PublishUnchanged`（+55.50%）的回退原因**：
   - `OnlineTerrainMapper` 经过 `ZColumn` 内联存储、`ankerl::unordered_dense` 与 `ankerl::svector<ZSpan, 2>` 优化后，几乎不再有高频小对象堆分配；每帧剩下的主要是一次性创建/销毁的 `VoxelColumnGrid`（`occ_spans` 与 `cleared_spans` 各约 `786 KiB`，以及 `StaticTerrainBuilder` 的临时网格数组）。
   - `MaMap::set_global_map` 每次调用也会创建/销毁整图规模的临时占据缓冲。
   - **`glibc`（`ptmalloc2`）** 具备动态 `M_MMAP_THRESHOLD` 机制：反复申请/释放数百 KiB ~ 数 MiB 缓冲时会自动提高 `mmap` 阈值，将大块保留在进程热 arena 中，后续几乎零系统调用、零缺页中断。
   - **`mimalloc 2.0.5`** 对 `large` 级别块（实测 `MIMALLOC_SHOW_STATS=1` 均值 `596.7 KiB`）的页回收/重分配路径开销高于 `glibc` 的热 arena 缓存。

### 4.2 两者优缺点速查

| 维度 | `glibc`（`ptmalloc2`） | `mimalloc` |
| :--- | :--- | :--- |
| **多线程高频小对象分配** | arena 竞争与碎片明显，高并发尾部毛刺较大 | 线程本地自由链表，极低锁竞争、P99 延迟稳 |
| **单线程反复申请/释放大块连续缓冲（几百 KiB~几 MiB）** | 动态 `M_MMAP_THRESHOLD` 保持热内存，表现优秀 | `2.0.5` 版本大块开销偏高（`2.1.x+` 有所改善） |
| **长跑 RSS 与内存碎片** | 偶发释放后内存不易归还 OS | 碎片更低、RSS 控制更紧 |
| **部署与调试** | 系统自带，与 ASan/TSan/MSan 零冲突 | 需额外部署/维护，且与 Sanitizer 互斥 |

---

## 5. 未来复测与使用指南（踩坑备忘）

### 5.1 零侵入 A/B 实测（推荐）
已安装 `libmimalloc2.0` 的机器上，无需改动任何代码或 CMake，直接通过环境变量对单个进程启用：

```bash
# 查看 mimalloc 是否真正接管并输出堆统计
MIMALLOC_SHOW_STATS=1 LD_PRELOAD=/lib/x86_64-linux-gnu/libmimalloc.so.2 \
  ./build/ma_nav/src/test/bench_nav_pipeline --sanity-only

# ROS 2 节点多线程实车/回放 A/B 对比（仅作用 ma_nav，避免影响 rviz2）
LD_PRELOAD=/lib/x86_64-linux-gnu/libmimalloc.so.2 ros2 run ma_nav ma_nav ...
```

### 5.2 如果未来重新考虑在 CMake 中集成，务必注意 4 条红线
1. **防 `--as-needed` 静默丢库**：Ubuntu GCC 默认开启 `--as-needed`，仅写 `target_link_libraries(exe PRIVATE mimalloc)` 而不引用 `mi_*` 符号会导致 `ld` 静默丢弃 `libmimalloc.so.2`；必须包裹 `-Wl,--no-as-needed ... -Wl,--as-needed` 并用 `ldd` + `MIMALLOC_SHOW_STATS=1` 复核。
2. **禁止与 `-flto=auto` + 静态归档 `libmimalloc.a` 混链**：仅对最终可执行文件链接共享库 `libmimalloc.so` 或显式关闭 LTO（`-fno-lto`）的官方 `mimalloc-obj`（`mimalloc.o`）。
3. **只链接到最终可执行文件**：绝不能只链接到中间 `.so` 或静态库传递依赖，避免与 ROS 2 / FastRTPS / PCL 共享库产生跨分配器释放崩溃。
4. **Sanitizer 互斥**：编译 ASan / TSan / MSan 时必须自动禁用 `mimalloc`。

### 5.3 比换分配器收益更高的优化方向
实测数据表明，当前离线基准中真正影响大块分配耗时的是**每帧重复构造/销毁大数组**（如 `OnlineTerrainMapper` 每帧新建 1.5 MiB 的 `VoxelColumnGrid`、`MaMap::set_global_map` 的临时缓冲）。通过**实例内复用 scratch 缓冲**直接消除每帧分配，比更换全局分配器收益更高且对 `glibc`/`mimalloc` 均有效。
