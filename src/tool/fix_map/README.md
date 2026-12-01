# 2.5D 导航地图可视化 P 图工具（`.pgm` + `.yaml` + `.terrain.bin`）

用于同时可视化并硬边编辑静态 2D 占据图（`.pgm`）与 2.5D 静态地形先验（`.terrain.bin`，含 `ground_z` 地面高度层与 `overhang_min_z` 悬空下沿层）。

## 启动方式

在仓库根目录执行（默认自动打开 `map/rmuc2027.pgm`）：

```bash
python3 src/tool/fix_map/terrain_editor.py
# 或显式指定任意地图（.pgm / .yaml / .terrain.bin 均可）
python3 src/tool/fix_map/terrain_editor.py map/rmuc2027.pgm
```

## 核心特性

- **三图层逐像素严格对齐**：完全遵循 `src/map/src/core/map_io.cpp` 与 `static_terrain_prior.cpp` 的 `MATP v1` 二进制格式及 `pgm_row = nx - 1 - ix` 翻转约定。
- **全硬边零抗锯齿**：画笔、矩形、多边形、魔棒连通域、两点斜坡、局部补洞刷均严格离散写入，绝不在台阶/洞口混出过渡假高度；区域工具（矩形/多边形/魔棒）支持切换为批量擦除置空模式（清 `NaN` / `+inf` / `UNKNOWN`）。
- **悬空双模式**：支持按**相对地面净空**（`ground_z + 净空`，画限高杆/洞顶最直观）或**绝对世界 Z** 写入 `overhang_min_z`，并支持切换到净空告警视图（低于阈值标红）。
- **PGM ↔ Terrain 联动 & 一致性体检**：涂障碍可自动清地形高度、涂可通行可自动邻域中位数补洞；一键检测 `FREE 缺地面`、`悬空<=地面`、`净空不足`、`障碍残余悬空`。
- **安全保存与原生 3D 预览**：原子写回（`.tmp` → `rename`），首次覆盖自动生成 `.bak` 备份；内置 50 步撤销/重做与纯 PyQt5+NumPy 非阻塞 3D 交互预览（支持旋转、平移、缩放、Z 轴夸张与实时刷新，不依赖 matplotlib `Axes3D`）。

## 常用快捷键

| 按键 | 功能 |
| :--- | :--- |
| `1` / `2` / `3` | 切换当前编辑图层（PGM / `ground_z` / `overhang_min_z`） |
| `B` / `E` / `R` / `P` / `G` / `L` / `M` / `I` | 画笔 / 橡皮擦 / 矩形 / 多边形 / 魔棒 / 两点斜坡 / 补洞刷 / 吸管 |
| `Alt + 左键` | 任意工具下快速吸取当前格高度或 PGM 状态 |
| `右键` | 画笔类工具快捷擦除；多边形工具闭合填充（也支持双击或 `Enter`） |
| `[` / `]` | 减小 / 增大笔刷（及斜坡）半径 |
| 滚轮 / 中键或 `Space+左键` / `0` | 以鼠标为中心缩放 / 平移画布 / 适应窗口 |
| `H` / `C` / `V` | 一键补洞 / 一致性体检 / 弹出交互式 3D 预览窗口 |
| `Ctrl+Z` / `Ctrl+Y` / `Ctrl+S` | 撤销 / 重做 / 原子保存 |

## 离线测试

```bash
python3 -m unittest src/tool/fix_map/test_terrain_io.py -v
```
