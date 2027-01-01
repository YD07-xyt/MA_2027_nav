# 21｜悬空先验缺格时，保留洞顶下的真实障碍

red1 的 `global_map.terrain.bin` 只存地面和最低悬空高度。按原人工多边形复算，region_0 有 153/538 格同时具备地面和悬空高度，region_4 有 242/826 格。雷达盲区和人工标注范围都会影响这个比例。它不是顶板召回率，修改 PGM 也不会自动补齐高度。

原代码只在整个先验不存在时用隧道标签按高度整列过滤。文件存在但当前缺格时，另一个视角看到的洞顶可能成为前景；反过来，无先验整列抑制会漏掉真实车辆。

## [DynamicSTVL](../../src/map/src/perception/dynamic_stvl_layer.cpp) 的判据

1. 先剥离静态墙面和贴地回波。有限的 3×3 悬空先验仍作为已知下沿，向下容差取 `overhang_margin` 与半个体素的较小值，5 cm 分辨率下最多 2.5 cm。
2. 局部缺格时，查询点有地面参考、属于隧道、相对高度至少为 `tunnel_clearance_z`（现配置 0.22 m），才沿 X、Y 分别找正负两格。两端也须在隧道内，有各自的实测先验值，且高度差不超过一格。当前回波距两端平均下沿不超过半格，才压掉这次回波。语义层只有隧道标志，不能区分相邻多边形的身份。
3. 没有几何证据时不靠标签消障。新含义以[配置声明](../../src/map/include/map/perception/dynamic_stvl_layer.hpp)为准。几何补齐不写回 `terrain.bin`，不替代 FoldGuard，不引入持续更新的可信度。

[自检](../../src/test/src/bench_nav_pipeline.cpp) 设置 25 cm 双侧下沿、中间缺格，检查顶面被抑制、20 cm 障碍保留；移除先验后仅凭隧道标记不能清掉 30 cm 障碍。大面积缺失可能仍堵路，已知下沿邻域仍可能误抑制边缘。实车测绘、人工区域修正与隧道穿行未由这组测试证明。参考 [ETH Elevation Mapping CuPy](https://github.com/leggedrobotics/elevation_mapping_cupy) 的悬空结构与可见性处理思路，本实现是 CPU 局部规则。
