# 19｜把本帧命中与仍有效的历史占据分开

一辆车刚离开某格时，雷达可能还没扫穿那一格。规划暂时保留障碍有意义，但若把它再次送给测速器，旧位置就会拉偏质心。原 [13](13_crossing_guard.md) 复制确认云、过滤云，再重新体素化求交。过滤云仍含地面；同格有回波不一定代表前景筛选通过。调试采集还会影响业务数据来源。

## 一次确认，两种输出

[DynamicStvlLayer](../../src/map/src/perception/dynamic_stvl_layer.cpp) 完成跨帧或相邻体素确认后，全部存活的确认体素继续投影给融合 ESDF。只有 `last_hit_frame == cur_frame` 的确认体素进入 `current_hits`。同一体素在一帧内无论击中多少次只输出一次。没有新前景但观测有效时，输出空集，跟踪器可短时预测；无效帧则直接打断跟踪。

[LocalPerceptionPipeline](../../src/map/src/perception/local_perception_pipeline.cpp) 在导航模式处理，地图组在 `process_cloud` 成功后立即调用 [MaMap::copy_dynamic_hits](../../src/map/include/map/ma_map.hpp)。输出由调用方持有，单位 m、世界系三维格心。版本随有效帧递增，不要求占据变化。重复消费同版本、4097 项超限标记都会清除预测；没有把截断的半台车送入关联。该接口不承诺跨线程读取，跨组只传 [运动快照](25_dynamic_risk.md)。

调试云恢复按订阅采集。原先依赖双云的求交已移除；仍有一次最多 4097 项的复制和按需扩容。参考 [STVL](https://github.com/SteveMacenski/spatio_temporal_voxel_layer) 的时空占据思想，复用本仓库的体素表，未引入它的 ROS 插件依赖。

[离线自检](../../src/test/src/bench_nav_pipeline.cpp) 在关闭调试输出时加入障碍，再切回纯静态帧，检查先有新命中，随后仍有占据但无新命中。后续清除条件见 [20](20_visibility.md)。
