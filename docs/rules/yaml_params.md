# YAML 与配置路径规则

修改 YAML、加载器、ROS 路径参数前读取本文件。

- 权威配置来自 YAML，由 yaml-cpp 直接加载；ROS 入口使用现有必填路径参数 `planner_params_path`，不为同一算法参数再维护一套 ROS 默认值。
- `launch/real.launch.py` 默认加载包 share 中的 `config/planner.yaml`，`use_sim_time=false`；`launch/sim.launch.py` 默认加载 `config/planner_sim.yaml`，`use_sim_time=true`。两者均可用 `planner_params_path:=<路径>` 覆盖，覆盖只切换 planner YAML 文件，不改变时钟或嵌套路径的解析基准。
- `use_sim_time` 是独立的 ROS 节点参数：`true` 跟随 `/clock`（仿真/回放），`false` 使用 `steady_clock`（真机）；它不是 YAML 字段，不由 `planner_params_path` 或嵌套路径决定，launch 同时传给 `ma_nav` 与 RViz。
- YAML 中嵌套的地图、保存、日志路径（如 `ros2.map_params_path`、`ros2.global_map_path`、`ros2.save_global_map_path`、`ros2.tunnel_regions_path`、`logger.dir`）按实际使用处相对进程工作目录解析，不假定相对 YAML 文件或包 share 目录；现有 `config/planner_sim.yaml` 与 `config/planner.yaml` 中仍有 `src/navigation/...` 历史相对路径，工具链迁移仅登记，不改比赛配置。后续修改路径先确认部署方式、启动工作目录和相对路径语义。
- 必填、默认值、数值范围、缺失/非法处理分开定义。新增加载不得静默猜值；已有 fallback 的变动须按根规范确认兼容性。
- 用户明确要求字段必填时，不保留掩盖缺失的 fallback；否则不擅自删除既有参数兼容性。未经明确要求，不将硬编码改为参数，不修改比赛默认值。
- 参数修改同步核对 C++ 读取、单位/坐标系注释与文档，不保留重复键。静态扫描覆盖 `config/**/*.yaml/yml/rviz` 和 `src/**/*.yaml/yml`。
- 删除参数同步处理读取、默认值、YAML 与文档；新增或修改物理量字段写明适用单位和坐标系，改默认值说明原因。配置语义和比赛参数变化按工作流留事后记录，不借此批量补改存量配置。
- `./scripts/verify.sh` 检查语法和重复键；它不证明 yaml-cpp 业务加载成功、路径文件可用或参数满足数值不变式。
