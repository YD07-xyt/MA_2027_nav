# NAV 规范与验证缺口

现状以本仓库源码为准。静态迁移只接入规则与工具，不将目标能力写成已完成。

| 项目 | 当前事实 | 完成条件 |
| :--- | :--- | :--- |
| 存量初筛 | 首次基线有 14 个候选：11 个重型公开头 include、3 个 Eigen 表达式模式 | 按接口/返回类型逐项人工判断，在独立任务处理；测试 include 不等于生产接口缺陷 |
| 格式 | 已有一方代码不完全符合当前 clang-format 18 配置 | full-scan 报告现状；相关修改逐步整理，不全仓格式化 |
| 构建模式 | 根 CMake 最低 3.16，已加入 `MA_NAV_WITH_ROS2`（默认 `ON`；`OFF` 跳过 ROS 目标/包导出，但 `BUILD_TESTING` 默认 `ON` 仍构建离线程序）、`BUILD_TESTING`（`OFF` 不构建测试工具）与 `MA_NAV_ENABLE_LTO`；选项矩阵、干净环境与默认 ROS 构建未验收（本机自检见下行） | 在干净环境复现独立核心与默认 ROS 构建，验证选项矩阵及 LTO 生效范围 |
| 测试闭环 | 本机已完成首次离线 Release 自检（仅本机该次，非干净机器或 ROS 运行验收）；`BUILD_TESTING=ON` 注册单项 CTest `nav_pipeline_sanity`（仅运行 `bench_nav_pipeline --sanity-only`）；其余离线程序未注册 CTest 且部分会写图片/数据 | 在干净机器与默认 ROS 环境验证 CTest 注册、退出码、无副作用及 `run_bench.py`/`compare_bench.py --strict` 协议闭环；其余程序逐项确认输入、断言、退出和副作用后另行接入 |
| clang-tidy/Sanitizer | 入口当前只静态解析，没有新构建数据库或插桩验证 | 授权后逐模式接入；旧 build 缓存不代表当前分支 |
| 依赖隔离 | 名称扫描只初筛 ROS，引入关系未做完整图验证；独立核心无 ROS 依赖未在干净环境验证 | 核对实际 target 传递依赖、公开头与循环依赖，并在干净环境验证独立核心不引入 ROS 依赖 |
| ROS 编排 | GlobalPlanner2d 尚含业务编排与状态维护 | 独立任务确认接口与职责后逐步处理 |
| 配置路径 | `config/planner_sim.yaml` 与 `config/planner.yaml` 内含 `src/navigation/...` 历史相对路径；嵌套路径按进程工作目录解析，覆盖 `planner_params_path` 不改变解析基准 | 确认仓库内资源/部署路径、启动工作目录及相对基准，单独调整配置与测试 |
| 配置语义 | 静态可解析不代表范围、单位、必填和退化合法；`use_sim_time` 为独立 ROS 参数，不由 YAML 控制 | 明确不变式，再由真实 yaml-cpp 加载与 ROS 参数场景验证 |
| 并发/性能 | 核心离线模块已有 `bench_nav_pipeline` + `run_bench.py`/`compare_bench.py --strict` 改前/改后对比流程；ROS 回调组、`spin_some()` 调度行为、TSan/ASan 并发插桩与高频分配尚未系统验收 | 补齐真实 ROS 共享状态与调度测试、Sanitizer、按阶段分配测量及同机协议对比 |
| 文档证据 | 静态入口已接入 `check_docs.py` 本地链接检查；工作区 `docs/tools/` 的 9 个已跟踪文件处于删除状态；未跟踪文档不纳入门禁或强制要求 | 先确认旧工具去留，需要时以独立夹具验证路径、输入/输出和失败传播 |
| 实机 | 无 ROS 运行或实机证据 | 按配置版本与场景记录，不以静态通过或离线自检替代 |

基线来源和扫描限制见 [TOOLCHAIN.md](TOOLCHAIN.md)。测试可信度规则见 [rules/testing.md](rules/testing.md)，执行与记录流程见 [WORKFLOW.md](WORKFLOW.md)。
