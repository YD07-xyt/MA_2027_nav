# 工具链

工具根目录由 `scripts/` 自身位置解析，只面向本仓库。依赖 Python >= 3.10、PyYAML、clang-format 18、Git；当前环境验证为 Python 3.10、PyYAML 5.4.1、clang-format 18.1.8。静态入口不构建；构建、运行与基准采集按 [AGENTS.md](../AGENTS.md) 和上级规范取得授权。

## 统一任务入口（可选 justfile）

根 `justfile` 是现有脚本与离线核心命令的薄封装，在 NAV 仓库根目录执行。`just` 为可选工具，不要求直接使用 `scripts/` 的用户安装；没有 `just` 时使用下方原命令。

| 任务 | 实际调用 | 授权与范围 |
| :--- | :--- | :--- |
| 裸 `just`、`just verify [args...]` | `bash scripts/verify.sh --static-only "$@"` | 纯静态；原解析器拒绝混用 `--format`/`--write-baseline`，保留显式 `--report` |
| `just verify-full [args...]` | `bash scripts/verify.sh --full-scan "$@"` | 纯静态全量扫描；同样拒绝混用 `--format`/`--write-baseline` |
| `just docs` | `python3 scripts/check_docs.py` | 纯静态文档链接检查 |
| `just format <文件>...` | `bash scripts/format.sh "$@"` | 必须至少一个显式 `src/` C++ 文件；写文件，不是静态验证 |
| `just configure` | `cmake -S . -B build/nav-core-release -DMA_NAV_WITH_ROS2=OFF -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release` | 配置，需授权 |
| `just build` | `cmake --build build/nav-core-release --target bench_nav_pipeline -j` | 构建，需授权 |
| `just test` | `ctest --test-dir build/nav-core-release -R '^nav_pipeline_sanity$' --no-tests=error --output-on-failure` | 运行测试，需授权；`--no-tests=error` 防止零测试通过 |
| `just check-core` | 顺序执行 `configure`、`build`、`test` | 任一失败立即停止，整体需授权 |
| `just bench <新报告路径> [filter]` | `python3 scripts/run_bench.py --build-dir build/nav-core-release --out "$1" --filter="$2" --repetitions 5` | 采集，需授权；filter 默认 `.*`，支持 `-` 开头的正则，显式新路径须在 `.cache/bench/` 下，不自动构建 |
| `just compare <改前> <改后>` | `python3 scripts/compare_bench.py --strict -- "$1" "$2"` | 只读严格比较，不额外增加回退/过滤开关 |

参数通过 `set positional-arguments` 与 `"$@"`/位置参数原样传递并传播非零退出码。`scripts/tests/test_justfile.py` 在临时目录复制 `justfile`，使用真实 `just` 与仅含 `sh` 及必要假工具的隔离 `PATH` 验证任务顺序、缺参拒绝、特殊字符不插值、原解析器互斥拒绝、失败阻断、退出码精确透传与只读性；未安装 `just` 时跳过该组用例，不引入安装依赖。

## 静态入口

```bash
./scripts/verify.sh
./scripts/verify.sh --static-only --report .cache/verify/latest.json
./scripts/verify.sh --full-scan --report .cache/verify/full.json
python3 scripts/check_boundaries.py
python3 scripts/check_docs.py
bash scripts/format.sh src/明确文件.cpp
```

默认/`--static-only`：全量语法、边界和本地文档链接扫描；边界与现有基线比较；格式按 HEAD 到工作区变化的行检查，新文件/重命名后路径检查完整文件。包含已暂存、未暂存和未跟踪源码；无源码改动时保留存量问题而不是宣称全仓通过。`--full-scan` 检查全部一方 C++ 格式，全部启发式发现参与失败判定。返回 0 表示声明范围通过，1 表示检查/工具失败，2 表示参数错误；不接受构建/动态选项（如 `--with-ros2`、`--tsan`、`--benchmark`、`--build`）。

`check_boundaries.py`：单独输出完整 JSON 初筛结果；语法错误或任一启发式发现即非零，不使用基线豁免。

`check_docs.py`：仅检查选定导航文档（`README.md`、根及 `src/`、`src/ros2/` 的 `AGENTS.md`、`docs/WORKFLOW.md`、`ARCHITECTURE.md`、`TOOLCHAIN.md`、`STANDARD_GAPS.md`、`docs/开发工作流.md`、`docs/rules/*.md`）的本地 Markdown 链接；忽略代码块/行内代码、外部 URL 与锚点，不执行文档中的命令；缺失、越界或符号链接目标失败。未列入的文档目录不检查。

格式修复只接受明确指定的 `src/` C++ 文件，检查所有路径后再写入。所有工具拒绝父路径越界和扫描范围中的符号链接，排除第三方、构建、安装、日志、缓存，不扫描父目录项目。

### 扫描范围与基线

| 检查 | 当前覆盖 | 限制 |
| :--- | :--- | :--- |
| YAML | `config/` 与 `src/` 的 yaml/yml，config 中 rviz 也作 YAML 解析 | 不检查 yaml-cpp 数值不变式与资源可用性 |
| Python/XML | `src/`、`launch/` 中 Python AST/XML 及 package.xml；工具脚本 AST | 不导入/执行 launch，不验证 ROS 运行 |
| C++/CMake | `src/` 一方源码/头、各 CMake 和根 CMake | 核心 ROS 名称、公开重型 include、部分 Eigen auto 正则初筛，可能误报/漏报 |
| Markdown 文档 | 选定 NAV 文档的本地链接 | 不检查外部链接、锚点或未列入目录 |
| 格式 | NAV 现有配置，clang-format replacement 与改动行相交 | 存量未修改文件的格式仅由 full-scan 检查 |
| 工具测试 | 隔离 NAV 夹具与假命令，验证路径、错误拒绝、只读和失败传播 | 不代表 NAV C++ 功能测试 |

存量初筛基线在 `scripts/static_baseline.json`，以规则+相对路径+代码摘要和次数匹配，移动行号不生成新豁免；新增重复条目仍失败。当前基线来源为首次迁移前 NAV revision；条目是待审查候选，不自动认定为 bug，特别是测试公开头和返回具体类型的函数可能触发初筛。

基线维护互斥：`--write-baseline "理由"` 需用户批准登记存量问题且理由非空，不能与 `--static-only`、`--full-scan`、`--report` 或 `--format` 同时使用；语法错误不能豁免，也不建立格式豁免；该操作只写基线，不是验证通过。默认验证只读源码、Git 和文档，报告仅在显式 `--report` 时写 `.cache/verify/`（先写 `NOT_VERIFIED` 占位，失败不会留下假通过）；不再出现的基线条目只在 stdout/报告 `missing_baseline` 中提示，不自动改写基线。增量报告写入 `scope=incremental`、`revision`、`workspace_digest`、`scanned_files`、`docs_checked`、`syntax_errors`、`doc_errors`、`heuristic_findings`、`new_findings`、`missing_baseline`、`format_errors`、`historical_format_replacements_in_changed_files`，其中 `runtime_tests`/`build` 为 `NOT_VERIFIED`；`workspace_digest` 覆盖 HEAD 与被检源码/文档/脚本/基线/`.clang-format` 内容。`--full-scan` 改变失败判定范围，不宣称构建或运行通过。

## 构建与测试（需授权）

根 `CMakeLists.txt` 最低要求 3.16。默认：`CMAKE_BUILD_TYPE=Release`（未指定且单配置时）、`MA_NAV_WITH_ROS2=ON`、`BUILD_TESTING=ON`（`include(CTest)`）、`MA_NAV_ENABLE_LTO=ON`；LTO 仅在支持 IPO 的 Release 构建生效，不支持时警告并关闭。`MA_NAV_WITH_ROS2=OFF` 不查找/构建 ROS 目标、`ma_nav` 与包导出，但 `BUILD_TESTING=ON` 默认仍构建 `src/test/` 离线程序（含 `bench_nav_pipeline`）；`BUILD_TESTING=OFF` 才不构建测试/离线工具。默认 ROS 包构建在工作区使用 colcon（见 [README.md](../README.md)）；构建与测试运行均须取得用户明确许可。

```bash
cmake -S . -B build/nav-core-release \
  -DMA_NAV_WITH_ROS2=OFF -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/nav-core-release --target bench_nav_pipeline -j
ctest --test-dir build/nav-core-release --no-tests=error --output-on-failure
```

`ctest` 命令需使用支持 `--test-dir` 与 `--no-tests=error` 的版本；版本不足时参数错误不能视为测试通过。

## 离线基准采集与严格比较

核心管线离线基准目标为 `src/test/src/bench_nav_pipeline.cpp`（CMake 目标 `bench_nav_pipeline`），不依赖 ROS；`bench_nav_pipeline --sanity-only` 只跑正确性自检（零基准计时）。只读输入含 `images/rmuc2024.png`、`config/map.yaml`、`config/planner.yaml`、`map/rmuc2027.pgm` 等（脚本校验哈希，`map/rmuc2027.terrain.bin` 可选）。`run_bench.py`/`compare_bench.py` 仅依赖 Python 3.10+ 标准库。

```bash
# 每次采集前（含改前/改后）按授权先构建目标
cmake --build build/ma_nav --target bench_nav_pipeline -j3

# 采集：需授权，不构建；离线构建目录则将下方 build/ma_nav 与 --build-dir 替换为对应目录
python3 scripts/run_bench.py --build-dir build/ma_nav \
  --out .cache/bench/before/new.json \
  --filter 'FsmReplan/FullReplan' --repetitions 5
```

`--out` 必须位于 `.cache/bench/` 下且为每轮唯一的新文件（拒绝覆盖、越界和符号链接）；默认 `--filter '.*'`、`--repetitions 5`。采集脚本独立校验构建目录/CMakeCache 源目录、`compile_commands.json` 中 `src/utils`、`src/map`、`src/planner` 与基准源文件的条目列表及参数、输入哈希、CPU 亲和性；另用 `--benchmark_list_tests=true` 独立取得 `expected_names` 清单，拒绝零匹配/重名，再验证原始报告无 `error_occurred`、名称与 5 次样本完整，成功后才写新报告。报告写入每轮唯一 `nav_run_id`、由 `nav_inputs` 计算的 `nav_protocol`（filter、repetitions、expected_names、配置/地图哈希、编译条目列表、构建元数据、CPU 亲和性），以及 `nav_provenance`（二进制 sha256、git revision/dirty/diff sha、构建新鲜度预检）。

局限：`compile_commands.json`/`CMakeCache.txt` 是配置记录而非实际编译链接过程证明；新鲜度检查比较源码/头/CMakeLists 与 `compile_commands.json`、`CMakeCache.txt` 相对二进制的 mtime（只拒绝比二进制新的文件），仍只检查时间戳且标记 `match_proven=false`，不能保证源码完全匹配或实际编译链接一致；`nav_protocol` 不含二进制/源码 provenance，同一协议不证明同一二进制或源码；报告只记录采集时刻状态，不保证采集期间/之后源码与产物未变，也不验证运行时实际加载的动态库或编译一致性。这些事项不得写成已验证。

```bash
# 严格验收（需同环境、同协议、不同 run_id、完整原始重复样本）
python3 scripts/compare_bench.py .cache/bench/before/new.json \
  .cache/bench/after/new.json --strict

# 旧格式报告（缺少协议/run_id/原始重复样本）只能普通模式参考，不能作为严格验收
python3 scripts/compare_bench.py .cache/bench/old_before.json \
  .cache/bench/old_after.json
```

严格模式要求 `host_name`、`num_cpus`、`library_build_type`、`cpu_scaling_enabled` 与 `nav_protocol` 一致、`nav_run_id` 不同，`expected_names`/repetitions/原始 iteration 样本完整且与协议相符；默认从原始样本计算 `real_time` median，阈值 `+/-5%`。严格模式禁止在比较时另加 `--filter`（返回 `STRICT_INVALID`/退出 2）；需要子集时须在采集阶段对前后使用同一 filter 并记入协议。不可比、无效、空集/缺失样本、基准集合不一致或严格非 `PASS` 均不能验收，必须同条件重新采集；严格模式空集等无效/不可比输入返回 2，`1` 仅表示检测到 `>= 5%` 回退，回退须核查并报告，不得调整阈值、修改报告或跳过用例掩盖。

退出码：`0` 成功（严格模式 `PASS`；普通模式完成比较，默认即使有回退也返回 0）；严格模式 `1` 仅表示回退（`REGRESSION_DETECTED`），空集/零匹配等无效或不可比输入（缺失/多余基准、样本不完整、名称不符、环境/协议不一致、run_id 相同、严格模式配 `--filter` 等）返回 `2`（`STRICT_INVALID`/`STRICT_INCOMPARABLE`）；普通模式加 `--fail-on-regression` 时回退或无匹配返回 `1`，参数/输入/JSON 错误返回 `2`。普通模式可读旧报告并默认只读输出（仅显式 `--json-out` 写文件），但不提供严格可比性保证，不能替代严格验收。

`scripts/tests/test_run_bench.py`、`test_compare_bench.py` 随 `./scripts/verify.sh` 在隔离夹具中执行。CPU 变频或大小核调度可能造成微基准/锁争用项波动，应同机同频点并视需要绑核，结合 `cv` 与上下文警告解读；离线基准不能替代 ROS 回调、rosbag 回放、TSan/ASan 或实机验证。

## 历史文档工具

迁移开始时已核查 `docs/tools/`，最终检查时该目录的 9 个已跟踪文件处于删除状态；删除不来自本次迁移补丁，保持当前现场。以下仅记录基线版本中的工具，当前工作区不能直接调用；新静态入口不依赖它们。基线中的 `extract_params.py`、`extract_launch.py`、`extract_ros2.py` 为按需静态证据提取器；`verify_docs.py`、`test_injection.py` 依赖缺失的 docs/nav 与 docs/_evidence 等输入；`cpp/inventory` 是需授权编译、运行时依赖 clangd 的独立 C++ 工具。以上均未接入本轮门禁。

## 后续模式

`./scripts/verify.sh` 保持纯静态，不执行构建或动态基准；全量构建预设、clang-tidy、ASan/UBSan、TSan 尚未接入统一入口，需要独立确认 CMake、输入、数据库和测试条件并取得授权。当前静态脚本不会因为传入扩展选项而生成代码或构建。
