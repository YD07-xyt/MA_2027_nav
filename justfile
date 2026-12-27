set positional-arguments

# 默认安全入口：静态验证（原 ./scripts/verify.sh --static-only）
verify *args:
    @bash scripts/verify.sh --static-only "$@"

# 全量静态验证（原 ./scripts/verify.sh --full-scan）
verify-full *args:
    @bash scripts/verify.sh --full-scan "$@"

# 检查选定文档的本地链接（原 scripts/check_docs.py）
docs:
    @python3 scripts/check_docs.py

# 仅格式化明确列出的一个以上 src/ C++ 文件
format +files:
    @bash scripts/format.sh "$@"

# 离线 Release 配置（需用户授权）
configure:
    @cmake -S . -B build/nav-core-release -DMA_NAV_WITH_ROS2=OFF -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release

# 构建离线基准目标 bench_nav_pipeline（需用户授权）
build:
    @cmake --build build/nav-core-release --target bench_nav_pipeline -j

# 运行 nav_pipeline_sanity 且禁止零测试（需用户授权）
test:
    @ctest --test-dir build/nav-core-release -R '^nav_pipeline_sanity$' --no-tests=error --output-on-failure

# 依次执行 configure、build、test，失败立即停止（需用户授权）
check-core: configure build test

# 采集离线基准报告：显式新路径，可选 filter 默认 .*，5 次重复，不自动构建（需用户授权）
bench out filter=".*":
    @python3 scripts/run_bench.py --build-dir build/nav-core-release --out "$1" --filter="$2" --repetitions 5

# 严格只读比较两份基准报告
compare baseline candidate:
    @python3 scripts/compare_bench.py --strict -- "$1" "$2"
