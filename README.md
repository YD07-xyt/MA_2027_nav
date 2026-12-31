# MA_Nav

ROS 2 导航功能包 `ma_nav`（本目录即功能包，位于工作区 `src/navigation/`）。规则与架构见 [AGENTS.md](AGENTS.md)、[开发工作流](docs/开发工作流.md)、[架构索引](docs/ARCHITECTURE.md)。

## 快速开始

本仓库根目录指 NAV 包目录 `src/navigation/`；`justfile`、静态脚本与离线核心命令以该目录为基准执行。ROS 2 依赖安装、`colcon build` 与 `ros2 launch` 命令在工作区根目录（包含 `src/navigation/` 的目录）执行，下文分别注明。

### 依赖

- ROS 2 Humble 及 `package.xml` 中的消息/组件依赖（`rclcpp`、`std_msgs`、`geometry_msgs`、`nav_msgs`、`sensor_msgs`、`visualization_msgs`、`std_srvs`、`rosgraph_msgs`、`pcl_conversions`、`tf2`、`tf2_ros`、`behaviortree_cpp` 等）与 C++20 工具链。
- CMake 直接查找的核心库：Eigen3、yaml-cpp、spdlog、PCL、OpenCV、OSQP/OsqpEigen、qpOASES、Google Benchmark；`MA_NAV_WITH_ROS2=ON` 时还需 OMPL、BehaviorTree.CPP 及 ROS 2 依赖。安装线索见 [docs/3rd.md](docs/3rd.md)，本仓库不固定第三方版本。
- 静态验证工具另需 Python 3.10+、PyYAML、clang-format 18、Git。`just` 为可选的统一任务入口，不是运行原脚本的必要依赖；缺少 `just` 时直接使用 `scripts/` 与 `docs/TOOLCHAIN.md` 中的原命令。
- 在已配置 ROS 2 的工作区根目录可用 `rosdep` 安装 ROS 依赖：

```sh
rosdep install --from-paths src/navigation --ignore-src -r -y
```

### 统一任务入口（可选）

根 `justfile` 封装现有脚本与离线核心命令，需在 NAV 仓库根目录（`src/navigation/`）执行；授权边界与原命令一致。

| 任务 | 对应命令 |
| :--- | :--- |
| `just` / `just verify [args...]` | `./scripts/verify.sh --static-only`（裸 `just` 默认仅做静态验证；原解析器拒绝混用 `--format`/`--write-baseline`，保留显式 `--report`） |
| `just verify-full [args...]` | `./scripts/verify.sh --full-scan`（同上拒绝混用写/格式化选项） |
| `just docs` | `python3 scripts/check_docs.py` |
| `just format <文件>...` | `bash scripts/format.sh`，至少一个显式 `src/` C++ 文件 |
| `just configure` | 离线 `build/nav-core-release` 配置（需授权） |
| `just build` | 构建 `bench_nav_pipeline`（需授权） |
| `just test` | 运行 `nav_pipeline_sanity` 且禁止零测试（需授权） |
| `just check-core` | 依次 configure、build、test，失败立即停止（需授权） |
| `just bench <新报告路径> [filter]` | 采集基准报告，默认 filter `.*`、5 次重复，不自动构建，支持 `-` 开头的 filter（需授权） |
| `just compare <改前> <改后>` | `scripts/compare_bench.py --strict` 严格只读比较 |

### 构建与启动

```sh
source /opt/ros/humble/setup.bash
colcon build --packages-select ma_nav \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON --symlink-install
source install/setup.bash
```

在工作区根目录按场景选择一个启动入口（替代原 `run.launch.py`）：

| 场景 | 启动命令 | 默认配置 | 默认时钟 |
| :--- | :--- | :--- | :--- |
| 实车 | `ros2 launch ma_nav real.launch.py` | `config/planner.yaml`（建图） | `use_sim_time:=false` |
| 仿真测试 | `ros2 launch ma_nav sim.launch.py` | `config/planner_sim.yaml`（静态图导航） | `use_sim_time:=true`，跟随 `/clock` |

两个入口默认都启动 RViz，传 `rviz:=false` 可关闭。仿真环境未发布 `/clock` 时，用 `ros2 launch ma_nav sim.launch.py use_sim_time:=false`。

**MuJoCo 联合仿真**使用上级工作区的 `ros2 launch bringup mujoco_nav.launch.py mode:=navigation headless:=true rviz:=true`，选用空闲本机 ROS 域。该入口自动启动 Z-Localization、折叠反馈和多点桥接，RViz 的 `3D Map` 显示地形先验和动态障碍。选择 `Waypoint / Nav Through Poses Mode` → `Nav2 Goal` 逐点标注 → `Start Nav Through Poses`。详见[仿真接口与实测](docs/nav_safety/16_mujoco_zlio_rviz.md)。独立 `sim.launch.py` 需外部提供定位、时钟和执行端，不能与联合入口重复启动。

### 配置与参数

- 两个入口都从 `ma_nav` 包的 share 目录加载默认 YAML，也可以用 `planner_params_path` 显式指定文件，例如：

```sh
ros2 launch ma_nav real.launch.py \
  planner_params_path:="$PWD/src/navigation/config/planner.yaml" rviz:=false
```

- `use_sim_time` 是独立的 ROS 节点参数，不是 YAML 字段：`true` 跟随 `/clock`（仿真/回放），`false` 使用 `steady_clock`（真机）；launch 同时把它传给 `ma_nav` 与 RViz。
- 覆盖 `planner_params_path` 只切换 planner YAML 文件，不改变嵌套路径的解析基准。YAML 内的 `ros2.map_params_path`、`ros2.global_map_path`、`ros2.save_global_map_path`、`ros2.tunnel_regions_path`、`logger.dir` 等按进程工作目录解析，不相对 YAML 文件或包 share 目录。当前两份 planner 配置中的 `src/navigation/...` 路径按工作区根目录启动时有效；从其他目录启动需自行调整或确认路径。
- 建图/导航模式由所选 YAML 的 `map.mapping_model` 决定（`planner_sim.yaml` 默认 `false` 规划/导航，`planner.yaml` 默认 `true` 建图）；修改配置后按实际安装方式重启节点（`--symlink-install` 或重新安装）。
- 保存服务名和输出路径来自所选 YAML，当前默认 `save_map_srv_topic=/save_global_map`、`save_tunnel_regions_srv_topic=/save_tunnel_regions`、`save_global_map_path=map`、`tunnel_regions_path=map/tunnel_regions.yaml`：

```sh
ros2 service call /save_global_map std_srvs/srv/Trigger "{}"
ros2 service call /save_tunnel_regions std_srvs/srv/Trigger "{}"
```

- 可视化默认随 launch 启动 RViz 并加载包 share 的 `config/nav.rviz`；如需手动启动（在工作区根目录）：

```sh
rviz2 -d install/ma_nav/share/ma_nav/config/nav.rviz
```

独立 `sim.launch.py` 复用的 `nav.rviz` 原固定帧为 `world`，使用 Z-Localization 时将 **Global Options → Fixed Frame** 切到 `map`，或关闭内置 RViz 后用 `rviz2 -d install/ma_nav/share/ma_nav/config/nav.rviz -f map --ros-args -p use_sim_time:=true`。MuJoCo 联合入口已自动设置 `map`。

- 单点/多点目标桥接（Nav2 RViz 面板 → `/goal_pose`、`/goal_poses`，订阅 `/ma_nav/nav_feedback`）：

```sh
source /opt/ros/humble/setup.bash
python3 src/navigation/scripts/nav2_rviz_waypoint_bridge.py
```

在工作区根目录运行；脚本还需要对应 ROS 2 环境（如 `nav2_msgs`），参数见 `--help`。安装后也可使用 `ros2 run ma_nav nav2_rviz_waypoint_bridge.py --frame-id map`。不要与联合仿真自动启动的桥接重复运行。

## 历史环境笔记（非必需）

以下为早期环境搭建记录，仅作参考，不是当前快速开始的必需步骤；版本未固定，其中的 `qpOASES`/`OsqpEigen` 等若环境中尚未安装仍需按实际环境准备，`casadi` 明确非必需。当前依赖与检查以 `CMakeLists.txt`、`package.xml` 和 [docs/TOOLCHAIN.md](docs/TOOLCHAIN.md) 为准。

```sh
sudo apt update
sudo apt install -y libmimalloc-dev cpufrequtils libompl-dev
```

```sh
# qpOASES（历史安装记录）
git clone https://github.com/coin-or/qpOASES.git
cd ./qpOASES
mkdir build && cd ./build
cmake ..
make
sudo make install
```

```sh
# OsqpEigen（历史安装记录）
git clone https://github.com/gbionics/osqp-eigen.git
cd ./osqp-eigen
mkdir build && cd ./build
cmake ..
make
sudo make install
```

```sh
# casadi（非必需）
sudo apt-get install swig
git clone https://github.com/casadi/casadi.git
cd casadi
mkdir build
cd build
cmake -DWITH_PYTHON=ON -DWITH_PYTHON3=ON -DWITH_IPOPT=ON -DWITH_MUMPS=ON ..
make
sudo make install
```

```sh
# ros2 安装器历史记录（非必需；已有 ROS 2 Humble 环境可跳过）
wget http://fishros.com/install -O fishros && . fishros
rosdepc install -r --from-paths src --ignore-src --rosdistro "$ROS_DISTRO" -y
```
