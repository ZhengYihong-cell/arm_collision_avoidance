# Phase 2 验收：通过，停在 FR3 RobotModel / Pinocchio Kinematics

日期：2026-09-11。项目：`/home/zyh/Projects/arm_collision_avoidance`。
本报告替换此前模型生成阻塞记录。用户已明确授权安装系统 `ros-humble-xacro`，
官方 Arm3R URDF 已成功生成并固化，完成本阶段实现和实际验收；不进入 Phase 3。

## 1. 官方模型来源与离线工具边界

- 官方仓库：https://github.com/frankarobotics/franka_description.git
- tag：`2.9.0`
- full SHA：`7aeeddc449edf8d62b594f9e36a81da53e7796f9`，获取和重复生成均严格验证。
- 型号：`fr3 / Arm3R`，没有改用 fr3v2 或 fr3v2_1。
- 生成方式：固定提交内的官方 `scripts/create_urdf.py`，系统 `/usr/bin/python3`。
- 固化文件：`models/fr3/generated/fr3.urdf`，非空普通文件，不是 symlink。
- URDF SHA256：`8d79beb2ffb27b976d49f025ffdba91ca1d31dedaa4fbd1287261e00c59bf25b`
- 最近重复生成 UTC：`2026-09-11T08:05:37.973843+00:00`。
- upstream LICENSE / NOTICE 原样复制至 `models/fr3/upstream/`。

生成命令（工作目录为已核验的官方源码根目录）：

```bash
/usr/bin/python3 scripts/create_urdf.py --no-ee --no-prefix fr3
```

完整入口为 `scripts/fetch_fr3_model.sh`，可从任意 cwd 调用。脚本执行 clone/fetch、固定
tag checkout、完整 SHA 校验、工具检查、临时 ament index、官方生成、XML 校验、固化、
manifest/版权记录。重复从 `/tmp` 执行成功，生成相同 SHA256。

| 工具或边界 | 实际结果 |
| --- | --- |
| 系统 xacro 来源 | `/opt/ros/humble/bin/xacro` |
| 安装包 | `ros-humble-xacro 2.1.1-1jammy.20260304.195513`，本次只新增这一个包 |
| 系统 Python 模块 | `/opt/ros/humble/local/lib/python3.10/dist-packages/xacro/__init__.py`，导入成功 |
| `xacro --version` | 此版本不支持该选项，返回 `no such option: --version`；以 dpkg 版本、导入及真实生成验证可用性 |
| 是否作为核心 runtime dependency | **NO** |
| 临时 ament prefix | 仅 `.cache/fr3_xacro_prefix/` |
| ament package share | `.cache/fr3_xacro_prefix/share/franka_description`，解析到已校验官方源码 |
| 官方 checkout | `.cache/franka_description/franka_description/`；名称满足官方脚本对 cwd basename 的要求 |
| 官方源码是否修改 | **NO**，生成前后 Git 工作区均干净 |
| 全局 ROS 设置、Conda 与 environment.yml | 未修改；隔离检查中 Conda Python 找不到 xacro |
| 固化 mesh | 未复制；URDF 保留官方 package URI，纯运动学不加载 mesh |
| 模型结构 | joint1..joint7 共 7 个 revolute；无 Hand 活动关节、Gazebo world joint、ros2_control 或 *_sc geometry |

生成环境只存在脚本子进程；未构建 ROS package 或 ROS workspace。运行时仅使用固化 YAML
和 URDF，在独立 `/tmp` 布局、没有 ROS/ament/cache 环境变量的进程中实际加载和运行成功。
URDF 自动生成注释保留源码绝对路径，因此其他 checkout 路径上的文件字节哈希可能不同；
该注释不是运行依赖。完整来源见 `models/fr3/SOURCE.md` 和 `model_manifest.yaml`。

## 2. git status

Phase 1 文件未提交，Git identity 未配置，按用户要求记录：

```text
Phase 1 checkpoint commit skipped because Git identity is not configured.
```

未设置 Git identity、创建 commit、添加 remote 或 push；项目仍无提交。
因此 Git 将 Phase 1 和 Phase 2 文件统一显示为未跟踪；第 4 节使用任务开始前 SHA256 快照区分实际修改。

```text
?? .clang-format
?? .gitignore
?? CMakeLists.txt
?? README.md
?? apps/
?? benchmarks/
?? cmake/
?? config/
?? docs/
?? environment.yml
?? include/
?? models/
?? scripts/
?? src/
?? tests/
```

## 3. tree -L 4

实际命令 `tree -L 4 -I build`；tree 默认不显示 `.cache`、`.git` 等隐藏目录及 `.gitkeep`。

```text
.
├── CMakeLists.txt
├── README.md
├── apps
│   ├── dependency_smoke.cpp
│   └── fr3_model_info.cpp
├── benchmarks
│   └── benchmark_fr3_kinematics.cpp
├── cmake
├── config
│   ├── common
│   └── fr3
│       └── robot.yaml
├── docs
│   ├── architecture.md
│   ├── coordinate_conventions.md
│   ├── interfaces.md
│   ├── performance_budget.md
│   ├── phase1_acceptance.md
│   ├── phase2_acceptance.md
│   ├── phase2_robot_model.md
│   └── roadmap.md
├── environment.yml
├── include
│   └── arm_avoidance
│       ├── collision
│       │   └── collision_engine.hpp
│       ├── common
│       │   ├── math_utils.hpp
│       │   ├── timing.hpp
│       │   └── types.hpp
│       ├── config
│       │   ├── config_loader.hpp
│       │   └── robot_model_config.hpp
│       ├── model
│       │   ├── pinocchio_robot_model.hpp
│       │   └── robot_model.hpp
│       ├── safety
│       │   ├── cbf_constraint.hpp
│       │   └── safety_filter.hpp
│       └── solver
│           └── qp_solver.hpp
├── models
│   └── fr3
│       ├── README.md
│       ├── SOURCE.md
│       ├── generated
│       │   └── fr3.urdf
│       ├── model_manifest.yaml
│       └── upstream
│           ├── LICENSE
│           └── NOTICE
├── scripts
│   ├── build.sh
│   ├── clean.sh
│   ├── fetch_fr3_model.sh
│   └── test.sh
├── src
│   ├── collision
│   ├── config
│   │   └── config_loader.cpp
│   ├── model
│   │   └── pinocchio_robot_model.cpp
│   ├── safety
│   │   └── safety_filter.cpp
│   └── solver
└── tests
    ├── test_foundation.cpp
    ├── test_fr3_model_asset.cpp
    ├── test_fr3_robot_model.cpp
    └── test_types.cpp

27 directories, 43 files
```

## 4. 修改/新增文件

修改（相对本次恢复任务前的文件 SHA256 快照）：

- `CMakeLists.txt`
- `README.md`
- `docs/architecture.md`
- `docs/coordinate_conventions.md`
- `docs/interfaces.md`
- `docs/performance_budget.md`
- `docs/phase2_acceptance.md`
- `docs/roadmap.md`
- `include/arm_avoidance/common/types.hpp`
- `include/arm_avoidance/config/config_loader.hpp`
- `include/arm_avoidance/model/robot_model.hpp`
- `models/fr3/README.md`
- `scripts/fetch_fr3_model.sh`
- `src/config/config_loader.cpp`

新增：

- `apps/fr3_model_info.cpp`
- `benchmarks/benchmark_fr3_kinematics.cpp`
- `config/fr3/robot.yaml`
- `docs/phase2_robot_model.md`
- `include/arm_avoidance/common/math_utils.hpp`
- `include/arm_avoidance/config/robot_model_config.hpp`
- `include/arm_avoidance/model/pinocchio_robot_model.hpp`
- `models/fr3/SOURCE.md`
- `models/fr3/generated/fr3.urdf`
- `models/fr3/model_manifest.yaml`
- `models/fr3/upstream/LICENSE`
- `models/fr3/upstream/NOTICE`
- `src/model/pinocchio_robot_model.cpp`
- `tests/test_fr3_model_asset.cpp`
- `tests/test_fr3_robot_model.cpp`

`environment.yml`、原始 FCL dependency smoke、CollisionEngine、CBF、QP 与 SafetyFilter
文件均与基线 SHA256 一致。下载、日志、临时 prefix 均位于已忽略的 `.cache/`。

## 5. CMake/build 输出

Ubuntu 22.04 x86-64，Intel Core i7-12700H；Conda `arm_avoid`。
GCC/G++ 15.3.0、CMake 4.4.3、Ninja 1.13.2、Eigen 5.0.1、Pinocchio 4.1.0、yaml-cpp 0.8.0。
使用 RelWithDebInfo、C++17、Ninja；`-Wall -Wextra -Wpedantic`，编译器不加 `-Werror`。
实际清理并重建后运行测试和程序，构建环境清除 ROS/ament/额外 Python 与链接搜索路径变量：

```bash
./scripts/clean.sh
./scripts/build.sh
./scripts/test.sh
./build/apps/dependency_smoke
./build/apps/fr3_model_info config/fr3/robot.yaml
./build/apps/benchmark_fr3_kinematics
```

清理输出：

```text
Removing verified build directory: /home/zyh/Projects/arm_collision_avoidance/build
```

完整配置及构建输出：

```text
Project root: /home/zyh/Projects/arm_collision_avoidance
Conda prefix: /home/zyh/miniconda3/envs/arm_avoid
C compiler: /home/zyh/miniconda3/envs/arm_avoid/bin/gcc
C++ compiler: /home/zyh/miniconda3/envs/arm_avoid/bin/g++
CMake: /home/zyh/miniconda3/envs/arm_avoid/bin/cmake
Ninja: /home/zyh/miniconda3/envs/arm_avoid/bin/ninja
-- The CXX compiler identification is GNU 15.3.0
-- Detecting CXX compiler ABI info
-- Detecting CXX compiler ABI info - done
-- Check for working CXX compiler: /home/zyh/miniconda3/envs/arm_avoid/bin/g++ - skipped
-- Detecting CXX compile features
-- Detecting CXX compile features - done
-- CMAKE_C_COMPILER=/home/zyh/miniconda3/envs/arm_avoid/bin/gcc (recorded; project language is CXX)
-- CMAKE_CXX_COMPILER=/home/zyh/miniconda3/envs/arm_avoid/bin/g++
-- Looking for sdformat -- found version 16.1.0
-- Searching for dependencies of sdformat
-- Looking for dlfcn.h - found
-- Looking for libdl - found
-- Found DL: TRUE
-- Looking for gz-math -- found version 9.3.0
-- Searching for dependencies of gz-math
-- Looking for gz-utils -- found version 4.0.0
-- Searching for dependencies of gz-utils
-- Looking for gz-utils -- found version 4.0.0
-- Searching for dependencies of gz-utils
-- Searching for <gz-utils> component [cli]
-- Looking for gz-utils-cli -- found version 4.0.0
-- Searching for dependencies of gz-utils-cli
-- Found OpenMP_CXX: -fopenmp (found version "4.5")
-- Found OpenMP: TRUE (found version "4.5")
-- coal FOUND. coal at /home/zyh/miniconda3/envs/arm_avoid/lib/libcoal.so
-- Default C++ standard: 201703
-- Minimal C++ standard upgraded to 14
-- C++ standard sufficient: Minimal required 14, currently defined: 17
-- Minimal C++ standard upgraded to 17
-- C++ standard sufficient: Minimal required 17, currently defined: 17
-- Verified imported target: Eigen3::Eigen
-- Verified imported target: fcl
-- Verified imported target: pinocchio::pinocchio
-- Verified imported target: yaml-cpp::yaml-cpp
-- Verified imported target: OsqpEigen::OsqpEigen
-- Configuring done (0.7s)
-- Generating done (0.0s)
-- Build files have been written to: /home/zyh/Projects/arm_collision_avoidance/build
[1/18] Building CXX object CMakeFiles/arm_avoidance_core.dir/src/safety/safety_filter.cpp.o
[2/18] Building CXX object CMakeFiles/test_types.dir/tests/test_types.cpp.o
[3/18] Building CXX object CMakeFiles/benchmark_fr3_kinematics.dir/benchmarks/benchmark_fr3_kinematics.cpp.o
[4/18] Building CXX object CMakeFiles/fr3_model_info.dir/apps/fr3_model_info.cpp.o
[5/18] Building CXX object CMakeFiles/test_fr3_model_asset.dir/tests/test_fr3_model_asset.cpp.o
[6/18] Building CXX object CMakeFiles/arm_avoidance_core.dir/src/config/config_loader.cpp.o
[7/18] Building CXX object CMakeFiles/test_foundation.dir/tests/test_foundation.cpp.o
[8/18] Building CXX object CMakeFiles/test_fr3_robot_model.dir/tests/test_fr3_robot_model.cpp.o
[9/18] Building CXX object CMakeFiles/dependency_smoke.dir/apps/dependency_smoke.cpp.o
[10/18] Building CXX object CMakeFiles/arm_avoidance_core.dir/src/model/pinocchio_robot_model.cpp.o
[11/18] Linking CXX static library libarm_avoidance_core.a
[12/18] Linking CXX executable apps/dependency_smoke
[13/18] Linking CXX executable apps/test_types
[14/18] Linking CXX executable apps/test_foundation
[15/18] Linking CXX executable apps/fr3_model_info
[16/18] Linking CXX executable apps/benchmark_fr3_kinematics
[17/18] Linking CXX executable apps/test_fr3_robot_model
[18/18] Linking CXX executable apps/test_fr3_model_asset

CMake compiler cache (CXX is compiled; C is recorded only):
CMAKE_CXX_COMPILER:STRING=/home/zyh/miniconda3/envs/arm_avoid/bin/g++
CMAKE_C_COMPILER:UNINITIALIZED=/home/zyh/miniconda3/envs/arm_avoid/bin/gcc
```

已有 Pinocchio 聚合依赖发现 sdformat/gz/coal 并不表示本阶段使用仿真、几何或碰撞 API；
核心代码没有 ROS runtime 或 Gazebo 集成。CMake 仍保留 Phase 1 依赖 smoke 的 FCL/OsqpEigen 检查。

## 6. CTest 完整输出

```text
Test project /home/zyh/Projects/arm_collision_avoidance/build
    Start 1: types
1/5 Test #1: types ............................   Passed    0.01 sec
    Start 2: foundation
2/5 Test #2: foundation .......................   Passed    0.01 sec
    Start 3: dependency_smoke
3/5 Test #3: dependency_smoke .................   Passed    0.01 sec
    Start 4: fr3_robot_model
4/5 Test #4: fr3_robot_model ..................   Passed    0.01 sec
    Start 5: fr3_model_asset
5/5 Test #5: fr3_model_asset ..................   Passed    0.01 sec

100% tests passed out of 5

Total Test time (real) =   0.06 sec
```

5 项测试覆盖原基础层、依赖 smoke、FR3 模型运动学以及生成资产。测试不依赖 Release assert。

额外实际 dependency_smoke 输出：

```text
========================================
arm_collision_avoidance dependency smoke
========================================

Eigen             : OK
FCL               : OK
Pinocchio         : OK
yaml-cpp          : OK
OsqpEigen         : OK

FCL sphere distance
-------------------
expected           : 0.100000 m
actual             : 0.100000 m
nearest A          : [0.100000 0.000000 0.000000]
nearest B          : [0.200000 0.000000 0.000000]
normal B -> A      : [-1.000000  0.000000  0.000000]
nearest order      : A/B and reversed B/A verified

ALL CHECKS PASSED
```

## 7. fr3_model_info 完整输出

```text
========================================
FR3 Robot Model Information
========================================
URDF: /home/zyh/Projects/arm_collision_avoidance/models/fr3/generated/fr3.urdf
Model: fr3 / Arm3R
nq: 7
nv: 7
Joint list (position rad, velocity rad/s)
joint1  q_min=-2.900700000  q_max=2.900700000  velocity_limit=2.620000000
joint2  q_min=-1.836100000  q_max=1.836100000  velocity_limit=2.620000000
joint3  q_min=-2.900700000  q_max=2.900700000  velocity_limit=2.620000000
joint4  q_min=-3.077000000  q_max=-0.116900000  velocity_limit=2.620000000
joint5  q_min=-2.876300000  q_max=2.876300000  velocity_limit=5.260000000
joint6  q_min=0.439800000  q_max=4.621600000  velocity_limit=4.180000000
joint7  q_min=-3.050800000  q_max=3.050800000  velocity_limit=5.260000000
Reference test q: [ 0.000000000 -0.785398163  0.000000000 -2.356194490  0.000000000  1.570796327  0.785398163] rad
Reference q within limits: true
Zero q within limits: false
Base frame: link0 (exists)
Tip frame: link8 (exists)
Tip position world: [0.306890567 0.000000000 0.590282052] m
Tip quaternion (w,x,y,z): [-0.000000000 0.923879533 -0.382683432 -0.000000000]
Tip Jacobian: 6 x 7
Point in tip frame: [ 0.020000000 -0.010000000  0.030000000] m
Point Jacobian: 3 x 7
Single-cycle FK: 0.013437000 ms
Single-cycle Jacobian queries: 0.012220000 ms
Single-cycle FK + pose + both Jacobians: 0.025887000 ms
Key frames: link0 link1 link2 link3 link4 link5 link6 link7 link8
No collision, CBF, QP or control executed.
```

这里的单周期时间包含首次查询开销；第 13 节是预热后的独立统计，不应混用。

## 8. joint limits

这些值由 Pinocchio 读取官方固化 URDF，测试逐项对照官方期望值；后端没有 FR3 限位常量。

| Joint | q_min (rad) | q_max (rad) | velocity_limit (rad/s) |
| --- | ---: | ---: | ---: |
| joint1 | -2.9007 | 2.9007 | 2.62 |
| joint2 | -1.8361 | 1.8361 | 2.62 |
| joint3 | -2.9007 | 2.9007 | 2.62 |
| joint4 | -3.0770 | -0.1169 | 2.62 |
| joint5 | -2.8763 | 2.8763 | 5.26 |
| joint6 | 0.4398 | 4.6216 | 4.18 |
| joint7 | -3.0508 | 3.0508 | 5.26 |

## 9. zero-q 验证

`isWithinPositionLimits(q_zero)` 实测为 false。joint4：`0 > -0.1169`；
joint6：`0 < 0.4398`，两者均越界。
`reference_test_configuration` 实测合法，不将其称为 official home pose：

```text
[0, -0.7853981633974483, 0, -2.356194490192345,
 0, 1.5707963267948966, 0.7853981633974483] rad
```

## 10. frame list 中关键 frame

实际枚举并验证：`link0 link1 link2 link3 link4 link5 link6 link7 link8`。
base_frame=`link0`，tip_frame=`link8`。完整模型还含根 base、固定关节及加速度计附属 frame。
活动关节 joint1..joint7，实测 nq=7、nv=7。核心接口分别保存 nq/nv，不将两者相等或 7DOF 写死。

## 11. frame Jacobian finite difference

参考姿态、tip=`link8`，中心差分 epsilon=`1e-7` rad，逐列欧氏范数容差 `1e-6`。
解析 Jacobian 为 6×nv：上 3 行是 frame 原点 world 线速度，下 3 行是 world 角速度。
使用 Pinocchio LOCAL_WORLD_ALIGNED；编译时核对 LINEAR=0、ANGULAR=3。

原点线速度每列误差（joint1..joint7）：

```text
[7.296849691e-16 6.545596902e-10 7.946742183e-16 9.835383587e-10
 2.041671791e-16 7.072769649e-11 0.000000000e+00]
最大误差：9.835383587e-10；PASS
```

额外 world 角速度校验每列误差：

```text
[9.853543537e-10 9.451712985e-10 2.033317963e-11 1.815127184e-09
 1.554714638e-15 5.838658446e-10 1.181615916e-09]
最大误差：1.815127184e-09；PASS
```

## 12. point Jacobian finite difference

局部固定点 `[0.02,-0.01,0.03]` m，world 点为 `p_frame + R_frame * point_in_frame`。
解析式 `J_point = J_linear - skew(R_frame * point_in_frame) * J_angular`，返回 3×nv。
使用同一中心差分 epsilon 和容差，每列误差：

```text
[8.680525235e-11 6.431804354e-10 2.000123665e-10 1.529091007e-09
 1.916160192e-10 6.391080765e-11 9.195782294e-11]
最大误差：1.529091007e-09；PASS
```

还对中间 link3 验证，确保非祖先关节列清零、不同 frame 查询后缓存不遗留旧值。
全部数值与异常契约检查原始输出：

```text
Official joint position/velocity limits: PASS
Zero q: invalid; joint4: 0 > -0.1169; joint6: 0 < 0.4398
FD frame: link8, epsilon=1.000000000e-07, tolerance=1.000000000e-06
Frame linear column errors: [7.296849691e-16 6.545596902e-10 7.946742183e-16 9.835383587e-10 2.041671791e-16 7.072769649e-11 0.000000000e+00]
Frame linear max error: 9.835383587e-10
Point column errors: [8.680525235e-11 6.431804354e-10 2.000123665e-10 1.529091007e-09 1.916160192e-10 6.391080765e-11 9.195782294e-11]
Point max error: 1.529091007e-09
Frame angular column errors: [9.853543537e-10 9.451712985e-10 2.033317963e-11 1.815127184e-09 1.554714638e-15 5.838658446e-10 1.181615916e-09]
Frame angular max error: 1.815127184e-09
FD frame: link3, epsilon=1.000000000e-07, tolerance=1.000000000e-06
Frame linear column errors: [4.010479640e-16 3.007941621e-10 0.000000000e+00 0.000000000e+00 0.000000000e+00 0.000000000e+00 0.000000000e+00]
Frame linear max error: 3.007941621e-10
Point column errors: [5.358014414e-12 5.792749662e-10 3.673829436e-10 0.000000000e+00 0.000000000e+00 0.000000000e+00 0.000000000e+00]
Point max error: 5.792749662e-10
Frame angular column errors: [1.557899056e-15 3.965696660e-10 1.495067505e-15 0.000000000e+00 0.000000000e+00 0.000000000e+00 0.000000000e+00]
Frame angular max error: 3.965696660e-10
Reference q legal; nq=7 nv=7; FK finite; frame=6x7 point=3x7
skew, exception contracts, cache lifecycle, intermediate link: PASS
FR3 ROBOT MODEL CHECKS PASSED
```

## 13. benchmark

Intel Core i7-12700H **x86-64 开发机**，单线程；每组预热 1000 次、采样 10000 次。
复用 Model/Data、输出 Jacobian 和样本存储；初始化、排序不计入计时，查询验证/名称查找计入。
单位全部为 ms，百分位使用最近秩。

| 测量 | average | p95 | p99 |
| --- | ---: | ---: | ---: |
| FK | 0.000661750 | 0.000691000 | 0.000711000 |
| FK + frame pose | 0.000744296 | 0.000766000 | 0.000785000 |
| FK + Jacobian | 0.000977885 | 0.001015000 | 0.001030000 |
| FK + point Jacobian | 0.001023473 | 0.001055000 | 0.001097000 |

含 min/max/p50 的完整输出：

```text
FR3 Kinematics Benchmark
Platform: x86-64 development machine; NOT RK3588 results
Threads: 1; warmup: 1000 per case; samples: 10000 per case
Units: ms; preallocated Jacobian outputs; initialization excluded
FK average=0.000661750 min=0.000639000 max=0.005880000 p50=0.000653000 p95=0.000691000 p99=0.000711000 ms
FK + frame pose average=0.000744296 min=0.000722000 max=0.003531000 p50=0.000737000 p95=0.000766000 p99=0.000785000 ms
FK + Jacobian average=0.000977885 min=0.000911000 max=0.003158000 p50=0.000968000 p95=0.001015000 p99=0.001030000 ms
FK + point Jacobian average=0.001023473 min=0.000959000 max=0.007696000 p50=0.001020000 p95=0.001055000 p99=0.001097000 ms
Checksum: 42729.788473337
No hard-real-time or ARM64 performance claim.
```

这些不是 RK3588 结果，也不证明完整避障链耗时或硬实时保证。按值矩阵接口会分配，
benchmark 使用预分配重载；尚未声称 Pinocchio 内部完全零分配。

## 14. compiler/CMake warnings

- 最终干净构建 compiler warnings：**0**。
- 最终 CMake warnings：**0**。
- clang-format 检查和全部 shell 脚本 bash 语法检查：通过。
- 最终 compile_commands：C++17、Wall/Wextra/Wpedantic，无 Werror、无 `/opt/ros` 搜索路径。
- 官方模型生成器输出两次 `--no-ee` 将移除的提示，原样保留；这是离线工具提示，不是 CMake/compiler warning。
- apt update 的现有 trusted.gpg legacy 提示与核心构建无关，未改系统密钥配置。

边界及可迁移运行检查：

```text
environment.yml unchanged: PASS
Collision/CBF/QP/SafetyFilter and original FCL smoke unchanged: PASS
Official source SHA and clean status: PASS
Generated URDF regular file: PASS
Public RobotModel has no Pinocchio types: PASS
All C++ file-level Doxygen headers: PASS
Generator has no hardcoded home directory: PASS
No project Git remotes: PASS
Standalone YAML + URDF relocation from /tmp: PASS
Runtime without ROS, ament or cache: PASS
No ROS/Python/CUDA/missing runtime libraries: PASS
Compiler flags C++17, Wall/Wextra/Wpedantic, no Werror: PASS
Conda xacro present: False
```

运行时链接实际检查未发现 `/opt/ros`、librcl、ament、Python/CUDA 或 missing libraries；
这不等同于移除 Conda Pinocchio 自带的 sdformat/gz/coal 传递库。

## 15. 当前实现了什么

- 官方固定 Arm3R 源码获取、离线生成和验证，固化 URDF、manifest、来源与版权文件。
- 机器人无关 RobotModel 接口与 Pimpl PinocchioRobotModel；公共 API 不暴露 Pinocchio 类型。
- Pose3d、skew、RobotModelConfig 与按 YAML 目录解析 URDF 路径。
- 独立初始化/实时查询阶段、Model/Data/frame 缓存、位置与速度限位、FK、world pose。
- world frame Jacobian 与任意局部固定点的 world 平移 Jacobian，提供预分配输出重载。
- 维度、有限性、初始化、首次 FK、frame 名称、输出尺寸与重加载失败/成功的明确异常契约。
- 零 q 非法与参考 q 合法校验；link8/link3 的线速度、角速度、点 Jacobian 有限差分验证。
- fr3_model_info、串行 benchmark、5 项 CTest，以及脱离 ROS/缓存的实际运行验证。
- README、架构、接口、坐标、性能预算、路线和本验收记录；roadmap 按要求 Phase 0/1 DONE、Phase 2 CURRENT。

## 16. 当前明确没有实现什么

未进入 Phase 3；未创建机器人 FCL CollisionObject、broad-phase、GeometryModel，未加载 mesh，
未实现自碰撞/环境碰撞、*_sc 几何、CBF、QP、安全速度生成、ROS2 runtime、Gazebo/RViz 集成、
真机控制、双臂、人形机器人或 RK3588 部署。Phase 1 的 FCL 几何 smoke 仍只是依赖检查。
SafetyFilter 保持未就绪及明确未实现异常，不能输出可用于机器人控制的安全指令。

未实现浮动基座模型选择、共享对象并发调用、硬实时调度或全路径内存分配保证。
没有创建远程仓库、commit 或 push。完成 Phase 2 后停止。

全部原始执行记录保存在 `.cache/phase2-validation/`，该目录不提交。
