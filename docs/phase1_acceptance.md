# Phase 1 验收报告

日期：2026-09-11。路径：`/home/zyh/Projects/arm_collision_avoidance`。

本报告来自实际命令输出。仅完成 Phase 1，未进入 FR3/Phase 2。

## A. 环境

依次为 CONDA_PREFIX、which gcc、gcc 首行版本、which g++、g++ 首行版本、Python、CMake、Ninja。

```text
/home/zyh/miniconda3/envs/arm_avoid
/home/zyh/miniconda3/envs/arm_avoid/bin/gcc
gcc (conda-forge gcc 15.3.0-4) 15.3.0
/home/zyh/miniconda3/envs/arm_avoid/bin/g++
g++ (conda-forge gcc 15.3.0-4) 15.3.0
Python 3.11.16
cmake version 4.4.3
1.13.2
```

## B. 工程结构

实际 `tree -L 4` 输出如下；该命令默认不显示点文件。系统原来没有 tree，
本次仅将 Ubuntu tree 2.0.2 包解到临时目录用于展示，没有安装系统软件或改变 Conda 依赖。

```text
.
├── CMakeLists.txt
├── README.md
├── apps
│   └── dependency_smoke.cpp
├── benchmarks
├── build
│   ├── CMakeCache.txt
│   ├── CMakeFiles
│   │   ├── 4.4.3
│   │   │   ├── CMakeCXXCompiler.cmake
│   │   │   ├── CMakeDetermineCompilerABI_CXX.bin
│   │   │   ├── CMakeSystem.cmake
│   │   │   └── CompilerIdCXX
│   │   ├── CMakeConfigureLog.yaml
│   │   ├── CMakeScratch
│   │   ├── CMakeTmp
│   │   ├── CTestScript.cmake
│   │   ├── FindOpenMP
│   │   │   └── ompver_CXX.bin
│   │   ├── InstallScripts.json
│   │   ├── TargetDirectories.txt
│   │   ├── arm_avoidance_core.dir
│   │   │   └── src
│   │   ├── cmake.check_cache
│   │   ├── dependency_smoke.dir
│   │   │   └── apps
│   │   ├── pkgRedirects
│   │   ├── rules.ninja
│   │   ├── test_foundation.dir
│   │   │   └── tests
│   │   └── test_types.dir
│   │       └── tests
│   ├── CTestTestfile.cmake
│   ├── DartConfiguration.tcl
│   ├── Testing
│   │   └── Temporary
│   │       ├── CTestCostData.txt
│   │       └── LastTest.log
│   ├── apps
│   │   ├── dependency_smoke
│   │   ├── test_foundation
│   │   └── test_types
│   ├── build.ninja
│   ├── cmake
│   │   └── tmp-cxx-standard.cpp
│   ├── cmake_install.cmake
│   ├── compile_commands.json
│   └── libarm_avoidance_core.a
├── cmake
├── config
│   ├── common
│   └── fr3
├── docs
│   ├── architecture.md
│   ├── coordinate_conventions.md
│   ├── interfaces.md
│   ├── performance_budget.md
│   ├── phase1_acceptance.md
│   └── roadmap.md
├── environment.yml
├── include
│   └── arm_avoidance
│       ├── collision
│       │   └── collision_engine.hpp
│       ├── common
│       │   ├── timing.hpp
│       │   └── types.hpp
│       ├── config
│       │   └── config_loader.hpp
│       ├── model
│       │   └── robot_model.hpp
│       ├── safety
│       │   ├── cbf_constraint.hpp
│       │   └── safety_filter.hpp
│       └── solver
│           └── qp_solver.hpp
├── models
│   └── fr3
│       └── README.md
├── scripts
│   ├── build.sh
│   ├── clean.sh
│   └── test.sh
├── src
│   ├── collision
│   ├── config
│   │   └── config_loader.cpp
│   ├── model
│   ├── safety
│   │   └── safety_filter.cpp
│   └── solver
└── tests
    ├── test_foundation.cpp
    └── test_types.cpp

45 directories, 49 files
```

## C. Git

已执行本地 `git init`；未提交、未添加远程仓库、未 push。`git status --short`：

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

## D. CMake configure

完整最终 configure 输出及工具路径：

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
```

CMake project 只启用 CXX。C compiler 由脚本显式传入并记录，C++ compiler 执行真实编译与 ABI 检测。

## E. Imported targets

| 依赖 | 实际使用的 target |
| --- | --- |
| Eigen | `Eigen3::Eigen` |
| FCL | `fcl` |
| Pinocchio | `pinocchio::pinocchio` |
| yaml-cpp | `yaml-cpp::yaml-cpp` |
| OsqpEigen | `OsqpEigen::OsqpEigen` |

以上名称在当前 Conda 的 *Targets.cmake 中逐项核对。核心只实际链接 Eigen/yaml-cpp；全部五项由 smoke 链接验证。

## F. 完整 build 输出

由 `./scripts/clean.sh` 清理后执行 `./scripts/build.sh`，不是仅报告 no work to do。

```text
[1/9] Building CXX object CMakeFiles/arm_avoidance_core.dir/src/config/config_loader.cpp.o
[2/9] Building CXX object CMakeFiles/arm_avoidance_core.dir/src/safety/safety_filter.cpp.o
[3/9] Linking CXX static library libarm_avoidance_core.a
[4/9] Building CXX object CMakeFiles/test_types.dir/tests/test_types.cpp.o
[5/9] Linking CXX executable apps/test_types
[6/9] Building CXX object CMakeFiles/test_foundation.dir/tests/test_foundation.cpp.o
[7/9] Linking CXX executable apps/test_foundation
[8/9] Building CXX object CMakeFiles/dependency_smoke.dir/apps/dependency_smoke.cpp.o
[9/9] Linking CXX executable apps/dependency_smoke

CMake compiler cache (CXX is compiled; C is recorded only):
CMAKE_CXX_COMPILER:STRING=/home/zyh/miniconda3/envs/arm_avoid/bin/g++
CMAKE_C_COMPILER:UNINITIALIZED=/home/zyh/miniconda3/envs/arm_avoid/bin/gcc
```

## G. 完整 CTest 输出

`./scripts/test.sh` 与下列直接命令都通过。`ctest --test-dir build --output-on-failure`：

```text
Test project /home/zyh/Projects/arm_collision_avoidance/build
    Start 1: types
1/3 Test #1: types ............................   Passed    0.00 sec
    Start 2: foundation
2/3 Test #2: foundation .......................   Passed    0.00 sec
    Start 3: dependency_smoke
3/3 Test #3: dependency_smoke .................   Passed    0.02 sec

100% tests passed out of 3

Total Test time (real) =   0.02 sec
```

## H. 完整 smoke 输出

`./build/apps/dependency_smoke`：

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

## I. Warning 与版本适配

最终干净构建的 compiler warnings：**0 条**。最终 CMake warnings：**0 条**。

首次配置遇到 2 条 CMP0167 提示，来自 Pinocchio/coal 间接查找 Boost。确认当前环境
提供 BoostConfig.cmake 后，设置 `CMAKE_FIND_PACKAGE_PREFER_CONFIG=TRUE` 使用 Config 查找；
未使用 `-Wno-*` 或修改安装目录。Pinocchio 4.1 使用新头文件 `<pinocchio/multibody.hpp>`，
没有沿用旧路径。编译选项实际包含 `-std=c++17 -Wall -Wextra -Wpedantic`，没有 `-Werror`。

没有新增另一套算法依赖，没有 apt/pip 替换、降级或手写依赖 include/lib 路径。
现有 Pinocchio 聚合包的 SDFormat/gz/coal 传递查找保留原样；未实现 Gazebo 集成，核心未链接这些后端。

## J. 本阶段创建的源码、脚本、文档与配置

列表包含点文件和空目录占位，不含忽略的 build/.cache/.git 生成内容：

```text
.clang-format
.gitignore
CMakeLists.txt
README.md
apps/dependency_smoke.cpp
benchmarks/.gitkeep
cmake/.gitkeep
config/common/.gitkeep
config/fr3/.gitkeep
docs/architecture.md
docs/coordinate_conventions.md
docs/interfaces.md
docs/performance_budget.md
docs/phase1_acceptance.md
docs/roadmap.md
environment.yml
include/arm_avoidance/collision/collision_engine.hpp
include/arm_avoidance/common/timing.hpp
include/arm_avoidance/common/types.hpp
include/arm_avoidance/config/config_loader.hpp
include/arm_avoidance/model/robot_model.hpp
include/arm_avoidance/safety/cbf_constraint.hpp
include/arm_avoidance/safety/safety_filter.hpp
include/arm_avoidance/solver/qp_solver.hpp
models/fr3/README.md
scripts/build.sh
scripts/clean.sh
scripts/test.sh
src/collision/.gitkeep
src/config/config_loader.cpp
src/model/.gitkeep
src/safety/safety_filter.cpp
src/solver/.gitkeep
tests/test_foundation.cpp
tests/test_types.cpp
```

## K. 设计与附加验证

已实现动态维度数据契约、world/B -> A 方向约定、Stopwatch、YAML 文件/内存解析、
模块抽象接口、明确不可执行的 SafetyFilter、独立静态核心库、构建与清理脚本、测试及中文文档。

未实现任何 FR3 模型、FK/Jacobian、机器人 FCL 世界、CBF 构造、避障 QP、仿真、
ROS2/Gazebo、真机、双臂、Drake、C-IRIS 或 RK3588 部署。OsqpEigen 仅构造 Solver，未构建 QP。
`SafetyFilter::step()` 抛 logic_error，不生成伪 safe command。性能预算均为目标，未宣称达标。

附加脚本与文档检查：

```text
build.sh without CONDA_PREFIX: correctly rejected
clean.sh symlink build path: rejected; external sentinel preserved
clean.sh normal build path from another cwd: removed only verified build
clean.sh missing project marker: correctly rejected
Every project .hpp/.cpp starts with required Chinese Doxygen file documentation
```

核心链接测试程序和 smoke 的运行时依赖检查通过：无缺失库、Python、CUDA、ROS 或 Gazebo runtime。
本机没有进行 ARM64 benchmark。源码 clang-format 检查与脚本 bash 语法检查通过。

实际链接记录：

```text
test_foundation
	linux-vdso.so.1 (0x00007ffda91f4000)
	libyaml-cpp.so.0.8 => /home/zyh/miniconda3/envs/arm_avoid/lib/libyaml-cpp.so.0.8 (0x000078b46983b000)
	libstdc++.so.6 => /home/zyh/miniconda3/envs/arm_avoid/lib/libstdc++.so.6 (0x000078b469400000)
	libm.so.6 => /lib/x86_64-linux-gnu/libm.so.6 (0x000078b469733000)
	libgcc_s.so.1 => /home/zyh/miniconda3/envs/arm_avoid/lib/libgcc_s.so.1 (0x000078b469705000)
	libc.so.6 => /lib/x86_64-linux-gnu/libc.so.6 (0x000078b469000000)
	libdl.so.2 => /lib/x86_64-linux-gnu/libdl.so.2 (0x000078b4696fe000)
	/lib64/ld-linux-x86-64.so.2 (0x000078b4698cf000)

dependency_smoke
	linux-vdso.so.1 (0x00007ffff3dca000)
	libfcl.so.0.7 => /home/zyh/miniconda3/envs/arm_avoid/lib/libfcl.so.0.7 (0x000070e94b000000)
	libyaml-cpp.so.0.8 => /home/zyh/miniconda3/envs/arm_avoid/lib/libyaml-cpp.so.0.8 (0x000070e94b839000)
	libOsqpEigen.so => /home/zyh/miniconda3/envs/arm_avoid/lib/libOsqpEigen.so (0x000070e94b82d000)
	libccd.so.2 => /home/zyh/miniconda3/envs/arm_avoid/lib/libccd.so.2 (0x000070e94b821000)
	libpinocchio_parsers.so.4.1.0 => /home/zyh/miniconda3/envs/arm_avoid/lib/libpinocchio_parsers.so.4.1.0 (0x000070e94aeee000)
	liburdfdom_sensor.so.6 => /home/zyh/miniconda3/envs/arm_avoid/lib/liburdfdom_sensor.so.6 (0x000070e94b815000)
	liburdfdom_model.so.6 => /home/zyh/miniconda3/envs/arm_avoid/lib/liburdfdom_model.so.6 (0x000070e94b7ec000)
	liburdfdom_world.so.6 => /home/zyh/miniconda3/envs/arm_avoid/lib/liburdfdom_world.so.6 (0x000070e94b7c3000)
	libsdformat.so.16 => /home/zyh/miniconda3/envs/arm_avoid/lib/libsdformat.so.16 (0x000070e94aa00000)
	libgz-math.so.9 => /home/zyh/miniconda3/envs/arm_avoid/lib/libgz-math.so.9 (0x000070e94ae86000)
	libgz-utils.so.4 => /home/zyh/miniconda3/envs/arm_avoid/lib/libgz-utils.so.4 (0x000070e94b7b8000)
	libpinocchio_collision.so.4.1.0 => /home/zyh/miniconda3/envs/arm_avoid/lib/libpinocchio_collision.so.4.1.0 (0x000070e94b7ae000)
	libcoal.so.3.0.4 => /home/zyh/miniconda3/envs/arm_avoid/lib/libcoal.so.3.0.4 (0x000070e94a200000)
	liboctomap.so.1.10 => /home/zyh/miniconda3/envs/arm_avoid/lib/liboctomap.so.1.10 (0x000070e94ae1c000)
	liboctomath.so.1.10 => /home/zyh/miniconda3/envs/arm_avoid/lib/liboctomath.so.1.10 (0x000070e94b7a6000)
	libboost_filesystem.so.1.90.0 => /home/zyh/miniconda3/envs/arm_avoid/lib/libboost_filesystem.so.1.90.0 (0x000070e94adef000)
	libgomp.so.1 => /home/zyh/miniconda3/envs/arm_avoid/lib/libgomp.so.1 (0x000070e94a9a5000)
	libpinocchio_extra.so.4.1.0 => /home/zyh/miniconda3/envs/arm_avoid/lib/libpinocchio_extra.so.4.1.0 (0x000070e94add2000)
	libpinocchio_default.so.4.1.0 => /home/zyh/miniconda3/envs/arm_avoid/lib/libpinocchio_default.so.4.1.0 (0x000070e949a00000)
	libboost_serialization.so.1.90.0 => /home/zyh/miniconda3/envs/arm_avoid/lib/libboost_serialization.so.1.90.0 (0x000070e94a95d000)
	libqhull_r.so.8.0 => /home/zyh/miniconda3/envs/arm_avoid/lib/libqhull_r.so.8.0 (0x000070e94a8e1000)
	libosqp.so => /home/zyh/miniconda3/envs/arm_avoid/lib/libosqp.so (0x000070e94adb1000)
	libstdc++.so.6 => /home/zyh/miniconda3/envs/arm_avoid/lib/libstdc++.so.6 (0x000070e949600000)
	libm.so.6 => /lib/x86_64-linux-gnu/libm.so.6 (0x000070e94a119000)
	libgcc_s.so.1 => /home/zyh/miniconda3/envs/arm_avoid/lib/libgcc_s.so.1 (0x000070e94a892000)
	libc.so.6 => /lib/x86_64-linux-gnu/libc.so.6 (0x000070e949200000)
	libconsole_bridge.so.1.0 => /home/zyh/miniconda3/envs/arm_avoid/lib/libconsole_bridge.so.1.0 (0x000070e94adab000)
	libtinyxml2.so.11 => /home/zyh/miniconda3/envs/arm_avoid/lib/libtinyxml2.so.11 (0x000070e94a0fe000)
	libdl.so.2 => /lib/x86_64-linux-gnu/libdl.so.2 (0x000070e94ada6000)
	libassimp.so.6 => /home/zyh/miniconda3/envs/arm_avoid/lib/libassimp.so.6 (0x000070e948600000)
	librt.so.1 => /lib/x86_64-linux-gnu/librt.so.1 (0x000070e94ada1000)
	libpthread.so.0 => /lib/x86_64-linux-gnu/libpthread.so.0 (0x000070e94ad9c000)
	libqdldl.so => /home/zyh/miniconda3/envs/arm_avoid/lib/libqdldl.so (0x000070e94a88d000)
	/lib64/ld-linux-x86-64.so.2 (0x000070e94b8d0000)
	libz.so.1 => /home/zyh/miniconda3/envs/arm_avoid/lib/./libz.so.1 (0x000070e9499e5000)
```

原始命令日志保存在 `.cache/phase1-validation/`（Git 忽略），报告保存在 `docs/`。

验收到此结束，停止于 Phase 1。
