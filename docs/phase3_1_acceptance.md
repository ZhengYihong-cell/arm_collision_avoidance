# Phase 3.1 验收：官方 SRDF 自碰撞 pair 语义修正

日期：2026-09-11。项目：`/home/zyh/Projects/arm_collision_avoidance`。
**验收通过，停止在 Phase 3.1，不进入 Phase 4。**

修正前仅过滤 same-owner 和直接邻接 link，没有使用官方 SRDF，属于不完整模型语义。
旧 reference link1/link3 collision 与 500/500 collision 不能解释成官方模型真实自碰撞结果。
本次只修正 pair semantics，保持官方 coarse geometry、0.03 m 膨胀和 reference q 不变。

## 1. generated fr3.srdf SHA256

- 官方仓库：https://github.com/frankarobotics/franka_description.git
- tag：`2.9.0`；完整 commit：`7aeeddc449edf8d62b594f9e36a81da53e7796f9`。
- 型号：`fr3 / Arm3R`，无 end-effector、无 prefix。
- 官方命令：`/usr/bin/python3 scripts/create_urdf.py --no-ee --no-prefix --with-sc fr3`。
- 现有入口 `scripts/fetch_fr3_model.sh --with-sc` 实际运行成功，官方源码无修改。
- 同次生成的 `urdfs/fr3.srdf` 原样复制到 `models/fr3/generated/fr3.srdf`，非 symlink。
- SHA256：`63bc99235724ee234a591b21b70faf0650fbb59c9d631b34ef0fde25f8465f9a`。
- 两个 manifest 均记录 generated_srdf、srdf_sha256、self_collision_semantics=official_generated_srdf。

新提取器使用 Python 标准库 ElementTree，只读取 SRDF 的 disable_collisions，不读取碰撞
结果或猜测几何相邻性。输出完整 pair/reason 与 source；从 /tmp 重复提取也得到一致集合。
系统 xacro/ament/Python 仍为离线生成工具，没有修改 Conda/environment.yml 或添加 ROS runtime。

## 2. 官方 disable_collisions 总数

**23 条**。完整 SRDF 和 YAML 保留所有记录，包括当前没有 primitive 的 link8。
canonical pair 为 min(linkA,linkB)、max(linkA,linkB)，原始 reason 大小写保留。

## 3. Runtime relevant disabled pair 数

**20 对**。两端均在实际 primitive owners=link0..link7 中时生效。
涉及 link8 的 3 对不生效但不报错，也未从配置中删除。同 owner 自动排除不计入这 20 对。
28 个不同 owner 组合中仍有 **8 个 enabled owner pairs**，并由实际大阈值查询验证可出现。

## 4. 完整 pair 表及 reason

| link A | link B | 官方 reason | runtime 生效 |
| --- | --- | --- | --- |
| link0 | link1 | Adjacent | 是 |
| link0 | link2 | Never | 是 |
| link0 | link3 | Never | 是 |
| link0 | link4 | Never | 是 |
| link1 | link2 | Adjacent | 是 |
| link1 | link3 | Never | 是 |
| link1 | link4 | Never | 是 |
| link2 | link3 | Adjacent | 是 |
| link2 | link4 | Never | 是 |
| link2 | link6 | Never | 是 |
| link3 | link4 | Adjacent | 是 |
| link3 | link5 | Never | 是 |
| link3 | link6 | Never | 是 |
| link3 | link7 | Never | 是 |
| link4 | link5 | Adjacent | 是 |
| link4 | link6 | Never | 是 |
| link4 | link7 | Never | 是 |
| link4 | link8 | Never | 否：link8 无 primitive |
| link5 | link6 | Adjacent | 是 |
| link5 | link7 | Never | 是 |
| link6 | link7 | Adjacent | 是 |
| link6 | link8 | Default | 否：link8 无 primitive |
| link7 | link8 | Adjacent | 否：link8 无 primitive |

明确测试 link1/link3、link3/link5、link5/link7 双向 disabled；link0/link5、link1/link7
为官方未禁用的非相邻 pair，双向 enabled。没有根据 reference q 或随机结果添加 ignore 项。

## 5. collision_pairs.yaml vs SRDF

**完整集合 mismatch=0，runtime relevant 集合 mismatch=0，reason mismatch=0。**
两条独立路径：Python ElementTree 离线提取 → YAML；C++ TinyXML2 直接解析原始 generated
SRDF，再与 yaml-cpp 生产加载器读取的配置比较。测试不是同一 parser 与自身比较。
还对实际 engine 的大阈值结果确认没有官方 disabled pair，并覆盖全部 enabled owner pairs。
TinyXML2 只链接测试，核心不读取 SRDF，srdf_path 仅用于来源展示。

完整语义检查输出：

```text
Official disable_collisions=23 runtime relevant=20 enabled owner pairs=8
Full / relevant YAML vs TinyXML2 SRDF: mismatches=0
link0 / link1 / Adjacent / effective=1
link0 / link2 / Never / effective=1
link0 / link3 / Never / effective=1
link0 / link4 / Never / effective=1
link1 / link2 / Adjacent / effective=1
link1 / link3 / Never / effective=1
link1 / link4 / Never / effective=1
link2 / link3 / Adjacent / effective=1
link2 / link4 / Never / effective=1
link2 / link6 / Never / effective=1
link3 / link4 / Adjacent / effective=1
link3 / link5 / Never / effective=1
link3 / link6 / Never / effective=1
link3 / link7 / Never / effective=1
link4 / link5 / Adjacent / effective=1
link4 / link6 / Never / effective=1
link4 / link7 / Never / effective=1
link4 / link8 / Never / effective=0
link5 / link6 / Adjacent / effective=1
link5 / link7 / Never / effective=1
link6 / link7 / Adjacent / effective=1
link6 / link8 / Default / effective=0
link7 / link8 / Adjacent / effective=0
Reference closest enabled pair:
distance_m=0.184282052304 pair=link2_sc_cylinder_0 / link5_sc_cylinder_0 owners=link2 / link5
nearest_A=-2.09580127043e-07  5.91498931536e-08              0.423
nearest_B=-2.09581665678e-07  5.91500298968e-08     0.607282052303
normal_B_to_A= 8.34935107986e-12 -7.42031933825e-13                 -1 normal_valid=1 nearest_points_valid=1 collision=0 penetration_m=0
Key disabled/enabled pairs, absent link8 primitives, runtime filtering: PASS
```

## 6. Reference q

- collision：**false**。
- minimum self distance：**0.184282052304 m**。
- closest enabled owner pair：**link2 / link5**。
- primitive IDs：`link2_sc_cylinder_0 / link5_sc_cylinder_0`。
- penetration_depth_m：0。
- nearest_points_valid / normal_valid：true / true。
- 原 link1/link3 是官方 Never pair，不再参与合法查询。

最近点和 B -> A 法向详见第 5 节真实输出。本次参考姿态未发生官方 enabled pair 碰撞，
所以无需触发停止条件。以后若出现此情况，必须输出 pair/深度后停止分析，不自动屏蔽。

## 7. Random 500

固定 seed=20260911，按 RobotModel 真实限位并保留 1e-7 rad 边界 margin 采样：

| 查询 | 无碰撞 configurations | 碰撞 configurations |
| --- | ---: | ---: |
| Self | **460** | **40** |
| Environment（3 个确定性障碍物） | 391 | 109 |

完整正式 30 primitive 模型实际包含 **460 个正 self-distance 样本**；没有靠几何子集代替。
这里的 safe count 仅指当前官方 coarse+SRDF 模型下无自碰撞，不是硬件控制安全证明。

## 8. 是否扩展到 2000

**未扩展，不需要**：500 个样本已经有正距离样本。
测试保留条件性扩展逻辑：若前 500 全部 collision，继续同 seed 序列到 2000，并输出 owner
统计；若仍无正距离则失败/停止，不修改 geometry 或禁用表。

## 9. Broad-phase vs brute-force

完整模型 **500 q**，DynamicAABBTree vs filtered N² oracle：

- Self / environment / combined minimum mismatch：**0**。
- 最大距离误差：**0 m**（容差 1e-7 m）。
- 最近 pair identity mismatch：**0**，允许同最小距离 tie，但返回 pair 必须也达到该距离。
- 穷举遍历仍只存在测试 helper，正式 engine 不调用 N² oracle。


```text
Full-model collision primitive-pair occurrences link0/link5=26
Full-model collision primitive-pair occurrences link0/link6=51
Full-model collision primitive-pair occurrences link0/link7=61
Full-model collision primitive-pair occurrences link1/link5=42
Full-model collision primitive-pair occurrences link1/link6=52
Full-model collision primitive-pair occurrences link1/link7=83
Full-model collision primitive-pair occurrences link2/link5=40
Full-model collision primitive-pair occurrences link2/link7=47
seed=20260911 configurations=500
Self safe=460 collision=40
Environment safe=391 collision=109
Minimum distance / identity (ties allowed): mismatches=0 max_error=0
Active thresholds 0 and 0.10: mismatches=0 total_returned_pairs=5555
Broad-phase vs brute-force PASS
First 500: self safe=460 collision=40 environment safe=391 collision=109
Full official model positive self-distance samples=460
```

## 10. Active set

activation thresholds **0 和 0.10 m** 的完整 pair 集合：**mismatch=0**。
覆盖 self+environment，验证不漏、不多、不重复，检查 distance 与 collision 标志一致。
500 个姿态两阈值累计返回 5555 个 pair；这不是不同 owner pair 的数量。

## 11. 新 benchmark

Ubuntu 22.04 x86-64 / Intel Core i7-12700H；GCC/G++15.3.0、FCL0.7.0、Pinocchio4.1.0。
单线程，每项/模式预热1000、测量10000，30 robot primitives 与3 environment primitives。
reference 和 seed=20260911 的固定256姿态序列分别测量；benchmark 代码与上阶段相同。

| 模式 | 项目 | average ms | p95 ms | p99 ms | max ms |
| --- | --- | ---: | ---: | ---: | ---: |
| reference | update | 0.005647926 | 0.006062000 | 0.006326000 | 0.012436000 |
| reference | self_min | 0.033597523 | 0.035035000 | 0.037202000 | 0.205768000 |
| reference | environment_min | 0.002959475 | 0.003034000 | 0.003136000 | 0.009117000 |
| reference | update+self | 0.039385235 | 0.041070000 | 0.043515000 | 0.047914000 |
| reference | update+self+environment | 0.042500330 | 0.044354000 | 0.047637000 | 0.055900000 |
| reference | active(.10) | 0.020033215 | 0.020761000 | 0.022534000 | 0.029608000 |
| random | update | 0.006240561 | 0.006823000 | 0.007387000 | 0.012892000 |
| random | self_min | 0.047066848 | 0.075475000 | 0.085030000 | 0.295539000 |
| random | environment_min | 0.012190861 | 0.020630000 | 0.024079000 | 0.030381000 |
| random | update+self | 0.052888816 | 0.080895000 | 0.090366000 | 0.102862000 |
| random | update+self+environment | 0.065970084 | 0.093963000 | 0.102447000 | 0.126562000 |
| random | active(.10) | 0.046793339 | 0.105456000 | 0.141369000 | 0.437192000 |

reference active(.10) 为 0 对；random 平均7.8427、最大106对。
官方 filter 去掉不应参与查询的 pair，因此 reference 不再零距离早停，self_min 的耗时
较旧错误语义有所增加；active 查询候选与返回集合减少。必须使用本次数据替代旧基准。
两个模式 update+self p99 均 <0.5 ms，update+self+environment p99 均 <1.0 ms。
这些是当前 x86 工作负载结果，没有 RK3588、硬实时或完整避障闭环保证。

完整 benchmark 输出（含 p50）：

```text
FR3 Collision Benchmark
Platform: x86-64 development machine; NOT RK3588
Threads=1 warmup=1000 samples=10000 per case/mode; units=ms
robot_primitives=30 environment_primitives=3
Initialization/geometry allocation excluded; active result allocations included.
Mode=reference_q
update average=0.005647926 p50=0.005650000 p95=0.006062000 p99=0.006326000 max=0.012436000
self_min average=0.033597523 p50=0.033529000 p95=0.035035000 p99=0.037202000 max=0.205768000
environment_min average=0.002959475 p50=0.002947000 p95=0.003034000 p99=0.003136000 max=0.009117000
update+self average=0.039385235 p50=0.039374000 p95=0.041070000 p99=0.043515000 max=0.047914000
update+self+environment average=0.042500330 p50=0.042452000 p95=0.044354000 p99=0.047637000 max=0.055900000
active(.10) average=0.020033215 p50=0.019960000 p95=0.020761000 p99=0.022534000 max=0.029608000
active_pair_count_average=0.000000000 max=0
Mode=fixed_random_sequence_256_seed_20260911
update average=0.006240561 p50=0.006213000 p95=0.006823000 p99=0.007387000 max=0.012892000
self_min average=0.047066848 p50=0.044736000 p95=0.075475000 p99=0.085030000 max=0.295539000
environment_min average=0.012190861 p50=0.011688000 p95=0.020630000 p99=0.024079000 max=0.030381000
update+self average=0.052888816 p50=0.050734000 p95=0.080895000 p99=0.090366000 max=0.102862000
update+self+environment average=0.065970084 p50=0.063831000 p95=0.093963000 p99=0.102447000 max=0.126562000
active(.10) average=0.046793339 p50=0.037966000 p95=0.105456000 p99=0.141369000 max=0.437192000
active_pair_count_average=7.842700000 max=106
Checksum=104027.839478124
No hard-real-time guarantee.
```

## 12. Compiler warnings

最终 clean build：**0**；C++17、-Wall、-Wextra、-Wpedantic 保持。
clang-format 检查、shell 语法、git diff whitespace 检查通过。

## 13. CMake warnings 与完整验证

最终配置：**0**。新增 TinyXML2 是本机已有库，仅供独立测试，不改 environment.yml。
最终 CTest 完整输出：

```text
Test project /home/zyh/Projects/arm_collision_avoidance/build
      Start  1: types
 1/10 Test  #1: types ............................   Passed    0.01 sec
      Start  2: foundation
 2/10 Test  #2: foundation .......................   Passed    0.01 sec
      Start  3: dependency_smoke
 3/10 Test  #3: dependency_smoke .................   Passed    0.01 sec
      Start  4: fr3_robot_model
 4/10 Test  #4: fr3_robot_model ..................   Passed    0.02 sec
      Start  5: fr3_model_asset
 5/10 Test  #5: fr3_model_asset ..................   Passed    0.02 sec
      Start  6: collision_primitives
 6/10 Test  #6: collision_primitives .............   Passed    0.01 sec
      Start  7: fr3_collision_engine
 7/10 Test  #7: fr3_collision_engine .............   Passed    0.01 sec
      Start  8: collision_broadphase
 8/10 Test  #8: collision_broadphase .............   Passed    0.20 sec
      Start  9: collision_assets
 9/10 Test  #9: collision_assets .................   Passed    0.06 sec
      Start 10: fr3_collision_semantics
10/10 Test #10: fr3_collision_semantics ..........   Passed    0.01 sec

100% tests passed out of 10

Total Test time (real) =   0.37 sec
```

资产与运行隔离检查：

```text
SRDF regular file, both manifests and pair provenance hashes: PASS
Independent XML -> YAML transform check: 1.3877787807814457e-17 2.718345674301793e-16 PASS
Relocated YAML+URDF, broken 16 mesh URIs, no ROS/cache environment: PASS
```

以下文件与修正前 commit `70910cb` 字节一致：collision_model.yaml、fr3.urdf、fr3_sc.urdf、
FCL narrow-phase adapter、Pinocchio RobotModel、benchmark 源码、environment.yml 和
SafetyFilter/CBF/QP 文件。因此结果变化没有通过缩小几何、删除膨胀或控制逻辑伪造。

fr3_collision_info 完整输出：

```text
========================================
FR3 Collision Model Information
========================================
Collision config: /home/zyh/Projects/arm_collision_avoidance/config/fr3/collision_model.yaml
Model: fr3 / Arm3R
Upstream: 2.9.0 7aeeddc449edf8d62b594f9e36a81da53e7796f9
SC URDF SHA256: a897fde57fda468b691d12899f9bfde64d3e5687b3e5cee1200ee4639e298ff8
Safety inflation: 0.03 m (already included)
Primitives: 30 spheres=20 cylinders=10
link0_sc_cylinder_0 owner=link0 frame=link0 shape=cylinder radius=0.09 length=0.03
link0_sc_sphere_1 owner=link0 frame=link0 shape=sphere radius=0.09 length=0
link0_sc_sphere_2 owner=link0 frame=link0 shape=sphere radius=0.09 length=0
link1_sc_cylinder_0 owner=link1 frame=link1 shape=cylinder radius=0.09 length=0.283
link1_sc_sphere_1 owner=link1 frame=link1 shape=sphere radius=0.09 length=0
link1_sc_sphere_2 owner=link1 frame=link1 shape=sphere radius=0.09 length=0
link2_sc_cylinder_0 owner=link2 frame=link2 shape=cylinder radius=0.09 length=0.12
link2_sc_sphere_1 owner=link2 frame=link2 shape=sphere radius=0.09 length=0
link2_sc_sphere_2 owner=link2 frame=link2 shape=sphere radius=0.09 length=0
link3_sc_cylinder_0 owner=link3 frame=link3 shape=cylinder radius=0.09 length=0.15
link3_sc_sphere_1 owner=link3 frame=link3 shape=sphere radius=0.09 length=0
link3_sc_sphere_2 owner=link3 frame=link3 shape=sphere radius=0.09 length=0
link4_sc_cylinder_0 owner=link4 frame=link4 shape=cylinder radius=0.09 length=0.12
link4_sc_sphere_1 owner=link4 frame=link4 shape=sphere radius=0.09 length=0
link4_sc_sphere_2 owner=link4 frame=link4 shape=sphere radius=0.09 length=0
link5_sc_cylinder_0 owner=link5 frame=link5 shape=cylinder radius=0.09 length=0.1
link5_sc_sphere_1 owner=link5 frame=link5 shape=sphere radius=0.09 length=0
link5_sc_sphere_2 owner=link5 frame=link5 shape=sphere radius=0.09 length=0
link5_sc_cylinder_3 owner=link5 frame=link5 shape=cylinder radius=0.055 length=0.14
link5_sc_sphere_4 owner=link5 frame=link5 shape=sphere radius=0.055 length=0
link5_sc_sphere_5 owner=link5 frame=link5 shape=sphere radius=0.055 length=0
link6_sc_cylinder_0 owner=link6 frame=link6 shape=cylinder radius=0.08 length=0.08
link6_sc_sphere_1 owner=link6 frame=link6 shape=sphere radius=0.08 length=0
link6_sc_sphere_2 owner=link6 frame=link6 shape=sphere radius=0.08 length=0
link7_sc_cylinder_0 owner=link7 frame=link7 shape=cylinder radius=0.07 length=0.14
link7_sc_sphere_1 owner=link7 frame=link7 shape=sphere radius=0.07 length=0
link7_sc_sphere_2 owner=link7 frame=link7 shape=sphere radius=0.07 length=0
link7_sc_cylinder_3 owner=link7 frame=link7 shape=cylinder radius=0.06 length=0.01
link7_sc_sphere_4 owner=link7 frame=link7 shape=sphere radius=0.06 length=0
link7_sc_sphere_5 owner=link7 frame=link7 shape=sphere radius=0.06 length=0
Collision semantics: Official SRDF
SRDF path: /home/zyh/Projects/arm_collision_avoidance/models/fr3/generated/fr3.srdf
SRDF SHA256: 63bc99235724ee234a591b21b70faf0650fbb59c9d631b34ef0fde25f8465f9a
Official disabled owner-pair count: 23
Effective disabled owner-pair count: 20
Effective disabled pairs (same-owner automatic):
link0 / link1 reason=Adjacent
link0 / link2 reason=Never
link0 / link3 reason=Never
link0 / link4 reason=Never
link1 / link2 reason=Adjacent
link1 / link3 reason=Never
link1 / link4 reason=Never
link2 / link3 reason=Adjacent
link2 / link4 reason=Never
link2 / link6 reason=Never
link3 / link4 reason=Adjacent
link3 / link5 reason=Never
link3 / link6 reason=Never
link3 / link7 reason=Never
link4 / link5 reason=Adjacent
link4 / link6 reason=Never
link4 / link7 reason=Never
link5 / link6 reason=Adjacent
link5 / link7 reason=Never
link6 / link7 reason=Adjacent
Reference self minimum (closest enabled pair):
distance_m=0.184282052304 pair=link2_sc_cylinder_0 / link5_sc_cylinder_0 owners=link2 / link5
nearest_A=-2.09580127043e-07  5.91498931536e-08              0.423
nearest_B=-2.09581665678e-07  5.91500298968e-08     0.607282052303
normal_B_to_A= 8.34935107986e-12 -7.42031933825e-13                 -1 normal_valid=1 nearest_points_valid=1 collision=0 penetration_m=0
Environment box center=[.65,0,.5], size=[.15,.2,.25] m:
distance_m=0.198109433407 pair=link7_sc_sphere_1 / test_box owners=link7 / 
nearest_A=   0.376890566593 4.56637092511e-16    0.617282052303
nearest_B=            0.575 4.56637092511e-16    0.617282052303
normal_B_to_A=-1  0  0 normal_valid=1 nearest_points_valid=1 collision=0 penetration_m=0
Active pairs at .10 m: 0
Runtime mesh loading: NO
No CBF/QP/control executed.
```

完整 clean build 输出：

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
-- Configuring done (0.6s)
-- Generating done (0.0s)
-- Build files have been written to: /home/zyh/Projects/arm_collision_avoidance/build
[1/33] Building CXX object CMakeFiles/arm_avoidance_core.dir/src/safety/safety_filter.cpp.o
[2/33] Building CXX object CMakeFiles/test_fr3_model_asset.dir/tests/test_fr3_model_asset.cpp.o
[3/33] Building CXX object CMakeFiles/test_types.dir/tests/test_types.cpp.o
[4/33] Building CXX object CMakeFiles/benchmark_fr3_kinematics.dir/benchmarks/benchmark_fr3_kinematics.cpp.o
[5/33] Building CXX object CMakeFiles/benchmark_fr3_collision.dir/benchmarks/benchmark_fr3_collision.cpp.o
[6/33] Building CXX object CMakeFiles/test_foundation.dir/tests/test_foundation.cpp.o
[7/33] Building CXX object CMakeFiles/fr3_collision_info.dir/apps/fr3_collision_info.cpp.o
[8/33] Building CXX object CMakeFiles/fr3_model_info.dir/apps/fr3_model_info.cpp.o
[9/33] Building CXX object CMakeFiles/arm_avoidance_core.dir/src/collision/fcl_adapter.cpp.o
[10/33] Building CXX object CMakeFiles/arm_avoidance_core.dir/src/config/config_loader.cpp.o
[11/33] Building CXX object CMakeFiles/test_collision_primitives.dir/tests/test_collision_primitives.cpp.o
[12/33] Building CXX object CMakeFiles/test_fr3_robot_model.dir/tests/test_fr3_robot_model.cpp.o
[13/33] Building CXX object CMakeFiles/test_fr3_collision_engine.dir/tests/test_fr3_collision_engine.cpp.o
[14/33] Building CXX object CMakeFiles/arm_avoidance_core.dir/src/collision/collision_engine.cpp.o
[15/33] Building CXX object CMakeFiles/test_fr3_collision_semantics.dir/tests/test_fr3_collision_semantics.cpp.o
[16/33] Building CXX object CMakeFiles/arm_avoidance_core.dir/src/config/collision_model_config.cpp.o
[17/33] Building CXX object CMakeFiles/test_collision_broadphase.dir/tests/test_collision_broadphase.cpp.o
[18/33] Building CXX object CMakeFiles/dependency_smoke.dir/apps/dependency_smoke.cpp.o
[19/33] Building CXX object CMakeFiles/arm_avoidance_core.dir/src/model/pinocchio_robot_model.cpp.o
[20/33] Linking CXX static library libarm_avoidance_core.a
[21/33] Linking CXX executable apps/test_types
[22/33] Linking CXX executable apps/test_foundation
[23/33] Linking CXX executable apps/dependency_smoke
[24/33] Linking CXX executable apps/test_fr3_model_asset
[25/33] Linking CXX executable apps/test_collision_primitives
[26/33] Linking CXX executable apps/benchmark_fr3_kinematics
[27/33] Linking CXX executable apps/fr3_model_info
[28/33] Linking CXX executable apps/test_fr3_collision_engine
[29/33] Linking CXX executable apps/test_collision_broadphase
[30/33] Linking CXX executable apps/test_fr3_robot_model
[31/33] Linking CXX executable apps/benchmark_fr3_collision
[32/33] Linking CXX executable apps/fr3_collision_info
[33/33] Linking CXX executable apps/test_fr3_collision_semantics

CMake compiler cache (CXX is compiled; C is recorded only):
CMAKE_CXX_COMPILER:STRING=/home/zyh/miniconda3/envs/arm_avoid/bin/g++
CMAKE_C_COMPILER:UNINITIALIZED=/home/zyh/miniconda3/envs/arm_avoid/bin/gcc
```

## 14. 工作区与 Git

验收起点：`70910cb7ed88f28663f15e66a33571b7154ab729`。
修复提交：`ae201ed7c1f71da6f1c92947798b249a1b31161e`。
提交说明：`fix: align FR3 collision filtering with official SRDF`。
已正常 push origin main，并以 git ls-remote 核对修复提交在远端存在，未使用 force 或改写历史。
推送后 git status --short 为空；已核对提交中的代码与最终测试版本字节一致。
本段 Git 记录随后以单独文档提交归档，源码/资产/测试结果不变。最终分支 HEAD 可用
`git rev-parse HEAD` 查询；修复的实现 SHA 为上述 ae201ed。

当前范围仅为 Phase 3.1 pair semantics 修复。未计算 Jacobian distance gradient、d_dot、
CBF、QP 或 dq_safe；SafetyFilter 继续未实现。完成后停止，不进入 Phase 4。
