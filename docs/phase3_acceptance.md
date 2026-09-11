# Phase 3 验收：FR3 CollisionEngine / FCL Distance Layer

日期：2026-09-11。项目：`/home/zyh/Projects/arm_collision_avoidance`。
**本阶段距离层实现与测试通过，停在 Phase 3。** 参考 q 和随机集存在官方膨胀包络碰撞，
已保留并分析；这不是机器人安全状态或可上机控制验收。

## 1. fr3_sc URDF 来源与 SHA256

- 官方仓库：https://github.com/frankarobotics/franka_description.git
- 固定 tag：`2.9.0`；完整 SHA：`7aeeddc449edf8d62b594f9e36a81da53e7796f9`。
- 型号 `fr3 / Arm3R`；upstream 无修改。
- 命令：`/usr/bin/python3 scripts/create_urdf.py --no-ee --no-prefix --with-sc fr3`。
- 入口：`scripts/fetch_fr3_model.sh --with-sc`，从任意 cwd 定位项目。
- 固化普通文件：`models/fr3/generated/fr3_sc.urdf`。
- SHA256：`a897fde57fda468b691d12899f9bfde64d3e5687b3e5cee1200ee4639e298ff8`。
- 生成日期/参数记录于 `models/fr3/collision_model_manifest.yaml`。
- 系统 Humble xacro `/opt/ros/humble/bin/xacro` 仅为离线工具，临时 ament prefix 只在 `.cache`；
  environment.yml、Conda 环境、Phase 2 URDF/manifest 未改，没有 ROS runtime 依赖。

离线提取器只使用 Python 标准库，输出合法 YAML（JSON 表示）；将 *_sc fixed joint 与
collision origin 组合到 owner frame，保留 source、半径和长度。运行时无需解析 sc URDF。
LICENSE/NOTICE 保留 Phase 2 的官方原件。

## 2. collision_model.yaml primitive inventory

**30 个 primitives = 20 spheres + 10 cylinders**，8 个 owner link。
没有合并为 FCL Capsule，没有 STL/DAE 对象；下表 cylinder length 是圆柱段长度。

| id | owner / frame | type | radius m | length m |
| --- | --- | --- | ---: | ---: |
| link0_sc_cylinder_0 | link0 / link0 | cylinder | 0.09 | 0.03 |
| link0_sc_sphere_1 | link0 / link0 | sphere | 0.09 | 0 |
| link0_sc_sphere_2 | link0 / link0 | sphere | 0.09 | 0 |
| link1_sc_cylinder_0 | link1 / link1 | cylinder | 0.09 | 0.283 |
| link1_sc_sphere_1 | link1 / link1 | sphere | 0.09 | 0 |
| link1_sc_sphere_2 | link1 / link1 | sphere | 0.09 | 0 |
| link2_sc_cylinder_0 | link2 / link2 | cylinder | 0.09 | 0.12 |
| link2_sc_sphere_1 | link2 / link2 | sphere | 0.09 | 0 |
| link2_sc_sphere_2 | link2 / link2 | sphere | 0.09 | 0 |
| link3_sc_cylinder_0 | link3 / link3 | cylinder | 0.09 | 0.15 |
| link3_sc_sphere_1 | link3 / link3 | sphere | 0.09 | 0 |
| link3_sc_sphere_2 | link3 / link3 | sphere | 0.09 | 0 |
| link4_sc_cylinder_0 | link4 / link4 | cylinder | 0.09 | 0.12 |
| link4_sc_sphere_1 | link4 / link4 | sphere | 0.09 | 0 |
| link4_sc_sphere_2 | link4 / link4 | sphere | 0.09 | 0 |
| link5_sc_cylinder_0 | link5 / link5 | cylinder | 0.09 | 0.1 |
| link5_sc_sphere_1 | link5 / link5 | sphere | 0.09 | 0 |
| link5_sc_sphere_2 | link5 / link5 | sphere | 0.09 | 0 |
| link5_sc_cylinder_3 | link5 / link5 | cylinder | 0.055 | 0.14 |
| link5_sc_sphere_4 | link5 / link5 | sphere | 0.055 | 0 |
| link5_sc_sphere_5 | link5 / link5 | sphere | 0.055 | 0 |
| link6_sc_cylinder_0 | link6 / link6 | cylinder | 0.08 | 0.08 |
| link6_sc_sphere_1 | link6 / link6 | sphere | 0.08 | 0 |
| link6_sc_sphere_2 | link6 / link6 | sphere | 0.08 | 0 |
| link7_sc_cylinder_0 | link7 / link7 | cylinder | 0.07 | 0.14 |
| link7_sc_sphere_1 | link7 / link7 | sphere | 0.07 | 0 |
| link7_sc_sphere_2 | link7 / link7 | sphere | 0.07 | 0 |
| link7_sc_cylinder_3 | link7 / link7 | cylinder | 0.06 | 0.01 |
| link7_sc_sphere_4 | link7 / link7 | sphere | 0.06 | 0 |
| link7_sc_sphere_5 | link7 / link7 | sphere | 0.06 | 0 |

全部 local_position/local_orientation_xyzw 固化在 collision_model.yaml。独立矩阵测试验证
提取变换与官方 XML 一致，包括 link7_sc 的 pi/4 固定旋转。

## 3. 官方 safety inflation

实际 `safety_distance=0.03 m`，已在官方 coarse radius 中生效。FCL distance 是“官方已膨胀
collision envelope 之间的剩余距离”，不是机器人真实外壳间的物理距离。
运行时不重复扩大、不重复扣除 .03。未来 Phase 4 如使用额外 d_safe，必须说明其位于已有
包络之外；本阶段没有设置 CBF margin。

## 4. disabled collision pairs

同 owner primitives 自动过滤；显式禁用如下，全部来自 URDF 直接父子关系：

- `link0 / link1`：directly connected kinematic neighbors
- `link1 / link2`：directly connected kinematic neighbors
- `link2 / link3`：directly connected kinematic neighbors
- `link3 / link4`：directly connected kinematic neighbors
- `link4 / link5`：directly connected kinematic neighbors
- `link5 / link6`：directly connected kinematic neighbors
- `link6 / link7`：directly connected kinematic neighbors

使用排序后的 owner pair，(A,B) 与 (B,A) 同义。没有额外非相邻禁用项。

## 5. reference q 最小自距离与非相邻接触分析

参考配置保持 Phase 2 的合法 reference_test_configuration。原始运行结果：

```text
Reference self result:
distance_m=0 pair=link1_sc_sphere_1 / link3_sc_sphere_2 owners=link1 / link3
nearest_A=  -0.033941125497 6.39227006869e-17    0.341941125497
nearest_B=  -0.033941125497 6.39227006869e-17    0.341941125497
normal_B_to_A=    0.499023253966 -9.39830769663e-16    -0.866588594433 normal_valid=1 nearest_points_valid=0 collision=1 penetration_m=0.0439697640251
Reference contact: distance_m=0 pair=link1_sc_sphere_1 / link3_sc_sphere_2 owners=link1 / link3
nearest_A=  -0.033941125497 6.39227006869e-17    0.341941125497
nearest_B=  -0.033941125497 6.39227006869e-17    0.341941125497
normal_B_to_A=    0.499023253966 -9.39830769663e-16    -0.866588594433 normal_valid=1 nearest_points_valid=0 collision=1 penetration_m=0.0439697640251
Reference contact center distance=0.136030235975 m
```

最近 pair 是 link1_sc_sphere_1 / link3_sc_sphere_2，两个官方膨胀球半径均 .09 m，
中心距离 .136030235975 m，故相交深度 .18-.136030235975=.043969764025 m。
它们来自官方半径 .06+.03 的表达式。仅对这两个未膨胀 coarse 球，间隙会为 .016030235975 m；
这个比较解释膨胀导致的重叠，不能当作真实外壳实测值。未修改几何、参考 q 或过滤配置。

穿透时 nearest_A/B 字段是实际 FCL 接触位置，nearest_points_valid=false；没有伪造两个
分离表面最近点。normal_valid=true 时为经过方向适配的 B -> A 法向。

## 6. penetration deterministic test

两个半径 .1 m 的球，中心距 .15 m，理论穿透 .05 m；FCL 实测和交换方向检查：

```text
sphere/sphere, sphere/box, cylinder/sphere: distances, swapped witnesses, B -> A PASS
Overlapping spheres: distance_m=0 pair= /  owners= / 
nearest_A=0.075     0     0
nearest_B=0.075     0     0
normal_B_to_A=-1 -0 -0 normal_valid=1 nearest_points_valid=0 collision=1 penetration_m=0.05
Primitive and pair-filter checks PASS
```

同时验证 sphere/sphere、sphere/box、cylinder/sphere 的解析距离、交换 A/B 后最近点交换
和法向反向。零 quaternion 拒绝，非单位 quaternion 归一化；同心球的法向明确无效。

## 7. broad-phase vs brute-force

采样从 RobotModel 的真实上下限生成，seed=20260911，限位 margin=1e-7 rad。
正式模型 500 个 q：self 无碰撞 0、碰撞 500；环境无碰撞 391、碰撞 109。
“无碰撞”仅指当前几何/filter 的查询，不是控制安全认证。

Self、environment、combined minimum 与 filtered N² oracle 比较，误差容差 1e-7 m；
同时验证实际返回 pair 也达到同一最小距离，允许 tie。Active thresholds=0/.10 全集合比较，
验证未漏 pair、未产生重复 pair，碰撞深度与距离语义由 primitive 测试独立覆盖。

完整 coarse 集合的最小距离均为零，因此额外用未改尺寸的 link0/link7 几何子集运行 500 q：
488 个正距离案例，minimum 和 pair identity 也全部通过。子集仅用于测试，未替换正式模型。

原始结果及各 owner 接触 primitive-pair 次数（不是独立姿态数）：

```text
Positive-distance supplement: link0/link7 unchanged geometry, 500 q, positive=488 mismatches=0
Full-model collision primitive-pair occurrences link0/link5=26
Full-model collision primitive-pair occurrences link0/link6=51
Full-model collision primitive-pair occurrences link0/link7=61
Full-model collision primitive-pair occurrences link1/link3=823
Full-model collision primitive-pair occurrences link1/link5=42
Full-model collision primitive-pair occurrences link1/link6=52
Full-model collision primitive-pair occurrences link1/link7=83
Full-model collision primitive-pair occurrences link2/link5=40
Full-model collision primitive-pair occurrences link2/link6=37
Full-model collision primitive-pair occurrences link2/link7=47
Full-model collision primitive-pair occurrences link3/link5=205
Full-model collision primitive-pair occurrences link5/link7=1240
seed=20260911 configurations=500
Self safe=0 collision=500
Environment safe=391 collision=109
Minimum distance / identity (ties allowed): mismatches=0 max_error=0
Active thresholds 0 and 0.10: mismatches=0 total_returned_pairs=23750
Broad-phase vs brute-force PASS
```

N² 遍历仅存在 tests/collision_test_support.hpp，生产后端通过 DynamicAABBTree callback 查询。
Active 查询保持固定剪枝阈值，不因遇到最近 pair 或碰撞而收紧/早停。对 AABB 剪枝界增加
1e-12*max(1,threshold) 舍入余量，再用 nextafter 包含边界；最终距离选择仍严格使用原始阈值。
该修复由实际等于 activation threshold 的测试发现并验证，不改变物体尺寸或安全 margin。

## 8. environment deterministic tests

- 远处 Sphere：环境距离 `16.6247900241 m`，不改变机器人最小距离。
- link0 外侧 Sphere：环境最小间距 `.005 m`，owner/object 身份正确。
- 同一 Sphere 平移 `.1 m` 后：间距 `.105 m`，manager 正确更新。
- 精确 activation threshold 包含对应 pair。
- 重复 ID、未知更新 ID、零 quaternion、非法尺寸变化明确拒绝；失败保留原环境。
- Box/Capsule 查询通过；remove 和 clear 后 manager 为空，返回 +inf、空 pair、无效法向。


```text
Reference self result:
distance_m=0 pair=link1_sc_sphere_1 / link3_sc_sphere_2 owners=link1 / link3
nearest_A=  -0.033941125497 6.39227006869e-17    0.341941125497
nearest_B=  -0.033941125497 6.39227006869e-17    0.341941125497
normal_B_to_A=    0.499023253966 -9.39830769663e-16    -0.866588594433 normal_valid=1 nearest_points_valid=0 collision=1 penetration_m=0.0439697640251
Reference contact: distance_m=0 pair=link1_sc_sphere_1 / link3_sc_sphere_2 owners=link1 / link3
nearest_A=  -0.033941125497 6.39227006869e-17    0.341941125497
nearest_B=  -0.033941125497 6.39227006869e-17    0.341941125497
normal_B_to_A=    0.499023253966 -9.39830769663e-16    -0.866588594433 normal_valid=1 nearest_points_valid=0 collision=1 penetration_m=0.0439697640251
Reference contact center distance=0.136030235975 m
Transform validation: 50 q x 30 primitives, max_position=0 max_rotation=1.76422656797e-15
Environment deterministic: far=16.6247900241 near=0.005 moved=0.105 PASS
Environment lifecycle, exceptions, reference checks PASS
```

## 9. transform validation 最大误差

50 个固定随机 q ×30 个 primitives：framePoseWorld * local_pose 对照实际 FCL object transform。
位置最大误差 **0 m**，旋转矩阵误差 **1.76422656797e-15**。
另有不共享 quaternion 乘法实现的 XML→YAML 离线旋转矩阵核对：

```text
Independent XML -> YAML transform check: 1.3877787807814457e-17 2.718345674301793e-16 PASS
Relocated YAML+URDF, broken 16 mesh URIs, no ROS/cache environment: PASS
```

## 10. CTest 完整输出

在 arm_avoid Conda 工具链中 clean 后构建，清除 ROS/ament 及额外 Python/链接搜索路径。

```text
Test project /home/zyh/Projects/arm_collision_avoidance/build
    Start 1: types
1/9 Test #1: types ............................   Passed    0.01 sec
    Start 2: foundation
2/9 Test #2: foundation .......................   Passed    0.02 sec
    Start 3: dependency_smoke
3/9 Test #3: dependency_smoke .................   Passed    0.01 sec
    Start 4: fr3_robot_model
4/9 Test #4: fr3_robot_model ..................   Passed    0.01 sec
    Start 5: fr3_model_asset
5/9 Test #5: fr3_model_asset ..................   Passed    0.02 sec
    Start 6: collision_primitives
6/9 Test #6: collision_primitives .............   Passed    0.01 sec
    Start 7: fr3_collision_engine
7/9 Test #7: fr3_collision_engine .............   Passed    0.01 sec
    Start 8: collision_broadphase
8/9 Test #8: collision_broadphase .............   Passed    0.32 sec
    Start 9: collision_assets
9/9 Test #9: collision_assets .................   Passed    0.06 sec

100% tests passed out of 9

Total Test time (real) =   0.48 sec
```

## 11. fr3_collision_info 完整输出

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
Disabled pairs (same-owner automatic):
link0 / link1 reason=directly connected kinematic neighbors
link1 / link2 reason=directly connected kinematic neighbors
link2 / link3 reason=directly connected kinematic neighbors
link3 / link4 reason=directly connected kinematic neighbors
link4 / link5 reason=directly connected kinematic neighbors
link5 / link6 reason=directly connected kinematic neighbors
link6 / link7 reason=directly connected kinematic neighbors
Reference self minimum:
distance_m=0 pair=link1_sc_sphere_1 / link3_sc_sphere_2 owners=link1 / link3
nearest_A=  -0.033941125497 6.39227006869e-17    0.341941125497
nearest_B=  -0.033941125497 6.39227006869e-17    0.341941125497
normal_B_to_A=    0.499023253966 -9.39830769663e-16    -0.866588594433 normal_valid=1 nearest_points_valid=0 collision=1 penetration_m=0.0439697640251
Reference self contact:
distance_m=0 pair=link1_sc_sphere_1 / link3_sc_sphere_2 owners=link1 / link3
nearest_A=  -0.033941125497 6.39227006869e-17    0.341941125497
nearest_B=  -0.033941125497 6.39227006869e-17    0.341941125497
normal_B_to_A=    0.499023253966 -9.39830769663e-16    -0.866588594433 normal_valid=1 nearest_points_valid=0 collision=1 penetration_m=0.0439697640251
Environment box center=[.65,0,.5], size=[.15,.2,.25] m:
distance_m=0.198109433407 pair=link7_sc_sphere_1 / test_box owners=link7 / 
nearest_A=   0.376890566593 4.56637092511e-16    0.617282052303
nearest_B=            0.575 4.56637092511e-16    0.617282052303
normal_B_to_A=-1  0  0 normal_valid=1 nearest_points_valid=1 collision=0 penetration_m=0
Active pairs at .10 m: 17
Runtime mesh loading: NO
No CBF/QP/control executed.
```

## 12. benchmark

Ubuntu 22.04 x86-64，Intel Core i7-12700H，GCC/G++15.3.0、FCL0.7.0、Pinocchio4.1.0。
RelWithDebInfo / C++17，单线程，每项每模式预热 1000、采样 10000；30 机器人 primitives、
3 环境 primitives（Box/Sphere/Capsule）。固定随机模式使用 256 个合法 q 的循环序列。
解析与创建 geometry 不计时；query-only 的状态更新不计时；组合项包含更新，active 结果的
分配/排序在计时内。非实时初始化资源复用，不承诺全部内部零分配。

| 模式 | 项目 | average ms | p95 ms | p99 ms | max ms |
| --- | --- | ---: | ---: | ---: | ---: |
| reference_q | update | 0.005664470 | 0.006123000 | 0.006296000 | 0.014381000 |
| reference_q | self_min | 0.010234478 | 0.010820000 | 0.012506000 | 0.023736000 |
| reference_q | environment_min | 0.003094039 | 0.003187000 | 0.003333000 | 0.030621000 |
| reference_q | update+self | 0.016243461 | 0.017031000 | 0.019001000 | 0.027984000 |
| reference_q | update+self+environment | 0.019788396 | 0.020619000 | 0.023997000 | 0.032350000 |
| reference_q | active(.10) | 0.048678569 | 0.054685000 | 0.083048000 | 0.352636000 |
| fixed_random_sequence_256_seed_20260911 | update | 0.006027226 | 0.006679000 | 0.007047000 | 0.024534000 |
| fixed_random_sequence_256_seed_20260911 | self_min | 0.010697255 | 0.028749000 | 0.044048000 | 0.098436000 |
| fixed_random_sequence_256_seed_20260911 | environment_min | 0.012650412 | 0.021438000 | 0.025110000 | 0.049277000 |
| fixed_random_sequence_256_seed_20260911 | update+self | 0.013736099 | 0.030380000 | 0.043015000 | 0.103018000 |
| fixed_random_sequence_256_seed_20260911 | update+self+environment | 0.023536930 | 0.036955000 | 0.056797000 | 0.112585000 |
| fixed_random_sequence_256_seed_20260911 | active(.10) | 0.097246440 | 0.168589000 | 0.211698000 | 0.349424000 |

完整输出含 p50 与 active pair 数量：

```text
FR3 Collision Benchmark
Platform: x86-64 development machine; NOT RK3588
Threads=1 warmup=1000 samples=10000 per case/mode; units=ms
robot_primitives=30 environment_primitives=3
Initialization/geometry allocation excluded; active result allocations included.
Mode=reference_q
update average=0.005664470 p50=0.005651000 p95=0.006123000 p99=0.006296000 max=0.014381000
self_min average=0.010234478 p50=0.010171000 p95=0.010820000 p99=0.012506000 max=0.023736000
environment_min average=0.003094039 p50=0.003069000 p95=0.003187000 p99=0.003333000 max=0.030621000
update+self average=0.016243461 p50=0.016178000 p95=0.017031000 p99=0.019001000 max=0.027984000
update+self+environment average=0.019788396 p50=0.019605000 p95=0.020619000 p99=0.023997000 max=0.032350000
active(.10) average=0.048678569 p50=0.048606000 p95=0.054685000 p99=0.083048000 max=0.352636000
active_pair_count_average=17.000000000 max=17
Mode=fixed_random_sequence_256_seed_20260911
update average=0.006027226 p50=0.005999000 p95=0.006679000 p99=0.007047000 max=0.024534000
self_min average=0.010697255 p50=0.006797000 p95=0.028749000 p99=0.044048000 max=0.098436000
environment_min average=0.012650412 p50=0.012123000 p95=0.021438000 p99=0.025110000 max=0.049277000
update+self average=0.013736099 p50=0.011191000 p95=0.030380000 p99=0.043015000 max=0.103018000
update+self+environment average=0.023536930 p50=0.021879000 p95=0.036955000 p99=0.056797000 max=0.112585000
active(.10) average=0.097246440 p50=0.088337000 p95=0.168589000 p99=0.211698000 max=0.349424000
active_pair_count_average=39.236500000 max=161
Checksum=624146.680589795
No hard-real-time guarantee.
```

两个模式 update+self 的 p99 均 <.5 ms；update+self+environment 的 p99 均 <1.0 ms。
但该完整 coarse 工作负载常在发现零距离时提前结束 minimum 查询，不能当作无碰撞最坏
查询上界。以上不是 RK3588 结果、完整避障闭环耗时或硬实时保证。

## 13. compiler warnings

最终 clean build：**0**。保留 -Wall -Wextra -Wpedantic，编译器不使用 -Werror。
clang-format 检查通过（格式工具的 --Werror 不属于编译器 flags），Git diff whitespace 检查通过。

## 14. CMake warnings

最终配置：**0**。核心开始实际链接 fcl；公共接口仍仅暴露 Eigen/STL/项目类型。
现有 Pinocchio 聚合 target 的 sdformat/gz/coal 传递库未改，不等于引入 ROS/Gazebo runtime 集成。
完整干净构建输出：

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
[1/31] Building CXX object CMakeFiles/arm_avoidance_core.dir/src/safety/safety_filter.cpp.o
[2/31] Building CXX object CMakeFiles/test_fr3_model_asset.dir/tests/test_fr3_model_asset.cpp.o
[3/31] Building CXX object CMakeFiles/test_types.dir/tests/test_types.cpp.o
[4/31] Building CXX object CMakeFiles/fr3_collision_info.dir/apps/fr3_collision_info.cpp.o
[5/31] Building CXX object CMakeFiles/test_foundation.dir/tests/test_foundation.cpp.o
[6/31] Building CXX object CMakeFiles/benchmark_fr3_kinematics.dir/benchmarks/benchmark_fr3_kinematics.cpp.o
[7/31] Building CXX object CMakeFiles/fr3_model_info.dir/apps/fr3_model_info.cpp.o
[8/31] Building CXX object CMakeFiles/benchmark_fr3_collision.dir/benchmarks/benchmark_fr3_collision.cpp.o
[9/31] Building CXX object CMakeFiles/arm_avoidance_core.dir/src/config/config_loader.cpp.o
[10/31] Building CXX object CMakeFiles/arm_avoidance_core.dir/src/collision/fcl_adapter.cpp.o
[11/31] Building CXX object CMakeFiles/test_collision_primitives.dir/tests/test_collision_primitives.cpp.o
[12/31] Building CXX object CMakeFiles/test_fr3_collision_engine.dir/tests/test_fr3_collision_engine.cpp.o
[13/31] Building CXX object CMakeFiles/test_fr3_robot_model.dir/tests/test_fr3_robot_model.cpp.o
[14/31] Building CXX object CMakeFiles/arm_avoidance_core.dir/src/config/collision_model_config.cpp.o
[15/31] Building CXX object CMakeFiles/test_collision_broadphase.dir/tests/test_collision_broadphase.cpp.o
[16/31] Building CXX object CMakeFiles/arm_avoidance_core.dir/src/collision/collision_engine.cpp.o
[17/31] Building CXX object CMakeFiles/dependency_smoke.dir/apps/dependency_smoke.cpp.o
[18/31] Building CXX object CMakeFiles/arm_avoidance_core.dir/src/model/pinocchio_robot_model.cpp.o
[19/31] Linking CXX static library libarm_avoidance_core.a
[20/31] Linking CXX executable apps/test_foundation
[21/31] Linking CXX executable apps/test_types
[22/31] Linking CXX executable apps/dependency_smoke
[23/31] Linking CXX executable apps/test_collision_primitives
[24/31] Linking CXX executable apps/benchmark_fr3_kinematics
[25/31] Linking CXX executable apps/test_fr3_model_asset
[26/31] Linking CXX executable apps/test_fr3_robot_model
[27/31] Linking CXX executable apps/fr3_collision_info
[28/31] Linking CXX executable apps/fr3_model_info
[29/31] Linking CXX executable apps/test_collision_broadphase
[30/31] Linking CXX executable apps/benchmark_fr3_collision
[31/31] Linking CXX executable apps/test_fr3_collision_engine

CMake compiler cache (CXX is compiled; C is recorded only):
CMAKE_CXX_COMPILER:STRING=/home/zyh/miniconda3/envs/arm_avoid/bin/g++
CMAKE_C_COMPILER:UNINITIALIZED=/home/zyh/miniconda3/envs/arm_avoid/bin/gcc
```

## 15. runtime 是否加载 mesh

**NO**。配置只包含解析 primitives，后端没有 mesh parser/URI 查询，也没有 GeometryModel。
独立测试只复制固化 YAML 与 Phase 2 URDF 到 /tmp，将 16 个 mesh URI 改为不存在路径，
从 /tmp 且没有 ROS/ament/cache 环境运行真实 fr3_collision_info，成功。

## 16. 当前实现了什么

官方 coarse URDF 生成/固化、离线变换提取和 provenance；通用 CollisionPrimitive 配置，
DistanceResult 碰撞/深度/有效性字段；CollisionPairFilter；双 DynamicAABBTree managers；
FK→world transforms→AABB 更新；自距离/环境距离/组合 minimum 和全部 active pairs；
Sphere/Box/Capsule 环境生命周期；FCL 最近点、接触深度、B -> A 方向适配；非法输入处理；
9 项 CTest、500+500 姿态 oracle/变换/资产隔离测试、信息程序、两模式 benchmark 和文档。

Phase 2 checkpoint 已创建：`842774eca60c64715ae6e6068a7d20b3415a25f0`。
仅本项目 Git identity：`ZhengYihong-cell <1755499346@qq.com>`，未修改 global identity。
GitHub 仓库：https://github.com/ZhengYihong-cell/arm_collision_avoidance 。
已通过现有 SSH 将 main 正常推送，未使用 force；远端与本地实现提交
`3c5d8c3465da59e09c516857639ccf52bcb637e4` 一致。当前工作区干净。
临时 GitHub CLI 设备授权等待已停止，无需用户继续输入设备代码。
公开 API 返回 rate-limit 403，因此未单独验证仓库可见性，不将其声称为已确认私有。

## 17. 当前没有实现什么

未进入 Phase 4；未把 nearest point 接入 Jacobian，不计算 d_dot 或 n^T(JA-JB)。
未实现 CBF、QP、SafetyFilter 控制/dq_safe、ROS2 runtime、Gazebo/RViz、真机、双臂、RK3588、
Drake/C-IRIS。未加载 mesh，未合并官方 capsule，未重复增加 .03 m，未忽略非相邻参考接触。
SafetyFilter 保持 ready=false 和明确未实现异常，不能输出机器人控制命令。

未提供连续碰撞检测、动态障碍物预测、线程共享、全路径零分配、硬实时调度或完整闭环保证。
距离层验收完成后停止。原始日志位于被 Git 忽略的 `.cache/phase3-validation/`。
