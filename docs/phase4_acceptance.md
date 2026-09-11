# Phase 4 验收：FR3 CBF-QP SafetyFilter

验收日期：2026-09-11。结论：本阶段硬条件全部 PASS，停留在 Phase 4。
正式目录 `/home/zyh/Projects/arm_collision_avoidance`；起始 main 与 origin/main 同步且干净，
基线 `3090c8a0f35f5ee9d12f0d78ae85c03fdde2d697`，保留 Phase 3.1 官方 SRDF 修复 `ae201ed7c1f71da6f1c92947798b249a1b31161e`。

Ubuntu 22.04 x86_64、i7-12700H（20 logical CPUs），Conda arm_avoid，GCC 15.3.0、CMake 4.4.3、Ninja 1.13.2，
Eigen 5.0.1、Pinocchio 4.1.0、FCL 0.7.0、yaml-cpp 0.8.0、OsqpEigen 0.11.2 / OSQP 1.0.0。
RelWithDebInfo、C++17、-O2 -g -DNDEBUG、-Wall -Wextra -Wpedantic；测试不依赖 assert。
普通桌面调度，未绑核/锁频，不将最大值解释为硬实时上界。

生产 safety.yaml 的初始参数保持原值。内部终止容差为 YAML 的 0.1 倍，ADMM rho=1、adaptive interval=10、
check termination=1、polishing=false，最大迭代仍为 100；原因与数学不变性见 [设计](phase4_cbf_qp.md)。
官方资产、几何膨胀及 SRDF pair 集合未修改。

## 1. Self distance gradient FD：PASS

固定 seed 20260911，20 个不同随机 q，预先选定官方 enabled 的分离球球 exact-pair 光滑族，
每个 q 验证七列，epsilon=1e-7 rad，阈值 <1e-5。没有按误差丢弃样本或放宽容差。
有效 samples=20，共 140 列；最大绝对误差 **8.86611423168e-10**，平均 **1.69910910102e-10**。
下列为每个样本最大误差及环境七列原始结果。覆盖范围不包括所有 cylinder witness 非光滑切换。

```text
self physical separation_delta=1.70130694419e-06 closing_delta=-1.70129435489e-06 PASS
self sample=1 pair=link0_sc_sphere_1/link7_sc_sphere_1 d=0.043721592385 max_abs=7.75074338044e-10
self sample=2 pair=link1_sc_sphere_1/link5_sc_sphere_4 d=0.0197527819842 max_abs=4.55019133483e-10
self sample=3 pair=link0_sc_sphere_1/link5_sc_sphere_1 d=0.0836379778787 max_abs=4.57870907855e-10
self sample=4 pair=link0_sc_sphere_1/link5_sc_sphere_1 d=0.0948925694519 max_abs=3.45327426376e-10
self sample=5 pair=link1_sc_sphere_1/link5_sc_sphere_1 d=0.0934756874594 max_abs=8.86611423168e-10
self sample=6 pair=link1_sc_sphere_1/link5_sc_sphere_4 d=0.0443156655564 max_abs=5.24119858625e-10
self sample=7 pair=link1_sc_sphere_1/link5_sc_sphere_1 d=0.0942670856681 max_abs=5.55544679703e-10
self sample=8 pair=link0_sc_sphere_1/link6_sc_sphere_1 d=0.0566120068617 max_abs=4.11095602004e-10
self sample=9 pair=link0_sc_sphere_1/link5_sc_sphere_4 d=0.0784808130133 max_abs=3.45386566569e-10
self sample=10 pair=link1_sc_sphere_1/link5_sc_sphere_1 d=0.0904404798685 max_abs=2.9081181907e-10
self sample=11 pair=link0_sc_sphere_1/link5_sc_sphere_4 d=0.0994524140415 max_abs=2.14467728299e-10
self sample=12 pair=link2_sc_sphere_1/link5_sc_sphere_4 d=0.0944963099409 max_abs=6.5740013433e-10
self sample=13 pair=link0_sc_sphere_1/link6_sc_sphere_1 d=0.0601891167674 max_abs=4.56602866628e-10
self sample=14 pair=link2_sc_sphere_1/link5_sc_sphere_1 d=0.0833005965508 max_abs=8.66804461541e-10
self sample=15 pair=link0_sc_sphere_1/link5_sc_sphere_1 d=0.0543406958882 max_abs=2.68838562523e-10
self sample=16 pair=link0_sc_sphere_1/link5_sc_sphere_1 d=0.0230401669834 max_abs=2.59751192777e-10
self sample=17 pair=link0_sc_sphere_1/link6_sc_sphere_2 d=0.0911480606069 max_abs=7.68318519917e-10
self sample=18 pair=link0_sc_sphere_1/link5_sc_sphere_4 d=0.0667143313528 max_abs=4.14071082977e-10
self sample=19 pair=link2_sc_sphere_1/link7_sc_sphere_1 d=0.0863244223668 max_abs=6.25608009841e-10
self sample=20 pair=link1_sc_sphere_1/link7_sc_sphere_1 d=0.0544250140345 max_abs=4.1382119953e-10
self count=20 max=8.86611423168e-10 mean_all_140_columns=1.69910910102e-10 witness_switch=0 (a priori separated sphere family)
environment pair=link7_sc_sphere_5/phase4_static_sphere d=0.04
per_joint_abs=5.37902500319e-11 7.33416105625e-10 1.52303669676e-10 9.46375811051e-10 2.25978388779e-10  2.0641334475e-10 1.51749120214e-10 max=9.46375811051e-10
physical separation delta=2.21716929279e-06 closing delta=-2.21714026251e-06 PASS
Distance gradient acceptance PASS
```

## 2. Environment gradient FD：PASS

reference q，静态球位于 `link7_sc_sphere_5` 外 .04 m，唯一最近 pair，激活五条环境约束。
七列误差见上方：最大 **9.46375811051e-10**。交换环境/机器人 A/B 顺序后仍通过七列 FD，且两解析梯度差范数 <1e-10。

## 3. 分离/靠近符号：PASS

self 的 dt=1e-5、dq=±gᵀ 实际 FCL distance 变化分别 `+1.70130694419e-6/-1.70129435489e-6 m`。
环境变化分别 `+2.21716929279e-6/-2.21714026251e-6 m`，与 B→A 法向和 g=nᵀ(JA−JB) 一致。

## 4. CBF 代数：PASS

h=.02、alpha=5 得到 lower=-.1；h=-.01 得到 lower=+.05。
有符号穿透 helper、非法配置、无效线性化、真实限位 damper 均检查。

```text
joint=4 lower=-2.62 upper=-0.2
joint=6 lower=0.2 upper=4.18
CBF algebra/configuration/joint-bound tests PASS
```

## 5. 确定性 QP：PASS

覆盖 A-G：无 CBF nominal 不变、已满足单约束不变、违反约束的解析投影、多约束投影、
同维度 warm update、维度变化重建、非法 bounds、每行合法但整体矛盾的不可行问题、非负 slack 与解析最优 slack。
额外验证非对角通用 Hessian，无 FR3/碰撞知识泄漏进求解器。

```text
slack status=solved iterations=19 residual=3.11209e-07
Deterministic QP A-G, general Hessian PASS
```

## 6. Joint-limit protection：PASS

joint4 在物理上限内 .01 rad（已经越过 .05 rad safe margin），nominal=+1，filter 输出 `-.200000818733 rad/s`。
joint6 在物理下限内 .01 rad，nominal=-1，输出 `+.199999508761 rad/s`。
两者均为无碰撞活跃约束的 SAFE 状态，含义是成功限位过滤，不是 nominal 必定保持不变。
独立 QP 也验证这两个 damper 的主动回退解。margin 过大导致不可能 bounds 时 STOP。

## 7. Environment SafetyFilter：PASS

五条 active 全部以真实输出验证 `g*dq_safe+slack>=lower−1e-5`，并复核真实 joint bounds。
nominal 对最近 pair 的法向速度为 -.15 m/s，下界 -.05，过滤后约 -.05000075、slack 4.51022e-7。
与更严格容差独立求解实例的最优目标差 **1.34786294716e-7**（测试门槛 1e-5）。
已满足全部约束的远离 nominal，输出差范数 **1.01878114302e-9**。

## 8. Self-collision SafetyFilter：PASS

固定随机搜索的合法 near q：17 条 active，最小 d=.026434632329 m，未穿透。
nominal 被修改，全部 CBF 与真实关节界限验证通过；WARNING，85 次初次迭代，最大 slack 1.28052307647e-6 m/s。
完整 pair/数值在第 13 节演示。

## 9. 穿透恢复：PASS（保守 STOP）

固定随机序列中的真实 self collision 构造了 contact-normal recovery；有效接触行的 lower>0，要求正分离速度。
该样本 100 次迭代内未收敛，返回 **STOP + 全零速度**，没有冒充 SAFE 或 CRITICAL。
候选最大 slack 7.57467689794e-6 m/s 仅是失败诊断，不能据此接受未收敛候选。
这一验收不宣称穿透深度梯度光滑，也不证明任意穿透都可恢复。

## 10. Invalid normal / QP failure：PASS

注入无效法向的接触证据返回 STOP。故障求解器和谎报 success 但违反原始约束的求解器均 STOP。
NaN q、dq 维度错误、非有限 nominal、越过物理限位、坏障碍物快照、过量 slack 均被拒绝，输出恰为 Zero(7)。
测试通过依赖注入实现，生产 API 不增加调试开关。

## 11. Prospective one-step：PASS

dt=1e-4 s，仅测试计算 q_next 后重新查询真实 FCL（不执行轨迹或控制）。
实际 h `0.00999499999883`，预测 `0.00999499992501`，绝对误差 **7.38243147169e-11 m**（门槛 1e-7）。
第 6–11 项完整日志：

```text
environment status=WARNING reason=accepted iter=98 residual=2.98882497494e-07
environment active=5 objective_error=1.34786294716e-07 max_slack=4.51021928326e-07
one-step actual_h=0.00999499999883 predicted_h=0.00999499992501 error=7.38243147169e-11
safe-away error=1.01878114302e-09
invalid obstacle snapshot STOP reason=Incomplete obstacle update
self near status=WARNING reason=accepted iter=85 residual=0
self active=17 slack=1.28052307647e-06
penetration STOP reason=QP failure/status=maximum iterations reached
penetration status=STOP slack=7.57467689794e-06
joint=4 filter_status=SAFE output=-0.200000818733 isolated_qp=-0.200000818733
joint=6 filter_status=SAFE output=0.199999508761 isolated_qp=0.200000818733
NaN q STOP reason=Invalid robot state/nominal command
dq dimension STOP reason=Invalid robot state/nominal command
nominal inf STOP reason=Invalid robot state/nominal command
physical position limit STOP reason=Invalid robot state/nominal command
invalid normal STOP reason=Invalid normal/distance linearization: link2_sc_cylinder_0 / link5_sc_cylinder_0
QP failure STOP reason=QP failure/status=injected failure
QP invalid successful candidate STOP reason=QP failure/status=
impossible joint bounds STOP reason=Impossible joint-limit velocity bounds
excess slack STOP reason=CBF slack exceeds STOP threshold
SafetyFilter end-to-end and failure tests PASS
```

## 12. 完整 CTest：100% PASS

正式工程执行 clean/build 后完整运行，14/14。Phase 0–3.1 回归测试全部保留。

```text
Test project /home/zyh/Projects/arm_collision_avoidance/build
      Start  1: types
 1/14 Test  #1: types ............................   Passed    0.01 sec
      Start  2: foundation
 2/14 Test  #2: foundation .......................   Passed    0.01 sec
      Start  3: dependency_smoke
 3/14 Test  #3: dependency_smoke .................   Passed    0.01 sec
      Start  4: fr3_robot_model
 4/14 Test  #4: fr3_robot_model ..................   Passed    0.01 sec
      Start  5: fr3_model_asset
 5/14 Test  #5: fr3_model_asset ..................   Passed    0.01 sec
      Start  6: collision_primitives
 6/14 Test  #6: collision_primitives .............   Passed    0.01 sec
      Start  7: fr3_collision_engine
 7/14 Test  #7: fr3_collision_engine .............   Passed    0.02 sec
      Start  8: collision_broadphase
 8/14 Test  #8: collision_broadphase .............   Passed    0.21 sec
      Start  9: collision_assets
 9/14 Test  #9: collision_assets .................   Passed    0.05 sec
      Start 10: fr3_collision_semantics
10/14 Test #10: fr3_collision_semantics ..........   Passed    0.01 sec
      Start 11: distance_gradients
11/14 Test #11: distance_gradients ...............   Passed    0.02 sec
      Start 12: cbf_constraints
12/14 Test #12: cbf_constraints ..................   Passed    0.01 sec
      Start 13: qp_solver
13/14 Test #13: qp_solver ........................   Passed    0.01 sec
      Start 14: safety_filter
14/14 Test #14: safety_filter ....................   Passed    0.03 sec

100% tests passed out of 14

Total Test time (real) =   0.44 sec
```

## 13. fr3_cbf_qp_demo 完整输出

只有三个静态场景 one-step 诊断；没有外部执行器、积分器或 ROS。

```text
scene=reference_no_obstacle
q=            0 -0.7853981634             0   -2.35619449             0   1.570796327  0.7853981634
nominal=0.1 0.1 0.1 0.1 0.1 0.1 0.1
safe=0.099999744 0.099999744 0.099999744 0.099999744 0.099999744 0.099999744 0.099999744
status=SAFE reason=accepted iterations=8 active=0 max_slack=0

scene=static_environment_active
q=            0 -0.7853981634             0   -2.35619449             0   1.570796327  0.7853981634
nominal=0.04439604252  0.2682588397 0.02627296133 -0.1581086034 0.02162815606 0.01869604761 -0.0322750861
safe=  0.0147991157  0.08942095991 0.008758018673  -0.0527035178 0.007209549653 0.006232203237 -0.01075859009
status=WARNING reason=accepted iterations=98 active=5 max_slack=4.510219283e-07
pair=link7_sc_cylinder_0 / phase4_static_sphere d=0.05660896754 h=0.02660896754 g*dq_nominal=-0.1823397908 lower=-0.1330448377 g*dq_safe=-0.06078073033 slack=6.971473141e-13
pair=link7_sc_cylinder_3 / phase4_static_sphere d=0.04021355061 h=0.01021355061 g*dq_nominal=-0.1514302548 lower=-0.05106775304 g*dq_safe=-0.05047752172 slack=5.676969146e-13
pair=link7_sc_sphere_1 / phase4_static_sphere d=0.04047047382 h=0.01047047382 g*dq_nominal=-0.1248201685 lower=-0.0523523691 g*dq_safe=-0.04160725519 slack=7.389311145e-13
pair=link7_sc_sphere_4 / phase4_static_sphere d=0.04101410323 h=0.01101410323 g*dq_nominal=-0.1517934487 lower=-0.05507051616 g*dq_safe=-0.0505985928 slack=5.727088652e-13
pair=link7_sc_sphere_5 / phase4_static_sphere d=0.04 h=0.01 g*dq_nominal=-0.15 lower=-0.05 g*dq_safe=-0.0500007499 slack=4.510219283e-07

scene=self_collision_near
q=-1.406145292  1.741472839 -1.751145451  -2.87654201 -2.814955964  1.879697776  1.148282903
nominal=-8.808161526e-17 -1.247822883e-17   0.005425046834    -0.4385316684   -0.03817078225      0.172942852  8.074148066e-17
safe=-2.144081335e-17  3.081955134e-08    0.00132058398    -0.1067483189  -0.009291367832    0.04209781001  1.965414283e-17
status=WARNING reason=accepted iterations=85 active=17 max_slack=1.280523076e-06
pair=link1_sc_cylinder_0 / link5_sc_sphere_1 d=0.09726108212 h=0.07726108212 g*dq_nominal=-0.08119799329 lower=-0.3863054106 g*dq_safe=-0.01976539153 slack=7.986641984e-12
pair=link1_sc_cylinder_0 / link7_sc_sphere_2 d=0.09474890845 h=0.07474890845 g*dq_nominal=-0.1487761194 lower=-0.3737445422 g*dq_safe=-0.03621536919 slack=6.238655061e-12
pair=link1_sc_sphere_1 / link5_sc_sphere_1 d=0.09426708567 h=0.07426708567 g*dq_nominal=-0.08312529571 lower=-0.3713354283 g*dq_safe=-0.02023453894 slack=7.779668954e-12
pair=link1_sc_sphere_1 / link7_sc_sphere_2 d=0.0873773309 h=0.0673773309 g*dq_nominal=-0.154734587 lower=-0.3368866545 g*dq_safe=-0.03766578909 slack=5.996725394e-12
pair=link2_sc_cylinder_0 / link5_sc_cylinder_0 d=0.08242346944 h=0.06242346944 g*dq_nominal=-0.06524177608 lower=-0.3121173472 g*dq_safe=-0.01588129298 slack=9.845311661e-12
pair=link2_sc_cylinder_0 / link5_sc_cylinder_3 d=0.08146214324 h=0.06146214324 g*dq_nominal=-0.1036172614 lower=-0.3073107162 g*dq_safe=-0.02522275489 slack=5.713875412e-12
pair=link2_sc_cylinder_0 / link5_sc_sphere_1 d=0.07685948793 h=0.05685948793 g*dq_nominal=-0.082692188 lower=-0.2842974397 g*dq_safe=-0.02012910961 slack=7.766193701e-12
pair=link2_sc_cylinder_0 / link5_sc_sphere_4 d=0.09230995244 h=0.07230995244 g*dq_nominal=-0.1290074415 lower=-0.3615497622 g*dq_safe=-0.03140328546 slack=4.669789958e-12
pair=link2_sc_cylinder_0 / link5_sc_sphere_5 d=0.09115848005 h=0.07115848005 g*dq_nominal=-0.07888967322 lower=-0.3557924003 g*dq_safe=-0.01920351188 slack=7.372350484e-12
pair=link2_sc_cylinder_0 / link7_sc_sphere_2 d=0.07732087871 h=0.05732087871 g*dq_nominal=-0.1908418529 lower=-0.2866043935 g*dq_safe=-0.04645509662 slack=4.430267322e-12
pair=link2_sc_sphere_2 / link5_sc_cylinder_0 d=0.06884007727 h=0.04884007727 g*dq_nominal=-0.04461630998 lower=-0.2442003863 g*dq_safe=-0.01086059787 slack=1.441936081e-11
pair=link2_sc_sphere_2 / link5_sc_cylinder_3 d=0.03889482909 h=0.01889482909 g*dq_nominal=-0.112813516 lower=-0.09447414543 g*dq_safe=-0.02746132759 slack=5.343896654e-12
pair=link2_sc_sphere_2 / link5_sc_sphere_1 d=0.0458614438 h=0.0258614438 g*dq_nominal=-0.08353752003 lower=-0.129307219 g*dq_safe=-0.02033488229 slack=7.717367822e-12
pair=link2_sc_sphere_2 / link5_sc_sphere_4 d=0.04061125769 h=0.02061125769 g*dq_nominal=-0.1180456199 lower=-0.1030562885 g*dq_safe=-0.02873493736 slack=5.126145301e-12
pair=link2_sc_sphere_2 / link5_sc_sphere_5 d=0.07179491662 h=0.05179491662 g*dq_nominal=-0.07119864422 lower=-0.2589745831 g*dq_safe=-0.0173313433 slack=8.260305642e-12
pair=link2_sc_sphere_2 / link7_sc_cylinder_0 d=0.05908264436 h=0.03908264436 g*dq_nominal=-0.1383636761 lower=-0.1954132218 g*dq_safe=-0.03368077279 slack=5.336010278e-12
pair=link2_sc_sphere_2 / link7_sc_sphere_2 d=0.02643463233 h=0.006434632329 g*dq_nominal=-0.1321731616 lower=-0.03217316165 g*dq_safe=-0.03217383719 slack=1.280523076e-06
This is a local one-step safety-filter demo.
No trajectory integration or robot control is executed.
```

## 14. Benchmark 完整数据

每个 workload 每项 warmup=1000、samples=10000，active 数为 **0/5/17**。
普通场景目标 p99<.5 ms、多约束目标 <1 ms；本机本轮都达到。

| active | full avg ms | full p99 ms | full max ms | warm solve p99 ms | rebuild setup p99 ms | rebuild 后 solve p99 ms |
| --- | --- | --- | --- | --- | --- | --- |
| 0 | .0682903514 | .076882 | .300395 | .001104 | .009060 | .004678 |
| 5 | .0789992709 | .094607 | .389011 | .002362 | .018071 | .080416 |
| 17 | .122116468 | .135510 | .228481 | .002571 | .029845 | .129590 |

固定状态重复输入；full step 包含所有数值复核、距离查询及分配。没有删除真实约束。
变维通过添加冗余可行诊断行后切回目标 QP 实现；两种维度都保留全部真实 CBF。
独立报告 setup/update 与 solve，不能用 warm solve 单独估算完整循环。

```text
workload=zero constraints=0 warmup=1000 samples=10000 cold_status=solved cold_iterations=8
distance_linearization ms avg=1.95003e-05 p50=1.9e-05 p95=2.1e-05 p99=2.2e-05 max=0.001883
cbf_construction ms avg=1.93456e-05 p50=1.9e-05 p95=2.1e-05 p99=2.3e-05 max=0.000236
qp_build ms avg=0.0006255722 p50=0.000612 p95=0.000687 p99=0.000891 max=0.006598
qp_warm_solve ms avg=0.0009553537 p50=0.000944 p95=0.001007 p99=0.001104 max=0.008587
qp_same_dimension_update ms avg=0.0005789564 p50=0.000572 p95=0.00062 p99=0.000668 max=0.007215
qp_dimension_change_setup ms avg=0.0069596413 p50=0.00688 p95=0.007433 p99=0.00906 max=0.028417
qp_after_rebuild_solve ms avg=0.003591926 p50=0.003574 p95=0.003703 p99=0.004678 max=0.011254
full_step ms avg=0.0682903514 p50=0.068002 p95=0.072162 p99=0.076882 max=0.300395
iterations_count count avg=1 p50=1 p95=1 p99=1 max=1
slack mps avg=0 p50=0 p95=0 p99=0 max=0
warm_failures=0 rebuild_failures=0 full_STOP=0 checksum=77000

workload=one_to_five constraints=5 warmup=1000 samples=10000 cold_status=solved cold_iterations=98
distance_linearization ms avg=0.0029866872 p50=0.002963 p95=0.003331 p99=0.004452 max=0.009728
cbf_construction ms avg=0.0005510028 p50=0.000552 p95=0.000667 p99=0.000778 max=0.002645
qp_build ms avg=0.0012481727 p50=0.001199 p95=0.001691 p99=0.002073 max=0.00785
qp_warm_solve ms avg=0.0017198233 p50=0.001634 p95=0.001901 p99=0.002362 max=0.01126
qp_same_dimension_update ms avg=0.0009245851 p50=0.000916 p95=0.001055 p99=0.001272 max=0.006464
qp_dimension_change_setup ms avg=0.0124154646 p50=0.012363 p95=0.014072 p99=0.018071 max=0.05649
qp_after_rebuild_solve ms avg=0.0646152371 p50=0.064749 p95=0.072319 p99=0.080416 max=0.36512
full_step ms avg=0.0789992709 p50=0.078036 p95=0.088227 p99=0.094607 max=0.389011
iterations_count count avg=1 p50=1 p95=1 p99=1 max=1
slack mps avg=4.51026469e-07 p50=4.51026469e-07 p95=4.51026469e-07 p99=4.51026469e-07 max=4.51026469e-07
warm_failures=0 rebuild_failures=0 full_STOP=0 checksum=5.5000077e+10

workload=many constraints=17 warmup=1000 samples=10000 cold_status=solved cold_iterations=85
distance_linearization ms avg=0.0116937347 p50=0.011624 p95=0.012105 p99=0.013516 max=0.27966
cbf_construction ms avg=0.0014800431 p50=0.001471 p95=0.001649 p99=0.001744 max=0.00723
qp_build ms avg=0.0027600495 p50=0.002717 p95=0.003132 p99=0.003426 max=0.008322
qp_warm_solve ms avg=0.0021751669 p50=0.002146 p95=0.002399 p99=0.002571 max=0.008561
qp_same_dimension_update ms avg=0.0017978433 p50=0.00177 p95=0.002028 p99=0.002135 max=0.007064
qp_dimension_change_setup ms avg=0.0261312097 p50=0.025939 p95=0.028031 p99=0.029845 max=0.040419
qp_after_rebuild_solve ms avg=0.116902415 p50=0.116658 p95=0.123817 p99=0.12959 max=0.443644
full_step ms avg=0.122116468 p50=0.121125 p95=0.131534 p99=0.13551 max=0.228481
iterations_count count avg=1 p50=1 p95=1 p99=1 max=1
slack mps avg=1.28051574e-06 p50=1.28051574e-06 p95=1.28051574e-06 p99=1.28051574e-06 max=1.28051574e-06
warm_failures=0 rebuild_failures=0 full_STOP=0 checksum=1.87000077e+11
Fixed-state repeated inputs; no hard-real-time guarantee.
```

## 15. Solver iterations

首次 setup：零约束 8、五约束 98、十七约束 85 次；稳定重复输入 warm/full 都为 1 次。
五约束首次收敛接近 100 次上限，不能据此宣称任意姿态/nominal 都可在上限内求解。
真实穿透样本达到上限被 STOP，最大迭代条件没有放宽。

## 16. Slack usage

重复输入最大 slack：0、4.51026469e-7、1.28051574e-6 m/s，均低于 .02 m/s。
三组各 10000 样本：warm failures=0、rebuild failures=0、full STOP=0。
额外故障测试覆盖超过 STOP slack 阈值的分支。slack 不构成严格碰撞安全保证。

## 17. Compiler warnings：0

从正式工程干净构建日志检查 `warning:` 为 0，49 个编译/链接步骤全部成功，无关闭告警或新增 suppression。
原始 [build.txt](phase4_logs/build.txt) 与所有测试日志一起固化。

## 18. CMake warnings：0

同次日志 `CMake Warning` 为 0；保持既有 Config 包查找策略与依赖版本，无 ROS/Conda 依赖污染。

## 19. Git commit SHA

验收基线：`3090c8a0f35f5ee9d12f0d78ae85c03fdde2d697`。
Phase 4 实现提交：`3514b887440b7821712bdc67baf5d843ca645abd`。
实现提交使用要求的 `feat: implement CBF-QP safety filter for FR3`，之后仅追加本节实际 SHA 的文档提交；
不能在一个提交的内容中嵌入它自己的最终哈希，因此不伪造或 amend 已推送历史。

## 20. 当前实现

SafetyConfig 加载/验证；显式端点 metadata/exact-pair；signed clearance；距离梯度与接触恢复；
CBF builder；真实速度/位置限位；通用 OSQP、warm update/rebuild；SafetyFilter/障碍快照/STOP；
逐约束诊断、确定性测试、one-step app、三类 benchmark 和完整中文说明。

## 21. 明确未实现

Phase 5 轨迹积分、全局规划、动态障碍预测、加速度/力矩/二阶 CBF、ROS2/Gazebo/RViz、MoveIt/OMPL、
FR3 真机、双臂、人形/浮动基座流形 adapter、RK3588、Drake/C-IRIS，以及硬实时/物理制动安全保证。
本阶段完成后停止；coarse 包络 margin 不能直接解释为真实外壳间距。
