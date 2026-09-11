# Phase 6 — 双臂 FR3 验收

验收日期：2026-09-11，Ubuntu 22.04 / Intel i7-12700H / x86_64。
起始 main=`634275bc87b3084f32f8532b679ada11c1b1c129`，开始前工作区干净、ff-only pull成功、HEAD==origin/main。
**Phase6硬验收全部通过：统一14D管线、两类有限差分、500姿态树查询对照、固定场景、随机碰撞零和完整旧回归。**
随机结果为41到达、37安全停滞、22安全停止；没有要求或宣称100%到达。

## 1. 固定安装配置和模型

配置：[robot_system.yaml](../config/dual_fr3/robot_system.yaml)。两个基座 world position：
left=[0,+.35,0]m，right=[0,-.35,0]m；两者 orientation_xyzw=[0,0,0,1]。
从初次搜索至全部验收均保持此布局，未根据Monte Carlo调整。

Composite nq=14，nv=14，left q_offset/v_offset=0，right=7。
实际 joint names：

```text
left/joint1 left/joint2 left/joint3 left/joint4 left/joint5 left/joint6 left/joint7
right/joint1 right/joint2 right/joint3 right/joint4 right/joint5 right/joint6 right/joint7
```

位置与速度限位均从两个底层官方模型拼接，无手写FR3限位。
一个统一SafetyFilter和QP，额外slack随active数增加；仿真步后独立核验实例不属于两个独立手臂控制器。

## 2. Composite FK / Jacobian / point FD

eps=1e-7，所有14列；线/角速度和frame局部偏移点均比较，非本实例列精确为零。

| 基座配置 | frame | 线速度最大误差 | 角速度最大误差 | point最大误差 |
| --- | --- | ---: | ---: | ---: |
| 固化identity | left/link8 | 9.83538e-10 | 1.81513e-9 | 8.99299e-10 |
| 固化identity | right/link8 | 9.83538e-10 | 1.81513e-9 | 8.99299e-10 |
| 右基座translation=(.2,-.4,.15), yaw=pi/2 | left/link8 | 9.83538e-10 | 1.81513e-9 | 8.99299e-10 |
| 同上 | right/link8 | 9.83538e-10 | 1.73927e-9 | 1.28795e-9 |

全部小于1e-6；位姿组合、限位拼接、独立namespace、重复实例名/模型拒绝、未知frame异常和单实例组合也PASS。
旋转基座仅属单元测试，不改变生产YAML。

## 3. Cross-arm distance gradient FD 和方向

20个固化**不同**sphere-sphere inter-arm pair，.01<d<.10m；总280列，eps=1e-7。
最大绝对误差 **9.51612677547e-10**，全部列平均 **1.41893766384e-10**；
各样本最大误差的平均为6.31923247063e-10，均远小于1e-5。
测试直接调用已有 DistanceConstraintBuilder，经组合点Jacobian自然得到 nᵀ(JA−JB)。
20例真实FCL小步均验证：+JAᵀn分离、+JBᵀn靠近、−JBᵀn分离，未只比较代数。
[固定样本](../config/dual_fr3/gradient_samples.yaml)，[完整CTest证据](phase6_logs/ctest.txt)。

## 4. Broad-phase 和 SRDF 语义

60个primitive=两次复用原30个官方膨胀几何，原URDF/coarse/SRDF字节不变。
左/右实例内owner过滤与原official generated SRDF 2.9.0一致；cross-arm900个无向primitive pair全部enabled。
显式检查 left/link1-right/link3 不被单臂SRDF误过滤，所有object/joint IDs全局唯一。

500个真实物理限位内随机dual q，DynamicAABBTree对照独立filtered brute-force：
**minimum mismatch=0，active set mismatch=0，最大距离误差=0**。
覆盖阈值0与.10m，检查每个pair身份、类别、collision状态和距离；类别active核验次数：
SELF_LEFT=2690，SELF_RIGHT=3225，INTER_ARM=6368（两阈值的合计，不是唯一pair数）。
生产查询仍使用树；穷举仅在测试helper。

## 5. 固定场景A–E

free两臂同时移动且全程无active，dq_safe≈dq_nominal，interventions=0，GOAL_REACHED。
交叉、多约束及环境场景均GOAL_REACHED，trap为SAFE_STALL。
全部filtered固定场景penetration=0、h<-1e-4=0、物理越限=0、未验证接受=0。

| 场景 | 终止 | self+inter同周期数 | 最小inter clearance(m) | 最小inter h(m) | max selfL/selfR/inter/env active |
| --- | --- | ---: | ---: | ---: | --- |
| dual_free_space | GOAL_REACHED | 0 | 0.4000000074 | 0.3700000074 | 0/0/0/0 |
| inter_arm_crossing | GOAL_REACHED | 0 | 0.03013704206 | 0.0001370420595 | 0/0/19/0 |
| simultaneous_self_interarm | GOAL_REACHED | 1034 | 0.03000146393 | 1.463926534e-06 | 26/8/26/0 |
| dual_environment | GOAL_REACHED | 0 | 0.3939439854 | 0.3639439854 | 0/0/0/8 |
| dual_trap | SAFE_STALL | 0 | 0.3949497561 | 0.3649497561 | 0/0/0/8 |

环境场景在左臂world安装位置放置静态障碍物，右臂也有独立非零目标变化；环境CBF触发，过滤后到达。
trap保持安全局部停滞，不将局部CBF当global planner。
[各类精确距离/active指标](phase6_logs/fixed_scenario_metrics.csv)，各场景完整控制台日志同目录。
完整14D逐步CSV位于.cache/phase6，包含两端world tip及逐对类别；没有将600MB以上原始轨迹写入Git。

## 6. Inter-arm crossing baseline vs filtered

相同start/goal/gain=.4/dt=.01/base poses，唯一差别为是否启用SafetyFilter。
原始baseline首次inter margin violation在 **1.81s**，首次penetration在 **1.95s**，
最小signed inter clearance约 **−0.0683835m**，178个穿透状态。
过滤后 **GOAL_REACHED，11.01s**，最小inter clearance=**.03013704206m**，
min h=**.0001370420595m**，穿透=0，177次干预，joint path=2.667439745rad，QP重建60次。
这满足“baseline确实碰撞/违规，而过滤后两臂均到达”的硬条件。
[交叉完整对照](phase6_logs/inter_arm_crossing.txt)。

## 7. 100/200Hz

固定交叉和self+inter均在两种频率下GOAL_REACHED，无穿透/物理越限/margin<-1e-4，所有候选验证通过。

| 场景 | Hz | min inter h(m) | joint path(rad) | interventions | QP rebuild |
| --- | ---: | ---: | ---: | ---: | ---: |
| crossing | 100 | .000137042 | 2.66744 | 177 | 60 |
| crossing | 200 | .0000722046 | 2.66714 | 355 | 61 |
| simultaneous | 100 | .00000146393 | 2.6898 | 489 | 72 |
| simultaneous | 200 | .000000609345 | 2.68973 | 979 | 76 |

200Hz同时self/inter仍活跃；min h接近零的事实如实保留。

## 8. Dual Monte Carlo 100

seed=20260911，14D真实限位内均匀生成，start/goal成对取样；只因start self/inter碰撞重采样33次。
11个初始状态位于额外margin内仍保留；未因goal、不达、STOP或结果质量筛样本。
因此随机实验不宣称所有时刻h≥0，而硬验收是过滤后实际碰撞与物理越限为零。

| 指标 | 结果 |
| --- | ---: |
| unfiltered any-collision cases | 60 |
| unfiltered left self / right self / inter-arm | 9 / 9 / 51 |
| filtered any-collision cases | 0 |
| filtered left self / right self / inter-arm / environment | 0 / 0 / 0 / 0 |
| GOAL_REACHED / SAFE_STALL / SAFETY_STOP | 41 / 37 / 22 |
| TIMEOUT / INVALID_STATE | 0 / 0 |
| physical limit violations | 0 |
| max slack(m/s) | 5.56129608807e-6 |

各碰撞类别可能重叠，9+9+51不等于any count。
[全部100起终点/终止/分类结果](phase6_logs/monte_carlo.csv)，[机器可读审计](phase6_logs/monte_carlo_audit.json)。

## 9. 数值策略和22个STOP

主求解116583次；116561个获准候选**全部**经同一个SafetyCandidateVerifier。
PRIMARY_OPTIMAL=114434，PRIMARY_VERIFIED_SUBOPTIMAL=1486，RETRY_OPTIMAL=592，RETRY_VERIFIED_SUBOPTIMAL=49。
verified suboptimal合计 **1535**；retry=**663**，成功**641**，失败**22**。

22个STOP均为主numerical候选未通过→同一QP一次cold400→最终候选仍验证失败，零速度输出并停止积分。
最终status为MaxIterations的14例、SolvedInaccurate的8例。没有宣称这些问题数学上不可行，
本阶段也未为消除STOP调大容差、迭代预算、slack阈值或改写数值策略。
[逐例STOP原始残差和两次状态](phase6_logs/stop_diagnostics.csv)；
[所有非primary-optimal事件](phase6_logs/numerical_events.csv)，原始逐对类别保留在对应完整缓存CSV。

获准候选 max CBF violation=9.97946214863904e-6，max joint violation=5.700232243318438e-6，
raw min slack=−3.3912409668986575e-9，max slack=5.561296088070454e-6；
均满足既定1e-5原始单位验证容差及.02m/s STOP slack阈值。
没有两个单臂SafetyFilter、没有DualArmQpSolver、没有把不准确状态冒充solved。

## 10. Active set / QP容量（用于未来容量设计）

MC全116583步包含最终被拒绝的22步：

| 指标 | avg | p95 | p99 | max |
| --- | ---: | ---: | ---: | ---: |
| left self active | 1.963888 | 21 | 35 | 40 |
| right self active | 2.108421 | 17 | 27 | 41 |
| inter-arm active | 5.316478 | 32 | 49 | 88 |
| environment active | 0 | 0 | 0 | 0 |
| total active | 9.388787 | 36 | 65 | 88 |
| QP variables | 23.388787 | 50 | 79 | 102 |
| QP rows | 32.777575 | 86 | 144 | 190 |

变量=14+m，rows=14+2m（slack开启）；不同类别的max可能在不同时间出现，不能直接相加。
MC dimension changes=3898，主QP rebuild=3998，rebuild ratio=**.0342931645266**。
固定crossing active p99/max=19/19，variables max33、rows max52；
固定many-constraints active p99/max=59/60，variables max74、rows max134。
这些是本机容量实测，不是RK3588设计容量或实时性结论。

## 11. 真实轨迹 benchmark 和deadline

每个场景/频率先预热1条，再计量5条，全部30条计量轨迹到达且无穿透/物理越限。
普通轨迹p99<1ms、many constraints p99<2ms的软目标本轮均达到。

| 场景 | Hz | SF avg(ms) | p50 | p95 | p99 | max | >1/>5/>10ms | retry次数 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- | ---: |
| dual_free_space | 100 | 0.190366 | 0.189957 | 0.206198 | 0.219343 | 0.293623 | 0/0/0 | 0 |
| dual_free_space | 200 | 0.186404 | 0.186598 | 0.196248 | 0.201276 | 0.255220 | 0/0/0 | 0 |
| inter_arm_crossing | 100 | 0.267330 | 0.273803 | 0.319195 | 0.451631 | 0.890694 | 0/0/0 | 30 |
| inter_arm_crossing | 200 | 0.261683 | 0.270698 | 0.308665 | 0.397359 | 0.926965 | 0/0/0 | 25 |
| simultaneous_self_interarm | 100 | 0.461636 | 0.400252 | 0.731756 | 0.887033 | 1.901775 | 11/0/0 | 10 |
| simultaneous_self_interarm | 200 | 0.448944 | 0.395219 | 0.679893 | 0.832909 | 1.962813 | 20/0/0 | 15 |

[分阶段完整benchmark](phase6_logs/benchmark.txt) 包含 CollisionEngine、distance linearization、QP、SafetyFilter和full closed loop的avg/p50/p95/p99/max，
各类别active、重建和真实QP大小。固定many场景的>1ms spikes主要来自重试，所有固定场景>5/>10ms为0。
完整闭环包含额外独立步后FCL、积分和逐步日志整理；不可只用SafetyFilter耗时宣称整个系统满足1ms。

## 12. MC runtime和重试峰值

```text
CollisionEngine_ms n=116583 avg=0.187083502071 p50=0.176714 p95=0.299686 p99=0.386636 max=0.627809 gt1ms=0 gt5ms=0 gt10ms=0
QP_ms n=116583 avg=0.057256938859 p50=0.011011 p95=0.233948 p99=0.572759 max=4.361371 gt1ms=471 gt5ms=0 gt10ms=0
SafetyFilter_ms n=116583 avg=0.261472427326 p50=0.204888 p95=0.55586 p99=1.067341 max=5.016568 gt1ms=1408 gt5ms=1 gt10ms=0
distance_linearization_ms n=116583 avg=0.00992461756002 p50=2.2e-05 p95=0.040222 p99=0.068576 max=0.113642 gt1ms=0 gt5ms=0 gt10ms=0
full_closed_loop_ms n=116583 avg=0.598448954282 p50=0.544104 p95=0.948537 p99=1.514239 max=5.610394 gt1ms=4865 gt5ms=7 gt10ms=0
retry_step_ms n=663 avg=1.92229522172 p50=1.751188 p95=3.388042 p99=4.447358 max=5.016568 gt1ms=579 gt5ms=1 gt10ms=0
```

MC SafetyFilter峰值 **5.016568ms**，>1ms=1408、>5ms=1、>10ms=0。
663个retry step中，>1ms=579、>5ms=1，峰值与全局峰值一致；未隐藏重试成本。
完整闭环峰值5.610394ms，>5ms=7、>10ms=0。这些是在i7上的运行测量，不能外推为硬实时保证。

## 13. Composite model benchmark 和原Phase2对照

1000次预热，100000次同样接口计量；不计加载，双臂更新两个子模型并查询两个tip，单臂查询一个tip。

```text
checksum=313.961
checksum=620.852
checksum=31392.9
checksum=62081.9
iterations=100000
all_tip_framePose_us single=0.02854754 dual=0.11147875 ratio=3.90502123826
all_tip_pointJacobian_us single=0.11684065 dual=0.49893414 ratio=4.27021023933
updateKinematics_us single=0.55899598 dual=1.23465822 ratio=2.20870679607
```

FK扩展约2.21倍，接近两个独立模型的线性成本；两个tip framePose约3.91倍、pointJacobian约4.27倍。
后两者包含namespace查找、固定变换及更宽全局Jacobian的构造/清零，当前未优化到2倍，明确保留此成本。
另运行原Phase2 benchmark：FK avg=.000568473ms，FK+frame=.000627685ms，FK+Jacobian=.000774216ms，
FK+point=.000803171ms；组合对照为分离操作循环，不能拿它直接除以包含FK的整套旧组合项。
[原Phase2基准原样重跑](phase6_logs/single_kinematics_benchmark.txt)。

## 14. 单臂回归、构建和告警

原Phase0–5.1的19项CTest完整保留，加5项Phase6测试，共 **24/24 PASS**。
其中旧谎报success拒绝、候选验证、一次重试与原五个单FR3固定场景/100、200Hz全部通过。
额外重跑原单臂100例：所有start/goal/seed/index和逐例终止、碰撞、物理越限字段与Phase5.1完全相同，
仍为80到达、20停滞、0STOP；unfiltered collision=13、filtered=0、physical=0。
[逐例回归核对](phase6_logs/single_regression_check.txt)，[单臂100结果](phase6_logs/single_regression.csv)。

arm_avoid环境，清除ROS/PYTHONPATH/LD_LIBRARY_PATH等外部注入后执行clean/build。
GCC15.3 / CMake4.4.3 / Ninja1.13.2 / C++17 RelWithDebInfo，-Wall/-Wextra/-Wpedantic。
**compiler warnings=0、CMake warnings=0**，未通过关闭告警实现。
[完整构建](phase6_logs/build.txt)、[24项详细CTest及FD数值](phase6_logs/ctest.txt)。
最后只补齐demo的joint names和solver统计输出，重编译该目标并重新运行全部5个demo，
[对应增量构建](phase6_logs/final_app_build.txt)；未改变控制算法或性能基准输入。另单独编译了 EXCLUDE_FROM_ALL 的离线场景生成器，零告警且未重新运行搜索。

原URDF、coarse/SRDF、single safety和场景、OSQP policy、verifier、CBF/QP builder及nominal字节校验通过：
[受保护文件SHA256](phase6_logs/protected_inputs_sha256.txt)。新安全配置只新增inter_arm_safe_distance_m=.03，
含义是官方膨胀包络外额外margin，不是实体外壳之间“物理6cm”。

## 15. Git、当前实现与明确未实现

实现提交SHA：`1cec472953e983c7baa888e3d4b16153501f5cd6`。本行通过追加文档提交记录真实SHA，不修改实现提交历史。
指定消息：`feat: extend CBF-QP safety filter to dual FR3`；正常push origin main，不force、不amend、不改写历史。

已实现：通用CompositeRobotModel及任意实例offset、固定base/world变换、命名空间、资产组合和官方SRDF验证、
显式碰撞类别与树查询、同一14D CBF-QP/5.1数值策略、通用仿真加载、五个固定场景、双频回归、
100对随机双臂对照、完整分类CSV、梯度/碰撞/安全测试和分阶段容量/延迟基准。

明确未实现：ROS2/Gazebo/RViz/libfranka/FR3真机、人形URDF/floating base、RK3588部署、动态障碍预测、
MoveIt/OMPL、whole-body dynamics、力矩控制、Drake/C-IRIS、global planner和fixed-capacity/fixed-sparsity QP。
22个残留数值STOP和Jacobian构造成本没有在本阶段继续优化，不宣称问题数学上不可行或硬实时。
路线图Phase0–5.1 DONE、Phase6 CURRENT；本轮完成后停止，不进入下一阶段。
