# Phase 5 验收：单 FR3 闭环运动学避障

日期：2026-09-11。正式路径：`/home/zyh/Projects/arm_collision_avoidance`。
结论：用户规定的固定场景硬条件 A–J 全部通过；Monte Carlo 的求解停止与初始 margin 内样本按实记录，不能解读为任意任务都可成功。
阶段结束停留在 Phase 5。

起始 HEAD=origin/main=`2b69fba8ddb52808cf78d6cffb938a364cc61660`，工作区干净，已执行 pull --ff-only。
Phase 4 实现基线：`3514b887440b7821712bdc67baf5d843ca645abd`。
核心源代码、官方几何/SRDF、环境依赖和 safety.yaml 均无修改。
`safety.yaml` SHA256：`050937aef6b4cd81f223badc1ac874c790d6b565460b6eeaacfe576719a0f68b`。

平台：Ubuntu 22.04、i7-12700H、Conda arm_avoid、GCC 15.3.0、CMake 4.4.3、Ninja 1.13.2；
Eigen 5.0.1、FCL .7.0、Pinocchio 4.1.0、yaml-cpp .8.0、OsqpEigen .11.2 / OSQP 1.0。
RelWithDebInfo、C++17、-O2 -g -DNDEBUG、-Wall -Wextra -Wpedantic。
只做 CPU 运动学仿真，未锁频/绑核，不推论硬实时或 RK3588 性能。

## 1. Fixed scenario 配置

共同参数：Kp=.4 /s、默认 dt=.01 s、max_time=40 s、goal tolerance=.02 rad、goal speed threshold=.02 rad/s、
stall speed threshold=.005 rad/s、stall time=.5 s。100/200 Hz 比较只覆盖 dt，其余配置完全一致。
精确 q_start/q_goal/障碍位姿均在以下固化 YAML；所有验收程序读取它们，不动态搜索。

| 配置 | SHA256 前 16 位 |
| --- | --- |
| [free_space.yaml](../config/fr3/scenarios/free_space.yaml) | `3d8481290d1b3496` |
| [environment_avoidance.yaml](../config/fr3/scenarios/environment_avoidance.yaml) | `173716c55797af82` |
| [self_collision_avoidance.yaml](../config/fr3/scenarios/self_collision_avoidance.yaml) | `6923436327651409` |
| [joint_limit.yaml](../config/fr3/scenarios/joint_limit.yaml) | `eaafacec06c834f2` |
| [local_trap.yaml](../config/fr3/scenarios/local_trap.yaml) | `c30fd7ea0fe7ab51` |

环境球：中心 `(0.36469954418132605,0.14962480737491707,0.59771345753802907) m`，半径 `.025 m`，单位姿态。
self 场景无环境对象。joint-limit 的 joint4 goal=`-.0169 rad`，位于物理上限 `-.1169 rad` 外 .1 rad。
local trap 目标为环境成功案例 start/goal 中点，位于障碍包络内，是故意不可安全到达的目标。

离线发现 seed=20260911：环境候选 6 首次闭环因最大迭代 STOP，候选 9 成功；self 候选 15556 成功。
前置几何筛选后实际闭环尝试分别为 2/1 组，均检查 100/200 Hz 后才固化。
搜索用途仅是构造演示，不作成功率统计；Monte Carlo 使用另一套不筛结果的规则。

## 2. Free-space transparency：PASS

filtered **GOAL_REACHED**，到达时间 5.75 s，最终无穷范数误差 0.01995848197 rad。
最大 `||dq_safe-dq_nominal||2`=1.629642668e-06 rad/s，小于 1e-5；干预计数 0，所有 575 步 active count=0。
自距离始终远大于 .1 m activation，无环境障碍。

## 3. Environment avoidance：ENVIRONMENT_AVOIDANCE_SUCCESS

同一 start/goal/gain/dt/obstacle：unfiltered 真实发生 coarse-envelope penetration。
首次 environment margin 违反 .29 s，首次穿透 .55 s，最小 signed clearance=-.03246906204 m。
filtered 到达目标，无穿透、无明显 h 越界，最小 environment clearance=.03010629438 m。

## 4. Self avoidance：SELF_AVOIDANCE_SUCCESS

unfiltered 最小 self clearance=.01094635533 m，未穿透但显著越过 .02 m self margin，最小 h=-.009053644666 m，首次违反 1.83 s。
filtered 到达目标，最小 self clearance=.02039705735 m，无穿透或 h<-1e-4。
这里证明的是“阻止明显 margin 违反并到达”，不把 baseline 说成已发生 self penetration。

两场景 100 Hz 完整路径摘要（clearance/h 为该场景主要碰撞类型）：

| 场景 | 模式 | termination | 到达时间 s | min clearance m | min h m | goal error rad | joint path rad | tip path m | 干预步数 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| environment_avoidance | unfiltered | GOAL_REACHED | 9.02 | -0.03246906204 | -0.06246906204 | 0.01997330388 | 1.418360402 | 0.4833024812 | 0 |
| environment_avoidance | filtered | GOAL_REACHED | 9.35 | 0.03010629438 | 0.00010629438 | 0.01997985558 | 1.444877629 | 0.5278467334 | 168 |
| self_collision_avoidance | unfiltered | GOAL_REACHED | 10.22 | 0.01094635533 | -0.009053644666 | 0.01995141691 | 2.100441628 | 0.9324104333 | 0 |
| self_collision_avoidance | filtered | GOAL_REACHED | 10.23 | 0.02039705735 | 0.0003970573507 | 0.01995598069 | 2.101810108 | 0.9393319408 | 72 |


## 5. Joint-limit protection：PASS

filtered **SAFE_STALL**，7.65 s，最终 goal error=0.1500755171 rad。
nominal 始终推动 joint4 向超限目标，filter 在 q4≈-.1669755 rad 减速停住，保持物理上限内并接近额外 .05 rad margin。
filtered physical limit violations=0，干预 100 步，最大干预 0.05963417861 rad/s。

unfiltered 对照的 Euler 尝试最终越过物理上限，因此明确 INVALID_STATE；非法尝试 q_next 保留但不应用、不 clamp。
此预期的 baseline 失败不计入 filtered 硬条件 E，不能把它隐藏成合法轨迹。

## 6. Local trap：SAFE_STALL（预期）

filtered **SAFE_STALL**，11.8 s，goal error=0.04577168136 rad；
min environment clearance=0.03000012891 m，h=1.289088212e-07 m，无穿透。
干预 1141 步。该目标落在障碍内，无法安全到达；本例展示局部安全保持而非规划成功。
本阶段不宣称 CBF-QP 能给出全局路径或保证可行目标均可达。

## 7. 100/200 Hz 敏感性

| 场景 | Hz | termination | min self h m | min environment h m | joint path rad | tip path m | 干预步数 | 到达时间 s |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| environment_avoidance | 100 | GOAL_REACHED | 0.1642820523 | 0.00010629438 | 1.444877629 | 0.5278467334 | 168 | 9.35 |
| environment_avoidance | 200 | GOAL_REACHED | 0.1642820523 | 5.586071471e-05 | 1.444799566 | 0.5277386229 | 338 | 9.36 |
| self_collision_avoidance | 100 | GOAL_REACHED | 0.0003970573507 | inf | 2.101810108 | 0.9393319408 | 72 | 10.23 |
| self_collision_avoidance | 200 | GOAL_REACHED | 0.0003705897758 | inf | 2.101725635 | 0.9392823431 | 144 | 10.235 |


四种运行全部 GOAL_REACHED，penetration=0。200 Hz 的 min h 更接近零而非严格大于 100 Hz，本报告不声称步长减半一定单调增大最小余量。
路径差很小，干预步数约翻倍主要来自采样步数翻倍，不能直接据此说干预更强。

## 8. Discrete safety：PASS

固定 free/environment/self/joint/trap 以及 environment/self 200 Hz 的所有 filtered 起点和积分后状态：
penetration_depth>0 计数 **0**，h<-1e-4 计数 **0**，物理限位违反 **0**。
CSV 独立扫描与 CTest 一致。每步用真实 FCL，不 clamp distance、h、q 或安全速度。

故障测试还人为注入一步速度进入固化环境的穿透姿态，验证第一次穿透即 SAFETY_STOP、保留前 10 步、不继续穿过障碍。
STOP 注入测试即使返回非零 dq，也不推进状态和时间；另有非法 Euler、实际 dq 反馈和高速穿目标测试。

## 9. Dynamic active set

以下为每组 5 条独立真实轨迹合计。rebuild 包括每次 run 第一条 setup；dimension changes 不含首次。

| 场景 / dt s | dimension changes | rebuild | update | rebuild ratio | iterations avg/p95/p99/max |
| --- | --- | --- | --- | --- | --- |
| environment_avoidance 0.01 | 60 | 65 | 4610 | 0.01390374332 | 9.94973262/29/37/77 |
| environment_avoidance 0.005 | 65 | 70 | 9290 | 0.007478632479 | 8.573717949/20/32/84 |
| self_collision_avoidance 0.01 | 185 | 190 | 4925 | 0.03714565005 | 10.57575758/27/39/96 |
| self_collision_avoidance 0.005 | 195 | 200 | 10035 | 0.0195407914 | 9.496824621/30/38/96 |


固定避障轨迹全部无 STOP；每步维度随状态变化，未使用固定 q replay，也未减少真实约束。
Monte Carlo 的 13 次 rebuild 调用停止见第 12 节，不能推广为“重建在所有轨迹都不会停止”。

## 10. 真实 trajectory runtime

每种场景/频率完整预热一条，然后重新初始化并运行 5 次闭环。单位均为 ms，包含每条轨迹首个 QP setup。

| 场景 / dt s | 实际采样步数 | SafetyFilter avg/p50/p95/p99/max | full loop 无 CSV avg/p50/p95/p99/max |
| --- | --- | --- | --- |
| environment_avoidance 0.01 | 4675 | 0.06777465775/0.060146/0.088247/0.103067/0.207272 | 0.1062411388/0.099804/0.126723/0.143569/0.253621 |
| environment_avoidance 0.005 | 9360 | 0.06763606506/0.060577/0.086106/0.093477/0.168278 | 0.1070981229/0.101215/0.124905/0.135039/0.211867 |
| self_collision_avoidance 0.01 | 5115 | 0.1402014231/0.1261/0.189578/0.215824/0.312132 | 0.2097447634/0.198436/0.256842/0.281102/0.372664 |
| self_collision_avoidance 0.005 | 10235 | 0.1376467865/0.124234/0.186464/0.201753/0.317748 | 0.2073090416/0.19739/0.25127/0.269979/0.508833 |


SafetyFilter 仅包围 step；full loop 包含 nominal、Euler、独立 FCL/限位检查、指标计算和内存日志 push，排除初始化文件读取与 CSV 写盘。
桌面调度抖动体现在 max；没有把固定状态暖启动数据冒充实际 trajectory。

## 11. Deadline misses

| 场景 / dt s | filter >1 ms | filter >5 ms | filter >10 ms | full >5 ms | full >10 ms |
| --- | --- | --- | --- | --- | --- |
| environment_avoidance 0.01 | 0 | 0 | 0 | 0 | 0 |
| environment_avoidance 0.005 | 0 | 0 | 0 | 0 | 0 |
| self_collision_avoidance 0.01 | 0 | 0 | 0 | 0 | 0 |
| self_collision_avoidance 0.005 | 0 | 0 | 0 | 0 | 0 |


100 Hz 的 10 ms、200 Hz 的 5 ms 观测 miss 均为 0。此结果仅针对本机本轮工作负载，不是 RK3588 或硬实时承诺。

## 12. Monte Carlo：100 组全部保留

固定 seed=20260911。仅当 start 自碰撞时整对重采样，共 4 次；通过规则后的 100 组没有删除/替换失败样本。
目标可能自碰撞或超出安全 margin，初始无碰撞不等于已经满足 .02 m self margin。

```text
seed=20260911 samples=100 start_collision_resamples=4
unfiltered_collision_count=13 rate=0.13
filtered_collision_count=0 rate=0
GOAL_REACHED=79
SAFE_STALL=7
SAFETY_STOP=14
TIMEOUT=0
INVALID_STATE=0
STOP_at_rebuild=13 STOP_at_update=1 max_iteration_stops=8 solved_inaccurate_stops=6
initial_cases_with_h_below_minus_1e_minus4=1 filtered_cases_with_margin_violation=1 physical_limit_violations=0 max_slack_mps=6.70948e-07
Statistics of a local safety filter, not global planning success.
```

14 次 SAFETY_STOP 原因：8 次最大迭代、6 次 SolvedInaccurate；13 次发生在 rebuild 调用中、1 次在 update 中。
这些是保守拒绝，不能算 GOAL_REACHED；也不能仅凭同时发生在 rebuild 就断言存在矩阵实现错误。
它们说明 Phase 4 当前 100 次上限与冷启动收敛策略在任意轨迹上并不总成功。没有调安全参数掩盖此限制。

索引 73 起点 self clearance=.018657219110677914 m，初始 h=-.0013427808893220865 m，first violation time=0。
该样本只在起点出现 h<-1e-4：第一步后 h=.0010096639565889583 m，之后计数为零，最终 SAFE_STALL。
它按既定“不碰撞即可作为 start”的规则保留，不是 100/200 Hz 正常固定场景的离散越界，也不能从总统计抹去。
SAFE_STALL 描述最终当前位置安全停滞；历史违反仍保留在 CSV 和此报告。

过滤碰撞数从 13/100 降至 0/100，并不等于全局规划成功率 100%；到达目标只有 79/100。

## 13. Slack acceptance

正常 environment 100/200 Hz 最大 slack 分别 2.802677838e-7 / 2.79231032e-7 m/s，self 为 1.407198729e-7 / 1.399685774e-7 m/s。
全 Monte Carlo 最大候选 slack=6.70948e-7 m/s，均远低于 .02 m/s STOP 阈值，未靠大量 slack 宣称成功。
求解失败时的候选 slack 不能使未收敛解获得接受。

## 14. CTest：17/17，100% PASS

正式工程 clean/build 后运行，耗时 2.35 s；Phase 0–4 原有 14 项全保留。
新增 closed_loop_simulator、phase5_scenarios、phase5_discrete_safety：覆盖 free、环境/self、限位、trap、STOP、不 clamp、100/200 Hz、CSV schema 和故障穿透历史。
100-case Monte Carlo 没有塞进快速 CTest。

`BUILD_KINEMATIC_SIMULATION=OFF` 单独配置检查通过，生成目标不含仿真库和 Phase 5 app，core 不依赖 sim。

## 15. Compiler warnings：0

正式干净构建 65 个编译/链接步骤，并额外编译 EXCLUDE_FROM_ALL 离线搜索工具；`warning:` 计数 0。
没有关闭项目告警，没有安装/升级库。

## 16. CMake warnings：0

主构建和 simulation OFF 配置 `CMake Warning` 计数均为 0。
日志只在 `.cache/phase5/build.txt` 等缓存中，不默认提交大日志。

## 17. Demo 输出与 CSV

运行 `./build/apps/fr3_closed_loop_demo config/fr3/scenarios/environment_avoidance.yaml` 的摘要输出如下。
其余四场景与 200 Hz 摘要/完整 CSV 均位于 `.cache/phase5/`。

```text
Scenario=environment_avoidance dt_s=0.01 gain=0.4
Start=        0 -0.785398         0  -2.35619         0    1.5708  0.785398
Goal=   0.62334 -0.0431884    0.35717   -1.65282  -0.631932    1.96908   0.855105
Obstacles=1
fixed_environment_sphere position_m=  0.3647 0.149625 0.597713 size_m=0.025     0     0

Unfiltered:
termination=GOAL_REACHED reason=Goal and velocity tolerance time_s=9.02 goal_error_rad=0.01997330388
min_self_m=0.1842820523 min_environment_m=-0.03246906204 min_self_h_m=0.1642820523 min_environment_h_m=-0.06246906204
self_collision_states=0 environment_collision_states=123 penetration_states=123 margin_below_minus_1e_minus4_states=190 first_violation_time_s=0.29 first_penetration_time_s=0.55 physical_limit_violations=0
joint_path_rad=1.418360402 tip_path_m=0.4833024812 interventions=0 max_intervention_rad_s=0 mean_intervention_rad_s=0 max_slack_mps=0
dimension_changes=0 rebuild_count=0 same_dimension_updates=0 rebuild_ratio=0
iterations avg=0 p95=0 p99=0 max=0
SafetyFilter_ms avg=0 p50=0 p95=0 p99=0 max=0
full_step_without_CSV_ms avg=0.05663975277 p50=0.054917 p95=0.066075 p99=0.071073 max=0.091566
deadline_misses_gt1ms=0 gt5ms=0 gt10ms=0 csv_write_ms=12.567319

Filtered:
termination=GOAL_REACHED reason=Goal and velocity tolerance time_s=9.35 goal_error_rad=0.01997985558
min_self_m=0.1842820523 min_environment_m=0.03010629438 min_self_h_m=0.1642820523 min_environment_h_m=0.00010629438
self_collision_states=0 environment_collision_states=0 penetration_states=0 margin_below_minus_1e_minus4_states=0 first_violation_time_s=inf first_penetration_time_s=inf physical_limit_violations=0
joint_path_rad=1.444877629 tip_path_m=0.5278467334 interventions=168 max_intervention_rad_s=0.1650785942 mean_intervention_rad_s=0.01856202289 max_slack_mps=2.802677838e-07
dimension_changes=12 rebuild_count=13 same_dimension_updates=922 rebuild_ratio=0.01390374332
iterations avg=9.94973262 p95=29 p99=37 max=77
SafetyFilter_ms avg=0.07062747701 p50=0.06216 p95=0.093513 p99=0.106973 max=0.202628
full_step_without_CSV_ms avg=0.1125112631 p50=0.105535 p95=0.135479 p99=0.158392 max=0.266822
deadline_misses_gt1ms=0 gt5ms=0 gt10ms=0 csv_write_ms=13.201369
KINEMATIC CLOSED-LOOP SIMULATION ONLY
No FR3 hardware, ROS2, Gazebo or dynamics is used.
```

所有 CSV 列含单位和 pre/post 状态约定；带逗号/引号的 reason 已做 schema 测试。
CSV 写盘单独测量，例如本轮 free filtered 7.123838 ms，不混入 SafetyFilter runtime。
本机没有 matplotlib，因此没有安装绘图库；CSV 已保存 tip xyz、distance/h、active/solver 数据，可直接离线绘图。

## 18. Git SHA

实现提交：`9408ca73cc136d9797de6e4db1b1ff44d6e10f4a`。
使用要求的 `feat: add closed-loop FR3 safety simulation` 提交；之后仅追加该真实 SHA 的文档提交。
避免在同一提交内容中伪造自引用哈希，不 force、不重写历史。

## 19. 当前实现

独立可关闭的 simulation 库；机器人无关 nominal 接口/关节吸引器；YAML 配置；原始安全速度 Euler；
真实步后碰撞/限位检查；五种终止分类；完整 CSV、干预/路径指标；五个固化场景；
100/200 Hz 对照、动态活跃集/迭代/重建统计、真实轨迹基准、100 组 Monte Carlo、测试和中文文档。

## 20. 明确未实现

ROS2/Gazebo/RViz、libfranka/FR3 hardware、双臂、人形、RK3588、动态预测、MoveIt/OMPL、全局规划、动力学、
加速度/力矩/二阶 CBF、Drake/C-IRIS、固定最大维度 QP，以及硬实时或真机安全证明。
没有修改 Phase 4 baseline、没有额外斥力/速度后处理或隐藏 clamp。完成后停止在 Phase 5。
