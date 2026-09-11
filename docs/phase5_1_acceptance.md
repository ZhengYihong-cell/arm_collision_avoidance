# Phase 5.1 验收报告

验收日期：2026-09-11，Ubuntu 22.04 / Intel i7-12700H / x86_64。
基线 main `46ea9d91e260b61ceb9a1fa848d9715c62d0d9f4`，Phase 5 实现 `9408ca73cc136d9797de6e4db1b1ff44d6e10f4a`。
**验收通过：同一 100 样本的 SAFETY_STOP 从 14 降为 0，过滤后碰撞与物理越限均为 0。**

## 1. 范围与配置不变

实现独立候选验证、非最优可行解接受、一次同问题冷启动重试及完整数值证据。
原 CBF builder/QP builder、距离梯度、碰撞实现、官方模型/SRDF、配置、名义控制器和五个场景与基线逐字节相同。
完整受保护文件及 SHA256 见 [输入校验](phase5_1_logs/protected_inputs_sha256.txt)。
`safety.yaml` SHA256：`050937aef6b4cd81f223badc1ac874c790d6b565460b6eeaacfe576719a0f68b`。
仅新增 solver_runtime.yaml：1e-5 原始单位验证容差、robust_retry=true、retry_max_iterations=400。
不变更安全距离、activation、alpha、joint margin、slack weight 或 STOP threshold。

## 2. 原 100-case Monte Carlo

seed=20260911，samples=100，dt=.01，起点碰撞重采样仍为 4。
分析脚本对所有 100 对 q_start/q_goal、seed 和 index 逐字段字符串相等检查通过，
生成与重采样逻辑、nominal controller 和积分完全保持；没有换样本或筛掉失败。

| 终止/安全指标 | Phase 5 | Phase 5.1 |
| --- | ---: | ---: |
| GOAL_REACHED | 79 | 80 |
| SAFE_STALL | 7 | 20 |
| SAFETY_STOP | 14 | 0 |
| TIMEOUT | 0 | 0 |
| INVALID_STATE | 0 | 0 |
| unfiltered collision cases | 13 | 13 |
| filtered collision cases | 0 | 0 |
| physical joint limit violations | 0 | 0 |

CBF-QP 为局部速度安全层，不是 global planner；13 个原 STOP 继续演化至 SAFE_STALL，并不等于可达目标。
原样本 73 初始 h=-0.0013427808893220865 m，仍保留，是唯一 margin violation case；
首次实际积分后 h=0.0010096639565889583 m。没有新增运行中 margin violation。
[100 例完整摘要](phase5_1_logs/monte_carlo.csv)；[机器可读审计](phase5_1_logs/summary.json)。

## 3. 原 14 STOP 逐例追踪

下表为新轨迹第一次数值事件，时间与旧 STOP 时刻一致。IA=solved inaccurate，MI=maximum iterations reached；
主求解全部实际迭代 100 次，原状态原样保留。CBF/joint/slack 列是**主候选**原始单位数据，
“本步 retry”只指该行时刻；“全程 retry”包含继续运行后的事件。所有最终接受候选验证通过。

| index | 旧状态→旧终止 | t(s) | 新主状态/迭代 | 主验证 | max CBF | max joint | max slack | 本步 retry/status | 全程 retry | 新终止 |
| --- | --- | ---: | --- | --- | ---: | ---: | ---: | --- | ---: | --- |
| 1 | IA→STOP | 7.35 | IA/100 | PASS | 0 | 0 | 3.8882e-07 | 无 | 0 | SAFE_STALL |
| 3 | MI→STOP | 8.51 | MI/100 | PASS | 2.14e-06 | 0 | 2.2604e-07 | 无 | 0 | SAFE_STALL |
| 6 | IA→STOP | 10.19 | IA/100 | PASS | 1.6835e-07 | 0 | 1.5604e-07 | 无 | 0 | SAFE_STALL |
| 11 | IA→STOP | 9.52 | IA/100 | PASS | 0 | 1.2709e-06 | 3.7136e-09 | 无 | 0 | SAFE_STALL |
| 12 | IA→STOP | 3.2 | IA/100 | PASS | 0 | 0 | 3.1158e-07 | 无 | 0 | SAFE_STALL |
| 17 | IA→STOP | 10.28 | IA/100 | PASS | 8.2276e-08 | 0 | 1.2783e-07 | 无 | 0 | SAFE_STALL |
| 19 | MI→STOP | 3.37 | MI/100 | FAIL | 2.3911e-05 | 0 | 4.0527e-07 | solved/132 | 8 | SAFE_STALL |
| 31 | MI→STOP | 3.39 | MI/100 | PASS | 0 | 0 | 1.1047e-07 | 无 | 7 | SAFE_STALL |
| 43 | IA→STOP | 3.14 | IA/100 | PASS | 9.8848e-06 | 0 | 8.0979e-08 | 无 | 1 | SAFE_STALL |
| 48 | MI→STOP | 5.47 | MI/100 | PASS | 1.1847e-06 | 0 | 2.2777e-07 | 无 | 0 | SAFE_STALL |
| 49 | MI→STOP | 7.38 | MI/100 | PASS | 0 | 0 | 3.162e-07 | 无 | 0 | SAFE_STALL |
| 50 | MI→STOP | 0.96 | MI/100 | FAIL | 5.753e-05 | 0 | 4.1003e-07 | solved/156 | 6 | GOAL_REACHED |
| 59 | MI→STOP | 5.4 | MI/100 | PASS | 0 | 0 | 1.1509e-07 | 无 | 0 | SAFE_STALL |
| 92 | MI→STOP | 6.52 | MI/100 | PASS | 0 | 0 | 1.7398e-07 | 无 | 1 | SAFE_STALL |

样本 19/50 的主候选 CBF 残差分别约 2.39e-5 / 5.75e-5，**均被拒绝**；
同一 QP 冷启动后分别 132/156 次 solved 并验证通过才输出。
样本 43 首次残差 9.88477e-6 接近但未超过 1e-5，记录该边界事实，不宣称残差为零。
[完整 14 例主/重试字段](phase5_1_logs/old_14_comparison.csv)；
[全程 158 次数值事件（含 q、nominal、原始残差和耗时）](phase5_1_logs/numerical_events.csv)。
旧 STOP q/nominal 快照固化在 tests/data/phase5_stop_cases.yaml。

## 4. 接受来源、重试与剩余 STOP 分类

共 132059 次主求解、132059 个获准候选，每一个均通过独立验证：

| 来源/计数 | 次数 |
| --- | ---: |
| PRIMARY_OPTIMAL | 131901 |
| PRIMARY_VERIFIED_SUBOPTIMAL / PRIMARY_NUMERICAL_BUT_VERIFIED | 135 |
| RETRY_OPTIMAL | 22 |
| RETRY_VERIFIED_SUBOPTIMAL / RETRY_NUMERICAL_BUT_VERIFIED | 1 |
| verified suboptimal 合计 | 136 |
| retry count / success / failure | 23 / 23 / 0 |
| remaining STOP | 0 |
| GENUINE_OR_REFERENCE_UNRESOLVED | 0 |
| RUNTIME_NUMERICAL_FAILURE | 0 |

主状态：solved=131901、inaccurate=77、maximum iterations=81。
重试频率 23/132059 = **0.0174164578%**；135+1 是被接受的数值事件，绝不计作 SAFETY_STOP。
不存在剩余 STOP，因此没有需要归因的 runtime rejection；不能把 SAFE_STALL 重新归类成 numerical failure。

## 5. 独立验证硬门

全部获准候选中的最大 CBF violation = 9.938678503448872e-6，最大 joint violation = 5.6620453782317264e-6，
均在固定 1e-5 数值容差内。raw min slack=-2.75519876260835e-10，max slack=8.027155733552633e-7 m/s，
远低于原 STOP threshold=.02 m/s。无任何未经验证的接受事件。
状态不绕过 finite/维度/原始 CBF/真实 joint damper/slack 检查；输入非法和最终拒绝保持 STOP+Zero(nv)。

## 6. Offline reference diagnostic

剩余 STOP 输入是空集，参考工具对该文件正常运行并写出仅表头的 [remaining_reference.csv](phase5_1_logs/remaining_reference.csv)。
此外对**原 14 个旧 STOP 数学问题**离线 cold 100/400/10000 做补充诊断，未将任何参考解用于控制。
全部 14 个 cold 10000 参考最终 solved 且独立验证通过；精确原始残差、dual residual、objective、warm/rebuild 和计时见
[old_reference.csv](phase5_1_logs/old_reference.csv)。各例达到 solved 的参考迭代数：

| index | cold 10000 实际迭代 | 独立验证 |
| --- | ---: | --- |
| 1 | 127 | PASS |
| 3 | 1943 | PASS |
| 6 | 101 | PASS |
| 11 | 106 | PASS |
| 12 | 105 | PASS |
| 17 | 105 | PASS |
| 19 | 132 | PASS |
| 31 | 127 | PASS |
| 43 | 127 | PASS |
| 48 | 115 | PASS |
| 49 | 139 | PASS |
| 50 | 156 | PASS |
| 59 | 145 | PASS |
| 92 | 160 | PASS |

原 sample 3 是旧唯一 update STOP。离线 cold 快照不复制该 warm-start 历史，故不可拿 cold 100 数值替代实时主结果。
该问题 cold 400 仍 max iterations，但候选已经通过安全验证；到 1943 次才 solved，直接展示最优性与安全可行性的区别。
本轮没有 reference-feasible runtime STOP 遗留，无需进入 fixed-capacity 重构。

## 7. 固定场景和 100/200 Hz

五个原场景均先预热一条，再分别在 100/200 Hz 测 5 条完整真实轨迹，总计 50 条计量轨迹。
环境/自避障仍 GOAL_REACHED，joint/trap 均 SAFE_STALL。所有场景/频率穿透=0、h<-1e-4=0、物理越限=0。
每个重复都检查日志汇总；joint/trap 的 non_goal_runs=5 是预期停滞，不是回归。

| 场景 | Hz | 终止 | avg ms | p95 ms | p99 ms | max ms | >1/>5/>10 ms |
| --- | ---: | --- | ---: | ---: | ---: | ---: | --- |
| free_space | 100 | GOAL_REACHED | 0.062918 | 0.067143 | 0.072256 | 0.131809 | 0/0/0 |
| free_space | 200 | GOAL_REACHED | 0.063840 | 0.068361 | 0.073340 | 0.253396 | 0/0/0 |
| environment_avoidance | 100 | GOAL_REACHED | 0.077795 | 0.101451 | 0.118743 | 0.357999 | 0/0/0 |
| environment_avoidance | 200 | GOAL_REACHED | 0.075942 | 0.097730 | 0.108165 | 0.191831 | 0/0/0 |
| self_collision_avoidance | 100 | GOAL_REACHED | 0.159361 | 0.213660 | 0.242943 | 0.489812 | 0/0/0 |
| self_collision_avoidance | 200 | GOAL_REACHED | 0.154251 | 0.207454 | 0.226552 | 0.510591 | 0/0/0 |
| joint_limit | 100 | SAFE_STALL | 0.048404 | 0.054864 | 0.063742 | 0.157900 | 0/0/0 |
| joint_limit | 200 | SAFE_STALL | 0.047627 | 0.053921 | 0.060790 | 0.309805 | 0/0/0 |
| local_trap | 100 | SAFE_STALL | 0.087656 | 0.096851 | 0.105463 | 0.175936 | 0/0/0 |
| local_trap | 200 | SAFE_STALL | 0.085402 | 0.093006 | 0.099457 | 0.184745 | 0/0/0 |

上述固定场景 retry=0，完整 step（不含 CSV）的 >5/>10 ms 也全为 0。
环境 100Hz 到达时间9.35s，最小 env h=0.00010629438m；自避障100Hz到达10.23s，min self h=0.00039705735m，与 Phase5 保持。
[全部轨迹 timing/FCL/限位日志](phase5_1_logs/trajectory_benchmark.txt)。

## 8. QP 分类 benchmark 和 retry 成本

benchmark_qp_robustness 读取原 100-case 实际逐步计时，按真实接受来源分类，不用 mock 或重新挑案例。
主求解耗时包括 setup/update+solve；retry_only 包括独立实例构造/setup/solve/释放；retry_step 包含完整 SafetyFilter。
CSV 写出和离线分析不计入 step。分位数采用仓库已有 floor(q*(n-1)) 定义。

```text
primary_solves=132059 verified_suboptimal_accepts=136 retry_count=23 retry_success=23 retry_failure=0 STOP=0 unverified_accepts=0 max_step_ms=1.211829 retry_frequency=0.000174164578
primary_solved_ms n=131901 avg=0.01140649464 p95=0.046905 p99=0.095906 max=0.38927 gt1ms=0 gt5ms=0 gt10ms=0
primary_verified_suboptimal_ms n=135 avg=0.2270794074 p95=0.37909 p99=0.405145 max=0.445839 gt1ms=0 gt5ms=0 gt10ms=0
retry_only_ms n=23 avg=0.389895 p95=0.644693 p99=0.748975 max=0.839571 gt1ms=0 gt5ms=0 gt10ms=0
retry_step_ms n=23 avg=0.7880019565 p95=1.066224 p99=1.152969 max=1.211829 gt1ms=3 gt5ms=0 gt10ms=0
all_step_ms n=132059 avg=0.0901237565 p95=0.204463 p99=0.275347 max=1.211829 gt1ms=3 gt5ms=0 gt10ms=0
```

本轮 retry 导致 **3 次 >1ms** 的 SafetyFilter step，最大 **1.211829ms**；>5ms/>10ms 都是0。
不能隐藏这部分成本，也不能由本机测量推断 RK3588 性能或硬实时保证。
性能数据采用正式目录单独运行结果；前期 /tmp 构建的预试数据不混入此表。

## 9. CTest、构建与告警

使用 arm_avoid Conda 环境，清除 ROS/PYTHONPATH/LD_LIBRARY_PATH 等外部注入，scripts/clean.sh 后完整构建。
GCC15.3、CMake4.4.3、Ninja1.13.2，C++17 RelWithDebInfo，-Wall/-Wextra/-Wpedantic。
完整 CTest **19/19 PASS**，其中原 Phase4 14项全部保留。
新增两项覆盖 verifier A–I、无 slack/维度/配置边界、真实约束下非最优 success=false 接受、
错误 Solved 候选拒绝、infeasible拒绝，以及一次同 P/q/A/l/u 冷启动重试。
原 Phase5三个测试仍通过；额外五场景双频benchmark完成。

**compiler warnings=0，CMake warnings=0**，没有抑制本工程告警。
最后仅加强测试和去除恒真日志条件，受影响目标重新编译并全量CTest通过；数学实现与上述实测一致。
[干净构建](phase5_1_logs/build.txt)、[最终增量构建](phase5_1_logs/final_build.txt)、[CTest](phase5_1_logs/ctest.txt)。

## 10. Git 和当前交付

实现提交 SHA：`ae1c1a83d1a1050860361eb3106cab91bbeeca08`。本行通过独立文档提交记录，不修改实现提交历史。
实现提交消息：`fix: improve safety QP numerical robustness`。常规 push origin main，不 amend、不 force、不改写历史。

已实现：typed QP quality/status、finite候选返回、独立原始单位验证、一次400次冷重试、
全部接受来源与两次残差诊断、原100样本复现审计、旧14快照与逐例跟踪、离线参考、真实轨迹和分类性能测量。

明确未实现：fixed-capacity/fixed-sparsity QP、Phase5.2优化、双臂、人形、ROS2/Gazebo、真机/libfranka、
RK3588、全局规划、动力学、加速度/力矩控制、二阶CBF以及连续时间/硬实时/硬件安全证明。
路线图 Phase0–5 DONE，Phase5.1 CURRENT；本轮完成后停止。
