# Phase 5：单 FR3 闭环运动学避障

Phase 4 只回答一个姿态下允许什么速度；Phase 5 把这个速度用于 Euler 积分，再以新姿态重新计算 FK、FCL、CBF 和 QP。
它是 **kinematic closed-loop simulation**，不是机器人动力学、硬实时控制或真机安全证明。
本阶段保持 Phase 4 `safety.yaml`、求解设置、官方 coarse geometry 和 SRDF 完全不变。

## 结构与模块边界

```mermaid
flowchart LR
    State[实际 q_k / 上一步实际速度] --> Nominal[JointSpaceAttractor]
    Goal[固定关节目标] --> Nominal
    Nominal -->|dq_nominal| Filter[Phase 4 SafetyFilter]
    State --> Filter
    Filter -->|dq_safe| Integrator[Euler 积分]
    Integrator --> Check[物理限位 + 独立真实 FCL]
    Check -->|q_next| State
    Filter -->|STOP| End[立即终止]
```

新增 `arm_avoidance_sim` 独立库，只依赖 `arm_avoidance_core`，核心库不依赖仿真。
`include/arm_avoidance_sim/` 放接口，`src/sim/` 放实现，`config/fr3/scenarios/` 放固化数据。
通过 `-DBUILD_KINEMATIC_SIMULATION=OFF` 可不构建该库；最终部署不需要携带仿真层。

`NominalController` 只接收 RobotState 和目标，输出 NominalCommand，不认识 FCL、CollisionEngine、CBF 或 SafetyFilter。
第一版 `JointSpaceAttractor` 使用

\[
\dot q_{nominal}=\operatorname{clip}(K_p(q_{goal}-q),-v_{max},v_{max}).
\]

速度幅值由 RobotModel 的真实 URDF 限位传入，没有硬编码 7DOF。Kp 来自 YAML。
当前 FR3 nq=nv=7；仿真显式限制标量关节 nq==nv，不支持浮动基座配置流形。

选择关节空间 P 控制器是为了单独观察 SafetyFilter 的闭环行为。
如果同时引入 Cartesian IK、任务 Jacobian、null-space 或轨迹规划器，就更难辨认避障效果来自哪个模块。
以后替换 nominal controller 不应改变 SafetyFilter。

## 每个离散周期

1. 检查 q_k 有限且在物理位置限位内。
2. 创建实际状态：q=q_k，dq=上一步实际应用的速度，初始 dq=零。
3. 名义控制器按同一固定目标计算 dq_nominal。
4. 静态障碍在 run 初始化时各登记一次；本阶段场景没有周期障碍更新。
5. 调用 SafetyFilter.step；STOP 立即记录并终止，没有时间或状态推进。
6. 记录当前状态、命令及求解诊断。
7. 唯一积分为 `q_next=q+dt*dq_safe`。
8. 检查积分后物理限位，再用独立模型/FCL 重新查询新状态。
9. 根据目标、停滞、穿透和时限判定是否继续。

积分器绝不再次限幅 dq_safe，也不 clamp q。即使注入的错误速度产生非法 q_next，也记录尝试值并返回 INVALID_STATE，保持最后合法状态。
真实 SafetyFilter 返回 STOP 时，不能继续用零速度跑满时间后称为 SAFE_STALL。
测试注入故意返回 STOP+非零速度，确认这个分支连非零输出也不会积分。

filtered 若积分后出现 penetration，立即以 SAFETY_STOP 结束，保留该步和之前的全部历史（因此有足够的前 10 步，若启动后不足 10 步则只能保留已有历史）。
不执行穿透后的继续积分或未经验证的恢复。
Unfiltered baseline 则继续运行相同 nominal，持续检测并记录穿透，才能量化如果没有安全层会怎样。

## 连续 CBF 不等于离散安全

Phase 4 使用 `g*dq+s>=-alpha*h`，这是当前状态的一阶速度条件。
在有限 dt 的 Euler 步中，曲率、最近点切换、slack 和求解误差都会影响实际新距离。
因此不能仅检查 QP 不等式就宣布整条轨迹安全。

每个新姿态都由真实 FCL 检查：

\[
h_{self}=d_{self,signed}-.02,\qquad h_{environment}=d_{environment,signed}-.03.
\]

距离仍使用官方已膨胀 coarse envelope；已有 .03 m inflation，不能把额外 margin 简单相加解释为真实外壳距离。
Phase 3 的非负 minimum distance 在遇到碰撞时可以早停；为了记录真正的最小 signed clearance，
仿真在碰撞状态额外查询全部碰撞对并取最大 penetration depth，不把某个零距离当作最深穿透。

起点和每个积分后姿态均进入安全摘要。普通固定避障场景要求 penetration_depth=0，`h<-1e-4 m` 计数为零。
同时记录所有负 h 的首次时间，不能把小误差 clamp 为零。
100 Hz 使用 dt=.01 s，200 Hz 使用 dt=.005 s。两种频率只改变 dt，不更换目标、障碍、gain 或 safety 参数。
仿真不 sleep，不模拟控制器周期等待；这里的 Hz 是积分采样频率，而非运行进程的实时调度保证。

## 目标与终止状态

| 终止状态 | 含义 |
| --- | --- |
| GOAL_REACHED | `||q_goal-q||inf<goal_tolerance` 且 `||dq_safe||inf<goal_velocity_threshold` |
| SAFE_STALL | 目标仍未达到，速度持续低于阈值；从未穿透，当前两类 h 均 >=-1e-4 |
| SAFETY_STOP | SafetyFilter 拒绝，或 filtered 初始/积分后发现穿透；立即终止 |
| TIMEOUT | 用尽最大模拟时长，仍未完成 |
| INVALID_STATE | 起点非法、输出速度非法或 Euler 后物理限位非法 |

SAFE_STALL 描述当前安全停滞，不能抹去历史 margin 违反。摘要始终保留起点与轨迹的最小 h、违反次数及首次时间。
这点对 Monte Carlo 尤其重要：允许无碰撞但已经在 safety margin 内的起点，不能因为结果不漂亮而重新抽样。

固化场景参数为 Kp=.4 /s、dt=.01 s、max_time=40 s、goal tolerance=.02 rad、goal speed threshold=.02 rad/s，
stall speed threshold=.005 rad/s、stall time=.5 s。
使用 .005 的原因是 `.005/Kp=.0125 rad` 小于目标容差，可避免普通 P 控制器在尚差 .0204 rad 时被过早判停滞。
这些是 simulation/nominal 参数，不修改 Phase 4 安全参数。

## 五个固化场景

- `free_space.yaml`：从 reference 出发的小关节运动，无环境对象，整个轨迹没有碰撞活跃约束。要求到达目标且最大干预范数 <1e-5。
- `environment_avoidance.yaml`：同一静态球环境与 nominal，未过滤轨迹真实穿透；过滤轨迹避开膨胀包络并到达目标。
- `self_collision_avoidance.yaml`：未过滤轨迹不一定穿透，但明显越过 self safe margin；过滤后 h 保持非负并到达目标。
- `joint_limit.yaml`：joint4 目标在物理上限外 .1 rad，名义速度继续向上限推进；过滤器在安全边界外减速到 SAFE_STALL，实际物理限位不违反。
- `local_trap.yaml`：沿环境案例方向的目标落在障碍包络内。过滤器无穿透但到不了目标，预期 SAFE_STALL。这是故意不可安全达到的目标，用来展示局部过滤器不能保证任务可达，不能把它冒充绕障成功。

后两种场景的目标失败不是一概的算法 bug；必须根据任务是否可达、nominal 是否提供绕行方向来解释。
CBF-QP 只是尽量保留名义速度的局部安全层，不会自动规划全局绕障路径，也不保证可行目标一定可达。

环境/自避障使用离线固定 seed=20260911 搜索，工具为 `tools/search_phase5_scenarios.cpp`，默认不构建，不属于 CTest。
环境第 6 个候选初次闭环遇到 QP 最大迭代 STOP；第 9 个候选成功。self 第 15556 个候选首次进入完整模拟即成功。
这些索引包含前置几何检查，完整闭环分别尝试 2/1 组。固化前同时检查 100/200 Hz。
此搜索用于构造演示，不能当成成功率实验；测试与正式验收只读取已提交 YAML，不重新搜索或选择结果。

## 日志与指标

`SimulationStepLog.q/dq_actual` 是调用前真实状态；`dq_nominal/dq_safe` 是该次控制结果。
`q_next` 是尝试的 Euler 结果，`integrated` 明确是否应用；`post_*` 距离、h、tip、goal error 来自实际积分后状态，STOP 时沿用当前状态。
`time_s` 为控制调用前时间；已积分的 post 状态时间为 `time_s+dt`，STOP 的 post 状态仍在 `time_s`。

CSV 列覆盖关节向量、SafetyStatus、active 数、两类 signed clearance/h、最大穿透、slack、QP iterations/success/rebuilt、tip xyz、goal error、intervention、filter/full step time。
列名标明 rad/rad_s/m/mps/s/ms，布尔和计数字段有相应后缀。字符串按 CSV 双引号规则转义。
无环境对象时 environment clearance/h 为 inf，不伪造一个有限大数。baseline 的 solver_success=false/iterations=0 表示没有调用 QP；`filter_enabled=false` 防止把它的 dq_safe 列误认成已验证安全输出。

`intervention_norm=||dq_safe-dq_nominal||2`，大于 1e-5 才计为干预。
摘要还计算所有步的 max/mean intervention、关节空间路径长度、tip 路径长度、到达时间、最小距离/h、碰撞/越界次数。
所有原始 CSV 默认位于 `.cache/phase5/`，已由现有 .gitignore 排除，不提交大型轨迹日志。
CSV 在完整轨迹之后写入，单独统计写入耗时；不混入安全层性能。

## 动态活跃集与性能

每条真实轨迹重新运行完整闭环，不能固定 q 重复求解。统计活跃数变化、QP rebuild/update 次数、rebuild ratio 和 iterations 的 avg/p95/p99/max。
rebuild_count 包括第一步 setup；dimension_changes 只计相邻步 active count 改变。
同 active 数但 pair 身份改变仍可能使用同维度更新，这是 Phase 4 原有策略。

`benchmark_fr3_closed_loop` 对环境/self、100/200 Hz 各完整预热一条，再重新运行 5 条轨迹。
每次 run 建立新 solver，所以计时数据仍包含各条轨迹第一次的 QP setup；模型/文件加载位于周期计时之外。
SafetyFilter 时间只包围 step 调用；full step 包含名义控制、独立 FCL 步后查询、指标计算和内存日志保存，排除 CSV 写盘。
分别报告 1/5/10 ms 超时次数；full loop 另报 >5/>10 ms 次数。
这些只是 i7-12700H 桌面测量，不是 RK3588 结论或硬实时上界。

固定正常场景中的维度变化未导致 STOP，但不能推广到任意起点/目标。Monte Carlo 明确出现了重建调用中的求解停止：
必须保留 Phase 4 的 100 步上限、SolvedInaccurate 拒绝和 fail-safe，不为了成功率修改容差、slack 或 margin。
冷启动可行性/收敛、活跃集变化和固定容量 QP 是未来优化候选，本阶段不改写成固定最大维度 QP。

## Monte Carlo 规则

默认 seed=20260911、samples=100。gain/dt/horizon 等配置沿用 `free_space.yaml`，无环境对象。
用真实物理限位内 `[lower+1e-7,upper-1e-7]` 的均匀分布生成整对 start/goal。
仅当 start 自碰撞时整对重新抽样，并统计 resample 数；不拒绝 margin 内的合法无碰撞 start，也不拒绝碰撞或不可达 goal。
每个通过初始规则的样本完整运行 unfiltered/filtered 对照，失败不删除。

`.cache/phase5/monte_carlo.csv` 保存每对 q、终止分类、距离/h、首次违反时间、初始 h、slack 等摘要。
穿透、margin 违反和 SAFETY_STOP 样本额外保存 `monte_carlo_diagnostic_<index>.csv`，可检查停止前全部历史。
报告 GOAL_REACHED/SAFE_STALL/SAFETY_STOP/TIMEOUT/INVALID_STATE 与碰撞率，不把这些统计称为全局规划成功率。

## 构建、运行与复现

```bash
conda activate arm_avoid
./scripts/build.sh
ctest --test-dir build --output-on-failure
./build/apps/fr3_closed_loop_demo config/fr3/scenarios/environment_avoidance.yaml
./build/apps/fr3_closed_loop_demo config/fr3/scenarios/self_collision_avoidance.yaml
./build/apps/fr3_closed_loop_demo config/fr3/scenarios/environment_avoidance.yaml .005
./build/apps/fr3_phase5_monte_carlo 20260911 100
./build/apps/benchmark_fr3_closed_loop 5
```

默认 CSV 名是 `<scenario>.csv` 和 `<scenario>_unfiltered.csv`；显式 dt 运行增加 `_200hz` 等后缀，避免覆盖主结果。
场景配置可通过其他 cwd 的绝对路径传入；模型根由 CMake 配置，不依赖当前 cwd。
本环境没有 matplotlib，未安装新依赖；CSV 可直接交给 Python/MATLAB 离线分析。

快速 CTest 新增 simulator 契约、五场景、100/200 Hz 离散安全三项，不包含 100-case Monte Carlo。
测试还覆盖 STOP 不积分、错误 q 不 clamp、实际 dq 反馈、快速穿过目标不误判、CSV schema/转义、步后穿透保留前 10 步并立即终止。
完整验收摘要见 [Phase 5 验收](phase5_acceptance.md)。

本阶段不实现 ROS2/Gazebo/RViz、libfranka、FR3 hardware、双臂/人形、RK3588、动态预测、MoveIt/OMPL、全局规划、动力学、加速度/力矩/二阶 CBF、Drake/C-IRIS。
