# 性能预算：仅设计目标

下表是未来控制周期的设计目标，**不是已验证的数据**。Phase 2/3/4 已增加运动学、碰撞与 CBF-QP benchmark；smoke 和 CTest 的耗时不能代替在线算法 benchmark。

| 阶段 | 目标 |
| --- | --- |
| FK | < 1 ms |
| Collision | < 2 ms |
| Jacobian | < 1 ms |
| QP | < 1 ms |
| Total | < 5 ms |

各模块上限不能机械相加作为已满足总周期的证明；Total 还包含编排、约束构造与数据更新。
当前提供的 Stopwatch 只使用 steady_clock 计量，TimingStats 默认零值不代表开销为零。

未来必须分别在 x86-64 开发机和 RK3588 ARM64 板端测量，记录 CPU、频率策略、操作系统、
编译器、依赖版本、编译参数、关节数、几何数、活跃 pair 数、约束数和 QP 迭代设置。
应区分初始化、预热和稳态周期，记录均值、p50/p95/p99、最大值、超时次数及原始样本。

初始化阶段须预分配 Model/Data、碰撞世界、pair 缓冲、Jacobians、稀疏模式和求解器工作区。
周期内禁止重复读取模型或创建整个 FCL 世界，并应检测内存分配、日志 I/O 和线程调度影响。

后续容量边界、退化最近点、QP 不可行、最大迭代和状态过期都要覆盖；性能达标与正确性
验证需要分别进行。当前 `benchmark_fr3_kinematics` 测量 x86 纯运动学，结果见 phase2_acceptance.md；没有 ARM 实验结果。

## Phase 3 距离层测量

x86 暂定目标：update+self 的 p99 <0.5 ms，update+self+简单环境的 p99 <1.0 ms。
采用官方 SRDF 后的两模式结果见 phase3_1_acceptance.md：每项预热 1000、采样 10000，单线程、三个静态环境物体。
reference q 与固定 seed 的 256 姿态序列分开记录。query-only 项的 FK/几何更新放在计时外，
组合项包含更新；解析、geometry 创建不计时，active 返回结果的分配/排序在计时内。

原 Phase 3 的过滤缺少官方 SRDF 语义，因此旧 500/500 collision 及对应早停性能不能作为
完整官方模型的结果。Phase 3.1 对 reference 和相同 seed 的 random 序列重新测量，验收使用
完整 30 primitive 模型中的正距离样本，不依赖 link0/link7 子集。性能只针对当前 x86 工作负载，
不证明完整控制周期、硬实时上界或 RK3588 性能。

## Phase 4 安全过滤测量

当前 x86 i7-12700H 完整 step 工程目标：0~5 active 时 p99<0.5 ms，较多 active 时 p99<1.0 ms。
这是目标，不是验收硬门槛；约束正确性、失败策略优先，不减少约束迎合性能。
`benchmark_fr3_safety_filter` 覆盖零、五条和多条活跃约束，每项预热 1000、采样 10000。
分别输出距离线性化、CBF 构造、QP 构造、同维度 update/warm solve、变维 setup/solve、full step。
每项报告 avg/p50/p95/p99/max，并报告迭代数、slack、失败/STOP 数。

场景搜索和 YAML/URDF 解析在计时外；full step 内含所有状态验证、FK、FCL 更新/查询、分配和原始约束复核。
输入是固定 q/nominal 重复，warm solve 数据不代表动态轨迹/活跃集变化。
变维测试显式切换维度，setup 与之后的 solve 分开报告；不能只看 warm solve 估计最坏延迟。
没有零分配或硬实时承诺，也没有 RK3588 结果。真实结果见 [Phase 4 验收](phase4_acceptance.md)。

## Phase 5 真实轨迹基准

`benchmark_fr3_closed_loop` 对固化 environment/self、dt=.01/.005 各完整预热一次，再独立重跑 5 次闭环。
q 每步实际变化，包含活跃集变化与冷 QP setup；不把 Phase 4 固定 q warm benchmark 当作闭环性能。
SafetyFilter 时间与 full simulation step（额外 FCL 步后核验、名义控制和内存日志）分开；CSV 在循环后计时。
统计 avg/p50/p95/p99/max、>1/>5/>10 ms 次数、rebuild/update、维度变化与迭代分布。
100/200 Hz 分别参考 10/5 ms 周期，结果只是 x86 开发机观测，不证明 RK3588、真实控制器或硬实时上界。

Phase 4 参数未调优。固定避障轨迹能通过不代表随机轨迹全部收敛；Monte Carlo 的 QP 停止（包括 rebuild 调用中停止）必须公开。
固定容量 QP、重建后的 warm start、冷启动收敛预算是未来优化候选，本阶段不重构这些策略。
结果见 [Phase 5 验收](phase5_acceptance.md)。
