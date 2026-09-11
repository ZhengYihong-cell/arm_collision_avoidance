# 性能预算：仅设计目标

下表是未来控制周期的设计目标，**不是已验证的数据**。Phase 2 已增加纯运动学 benchmark，碰撞模型和避障 QP 尚未实现；smoke 和 CTest 的耗时不能代替在线算法 benchmark。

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
