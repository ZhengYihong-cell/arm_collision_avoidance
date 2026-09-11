# Phase 6 — Dual FR3 Unified 14-DOF Collision Avoidance

## 一个系统、一个 QP

左右 FR3 各有七个关节，总 q/dq 为 [left,right]。两条独立 SafetyFilter 无法表达同一相对距离对双方速度的约束，
因此本阶段使用一个 CompositeRobotModel、一个 FclCollisionEngine 和一个 SafetyFilter。
QP 的速度部分为14维，额外变量仅为原有各 CBF slack；没有 DualArmQpSolver 或复制两套算法。

ClosedLoopSimulator 仍只有一份积分和终止逻辑。原先构造 PinocchioRobotModel 的位置改为通用 loadRobotSystem，
默认目录 config/fr3 保持单臂；场景可以显式指定其他机器人配置目录。
步后物理核验使用独立模型/碰撞实例，不与 SafetyFilter 共享可变 FK 缓存或求解状态。

## 实例、命名空间与布局

RobotInstanceConfig 包含 name、shared_ptr<RobotModel> 和 base_pose_world。
CompositeRobotModel 拒绝重复/空/带斜线实例名、未初始化模型、重复模型指针以及非法基座位姿；
禁止复制组合模型，防止误共享 mutable FK 缓存。调用者不得在运行中独立重载或更新子模型。
初始化按照任意长度实例列表计算 q_offset/v_offset，拼接底层实际限位、frame 和 joint 名，不写死2或7。

Phase6 固定布局：left=(0,+.35,0)m，right=(0,-.35,0)m，两者 xyzw=(0,0,0,1)。
这是一对相距.7m、朝向一致的 side-by-side 固定安装基座，不增加自由度。
模型仍指向同一个原官方 Arm3R URDF，但各自持有独立 Pinocchio Model/Data。
配置在 robot_system.yaml；测试和运行不动态移动基座。

q顺序由 YAML instances 顺序给出，当前 left q/v offset=0、right=7。
frame是 left/link0…link8、right/link0…link8；joint是 left/joint1…joint7、right/joint1…joint7。
未知 frame 查询抛异常，frameExists 按既有接口返回false。

## 固定基座坐标变换

对每个 frame，T_WF=T_WB*T_BF，p_W=R_WB*p_B+t_WB，R_WF=R_WB*R_BF。
底层模型的 world 是其基座坐标系，组合模型的 world 是统一 global world。
所有 FCL 最近点、B→A 法向、障碍物及两个 tip 都表达在 global world。

底层 frame Jacobian 上三行为 frame 原点线速度、下三行为角速度，均在 base/world 轴表达。
固定基座仅对两块左乘 R_WB，再放入相应 v_offset 列，其他实例列精确置零。
不加 translation×omega：这里改变的是表达坐标轴，速度参考点始终为同一个 frame 原点。
pointJacobian 的输入保持 frame 局部固定点，只旋转其速度 Jacobian，再嵌入全局列。
每周期 updateKinematics 只提取实例 q slice 并更新已有模型，不加载 URDF。

单元测试对左右 tip 的全部14列执行 eps=1e-7 中心差分，分别检查线速度、角速度和偏移点。
额外测试右基座 translation=(.2,-.4,.15)m、yaw=pi/2，证明公式不依赖 identity；此变换只在专门单元测试，
不改生产固化布局。

## 碰撞资产和 SRDF

buildCompositeCollisionConfig 在启动期复用原30个 primitive 描述并 namespace，得到60个，不复制或修改 URDF、mesh或膨胀几何。
每个对象携带显式 robot_instance 和 self_category，owner/frame/id 全局唯一。
原官方 generated SRDF 2.9.0 的 disabled pairs 分别加 left/ 和 right/。
固化 collision_pairs.yaml 在启动时与 builder 的准确展开结果及上游 provenance 校验一致，拒绝额外/缺失禁用项。
同 owner 仍自动过滤，跨臂全部900个 primitive pair 默认启用；left/link1-right/link3 不受单臂禁用对影响。

FCL 继续使用 DynamicAABBTree 的 robot/environment 双 manager。
queryMinimumCategory 通过树 callback 中的显式类别过滤取得各类最小距离，不引入生产穷举。
SELF_LEFT、SELF_RIGHT、INTER_ARM、ROBOT_ENVIRONMENT 是本阶段类别；SELF 保留通用单模型或其他实例内类别。
legacy is_self_collision 仍表示两端都是机器人，含 inter-arm；具体安全距离取 category。
500 个物理合法随机双臂 q 的 filtered brute-force 只位于测试，独立创建 FCL 对象，比较所有类别最小距离和完整活跃集。

## 跨臂距离梯度

已有 DistanceConstraintBuilder 对两端都查询组合模型 point Jacobian，直接计算：

`g = nᵀ(J_A - J_B)`，其中 `n` 从 B 指向 A。

左端 J_A=[J_left,0]，右端 J_B=[0,J_right]，故自然得到 [nᵀJ_left,-nᵀJ_right]。
两臂同时进入同一条 CBF 和同一个14D速度优化问题，不另写跨臂梯度公式。
物体互换会同时翻转法向及端点差，距离梯度物理意义一致。

固化20个不同、光滑 sphere-sphere inter-arm pair，距离.01–.10m，对全部14列做真实 FCL exact-pair 中心差分。
测试不搜索、不按误差挑选样本；同时用真实 FCL 小步验证 +JAᵀn 分离、+JBᵀn 靠近、−JBᵀn 分离。

## 安全参数与数值策略

原单臂配置字节保持；双臂复制同样数值并增加 inter_arm_safe_distance_m=.03。
这.03m是**官方已膨胀 coarse 包络之间的额外 margin**，不是未膨胀真实外壳的物理6cm间距。
距离分类只选择合适的 safe distance；其余 CBF 数学、joint damper、slack权重、停止阈值、OSQP和验证器不变。

所有接受候选仍须通过 Phase5.1 独立验证：finite/维度、原始 joint bounds、CBF rows、slack非负及阈值。
非最优可行解保留原 solver status，标记 FEASIBLE_SUBOPTIMAL；不可行 numerical候选最多同问题冷启动400次。
最终拒绝保持 STOP+Zero(nv)，不把 dq_nominal 当故障回退。没有为双臂另写solver policy。

## 固定场景和统计

五个场景：dual_free_space、inter_arm_crossing、simultaneous_self_interarm、dual_environment、dual_trap。
双臂都运动；free验证透明性，crossing验证基线穿透→过滤后到达，多约束验证self/inter同周期，
environment复用原单臂环境场景并按左安装位姿变换静态障碍物，trap验证局部停滞。
离线搜索seed20260911找到crossing trial9、多约束trial478，结果固化；搜索目标是合适验收场景，
该工具 EXCLUDE_FROM_ALL，不被测试/benchmark/Monte Carlo调用。没有根据 Monte Carlo 失败修改场景或采样规则。

Dual Monte Carlo 从真实限位均匀生成14D start/goal，固定seed20260911，仅当初始任一self/inter碰撞时重采样。
目标不筛选、初始位于额外margin内也保留。所有100例终止和完整filtered CSV保存在.cache/phase6；
发生碰撞的unfiltered轨迹也保存。非最优、retry和STOP由solver诊断分别统计，不能把SAFE_STALL说成全局可行性证明。

CSV 包含14D q/q_next/actual/nominal/safe、两个global tip、每类distance/h/contact/active count，
并逐对保存 objectA|objectB:category、主/重试验证及分阶段计时。QP大小按真实active数计算。
benchmark 的 CollisionEngine_ms=更新FK/几何+AABB+距离查询，distance_linearization_ms为距离线性化，
QP_ms含候选验证/一次retry，SafetyFilter_ms为调用总时间；full_closed_loop_ms另含步后FCL、积分和日志整理，不含写盘。

本阶段保留动态稀疏模式QP和动态分配，记录容量与延迟用于后续优化，不声明硬实时或RK3588性能。
