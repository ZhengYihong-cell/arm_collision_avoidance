# 公共接口契约

所有类型位于 `arm_avoidance`，长度 m、旋转关节 rad/rad/s、状态时间 s、性能统计 ms。
空间数据默认属于 world frame。Phase 4 已实现 RobotModel、官方 SRDF CollisionEngine 和局部 CBF-QP SafetyFilter；控制系统尚未接入。

## actual、nominal、safe 三者分离

| 数据 | 来源 | 含义 | 是否可当作实际状态 |
| --- | --- | --- | --- |
| `RobotState.q/dq` | 传感器或底层控制器 | actual robot state | 是 |
| `NominalCommand.dq_nominal` | 大脑或规划器 | 无安全层时希望执行的速度 | 否 |
| `SafetyOutput.dq_safe` | SafetyFilter | 安全过滤后的速度命令 | 否 |

不能用目标关节角计算当前碰撞位姿，也不能将 `dq_nominal` 写入 `RobotState.dq` 伪装为反馈。

## RobotState 与 NominalCommand

`RobotState` 包含 `stamp_s=0`、动态 `q` 和 `dq`。默认向量为空，不代表一个有效机器人状态。
`NominalCommand` 只包含动态 `dq_nominal`。

`q.size()` 对应模型配置维度 nq；`dq.size()`、`dq_nominal.size()` 和未来 `dq_safe.size()`
对应速度维度 nv。固定基座普通旋转链通常 nq=nv；保留配置四元数导致 nq≠nv 的扩展空间，
不在 Phase 1 实现浮动基座。旋转关节采用 rad/rad/s；未来平移关节采用 m/m/s，配置四元数
为无量纲，届时适配器必须显式说明。7、14、15 自由度是测试输入，不是核心模板维度。

## Obstacle

字段为 `id`、`type`、`position_world`、`orientation_world` 和 `size`。
类型包括 SPHERE、BOX、CAPSULE。姿态表示局部坐标到 world 的旋转，默认单位四元数；
当前后端验证有限性、非零范数并归一化，不能默认接受 NaN 或零四元数。

`size`：Sphere=[半径,0,0]；Box=[x全长,y全长,z全长]；Capsule=[半径,圆柱段长,0]，局部 z 轴。
默认零尺寸只是初始化值，不构成有效碰撞对象。周期内障碍物标识与几何拓扑应稳定。

## DistanceResult

| 字段 | 契约 |
| --- | --- |
| `object_a` / `object_b` | 对象身份，最近点顺序严格对应 A/B |
| `distance_m` | 默认/空集合 +inf；分离时非负表面距离，碰撞时为 0 |
| `nearest_point_a_world` | A 上最近点，world，m |
| `nearest_point_b_world` | B 上最近点，world，m |
| `normal_world` | 严格为 B -> A 的无量纲单位向量 |
| `in_collision` / `penetration_depth_m` | FCL 接触标志与独立非负穿透深度，m |
| `normal_valid` / `nearest_points_valid` | 法向和分离表面见证点的有效性，不能忽略 |
| `owner_link_a` / `owner_link_b` | 机器人 owner，环境为空 |
| `is_self_collision` | 对象对是否属于机器人内部，不表示已经发生穿透 |

当最近点足够分离，`n=(p_A-p_B)/||p_A-p_B||`；当重合或几乎重合，公共结构保留零方向，
不自动 normalized。碰撞法向从 FCL contact 转为 B -> A；同心球法向无效。
穿透的最近点字段存放 FCL contact position，nearest_points_valid=false，不冒充两个表面见证点。
默认 +inf 和空对象名称不能作为“环境安全”的证据。

Smoke 使用真实 FCL 0.7，核对距离、几何指针身份、两个最近点世界坐标，且交换调用顺序
再次核实 nearest_points 对应输入对象的顺序。

## SafetyInput、SafetyOutput 与 TimingStats

`SafetyInput` 聚合 `robot_state` 与 `nominal_command`，不包含实际避障计算。
`SafetyOutput` 包含 `dq_safe`、`minimum_distance_m`、`status`、`active_constraints`、`timing`。
`active_constraints` 是距离证据列表，不是已组装的 QP 系数矩阵。

`SafetyStatus` 包含 SAFE、WARNING、CRITICAL、STOP，Phase 4 判据见下方。
默认 `SafetyOutput.status=SAFE` 按请求保留，但默认构造对象没有执行过安全检查；
`dq_safe` 为空、最小距离为 +inf。严禁把这些默认值当作安全保证或下发命令。
`TimingStats` 的 fk/collision/jacobian/qp/total 均初始化为 0 ms，不是测量结论。

## 模块接口

`RobotModel` 在 Phase 2 提供 initialize、initialized、nq、nv、jointNames、frameNames、
positionLowerLimits、positionUpperLimits、velocityLimits、isWithinPositionLimits、
updateKinematics(q)、frameExists、framePoseWorld、frameJacobianWorld 和 pointJacobianWorld。

`Pose3d.position_world` 是 frame 原点的 world 位置，`orientation_world` 是局部到 world 的
Eigen 单位四元数。公共接口不再返回 SE3 或具体后端对象。

frame Jacobian 为 6×nv，前 3 行是 frame 原点线速度，后 3 行角速度，全部使用 world 轴。
pointJacobianWorld 的输入 **point_in_frame 是局部固定坐标**，输出 3×nv world 线速度矩阵。
旧 pointLinearJacobianWorld 的 world 点参数保留显式转换适配。两类新 Jacobian 查询均提供
按值返回与预分配输出版本；只有后者避免结果矩阵分配。

固定基座后端一次性建立 Model/Data 和名称缓存，不同 q 更新 FK；新状态首次 Jacobian
查询刷新缓存。未初始化或未先更新 FK 抛 logic_error，未知/歧义 frame、维度错误、非有限
q 或非法输出尺寸显式拒绝。按值矩阵、线程共享及模型重配置不作硬实时保证。

`RobotModelConfig` 含 name、model_type、绝对 filesystem::path urdf_path、base_frame、tip_frame
和 reference_test_configuration。ConfigLoader::loadRobotConfig 按 YAML 文件目录解析 URDF
相对路径；该参考配置不是 actual state 或官方 home pose。模型加载后仍需验证维度、限位与
frame 存在性。详见 [Phase 2 设计](phase2_robot_model.md)。

`CollisionEngine` 是抽象接口，`FclCollisionEngine` 使用 Pimpl 隐藏 FCL。初始化接收
可变 RobotModel 引用与 CollisionModelConfig。模型生命周期必须覆盖 engine，之后不得绕过
engine 独立更新或重载同一模型；实例不可并发共享。`updateRobotState(q)` 更新 FK 和碰撞世界。
`queryMinimumSelfDistance`、`queryMinimumEnvironmentDistance`、`queryMinimumDistance` 返回
非负最小距离，空集合 +inf/空 ID；`queryActiveDistances(threshold)` 返回阈值内全部 primitive
pairs，包括碰撞，阈值含边界。返回容器及字符串可能分配，目前无容量/硬实时保证。

`setObstacles` 替换整个环境集合，重复/机器人冲突 ID 拒绝；验证失败保留旧集合。
`updateObstacle` 只修改已知 ID 的位姿，尺寸/形状变化明确拒绝；`removeObstacle` 注销对象，
未知 ID 返回 false；`clearObstacles` 清空对象与 manager。集合操作属于非实时重配置。
`primitivePoseWorld` 提供实际 FCL 对象位姿快照供诊断，不暴露 FCL 类型。

`CollisionPrimitive.local_pose` 表示相对 frame_name 的局部位姿，虽复用 Pose3d 字段名，
此处 position_world/orientation_world 的参考系是父 frame；后端显式与 frame world pose 相乘。
`CollisionPairFilter` 以排序后的 owner pair 为键，同 owner 自动过滤。FR3 的其他禁用项来自
官方 generated SRDF，保留原始 reason，禁止从碰撞结果自动补充。YAML 读取时规范化 A/B，
重复 canonical pair、空 reason 或来源版本与 geometry 不一致均拒绝。
`CollisionModelConfig.disabled_pairs` 保留完整 SRDF 集合；`effectiveDisabledPairs(config)`
只选取两端均有 primitive 的项，缺少几何的 link8 不报错。23 条官方记录当前生效 20 对。
`pair_source_type`、`srdf_path`、`srdf_sha256` 记录语义来源；路径相对 pair YAML 解析，
不要求运行时 SRDF 文件存在，不进行实时 XML 解析。仅邻接过滤不是完整 FR3 模型语义。


`CbfConstraint` 只存 `gradient`、`lower_bound` 与 `distance_result`，约定
`gradient^T*dq_safe >= lower_bound`。空梯度不是有效约束，本阶段没有 barrier 函数、
安全距离、增益或数学构造。对于距离导数，系数单位为 m/rad（旋转列），右端为 m/s。


## Phase 4 接口

`DistanceResult` 增加 `object_a_is_robot/object_b_is_robot`，不改变非负 distance/depth；
`signedClearance(d)` 在穿透时返回 -depth，分离时返回 distance。
`queryObjectPairDistance(a,b)` 使用真实 narrow phase 并保留顺序，拒绝非法 pair。

`DistanceConstraintBuilder::build(d,model,config)` 返回 DistanceLinearization：原始证据、signed clearance、safe distance、h、
1×nv gradient、recovery_mode、valid。模型必须与证据处于同一 q；环境 Jacobian 为零。
`CbfConstraintBuilder::build` 返回 gradient/lower_bound/h/safe_distance/recovery_mode/distance_result。
无效法向返回 invalid 或抛异常，由 filter 转为 STOP，不能静默丢弃。

`jointVelocityBounds` 从真实 URDF 限位计算硬上下界，明确限定标量关节；`buildSafetyQp` 构造 x=[dq,s]。
`QpSolver::solve(QpProblem)` 接收 P/q/A/l/u，返回 solution、success、status、iterations、objective、
setup_update_ms、solve_ms、max_violation、rebuilt。旧 Phase 1 未实现的 initialize/solve 占位签名由此正式替换。
OsqpEigenQpSolver 隐藏所有 OSQP 类型，独占数值 buffer，支持更新与重建。

`ConfigLoader::loadSafetyConfig(path)` 读取必需 safety/solver 字段并校验。
`SafetyFilter::initialize(safety_yaml)` 读取同目录 robot/collision_model/collision_pairs YAML；
依赖注入重载接收已初始化的 unique_ptr<Model/Engine/Solver> 和配置，接收方拥有生命周期。
engine 必须引用传入的同一个 model，不能保持可变外部别名。
`ready()` 初始化成功为 true；未初始化 step/updateObstacles 抛 logic_error。
`step(SafetyInput)` 返回速度与诊断，运行失败 STOP+Zero(nv)。

`updateObstacles` 是显式快照更新，同 ID/形状/尺寸仅更新 pose；变化时才 setObstacles。
更新失败锁存 invalid，直到完整快照成功；期间 step 必须 STOP。

`SafetyOutput.diagnostics` 包括 solver_success、qp_status、qp_candidate_available、qp_iterations、qp_rebuilt、
分阶段构造/求解耗时、max_qp_violation、max_cbf_slack_mps、nominal_safe_velocity_error_norm、reason、
以及和 active_constraints 同序的 CbfDiagnostic 列表（gradient/lower/h/safe_distance/slack/recovery）。
`minimum_distance_m` 是全局非负最小距离；穿透程度看对应 DistanceResult。
`TimingStats.fk_ms` 包含 FK 与 FCL transforms/AABB 更新；collision_ms 包含活跃与最小距离查询；
jacobian_ms 为距离线性化；qp_ms 为后端调用全程；total_ms 为整个 step。

SAFE：无碰撞活跃约束且求解成功；WARNING：活跃且无穿透；CRITICAL：存在恢复约束；
后三者中的 WARNING/CRITICAL 都要求成功且 slack 不超阈值。
无效状态/法向、不可能的关节界限、QP 失败、更新错误或 slack 超阈值均 STOP。
STOP 的零速度不保证满足恢复约束；其诊断描述候选求解，不能当作已验收的输出命令。

求解成功仅接受 Solved 与原始单位最大约束违反 <=1e-5；内部终止容差取 YAML 的 0.1 倍，
ADMM rho=1、adaptive interval=10、max_iterations=100。完整数学与适用条件见 [设计](phase4_cbf_qp.md)。

## Phase 5 仿真接口（独立 namespace / library）

`arm_avoidance_sim::NominalController::compute(RobotState,goal)` 返回 NominalCommand，无碰撞/CBF 依赖。
`JointSpaceAttractor(gain,velocity_limits)` 复制真实速度幅值，按动态维度逐关节限幅 nominal。
`SimulationConfig` 含 dt/max_time/goal position+velocity tolerance/stall speed+duration，均从 YAML 加载且必须有限为正。
`SimulationScenario` 含 name/q_start/q_goal/obstacles/controller_gain/config；起点须物理合法，目标允许越界以测试限位保护。
`ClosedLoopSimulator(root).run(scenario,filtered)` 返回 SimulationResult；每次 run 初始化独立 solver，baseline 同样查 FCL。
可注入 SafetyStep callback 验证 STOP/错误输出契约，正式默认调用原 Phase 4 filter；注入不是二次修改真实 dq_safe 的后处理器。

SimulationTermination：GOAL_REACHED、SAFE_STALL、SAFETY_STOP、TIMEOUT、INVALID_STATE。
SimulationStepLog 保存 pre q/dq_actual/nominal/safe、attempted q_next、integrated、post FCL/tip/goal、QP/计时与原因。
STOP 行 integrated=false，q 和实际时间不推进；非法 attempted q_next 保留在日志但不应用。
SimulationResult 保存路径、最小 clearance/h、穿透/物理/margin 违反、首次违反、干预、动态维度/重建及完整逐步记录。
SAFE_STALL 描述当前安全停滞，历史 margin 违反另行保留；TIMEOUT 只在时限耗尽时使用。
`writeCsv(path,result)` 在循环外写出并返回写盘耗时，不成为 core runtime 依赖。
CSV 时间和状态对齐规则、全部单位见 [Phase 5](phase5_closed_loop.md)。

## Phase 5.1 求解候选契约

`QpResult` 新增 typed `solver_status`、`solution_quality`、`has_candidate`、原始 residuals 和 `warm_started`。
字符串 `status` 保留 OSQP 原话；旧 `success` 仅是通用 QP 的 Solved/残差检查，不能判断机器人安全。
所有后端需显式填 `has_candidate` 和状态枚举，只有 legacy success=true 不会获准。
`solveCold(problem, max_iterations)` 默认不支持并失败；OsqpEigen 实现创建独立实例，warm_start=false。
`SafetyDiagnostics.solver_success` 为兼容旧接口，表示候选经安全门且允许使用，**不表示最优**；
最优性看 `solution_quality`，来源看 `accepted_from`。`candidate_verified` 只表示几何/边界验证，
最终接受还需允许的后端状态，因此显式 infeasible 即使携带有限向量也 STOP。
`primary_verification` 和 `verification` 分别保存主候选及最终候选的原始残差；旧 CBF slack 显示字段仍投影至零，
接受判据使用未投影原值。QP 重建计数仍指主求解；retry_used 单独表示额外冷启动。

## Phase 6 组合模型与分类

`CompositeRobotModel` 实现同一 RobotModel，实例 q/v offset 由列表生成。frame/point Jacobian 使用全局 world，
其他实例的列精确为零；不应在调用层给子模型单独更新状态。`loadRobotSystem(directory)` 返回已初始化模型、
组合碰撞配置、tip列表和reference q；模型类型只在初始化入口区分。
`DistanceResult.category` 及 primitive.robot_instance/self_category 为显式元数据；is_self_collision 保持两端均机器人语义。
`queryMinimumCategory` 为 FCL 树查询。`SimulationScenario.robot_config_directory` 空值保持原单臂路径，
YAML 指定时相对于场景文件解析。SimulationStepLog 记录每类计数及所有 pair 的标签，旧 CSV 前部列继续保留。
