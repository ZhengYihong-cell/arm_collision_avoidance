# 公共接口契约

所有类型位于 `arm_avoidance`，长度 m、旋转关节 rad/rad/s、状态时间 s、性能统计 ms。
空间数据默认属于 world frame。Phase 2 增加真实 RobotModel 运动学；碰撞、安全过滤和控制系统仍未完成。

## actual、nominal、safe 三者分离

| 数据 | 来源 | 含义 | 是否可当作实际状态 |
| --- | --- | --- | --- |
| `RobotState.q/dq` | 传感器或底层控制器 | actual robot state | 是 |
| `NominalCommand.dq_nominal` | 大脑或规划器 | 无安全层时希望执行的速度 | 否 |
| `SafetyOutput.dq_safe` | 未来 SafetyFilter | 安全过滤后的速度命令 | 否 |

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
未来输入需要验证有效性与归一化，不能默认接受 NaN 或零四元数。

`size` 的半径/直径、完整边长/半边长及胶囊轴向语义留待按类型规范，Phase 1 不作假设。
默认零尺寸只是初始化值，不构成有效碰撞对象。周期内障碍物标识与几何拓扑应稳定。

## DistanceResult

| 字段 | 契约 |
| --- | --- |
| `object_a` / `object_b` | 对象身份，最近点顺序严格对应 A/B |
| `distance_m` | 默认 +inf 表示尚未查询；分离时为非负表面距离，穿透策略后续规定 |
| `nearest_point_a_world` | A 上最近点，world，m |
| `nearest_point_b_world` | B 上最近点，world，m |
| `normal_world` | 严格为 B -> A 的无量纲单位向量 |
| `is_self_collision` | 对象对是否属于机器人内部，不表示已经发生穿透 |

当最近点足够分离，`n=(p_A-p_B)/||p_A-p_B||`；当重合或几乎重合，公共结构保留零方向，
不自动 normalized。后续 CollisionEngine 必须处理退化情形并定义有效性/失败传播。
默认 +inf 和空对象名称不能作为“环境安全”的证据。

Smoke 使用真实 FCL 0.7，核对距离、几何指针身份、两个最近点世界坐标，且交换调用顺序
再次核实 nearest_points 对应输入对象的顺序。

## SafetyInput、SafetyOutput 与 TimingStats

`SafetyInput` 聚合 `robot_state` 与 `nominal_command`，不包含实际避障计算。
`SafetyOutput` 包含 `dq_safe`、`minimum_distance_m`、`status`、`active_constraints`、`timing`。
`active_constraints` 是距离证据列表，不是已组装的 QP 系数矩阵。

`SafetyStatus` 包含 SAFE、WARNING、CRITICAL、STOP，阈值尚未定义。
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

`CollisionEngine` 分离 `initialize`、`updateRobotGeometry`、`updateObstacles`、
`queryMinimumDistance` 和 `queryActiveDistances`。初始化模型的生命周期必须覆盖后端。
查询写入调用者拥有的缓冲区；容量不足时的策略留给后续实现，不能宣称 Phase 1 已无分配。

`CbfConstraint` 只存 `gradient`、`lower_bound` 与 `distance_result`，约定
`gradient^T*dq_safe >= lower_bound`。空梯度不是有效约束，本阶段没有 barrier 函数、
安全距离、增益或数学构造。对于距离导数，系数单位为 m/rad（旋转列），右端为 m/s。

`QpSolver` 接受稀疏 H、g、A、lower、upper，目标为
`min 0.5*x^T*H*x+g^T*x`，约束为 `lower <= A*x <= upper`。
initialize 使用矩阵维度和稀疏模式，solve 复用同模式；solution 是预分配缓冲区，false 时
结果无效。Phase 1 为抽象接口，未实现求解器适配或任何真实 QP。

`SafetyFilter` 默认构造后 ready 为 false；initialize、updateObstacles、step 均抛出
`std::logic_error("Not implemented in Phase 1")`。不会缩放名义速度或随意输出零速度。

`ConfigLoader` 使用 yaml-cpp 读取文件/内存文本，Phase 2 增加机器人必需字段、有限参考值和模型路径检查；不在实时循环中调用，其余安全算法 schema 仍未实现。

`Stopwatch` 使用 steady_clock，构造即开始计时，reset 重置起点，elapsedMilliseconds
返回 double 毫秒。只提供耗时计量，不提供时间戳同步或硬实时保证。
