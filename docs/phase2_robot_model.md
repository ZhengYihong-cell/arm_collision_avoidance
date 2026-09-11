# Phase 2：FR3 RobotModel / Pinocchio Kinematics

本阶段实现固定基座纯运动学：官方 URDF → Pinocchio Model/Data → nq/nv、名称与限位 →
FK → frame pose → frame/point Jacobian → 有限差分验收与串行 benchmark。
FR3 是首个验证模型，核心不写死 Franka、Arm3R 参数或 7DOF；CBF/QP 和碰撞世界尚未实现。

## 后端与模型来源

使用现有 Conda Pinocchio 4.1.0，它提供 URDF 解析、关节类型和高效解析 Jacobian。
通过 Pimpl 隐藏 Model/Data/FrameIndex/SE3，RobotModel 公共接口只使用 Eigen、STL 和项目类型，
因此未来可增加其他机器人或运动学后端。当前实现固定基座，不提前实现浮动基座或双臂。

模型只来自官方 franka_description 2.9.0，完整 SHA
`7aeeddc449edf8d62b594f9e36a81da53e7796f9`；型号固定 `fr3 = Arm3R`。
系统 xacro 只用于离线生成，临时 ament prefix 全在 `.cache`，Conda 与核心 runtime 无 ROS
依赖。详见 `models/fr3/SOURCE.md`。URDF 固化为普通文件，运行时无需缓存或 mesh。

## 接口与维度

`initialize(path)` 初始化；`initialized()` 查询状态；`nq()` 和 `nv()` 分别给出配置空间
与速度空间维度。`jointNames()` 只返回非零 velocity DOF 的活动关节，不包含 universe/fixed。
多自由度关节可能只有一个名称，所以通用接口不能假定关节名称数量等于 nv。
当前 Arm3R 实测 nq=nv=7、活动关节 joint1..joint7。`frameNames()` 可离线枚举全部 frame。

`positionLowerLimits()`、`positionUpperLimits()` 和 `velocityLimits()` 直接引用模型数据，
不在后端写入 FR3 限位常量。FR3 专属单元测试使用独立官方期望值对照上下界和速度幅值。
`isWithinPositionLimits(q,tolerance)` 检查逐配置坐标含边界限位；非有限/负 tolerance 或
错误维度/非有限 q 抛 invalid_argument。这个检查不代表碰撞安全或四元数流形完整验证。

`Pose3d` 只包含 world 位置与 Eigen::Quaterniond，姿态为局部 frame 到 world，输出归一化。
Phase 1 的 ready/dof/configurationSize 和限位名字保留兼容别名；framePoseWorld 返回值按
Phase 2 要求升级为 Pose3d。旧 pointLinearJacobianWorld 接收 world 点，其适配层显式转到
局部点再调用新接口，避免悄悄改变输入坐标含义。

## FK 数据流与生命周期

```text
initialize(URDF)
    -> Model
    -> Data + frame index cache + 6 x nv scratch

updateKinematics(q)
    -> validate dimension / finite values
    -> forwardKinematics(Model, Data, q)
    -> updateFramePlacements(Model, Data)
    -> invalidate joint-Jacobian cache

framePoseWorld(name)
    -> cached FrameIndex
    -> Data.oMf[index]
    -> Pose3d (normalized quaternion)
```

未初始化操作抛 logic_error；初始化后首次 update 前不能查询 pose/Jacobian。不存在 frame
抛 invalid_argument，重复 frame 名称在初始化时显式拒绝以避免名称歧义。坏模型重加载不会
破坏旧模型；成功重加载后旧 FK 被清除。周期内不重新解析 URDF、不重建 Model/Data。

FK 本身检查 q 的维度和有限性，不自动夹紧位置，也不将限位检查与纯数学运动学混在一起。
使用者可显式调用 isWithinPositionLimits。该对象的内部 Data/Jacobian 暂存可变，不可并发
共享调用；线程安全、时间戳一致性与硬实时控制策略不在本阶段实现。

## 世界坐标 Jacobian

对外 `frameJacobianWorld(frame_name)` 返回 6 x nv：

```text
rows 0..2: frame 原点线速度 Jacobian，world 坐标轴
rows 3..5: frame 角速度 Jacobian，world 坐标轴
```

实现采用 Pinocchio `LOCAL_WORLD_ALIGNED`，参考点在 frame 原点、坐标轴与 world 对齐。
不能直接使用 `WORLD`：它的空间线速度参考点在 world 原点，物理含义不同。
当前 Pinocchio 行序本就 LINEAR=0、ANGULAR=3，编译时 static_assert 核实，无需换行。
详见 [Pinocchio 接口说明](https://docs.ros.org/en/rolling/p/pinocchio/generated/function_namespacepinocchio_1a10afd10589bb0c0984e504b3685e5910.html)，
并以本机 4.1.0 头文件实际签名为准。

首次 Jacobian 查询调用无 q 版本 computeJointJacobians，复用已经计算好的 FK，后续同状态
查询复用关节 Jacobian。输出先清零，防止只写祖先关节列的 API 留下上次其他 frame 的数据。

## 任意局部点的 Jacobian

`pointJacobianWorld(frame_name, point_in_frame)` 的输入点是 frame 局部固定坐标，单位 m。
其输出为 3 x nv，满足 `v_point_world = J_point_world * dq`。

```text
r_world = R_world_frame * point_in_frame
v_point = v_origin + omega x r_world
J_point = J_linear - skew(r_world) * J_angular
```

减号来自叉乘反交换性：`skew(r)*omega = r x omega`，但物理速度项是 `omega x r`，
所以等于 `-skew(r)*omega`。r 是偏移，不包含 frame 原点平移；否则会重复计算参考点偏移。

未来碰撞模块得到 link 上最近点后，需要把 world 点显式转换到所属 frame 局部坐标，
再使用这个 Jacobian 计算最近点速度/距离导数。这是碰撞避障所需的运动学基础；本阶段
没有接入 FCL 机器人碰撞查询，也没有构造任何 CBF 约束。

## 参考姿态、零姿态与实际 frame

配置为 `config/fr3/robot.yaml`，URDF 相对路径按 YAML 所在目录解析，程序不依赖启动 cwd。
参考姿态称为 reference_test_configuration，**不是 official home pose**：

```text
[0, -0.7853981633974483, 0, -2.356194490192345,
 0, 1.5707963267948966, 0.7853981633974483] rad
```

零姿态非法：joint4 的上限是 -0.1169 rad，0 超过上限；joint6 的下限是 0.4398 rad，
0 低于下限。测试明确验证这两条。base_frame 为 link0、tip_frame 为 link8，实际模型还
包含根 base、固定关节和加速度计附属 frame，均来自官方原样输出。world 是固定模型根
base；当前官方 base_joint 恒等，link0 与 world 对齐，不支持通过配置名字任意重定义 world。

## 验证与性能边界

中心差分 epsilon=1e-7 rad，列向量误差使用欧氏范数，容差 1e-6。
验证 link8 原点位置 Jacobian、局部点 `[0.02,-0.01,0.03]` 的位置 Jacobian；额外检查
world 角速度 Jacobian和中间 link3，覆盖非祖先列清零、缓存顺序和叉乘符号。
非法维度、NaN、未初始化、未更新 FK、不存在 frame、错误输出尺寸及重加载契约都有测试。

按值 MatrixXd 接口会分配；两个查询都提供写入预分配 Eigen::Ref 的重载。
benchmark 使用预分配矩阵、单个 Model/Data 和样本数组，串行每组预热 1000 次、测量
10000 次，记录 min/max/average/p50/p95/p99（最近秩百分位）。计时包含边界检查、名称查找
及调用开销，不包含模型初始化和结果排序；没有多线程加速。

这些是 x86-64 开发机结果，不能推断 RK3588 耗时，也不能据此声称整个避障链 <5 ms。
Phase 2 不承诺 Pinocchio 内部全部零分配，没有开展复杂内存优化或硬实时调度。
