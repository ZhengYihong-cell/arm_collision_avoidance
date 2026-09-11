# 坐标与单位规范

本文件属于算法接口规范。后续修改必须同时审查碰撞距离、Jacobian、CBF 及相关测试，
不得随意反转法向量定义。

## world frame

机器人 link/frame 位姿、障碍物位置、最近碰撞点和法向量默认全部使用同一个 world frame。
`orientation_world` 表示障碍物局部坐标到 world 的旋转，`framePoseWorld` 返回
`T_world_frame`。局部 frame 数据必须在变量名或接口文档中显式标记，不能隐式混入 world 数据。
world 原点和重力轴由未来机器人部署配置定义，本阶段不伪造 FR3 安装姿态。

## 单位

| 量 | 单位 |
| --- | --- |
| 距离、长度、三维位置 | m |
| 旋转关节角度 | rad |
| 旋转关节角速度 | rad/s |
| RobotState 时间戳 | s |
| FK/FCL/Jacobian/QP/Total 性能统计 | ms |
| 单位法向量、旋转四元数 | 无量纲 |

未来平移关节采用 m/m/s，并由模型明确关节类型；不能把所有广义坐标都假定为转角。
四元数配置坐标无量纲且可能导致 nq≠nv，需后续适配器扩展验证。
输入状态时间戳必须来自约定一致的时钟，不把 Stopwatch 的单调耗时直接当成 Unix 时间戳。

## 法向量始终 B -> A

对于非退化、分离的最近点：

```text
p_A = nearest_point_a_world
p_B = nearest_point_b_world
n   = (p_A - p_B) / ||p_A - p_B||
```

`DistanceResult.normal_world` 永远定义为从 B 的最近点指向 A 的最近点。距离变化率：

```text
d_dot = n^T (v_A - v_B)
```

v_A、v_B 必须为同一 world frame 中、同一时刻对应最近点的线速度；机器人自碰撞时 B 也
在运动，不能省略 v_B。Jacobian 和速度顺序必须与 A/B 对象顺序一致。对于非光滑接触、
最近点切换及穿透，此距离导数的适用条件与失败策略见下方 Phase 4。

验收例：A 球心 `(0,0,0)`、B 球心 `(0.3,0,0)`，均为半径 0.1 m。
得到 `p_A=(0.1,0,0)`、`p_B=(0.2,0,0)`、距离 0.1 m、`n=(-1,0,0)`。
若 A 向正 x 移动而 B 静止，则 d_dot 为负，符合 A 向 B 接近的含义。

最近点重合或接近重合时，公共结构禁止自动归一化，避免 NaN。其默认法向量为零、
距离为 +inf，表示未完成查询，不是有效安全证据。退化方向与有符号穿透距离处理留给
Phase 3 CollisionEngine，并且必须保留 B -> A 契约。

## Phase 2 运动学补充

当前固定基座 world 为 URDF 根 base；官方 base_joint 是恒等固定变换，因此 link0 与 world
对齐。base_frame 配置只是选择名称，不会自动将其他 frame 改为世界原点。
frameJacobianWorld 为 [J_linear; J_angular]，使用 frame 原点速度和 world 坐标轴。
实现采用 LOCAL_WORLD_ALIGNED，不能混用 Pinocchio WORLD 的空间速度参考点。

pointJacobianWorld 的输入是 frame 局部点 p_local（m），r_world=R_world_frame*p_local，
J_point=J_linear-skew(r_world)*J_angular。旧 world 点接口会显式转回局部坐标。
这些接口遵守原有 DistanceResult 的 B -> A 约定，没有更改距离法向量方向。

## Phase 3 碰撞距离与接触

几何世界变换为 T_world_object = T_world_frame * T_frame_primitive。
离线工具已组合 *_sc fixed joint 与 collision origin，运行时使用 Phase 2 的 link0..link7。
URDF rpy 为 Rz(yaw) Ry(pitch) Rx(roll)，YAML 四元数为 xyzw；Eigen 构造顺序 wxyz，适配层显式转换。

分离点 pA/pB 直接来自 FCL narrow phase；normal=(pA-pB)/norm，严格 B -> A。
FCL contact normal 原约定 A -> B，在内部适配层转换。碰撞 distance_m=0，深度单独存储；
接触位置是 FCL contact.pos，不是两个分离表面的最近点，nearest_points_valid=false。
同心球等无唯一法向的退化情形 normal_valid=false。SafetyFilter 已检查有效性，无效法向触发 STOP。

距离对应官方已膨胀 envelope，默认 safety_distance=0.03 m 已包含在几何半径中。
没有二次扩张或再次扣除 0.03；两物体的膨胀效应取决于各自尺寸，不能把结果直接称为真实外壳距离。

## Phase 4 距离梯度

每个机器人端点先将 world witness 用 `Rᵀ(p−t)` 转回 owner frame，再取 pointJacobianWorld。
根据显式端点 metadata 计算 `g=nᵀ(JA−JB)`；静态环境端点 J=0；反转 A/B 时法向和 Jacobian 差同时反号，g 不变。
分离时使用唯一光滑最近点的包络性质；穿透时只解释为 contact-normal separation velocity。
`g*dq>0` 代表分离，`h=signedClearance−safe_distance`，`lower=−alpha*h`。
长度余量 h 单位 m，g 对转动关节为 m/rad，lower/slack 为 m/s，alpha 为 1/s。
joint_limit_margin_rad 为当前 FR3 的标量转动关节 margin，不能直接推广为四元数流形误差。
实际 dq 仅做状态验证；不与 nominal 或 safe 混用。
