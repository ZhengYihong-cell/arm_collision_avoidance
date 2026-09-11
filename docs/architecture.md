# 大脑与小脑架构

大脑负责感知、任务规划和运动规划，产生 dq_nominal。安全层读取实际 q/dq、名义速度
和障碍物，通过运动学、距离、CBF 和 QP 输出 dq_safe。Phase 4 已接入独立距离线性化、CBF 和通用 OSQP 安全过滤；Phase 5 在独立库中实现运动学闭环。

```text
Brain -- dq_nominal --> SafetyFilter <--- actual RobotState + obstacles
                         |
                         +--> RobotModel       Phase 2 已实现固定基座 Pinocchio 运动学
                         +--> CollisionEngine  Phase 3 已实现 FCL primitives 距离层
                         +--> CBF              DistanceConstraintBuilder → CbfConstraintBuilder
                         +--> QP               SafetyQpBuilder → OsqpEigenQpSolver
                         |
                         v
                      dq_safe  --> Low-level Controller（未来）
```

SafetyFilter 初始化后提供 one-step dq_safe；失败返回 STOP 与零速度，actual、nominal 和 safe 保持分离。
STOP 零速是拒绝运动建议，不是已满足接触 CBF 或真实制动的证明。

## 当前模块与生命周期

ConfigLoader 在初始化阶段解析 YAML 与模型路径；PinocchioRobotModel 一次性读取固定 URDF，
建立 Model/Data、frame 索引和暂存矩阵。周期输入 q，更新 FK 和 frame placements，按需
刷新关节 Jacobian，并提供 world 位姿、frame 原点和局部点 Jacobian。

CollisionEngine 初始化建立解析几何、对象、metadata、owner filter 和两棵 DynamicAABBTree。
周期更新 FK、world transforms、AABB 和 robot manager；静态环境不重建。环境集合更换是
显式非实时操作，单对象移动复用几何并更新 environment manager。安全层基于当前 witness 的点 Jacobian 建立 CBF，再与真实关节限位一起构造 QP。

RobotModel 公共 API 只使用 Eigen、STL、Pose3d，Pinocchio 类型在 Pimpl 实现内部。
动态 nq/nv 不固定为 7，保持机器人无关；当前仅以官方 fr3/Arm3R 实例验证，未实现双臂或腰部。

## 工具与运行边界

系统 ROS2 Humble xacro 仅用于离线展开官方 Xacro，临时 ament index 在 `.cache`。
运行阶段只读取 `models/fr3/generated/fr3.urdf` 普通文件，不需要 upstream cache、ROS、
ament 或 xacro。核心是 C++17 CPU 库，使用现有 Conda Eigen/Pinocchio/FCL/yaml-cpp，
不使用 Python runtime、GPU、CUDA、ROS 节点或 Gazebo。

Pinocchio 聚合 target 的现有 SDFormat/gz/coal 传递链接保持原样，不代表实现了仿真或碰撞。
没有 Pinocchio GeometryModel 或 mesh 加载；FCL 机器人对象只含 sphere/cylinder。Phase 1 的两个球 smoke 保持依赖检查用途。

当前 x86-64 benchmark 分别测运动学与碰撞距离。最终 RK3588 的控制、通信、约束失败处理和时间预算
仍须在后续阶段单独实现与验收。细节见 [Phase 2 模型设计](phase2_robot_model.md) 与 [Phase 3 距离层](phase3_collision_engine.md)。

## Phase 3.1 语义来源

Franka 官方 coarse geometry 与同 tag/SHA 的 generated SRDF 必须配套。
离线生成 fr3.srdf → 独立 pair 提取器 → collision_pairs.yaml → 初始化 owner filter。
完整保留全部官方 reason/禁用对；当前只对有 primitive 的 owner pair 应用，link8 不报错。
原 Phase 3 仅过滤邻接 link 是不完整模型语义，原 500/500 统计已被 Phase 3.1 验收取代。

## Phase 4 组合边界

SafetyFilter 独占 RobotModel、CollisionEngine、两个 builder、SafetyConfig 和 QpSolver。
DistanceConstraintBuilder 只理解端点归属/点 Jacobian；CbfConstraintBuilder 只计算 -alpha*h。
SafetyQpBuilder 装配碰撞与关节约束；QpSolver 只接收 P/q/A/l/u，不理解机器人或碰撞。
Diagnostics 与 CbfConstraint 分开声明，避免 common/types.hpp 和 safety 类型循环依赖。

step 只消费实际状态与 nominal，不在周期内创建障碍物。updateObstacles 单独处理快照，pose 变化复用对象，拓扑变化重建。
QP 同稀疏结构优先 update/warm start，活跃数量变化允许重新 setup。当前包含动态分配和矩阵装配，不承诺硬实时。
初始化/未初始化错误抛异常；已初始化 step 内错误转为 STOP，诊断保留原因与可用候选证据。
完整推导、限制和数据见 [Phase 4](phase4_cbf_qp.md) 与 [验收](phase4_acceptance.md)。

## Phase 5 simulation 与 core 的分离

`arm_avoidance_sim -> arm_avoidance_core` 单向依赖。NominalController 接收实际状态与目标；JointSpaceAttractor 仅做 P 控制和名义速度限幅。
ClosedLoopSimulator 组合现有 SafetyFilter，按原始 dq_safe 做 Euler，再用独立 RobotModel/FCL 检查新姿态；不改 CBF 或额外加斥力。
STOP 不积分；物理限位错误不 clamp；步后穿透立即停止且保留历史。静态障碍只在初始化登记。
仿真库可以独立关闭，不是未来硬件部署的必需部分。程序不实时等待，Hz 仅表示积分 dt。
完整时序和分类见 [Phase 5](phase5_closed_loop.md)。
