# 大脑与小脑架构

大脑负责感知、任务规划和运动规划，产生 dq_nominal。小脑未来读取实际 q/dq、名义速度
和障碍物，通过运动学、距离、CBF 和 QP 输出 dq_safe。Phase 3.1 已实现 RobotModel 与采用官方 SRDF 语义的独立 CollisionEngine 距离层，尚未接入安全过滤。

```text
Brain -- dq_nominal --> SafetyFilter <--- actual RobotState + obstacles
                         |
                         +--> RobotModel       Phase 2 已实现固定基座 Pinocchio 运动学
                         +--> CollisionEngine  Phase 3 已实现 FCL primitives 距离层
                         +--> CBF              尚未实现，仅数据类型
                         +--> QP               尚未实现，仅抽象接口
                         |
                         v
                      dq_safe  --> Low-level Controller（未来）
```

SafetyFilter 的 step 仍抛出 Not implemented in Phase 1，表示安全层尚未实现；没有因为
运动学可用就允许输出伪 safe command。actual、nominal 和 safe 必须继续分离。

## 当前模块与生命周期

ConfigLoader 在初始化阶段解析 YAML 与模型路径；PinocchioRobotModel 一次性读取固定 URDF，
建立 Model/Data、frame 索引和暂存矩阵。周期输入 q，更新 FK 和 frame placements，按需
刷新关节 Jacobian，并提供 world 位姿、frame 原点和局部点 Jacobian。

CollisionEngine 初始化建立解析几何、对象、metadata、owner filter 和两棵 DynamicAABBTree。
周期更新 FK、world transforms、AABB 和 robot manager；静态环境不重建。环境集合更换是
显式非实时操作，单对象移动复用几何并更新 environment manager。CBF/QP 仍未实现。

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
