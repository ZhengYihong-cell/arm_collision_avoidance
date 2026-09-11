# 分阶段路线图

| 阶段 | 名称 | 状态与范围 |
| --- | --- | --- |
| Phase 0 | Environment | DONE：Conda 核心依赖已验证 |
| Phase 1 | Core Project Skeleton | DONE：类型、接口、计时、脚本、真实 smoke |
| Phase 2 | FR3 RobotModel | DONE：官方 Arm3R URDF、joint limits、FK、frame pose、Jacobian、有限差分与 benchmark |
| Phase 3 | FR3 CollisionEngine | DONE：官方 coarse primitives + SRDF disable_collisions、FCL 双树、距离/接触及 oracle 验证 |
| Phase 3.1 | Official SRDF Collision Semantics | DONE：官方禁用对与资产验收 |
| Phase 4 | CBF-QP | DONE：距离梯度、CBF、OSQP、限位、STOP 策略及独立验收 |
| Phase 5 | Single FR3 closed-loop kinematic simulation | DONE：独立仿真库、五个固化场景、100/200 Hz、Monte Carlo 与动态轨迹基准 |
| Phase 5.1 | Safety QP Numerical Robustness | DONE：独立候选验证、一次冷启动重试及同样本验收 |
| Phase 6 | Dual FR3 Unified 14-DOF Collision Avoidance | CURRENT：统一组合模型、全类别碰撞、14D QP 与闭环验收 |
| Phase 7 | Humanoid robot | 未开始：人形双臂与腰部 |
| Phase 8 | RK3588 deployment | 未开始：ARM64 编译、板端测量与部署 |

Phase 6 完成后停止，不进入 ROS2/Gazebo、硬件控制、双臂、人形或 RK3588。FR3 为首个验证平台，长期对象是 humanoid dual-arm，
最终计算平台 RK3588。实物若为 Arm3Rv2/Arm3Rv2.1，应后续经确认切换官方模型配置与验收
期望，不能把本次 Arm3R 自动替换，也无需破坏 RobotModel 抽象。
