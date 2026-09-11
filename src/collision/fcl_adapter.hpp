/**
 * @file fcl_adapter.hpp
 * @brief 内部 FCL primitive/距离适配；只供后端和测试 oracle 使用。
 * @details 初始化负责分配与配置，周期查询复用几何；位置和距离单位 m，姿态局部到 world，法向 B ->
 * A。 不计算 Jacobian/CBF/QP，不声明硬实时；错误输入显式抛出，实例不可并发共享。
 */
#pragma once
#include <fcl/fcl.h>

#include "arm_avoidance/collision/collision_model.hpp"
namespace arm_avoidance::detail {
/** @brief 验证位姿并归一化 quaternion；零/非有限 quaternion 显式拒绝。 */
fcl::Transform3d transform(const Pose3d& pose);
/** @brief 初始化创建解析形状，禁止 mesh；验证所有实际使用的尺寸。 */
std::shared_ptr<fcl::CollisionGeometryd> geometry(const CollisionPrimitive& primitive);
/** @brief 真正 FCL narrow phase，分离最近点和碰撞接触统一为项目数据契约。 */
DistanceResult narrowDistance(const fcl::CollisionObjectd& a, const fcl::CollisionObjectd& b);
}  // namespace arm_avoidance::detail
