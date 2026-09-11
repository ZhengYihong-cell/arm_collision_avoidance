/**
 * @file composite_collision_model.hpp
 * @brief 复用单模型碰撞资产并添加实例命名空间。
 * @details Phase 6 固定基座组合模型；统一 world/m、rad/rad/s，不涉及动力学或硬件。
 */
#pragma once
#include "arm_avoidance/collision/collision_model.hpp"
namespace arm_avoidance {
/** @brief 独立实例的原始碰撞资产和明确类别。 */
struct CollisionInstanceConfig {
    std::string name;
    CollisionModelConfig collision;
    CollisionConstraintCategory self_category = CollisionConstraintCategory::SELF;
};
/** @brief 启动期复制并 namespace primitives/SRDF；不禁用任何跨实例 pair。 */
CollisionModelConfig buildCompositeCollisionConfig(const std::vector<CollisionInstanceConfig>&);
}  // namespace arm_avoidance
