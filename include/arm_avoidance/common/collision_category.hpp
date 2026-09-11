/**
 * @file collision_category.hpp
 * @brief 显式碰撞类别与稳定日志名称。
 * @details Phase 6 固定基座组合模型；统一 world/m、rad/rad/s，不涉及动力学或硬件。
 */
#pragma once
#include <cstddef>
namespace arm_avoidance {
/** @brief 实例内、实例间与环境类别；SELF 用于单臂及未指定左右的其他实例。 */
enum class CollisionConstraintCategory {
    SELF_LEFT,
    SELF_RIGHT,
    INTER_ARM,
    ROBOT_ENVIRONMENT,
    SELF
};
constexpr std::size_t collision_category_count = 5;
/** @brief 数组指标索引，避免从对象名字猜测类别。 */
inline std::size_t categoryIndex(CollisionConstraintCategory c) {
    return static_cast<std::size_t>(c);
}
/** @brief 输出稳定 CSV 标签。 */
inline const char* categoryName(CollisionConstraintCategory c) {
    switch (c) {
        case CollisionConstraintCategory::SELF_LEFT:
            return "SELF_LEFT";
        case CollisionConstraintCategory::SELF_RIGHT:
            return "SELF_RIGHT";
        case CollisionConstraintCategory::INTER_ARM:
            return "INTER_ARM";
        case CollisionConstraintCategory::ROBOT_ENVIRONMENT:
            return "ROBOT_ENVIRONMENT";
        default:
            return "SELF";
    }
}
}  // namespace arm_avoidance
