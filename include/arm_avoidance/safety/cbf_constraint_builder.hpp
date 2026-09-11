/**
 * @file cbf_constraint_builder.hpp
 * @brief 从距离线性化生成 CBF，不依赖求解器。
 * @details Phase 4 局部速度安全层；空间量使用 world/m，关节使用 rad/rad/s，计时 ms。
 * 不执行轨迹积分或机器人控制，不承诺硬实时。
 */
#pragma once
#include "arm_avoidance/config/safety_config.hpp"
#include "arm_avoidance/safety/cbf_constraint.hpp"
#include "arm_avoidance/safety/distance_linearization.hpp"
namespace arm_avoidance {
/** @brief h_dot + alpha*h >= 0 的代数变换。 */
class CbfConstraintBuilder {
   public:
    /** @brief 无效线性化显式抛异常；调用者必须 STOP。 */
    CbfConstraint build(const DistanceLinearization&, const SafetyConfig&) const;
};
}  // namespace arm_avoidance
