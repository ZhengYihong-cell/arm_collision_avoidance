/**
 * @file distance_constraint_builder.hpp
 * @brief 从 FCL 证据和点 Jacobian 构造距离线性化。
 * @details Phase 4 局部速度安全层；空间量使用 world/m，关节使用 rad/rad/s，计时 ms。
 * 不执行轨迹积分或机器人控制，不承诺硬实时。
 */
#pragma once
#include "arm_avoidance/config/safety_config.hpp"
#include "arm_avoidance/model/robot_model.hpp"
#include "arm_avoidance/safety/distance_linearization.hpp"
namespace arm_avoidance {
/** @brief 无持久运动学状态；调用时模型必须与距离证据来自同一个 q。 */
class DistanceConstraintBuilder {
   public:
    /** @brief 端点依据 metadata 处理；无效法向/证据返回 valid=false，不跳过。 */
    DistanceLinearization build(const DistanceResult&, const RobotModel&,
                                const SafetyConfig&) const;
};
}  // namespace arm_avoidance
