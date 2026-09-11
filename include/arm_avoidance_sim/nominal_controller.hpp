/**
 * @file nominal_controller.hpp
 * @brief 与碰撞和安全层解耦的名义控制接口。
 * @details Phase 5 离线运动学仿真；world/m、rad/rad/s、s/ms；不涉及动力学或硬件。
 */
#pragma once
#include "arm_avoidance/common/types.hpp"
namespace arm_avoidance_sim {
/** @brief 只消费实际状态与关节目标，不认识 FCL/CBF/SafetyFilter。 */
class NominalController {
   public:
    virtual ~NominalController() = default;
    /** @brief 输出尚未经过安全过滤的原始关节速度。 */
    virtual arm_avoidance::NominalCommand compute(const arm_avoidance::RobotState&,
                                                  const Eigen::VectorXd& goal) const = 0;
};
}  // namespace arm_avoidance_sim
