/**
 * @file joint_space_attractor.hpp
 * @brief 透明的逐关节 P 控制器。
 * @details Phase 5 离线运动学仿真；world/m、rad/rad/s、s/ms；不涉及动力学或硬件。
 */
#pragma once
#include "arm_avoidance_sim/nominal_controller.hpp"
namespace arm_avoidance_sim {
/** @brief dq_nominal=Kp*(goal-q)，仅此 nominal 层按真实速度限值饱和。 */
class JointSpaceAttractor final : public NominalController {
   public:
    /** @brief 复制模型提供的速度幅值；禁止非正 gain/limit。 */
    JointSpaceAttractor(double gain, const Eigen::VectorXd& velocity_limits);
    /** @copydoc NominalController::compute */
    arm_avoidance::NominalCommand compute(const arm_avoidance::RobotState&,
                                          const Eigen::VectorXd&) const override;

   private:
    double gain_;
    Eigen::VectorXd limits_;
};
}  // namespace arm_avoidance_sim
