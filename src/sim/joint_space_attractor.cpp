/**
 * @file joint_space_attractor.cpp
 * @brief 无碰撞知识的名义速度生成器。
 * @details Phase 5 离线运动学仿真；world/m、rad/rad/s、s/ms；不涉及动力学或硬件。
 */
#include "arm_avoidance_sim/joint_space_attractor.hpp"

#include <cmath>
#include <stdexcept>
namespace arm_avoidance_sim {
JointSpaceAttractor::JointSpaceAttractor(double gain, const Eigen::VectorXd& v)
    : gain_(gain), limits_(v) {
    if (!std::isfinite(gain) || gain <= 0 || v.size() == 0 || !v.allFinite() ||
        (v.array() <= 0).any())
        throw std::invalid_argument("Invalid attractor gain/velocity limits");
}
arm_avoidance::NominalCommand JointSpaceAttractor::compute(const arm_avoidance::RobotState& s,
                                                           const Eigen::VectorXd& goal) const {
    if (s.q.size() != limits_.size() || s.dq.size() != limits_.size() ||
        goal.size() != limits_.size() || !s.q.allFinite() || !s.dq.allFinite() || !goal.allFinite())
        throw std::invalid_argument("Invalid nominal state/goal");
    const Eigen::VectorXd raw = gain_ * (goal - s.q);
    if (!raw.allFinite()) throw std::invalid_argument("Attractor overflow");
    return {raw.cwiseMax(-limits_).cwiseMin(limits_)};
}
}  // namespace arm_avoidance_sim
