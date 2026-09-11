/**
 * @file safety_qp_builder.hpp
 * @brief 连接 CBF 与通用 QP 的薄构造层。
 * @details Phase 4 局部速度安全层；空间量使用 world/m，关节使用 rad/rad/s，计时 ms。
 * 不执行轨迹积分或机器人控制，不承诺硬实时。
 */
#pragma once
#include "arm_avoidance/model/robot_model.hpp"
#include "arm_avoidance/safety/cbf_constraint.hpp"
#include "arm_avoidance/solver/qp_solver.hpp"
namespace arm_avoidance {
/** @brief 关节速度硬上下界；valid=false 时禁止求解。 */
struct JointVelocityBounds {
    Eigen::VectorXd lower, upper;
    bool valid = false;
};
/** @brief 仅适用 scalar revolute/prismatic nq==nv；不支持浮动基座或流形配置。 */
JointVelocityBounds jointVelocityBounds(const RobotModel&, const Eigen::VectorXd&,
                                        const SafetyConfig&);
/** @brief x=[dq,s]，P=diag(I,rho*I)，q=[-nominal,0]，CBF 与 slack 下界/关节界限。 */
QpProblem buildSafetyQp(const Eigen::VectorXd& nominal, const JointVelocityBounds&,
                        const std::vector<CbfConstraint>&, const SafetyConfig&);
}  // namespace arm_avoidance
