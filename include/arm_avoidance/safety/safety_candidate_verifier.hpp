/**
 * @file safety_candidate_verifier.hpp
 * @brief 独立于求解器状态的原始安全约束验证器。
 * @details Phase 5.1 在原始单位验证候选；不改变安全数学，不承诺硬实时。
 */
#pragma once
#include "arm_avoidance/common/qp_diagnostics.hpp"
#include "arm_avoidance/safety/safety_qp_builder.hpp"
namespace arm_avoidance {
/** @brief 验证原始 dq/slack；容差仅用于不等式残差，不放宽 STOP slack 阈值。
 * @details 无 slack 模式传空向量；CBF 使用原始行，bounds 同时包含速度和位置阻尼器。
 */
CandidateVerification verifySafetyCandidate(const Eigen::VectorXd& dq,
                                            const Eigen::VectorXd& slacks,
                                            const std::vector<CbfConstraint>& cbf,
                                            const JointVelocityBounds& bounds,
                                            const SafetyConfig& config);
}  // namespace arm_avoidance
