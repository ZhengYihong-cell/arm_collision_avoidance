/**
 * @file safety_candidate_verifier.cpp
 * @brief 以原始单位复核全部安全不等式。
 * @details Phase 5.1 在原始单位验证候选；不改变安全数学，不承诺硬实时。
 */
#include "arm_avoidance/safety/safety_candidate_verifier.hpp"

#include <algorithm>
#include <cmath>
namespace arm_avoidance {
CandidateVerification verifySafetyCandidate(const Eigen::VectorXd& dq,
                                            const Eigen::VectorXd& slacks,
                                            const std::vector<CbfConstraint>& cbf,
                                            const JointVelocityBounds& bounds,
                                            const SafetyConfig& config) {
    CandidateVerification v;
    const auto n = dq.size();
    v.dimensions_ok =
        n > 0 && bounds.lower.size() == n && bounds.upper.size() == n &&
        slacks.size() == (config.use_slack ? static_cast<Eigen::Index>(cbf.size()) : 0);
    for (const auto& row : cbf) v.dimensions_ok = v.dimensions_ok && row.gradient.size() == n;
    if (!v.dimensions_ok) return v;
    v.finite = dq.allFinite() && slacks.allFinite() && bounds.lower.allFinite() &&
               bounds.upper.allFinite();
    for (const auto& row : cbf)
        v.finite = v.finite && row.gradient.allFinite() && std::isfinite(row.lower_bound);
    if (!v.finite) return v;
    const double tol = config.solver.candidate_feasibility_tolerance;
    if (!std::isfinite(tol) || tol <= 0 || !std::isfinite(config.stop_slack_threshold_mps) ||
        config.stop_slack_threshold_mps < 0)
        return v;
    v.max_joint_bound_violation = 0;
    v.joint_bounds_ok = bounds.valid;
    for (Eigen::Index j = 0; j < n; ++j) {
        v.max_joint_bound_violation = std::max(
            {v.max_joint_bound_violation, bounds.lower[j] - dq[j], dq[j] - bounds.upper[j]});
        v.joint_bounds_ok = v.joint_bounds_ok && bounds.lower[j] <= bounds.upper[j] &&
                            dq[j] >= bounds.lower[j] - tol && dq[j] <= bounds.upper[j] + tol;
    }
    v.max_cbf_violation = 0;
    v.cbf_constraints_ok = true;
    for (std::size_t k = 0; k < cbf.size(); ++k) {
        const double lhs = cbf[k].gradient.dot(dq) + (config.use_slack ? slacks[k] : 0);
        v.cbf_constraints_ok =
            v.cbf_constraints_ok && std::isfinite(lhs) && lhs >= cbf[k].lower_bound - tol;
        v.max_cbf_violation = std::max(v.max_cbf_violation, cbf[k].lower_bound - lhs);
    }
    if (slacks.size()) {
        v.min_slack = slacks.minCoeff();
        v.max_slack = slacks.maxCoeff();
    }
    v.slack_nonnegative = v.min_slack >= -tol;
    v.slack_threshold_ok = v.max_slack <= config.stop_slack_threshold_mps;
    v.accepted =
        v.joint_bounds_ok && v.cbf_constraints_ok && v.slack_nonnegative && v.slack_threshold_ok;
    return v;
}
}  // namespace arm_avoidance
