/**
 * @file qp_diagnostics.hpp
 * @brief 求解质量、接受来源和独立验证证据。
 * @details Phase 5.1 在原始单位验证候选；不改变安全数学，不承诺硬实时。
 */
#pragma once
#include <limits>
namespace arm_avoidance {
/** @brief 数值最优性与可行性分类；机器人接受仍须独立验证。 */
enum class QpSolutionQuality {
    OPTIMAL,
    FEASIBLE_SUBOPTIMAL,
    INFEASIBLE,
    NUMERICAL_FAILURE,
    NO_SOLUTION
};
/** @brief 保留后端状态语义，不把非最优状态改称 solved。 */
enum class QpSolverStatus {
    SOLVED,
    SOLVED_INACCURATE,
    MAX_ITERATIONS,
    INFEASIBLE,
    ERROR,
    NO_SOLUTION
};
/** @brief 实际通过安全门的候选来源。 */
enum class QpAcceptedFrom {
    PRIMARY_OPTIMAL,
    PRIMARY_VERIFIED_SUBOPTIMAL,
    RETRY_OPTIMAL,
    RETRY_VERIFIED_SUBOPTIMAL,
    NONE
};
/** @brief 原始 CBF、关节和 slack 检查，拒绝结果不代表零速可行。 */
struct CandidateVerification {
    bool dimensions_ok = false, finite = false, joint_bounds_ok = false, cbf_constraints_ok = false;
    bool slack_nonnegative = false, slack_threshold_ok = false, accepted = false;
    double max_cbf_violation = std::numeric_limits<double>::infinity();
    double max_joint_bound_violation = std::numeric_limits<double>::infinity();
    double min_slack = 0, max_slack = 0;
};
/** @brief 稳定的报告名称。 */
inline const char* toString(QpSolutionQuality q) {
    switch (q) {
        case QpSolutionQuality::OPTIMAL:
            return "OPTIMAL";
        case QpSolutionQuality::FEASIBLE_SUBOPTIMAL:
            return "FEASIBLE_SUBOPTIMAL";
        case QpSolutionQuality::INFEASIBLE:
            return "INFEASIBLE";
        case QpSolutionQuality::NUMERICAL_FAILURE:
            return "NUMERICAL_FAILURE";
        default:
            return "NO_SOLUTION";
    }
}
/** @brief 稳定的接受来源名称。 */
inline const char* toString(QpAcceptedFrom q) {
    switch (q) {
        case QpAcceptedFrom::PRIMARY_OPTIMAL:
            return "PRIMARY_OPTIMAL";
        case QpAcceptedFrom::PRIMARY_VERIFIED_SUBOPTIMAL:
            return "PRIMARY_VERIFIED_SUBOPTIMAL";
        case QpAcceptedFrom::RETRY_OPTIMAL:
            return "RETRY_OPTIMAL";
        case QpAcceptedFrom::RETRY_VERIFIED_SUBOPTIMAL:
            return "RETRY_VERIFIED_SUBOPTIMAL";
        default:
            return "NONE";
    }
}
}  // namespace arm_avoidance
