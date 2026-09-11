/**
 * @file safety_qp_builder.cpp
 * @brief 位置限位 damper 与标准 QP 的数值装配。
 * @details Phase 4 局部速度安全层；空间量使用 world/m，关节使用 rad/rad/s，计时 ms。
 * 不执行轨迹积分或机器人控制，不承诺硬实时。
 */
#include "arm_avoidance/safety/safety_qp_builder.hpp"

#include <cmath>
#include <limits>
namespace arm_avoidance {
JointVelocityBounds jointVelocityBounds(const RobotModel& model, const Eigen::VectorXd& q,
                                        const SafetyConfig& c) {
    JointVelocityBounds b;
    const auto n = model.nv();
    if (model.nq() != n || static_cast<Eigen::Index>(model.jointNames().size()) != n ||
        q.size() != n || !q.allFinite())
        return b;
    const auto& lo = model.positionLowerLimits();
    const auto& hi = model.positionUpperLimits();
    const auto& v = model.velocityLimits();
    if (!lo.allFinite() || !hi.allFinite() || !v.allFinite() || (v.array() <= 0).any()) return b;
    b.lower = (-v).cwiseMax(-c.joint_limit_alpha *
                            (q - (lo.array() + c.joint_limit_margin_rad).matrix()));
    b.upper =
        v.cwiseMin(c.joint_limit_alpha * ((hi.array() - c.joint_limit_margin_rad).matrix() - q));
    b.valid =
        b.lower.allFinite() && b.upper.allFinite() && (b.lower.array() <= b.upper.array()).all();
    return b;
}
QpProblem buildSafetyQp(const Eigen::VectorXd& nominal, const JointVelocityBounds& bounds,
                        const std::vector<CbfConstraint>& cbf, const SafetyConfig& c) {
    const Eigen::Index n = nominal.size(), m = static_cast<Eigen::Index>(cbf.size()),
                       s = c.use_slack ? m : 0;
    if (!bounds.valid || n <= 0 || bounds.lower.size() != n || bounds.upper.size() != n ||
        !nominal.allFinite())
        throw std::invalid_argument("Invalid safety QP inputs/bounds");
    QpProblem p;
    p.P.resize(n + s, n + s);
    p.A.resize(n + m + s, n + s);
    p.q = Eigen::VectorXd::Zero(n + s);
    p.q.head(n) = -nominal;
    p.l = Eigen::VectorXd::Zero(n + m + s);
    p.u = Eigen::VectorXd::Constant(n + m + s, std::numeric_limits<double>::infinity());
    std::vector<Eigen::Triplet<double>> h, a;
    // OSQP 的目标已含 0.5，不能再给 P 乘 2。省略与变量无关的 nominal 常数项。
    for (Eigen::Index j = 0; j < n; ++j) {
        h.emplace_back(j, j, 1);
        a.emplace_back(j, j, 1);
    }
    p.l.head(n) = bounds.lower;
    p.u.head(n) = bounds.upper;
    for (Eigen::Index k = 0; k < m; ++k) {
        if (cbf[k].gradient.size() != n || !cbf[k].gradient.allFinite() ||
            !std::isfinite(cbf[k].lower_bound))
            throw std::invalid_argument("Invalid CBF row");
        // 显式保留零系数，使同 active 数时稀疏模式固定；不删除任何安全约束。
        for (Eigen::Index j = 0; j < n; ++j) a.emplace_back(n + k, j, cbf[k].gradient[j]);
        p.l[n + k] = cbf[k].lower_bound;
        if (s) {
            h.emplace_back(n + k, n + k, c.slack_weight);
            a.emplace_back(n + k, n + k, 1);
            a.emplace_back(n + m + k, n + k, 1);
        }
    }
    p.P.setFromTriplets(h.begin(), h.end());
    p.A.setFromTriplets(a.begin(), a.end());
    return p;
}
}  // namespace arm_avoidance
