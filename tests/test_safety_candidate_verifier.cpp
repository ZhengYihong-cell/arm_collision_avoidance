/**
 * @file test_safety_candidate_verifier.cpp
 * @brief 独立验证器边界、维度与非有限值测试。
 * @details Phase 5.1 在原始单位验证候选；不改变安全数学，不承诺硬实时。
 */
#include "arm_avoidance/safety/safety_candidate_verifier.hpp"
#include "fr3_safety_scenarios.hpp"
using namespace arm_avoidance;
using phase4_support::require;
/** @brief 用解析不等式测试接受门，不依赖 OSQP 返回值。 */
int main() {
    try {
        SafetyConfig c;
        require(c.solver.candidate_feasibility_tolerance == 1e-5 && c.solver.robust_retry &&
                    c.solver.retry_max_iterations == 400,
                "runtime defaults");
        auto invalid = c.solver;
        invalid.retry_max_iterations = 0;
        phase4_support::rejects([&] { invalid.validate(); });
        invalid = c.solver;
        invalid.candidate_feasibility_tolerance = std::numeric_limits<double>::quiet_NaN();
        phase4_support::rejects([&] { invalid.validate(); });
        JointVelocityBounds b;
        b.valid = true;
        b.lower = Eigen::VectorXd::Constant(1, -1);
        b.upper = Eigen::VectorXd::Constant(1, 1);
        CbfConstraint row;
        row.gradient = Eigen::RowVectorXd::Ones(1);
        row.lower_bound = 0;
        Eigen::VectorXd dq = Eigen::VectorXd::Zero(1), s = Eigen::VectorXd::Zero(1);
        auto check = [&] { return verifySafetyCandidate(dq, s, {row}, b, c); };
        require(check().accepted, "A valid");
        dq[0] = -.1;
        require(!check().cbf_constraints_ok, "B CBF");
        dq[0] = 1.1;
        require(!check().joint_bounds_ok, "C velocity");
        b.upper[0] = .05;
        dq[0] = .1;
        require(!check().joint_bounds_ok, "D damper");
        b.upper[0] = 1;
        dq[0] = .1;
        s[0] = -2e-5;
        require(!check().slack_nonnegative, "E negative slack");
        s[0] = c.stop_slack_threshold_mps + 1e-12;
        require(!check().slack_threshold_ok, "F strict slack threshold");
        s[0] = 0;
        dq[0] = std::numeric_limits<double>::quiet_NaN();
        require(!check().finite, "G NaN");
        dq[0] = -1e-5;
        require(check().accepted, "H exact CBF tolerance");
        dq[0] = -1.01e-5;
        require(!check().accepted, "I beyond tolerance");
        dq[0] = 1 + 1e-5;
        require(check().accepted, "joint tolerance boundary");
        dq[0] = .1;
        s[0] = -1e-5;
        require(check().accepted, "slack tolerance boundary");
        s[0] = c.stop_slack_threshold_mps;
        require(check().accepted, "threshold equality");
        s.resize(0);
        require(!check().dimensions_ok, "wrong dimension");
        c.use_slack = false;
        require(check().accepted, "no slack mode");
        b.valid = false;
        require(!check().accepted, "invalid bounds");
        std::cout << "Candidate verifier A-I PASS\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
