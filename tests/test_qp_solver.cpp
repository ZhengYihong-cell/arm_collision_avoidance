/**
 * @file test_qp_solver.cpp
 * @brief 通用 QP 的可解析最优解、warm start、不可行与 slack 验收。
 * @details Phase 4 局部速度安全层；空间量使用 world/m，关节使用 rad/rad/s，计时 ms。
 * 不执行轨迹积分或机器人控制，不承诺硬实时。
 */
#include "fr3_safety_scenarios.hpp"
using namespace phase4_support;
/** @brief 独立的小规模凸问题可直接推导解，不用被测算法生成期望值。 */
int main() {
    try {
        SafetyConfig c;
        c.use_slack = false;
        OsqpEigenQpSolver solver;
        JointVelocityBounds bounds{Eigen::VectorXd::Constant(3, -2),
                                   Eigen::VectorXd::Constant(3, 2), true};
        Eigen::VectorXd nominal(3);
        nominal << .2, -.3, .4;
        auto p = buildSafetyQp(nominal, bounds, {}, c);
        auto r = solver.solve(p);
        require(r.success && (r.solution - nominal).norm() < 1e-5, "no CBF exact nominal");
        CbfConstraint row;
        row.gradient = Eigen::RowVectorXd::Zero(3);
        row.gradient[0] = 1;
        row.lower_bound = -.1;
        p = buildSafetyQp(nominal, bounds, {row}, c);
        r = solver.solve(p);
        require(r.success && (r.solution - nominal).norm() < 1e-5,
                "satisfied single row unchanged");
        nominal[0] = -.5;
        p = buildSafetyQp(nominal, bounds, {row}, c);
        r = solver.solve(p);
        require(r.success && std::abs(r.solution[0] + .1) < 1e-5 &&
                    std::abs(r.solution[1] - nominal[1]) < 1e-5,
                "single violated row projection");
        require(!r.rebuilt, "same dimension warm update");
        CbfConstraint second = row;
        second.gradient << 0, 1, 0;
        second.lower_bound = .1;
        p = buildSafetyQp(nominal, bounds, {row, second}, c);
        r = solver.solve(p);
        require(
            r.success && std::abs(r.solution[0] + .1) < 1e-5 && std::abs(r.solution[1] - .1) < 1e-5,
            "multiple independent projections");
        require(r.rebuilt, "dimension change rebuild");
        auto impossible = p;
        impossible.l[0] = 3;
        impossible.u[0] = 2;
        require(!solver.solve(impossible).success, "infeasible hard bounds");
        // l<=u 每行均合法，但 x0>=3 与 x0<=2 共同不可行，应由真正 OSQP 检出。
        auto contradiction = row;
        contradiction.lower_bound = 3;
        require(!solver.solve(buildSafetyQp(nominal, bounds, {contradiction}, c)).success,
                "coupled infeasible QP");
        c.use_slack = true;
        p = buildSafetyQp(nominal, bounds, {row}, c);
        r = solver.solve(p);
        std::cout << "slack status=" << r.status << " iterations=" << r.iterations
                  << " residual=" << r.max_violation << "\n";
        require(r.success, "slack solve");
        // min .5*(x+.5)^2 + .5*rho*s², x+s=-.1 -> s=.4/(rho+1)。
        const double expected = .4 / (c.slack_weight + 1);
        require(r.solution[3] >= -1e-8 && std::abs(r.solution[3] - expected) < 1e-7,
                "nonnegative optimal slack");
        require(std::abs(r.solution[0] - (-.1 - expected)) < 1e-5, "analytic slack optimum");
        // 非对角通用 P：无约束最优点解 P*x=-q，验证接口没有机器人专用假设。
        QpProblem generic;
        Eigen::Matrix2d h;
        h << 2, 1, 1, 3;
        generic.P = h.sparseView();
        generic.q = Eigen::Vector2d(-1, 2);
        generic.A.resize(0, 2);
        generic.l.resize(0);
        generic.u.resize(0);
        r = solver.solve(generic);
        require(r.success && (r.solution - Eigen::Vector2d(1, -1)).norm() < 1e-5,
                "general Hessian");
        std::cout << "Deterministic QP A-G, general Hessian PASS\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << "\n";
        return 1;
    }
}
