/**
 * @file test_qp_robustness.cpp
 * @brief 注入非最优候选并验证一次同问题冷启动策略。
 * @details Phase 5.1 在原始单位验证候选；不改变安全数学，不承诺硬实时。
 */
#include "fr3_safety_scenarios.hpp"
using namespace phase4_support;
/** @brief 注入状态及坏候选，同时检查重试矩阵逐项未变。 */
class Injected final : public QpSolver {
   public:
    QpSolverStatus status;
    bool bad, retry_bad;
    int calls = 0;
    QpProblem original;
    /** @brief 固定本次注入的主状态与候选是否违规。 */
    Injected(QpSolverStatus s, bool b, bool rb) : status(s), bad(b), retry_bad(rb) {}
    /** @brief 真实最优解作为测试基准，按测试参数注入错误。 */
    QpResult candidate(const QpProblem& p, bool invalid, QpSolverStatus st) {
        SolverConfig c;
        c.max_iterations = 10000;
        OsqpEigenQpSolver real(c);
        auto result = real.solve(p);
        require(result.success, "mock source optimum");
        if (invalid) result.solution.setConstant(100);
        result.has_candidate = true;
        result.solver_status = st;
        result.status = "injected";
        result.iterations = 100;
        // 非最优状态显式 success=false；证明接受门不依赖 legacy bool。
        result.success = st == QpSolverStatus::SOLVED;
        return result;
    }
    /** @copydoc QpSolver::solve */
    QpResult solve(const QpProblem& p) override {
        original = p;
        return candidate(p, bad, status);
    }
    /** @copydoc QpSolver::solveCold */
    QpResult solveCold(const QpProblem& p, int iterations) override {
        ++calls;
        require(calls == 1 && iterations == 400, "one bounded cold retry");
        require((Eigen::MatrixXd(p.P).array() == Eigen::MatrixXd(original.P).array()).all() &&
                    (Eigen::MatrixXd(p.A).array() == Eigen::MatrixXd(original.A).array()).all() &&
                    (p.q.array() == original.q.array()).all() &&
                    (p.l.array() == original.l.array()).all() &&
                    (p.u.array() == original.u.array()).all(),
                "identical P q A l u");
        return candidate(p, retry_bad, QpSolverStatus::MAX_ITERATIONS);
    }
};
/** @brief 真实 FR3 环境约束下测试状态不能绕过独立安全门。 */
int main(int argc, char** argv) {
    try {
        require(argc == 2, "root");
        Fixture f(argv[1]);
        const auto env = environmentScene(f);
        for (auto status : {QpSolverStatus::SOLVED_INACCURATE, QpSolverStatus::MAX_ITERATIONS,
                            QpSolverStatus::SOLVED, QpSolverStatus::INFEASIBLE})
            for (bool bad : {false, true})
                for (bool retry_bad : {false, true}) {
                    auto model = std::make_unique<PinocchioRobotModel>();
                    model->initialize(f.rc.urdf_path);
                    auto engine = std::make_unique<FclCollisionEngine>();
                    engine->initialize(*model, f.cc);
                    auto solver = std::make_unique<Injected>(status, bad, retry_bad);
                    auto* observer = solver.get();
                    SafetyFilter filter;
                    filter.initialize(std::move(model), std::move(engine), std::move(solver), f.sc);
                    filter.updateObstacles(env.obstacles);
                    auto in = input(env.q, closingNominal(f, env));
                    auto out = filter.step(in);
                    bool numerical = status == QpSolverStatus::SOLVED_INACCURATE ||
                                     status == QpSolverStatus::MAX_ITERATIONS;
                    bool retry = numerical && bad;
                    bool accepted =
                        status != QpSolverStatus::INFEASIBLE && (!bad || (retry && !retry_bad));
                    require(observer->calls == int(retry) && out.diagnostics.retry_used == retry,
                            "retry policy");
                    require((out.status != SafetyStatus::STOP) == accepted, "acceptance policy");
                    if (accepted) {
                        verifyAccepted(out, in, f.model, f.sc);
                        require(out.diagnostics.candidate_verified, "verified");
                        require(out.diagnostics.solution_quality ==
                                    (status == QpSolverStatus::SOLVED
                                         ? QpSolutionQuality::OPTIMAL
                                         : QpSolutionQuality::FEASIBLE_SUBOPTIMAL),
                                "quality");
                    } else
                        require(out.dq_safe.isZero(0), "STOP zero");
                }
        SolverConfig config;
        OsqpEigenQpSolver real(config);
        JointVelocityBounds bounds;
        bounds.valid = true;
        bounds.lower = Eigen::VectorXd::Constant(7, -1);
        bounds.upper = -bounds.lower;
        auto p = buildSafetyQp(Eigen::VectorXd::Constant(7, .1), bounds, {}, f.sc);
        auto cold = real.solveCold(p, 400);
        require(cold.success && cold.rebuilt && !cold.warm_started, "actual cold setup");
        std::cout << "Numerical candidate and retry injection PASS\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
