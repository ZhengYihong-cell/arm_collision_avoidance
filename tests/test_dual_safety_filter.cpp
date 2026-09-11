/**
 * @file test_dual_safety_filter.cpp
 * @brief 统一 14D QP 和独立安全门的真实双臂闭环测试。
 * @details Phase 6 固定基座组合模型；统一 world/m、rad/rad/s，不涉及动力学或硬件。
 */
#include "arm_avoidance/safety/safety_qp_builder.hpp"
#include "dual_fr3_support.hpp"
using namespace dual_support;
/** @brief 透明记录原 QP 大小；求解与重试完全委托原后端。 */
class Recorder final : public QpSolver {
    OsqpEigenQpSolver solver_;

   public:
    QpProblem last;
    /** @brief 固定同一生产配置。 */
    explicit Recorder(const SolverConfig& c) : solver_(c) {}
    /** @copydoc QpSolver::solve */
    QpResult solve(const QpProblem& p) override {
        last = p;
        return solver_.solve(p);
    }
    /** @copydoc QpSolver::solveCold */
    QpResult solveCold(const QpProblem& p, int iterations) override {
        return solver_.solveCold(p, iterations);
    }
};
/** @brief 在真实交叉轨迹中逐候选复核 14D bounds 和 CBF，并查证跨臂行同时含两侧列。 */
int main(int argc, char** argv) {
    try {
        require(argc == 2, "root");
        const std::filesystem::path root = argv[1];
        auto system = loadRobotSystem(root / "config/dual_fr3");
        auto* model = system.model.get();
        auto config = ConfigLoader::loadSafetyConfig(root / "config/dual_fr3/safety.yaml");
        auto collision = std::make_unique<FclCollisionEngine>();
        collision->initialize(*model, system.collision);
        auto solver = std::make_unique<Recorder>(config.solver);
        auto* recorder = solver.get();
        SafetyFilter filter;
        filter.initialize(std::move(system.model), std::move(collision), std::move(solver), config);
        bool coupled = false;
        std::size_t verified = 0;
        const auto scenario =
            loadScenario(root / "config/dual_fr3/scenarios/inter_arm_crossing.yaml");
        ClosedLoopSimulator sim(root);
        auto result = sim.run(scenario, true, [&](const SafetyInput& in) {
            auto out = filter.step(in);
            if (out.status != SafetyStatus::STOP) {
                require(out.dq_safe.size() == 14 && out.diagnostics.candidate_verified,
                        "Unified verified 14D output");
                ++verified;
                const auto bounds = jointVelocityBounds(*model, in.robot_state.q, config);
                require((out.dq_safe.array() >= bounds.lower.array() - 1e-5).all() &&
                            (out.dq_safe.array() <= bounds.upper.array() + 1e-5).all(),
                        "All 14 joint/damper bounds");
                require(recorder->last.q.size() ==
                            14 + static_cast<Eigen::Index>(out.active_constraints.size()),
                        "One dq14 plus all slacks");
                for (std::size_t k = 0; k < out.diagnostics.cbf_constraints.size(); ++k) {
                    const auto& row = out.diagnostics.cbf_constraints[k];
                    require(
                        row.gradient.size() == 14 &&
                            row.gradient.dot(out.dq_safe) + row.slack_mps >= row.lower_bound - 1e-5,
                        "Every original CBF");
                    if (out.active_constraints[k].category ==
                            CollisionConstraintCategory::INTER_ARM &&
                        row.gradient.head(7).norm() > 1e-6 && row.gradient.tail(7).norm() > 1e-6)
                        coupled = true;
                }
            }
            return out;
        });
        safe(result);
        require(result.termination == SimulationTermination::GOAL_REACHED && coupled,
                "Coupled goal");
        SafetyInput invalid;
        invalid.robot_state.q = Eigen::VectorXd::Zero(13);
        invalid.robot_state.dq = Eigen::VectorXd::Zero(14);
        invalid.nominal_command.dq_nominal = Eigen::VectorXd::Zero(14);
        auto stop = filter.step(invalid);
        require(stop.status == SafetyStatus::STOP && stop.dq_safe.size() == 14 &&
                    stop.dq_safe.isZero(0),
                "14D fail-safe");
        std::cout << "Unified_QP=14 verified_steps=" << verified << " coupled_interarm_row=PASS\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
