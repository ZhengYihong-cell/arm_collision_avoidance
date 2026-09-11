/**
 * @file fr3_cbf_qp_demo.cpp
 * @brief 三个静态场景的一次局部安全过滤诊断。
 * @details Phase 4 局部速度安全层；空间量使用 world/m，关节使用 rad/rad/s，计时 ms。
 * 不执行轨迹积分或机器人控制，不承诺硬实时。
 */
#include <iomanip>

#include "fr3_safety_scenarios.hpp"
using namespace phase4_support;
/** @brief 仅输出 dq 及每条约束证据，不连接执行器。 */
int main(int argc, char** argv) {
    try {
        const std::filesystem::path root = argc > 1 ? argv[1] : ARM_AVOIDANCE_PROJECT_ROOT;
        Fixture f(root);
        SafetyFilter filter;
        filter.initialize((root / "config/fr3/safety.yaml").string());
        std::cout << std::setprecision(10);
        auto run = [&](const std::string& name, const Scene& scene,
                       const Eigen::VectorXd& nominal) {
            filter.updateObstacles(scene.obstacles);
            const auto out = filter.step(input(scene.q, nominal));
            std::cout << "\nscene=" << name << "\nq=" << scene.q.transpose()
                      << "\nnominal=" << nominal.transpose() << "\nsafe=" << out.dq_safe.transpose()
                      << "\nstatus=" << statusName(out.status)
                      << " reason=" << out.diagnostics.reason
                      << " iterations=" << out.diagnostics.qp_iterations
                      << " active=" << out.active_constraints.size()
                      << " max_slack=" << out.diagnostics.max_cbf_slack_mps << "\n";
            for (std::size_t k = 0; k < out.diagnostics.cbf_constraints.size(); ++k) {
                const auto& row = out.diagnostics.cbf_constraints[k];
                const auto& d = out.active_constraints[k];
                std::cout << "pair=" << d.object_a << " / " << d.object_b << " d=" << d.distance_m
                          << " h=" << row.h << " g*dq_nominal=" << (row.gradient * nominal)[0]
                          << " lower=" << row.lower_bound
                          << " g*dq_safe=" << (row.gradient * out.dq_safe)[0]
                          << " slack=" << row.slack_mps << "\n";
            }
            require(out.status != SafetyStatus::STOP, "Demo scene STOP: " + out.diagnostics.reason);
        };
        run("reference_no_obstacle", {f.rc.reference_test_configuration, {}, {}},
            Eigen::VectorXd::Constant(7, .1));
        const auto env = environmentScene(f);
        run("static_environment_active", env, closingNominal(f, env));
        const auto near = selfScene(f);
        run("self_collision_near", near, closingNominal(f, near));
        std::cout << "This is a local one-step safety-filter demo.\nNo trajectory integration or "
                     "robot control is executed.\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << "\n";
        return 1;
    }
}
