/**
 * @file fr3_qp_reference.cpp
 * @brief 旧 STOP 快照及剩余 STOP 的离线同问题诊断。
 * @details Phase 5.1 在原始单位验证候选；不改变安全数学，不承诺硬实时。
 */
#include <yaml-cpp/yaml.h>

#include <fstream>
#include <iomanip>

#include "arm_avoidance/common/timing.hpp"
#include "arm_avoidance/safety/safety_candidate_verifier.hpp"
#include "fr3_safety_scenarios.hpp"
using namespace phase4_support;
/** @brief 读取 q_stop/dq_nominal 重建原始 QP；10000 次参考仅诊断，绝不进入控制。 */
int main(int argc, char** argv) {
    try {
        require(argc == 4, "usage: root cases.yaml output.csv");
        Fixture f(argv[1]);
        auto cases = YAML::LoadFile(argv[2])["cases"];
        std::ofstream out(argv[3]);
        require(bool(out), "output");
        out << std::setprecision(17)
            << "sample_index,attempt,status,iterations,verified,max_cbf_violation,max_joint_"
               "violation,min_slack,max_slack,primal_residual,dual_residual,objective,warm_started,"
               "rebuilt,qp_ms\n";
        auto vector = [](const YAML::Node& node) {
            auto v = node.as<std::vector<double>>();
            return Eigen::Map<Eigen::VectorXd>(v.data(), v.size()).eval();
        };
        for (const auto& item : cases) {
            const auto q = vector(item["q_stop"]), nominal = vector(item["dq_nominal"]);
            f.engine.updateRobotState(q);
            std::vector<CbfConstraint> rows;
            for (const auto& d : f.engine.queryActiveDistances(f.sc.activation_distance_m))
                rows.push_back(CbfConstraintBuilder{}.build(
                    DistanceConstraintBuilder{}.build(d, f.model, f.sc), f.sc));
            const auto bounds = jointVelocityBounds(f.model, q, f.sc);
            const auto p = buildSafetyQp(nominal, bounds, rows, f.sc);
            for (int maxiter : {100, 400, 10000}) {
                auto cfg = f.sc.solver;
                cfg.warm_start = false;
                cfg.max_iterations = maxiter;
                OsqpEigenQpSolver solver(cfg);
                Stopwatch clock;
                auto result = solver.solve(p);
                const double ms = clock.elapsedMilliseconds();
                CandidateVerification v;
                if (result.has_candidate && result.solution.size() == p.q.size())
                    v = verifySafetyCandidate(result.solution.head(f.model.nv()),
                                              result.solution.tail(rows.size()), rows, bounds,
                                              f.sc);
                out << item["sample_index"].as<int>() << ',' << maxiter << ',' << result.status
                    << ',' << result.iterations << ',' << v.accepted << ',' << v.max_cbf_violation
                    << ',' << v.max_joint_bound_violation << ',' << v.min_slack << ','
                    << v.max_slack << ',' << result.primal_residual << ',' << result.dual_residual
                    << ',' << result.objective << ',' << result.warm_started << ','
                    << result.rebuilt << ',' << ms << '\n';
            }
        }
        out.close();
        require(bool(out), "write");
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
