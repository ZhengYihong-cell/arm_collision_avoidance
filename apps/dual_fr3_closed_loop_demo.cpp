/**
 * @file dual_fr3_closed_loop_demo.cpp
 * @brief 通过统一模型和同一仿真器运行双臂基线/安全层对照。
 * @details Phase 6 固定基座组合模型；统一 world/m、rad/rad/s，不涉及动力学或硬件。
 */
#include <iomanip>

#include "phase6_metrics.hpp"
using namespace dual_support;
/** @brief 输出固定基座、14D 起终点、类别距离与数值诊断，保存两条完整 CSV。 */
int main(int argc, char** argv) {
    try {
        const std::filesystem::path root = ARM_AVOIDANCE_PROJECT_ROOT;
        const auto path = argc > 1 ? std::filesystem::path(argv[1])
                                   : root / "config/dual_fr3/scenarios/inter_arm_crossing.yaml";
        auto s = loadScenario(path);
        Fixture f(root);
        auto& model = dynamic_cast<CompositeRobotModel&>(*f.system.model);
        std::cout << std::setprecision(12) << "nq=" << model.nq() << " nv=" << model.nv()
                  << " joint_names:";
        for (const auto& name : model.jointNames()) std::cout << " " << name;
        std::cout << '\n';
        for (const auto& i : model.instances())
            std::cout << i.config.name
                      << " base_position=" << i.config.base_pose_world.position_world.transpose()
                      << " base_xyzw="
                      << i.config.base_pose_world.orientation_world.coeffs().transpose()
                      << "\nstart="
                      << s.q_start.segment(i.q_offset, i.config.model->nq()).transpose()
                      << "\ngoal=" << s.q_goal.segment(i.q_offset, i.config.model->nq()).transpose()
                      << '\n';
        ClosedLoopSimulator sim(root);
        for (bool filtered : {false, true}) {
            auto result = sim.run(s, filtered);
            std::cout << (filtered ? "Filtered:\n" : "Unfiltered:\n");
            result.csv_write_time_ms =
                writeCsv(root / ".cache/phase6" /
                             (s.name + (filtered ? "_filtered.csv" : "_unfiltered.csv")),
                         result);
            printSummary(result);
            if (filtered) {
                Metrics metrics;
                metrics.add(result);
                metrics.print();
            }
        }
        std::cout << "DUAL FR3 KINEMATIC SIMULATION ONLY\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
