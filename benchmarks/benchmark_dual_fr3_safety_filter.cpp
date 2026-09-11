/**
 * @file benchmark_dual_fr3_safety_filter.cpp
 * @brief 统一双臂真实轨迹的分阶段时间与 QP 容量基准。
 * @details Phase 6 固定基座组合模型；统一 world/m、rad/rad/s，不涉及动力学或硬件。
 */
#include "phase6_metrics.hpp"
using namespace dual_support;
/** @brief 每个固定场景先预热一次，再计量五条；交叉和多约束均测 100/200Hz。 */
int main(int argc, char** argv) {
    try {
        const int repeats = argc > 1 ? std::stoi(argv[1]) : 5;
        require(repeats > 0, "Positive repeats");
        const std::filesystem::path root = ARM_AVOIDANCE_PROJECT_ROOT;
        ClosedLoopSimulator sim(root);
        for (const std::string name :
             {"dual_free_space", "inter_arm_crossing", "simultaneous_self_interarm"})
            for (double dt : {.01, .005}) {
                auto s = loadScenario(root / "config/dual_fr3/scenarios" / (name + ".yaml"));
                s.config.dt_s = dt;
                (void)sim.run(s);
                Metrics metrics;
                for (int trial = 0; trial < repeats; ++trial) {
                    auto result = sim.run(s);
                    safe(result);
                    require(result.termination == SimulationTermination::GOAL_REACHED &&
                                result.margin_violation_states == 0,
                            "Fixed benchmark regression");
                    metrics.add(result);
                }
                std::cout << "scenario=" << name << " dt=" << dt << " repeats=" << repeats << '\n';
                metrics.print();
            }
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
