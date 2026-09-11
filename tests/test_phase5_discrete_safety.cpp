/**
 * @file test_phase5_discrete_safety.cpp
 * @brief 100/200 Hz 真实 FCL 步后安全复核。
 * @details Phase 5 离线运动学仿真；world/m、rad/rad/s、s/ms；不涉及动力学或硬件。
 */
#include "phase5_test_support.hpp"
using namespace phase5_test;
/** @brief 相同固定场景只改变 dt，保留所有失败，不通过调参更换 margin。 */
int main(int argc, char** argv) {
    try {
        require(argc == 2, "root");
        const std::filesystem::path root = argv[1];
        ClosedLoopSimulator sim(root);
        for (const std::string name : {"environment_avoidance", "self_collision_avoidance"})
            for (double dt : {.01, .005}) {
                auto s = loadScenario(root / "config/fr3/scenarios" / (name + ".yaml"));
                s.config.dt_s = dt;
                const auto r = sim.run(s);
                safe(r);
                integration(r, dt);
                require(r.termination == SimulationTermination::GOAL_REACHED,
                        "Both rates reach target: " + name + " " + r.reason);
                std::cout << name << " dt=" << dt << " steps=" << r.steps.size()
                          << " min_self_h=" << r.min_self_h_m
                          << " min_env_h=" << r.min_environment_h_m
                          << " path=" << r.joint_path_length_rad
                          << " interventions=" << r.intervention_steps << '\n';
            }
        std::cout
            << "100/200Hz penetration=0, h<-1e-4 count=0, no physical limit violations PASS\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
