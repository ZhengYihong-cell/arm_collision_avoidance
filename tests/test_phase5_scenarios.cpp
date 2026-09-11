/**
 * @file test_phase5_scenarios.cpp
 * @brief 只运行五个固化 YAML 场景，核验成功、保护与局部停滞。
 * @details Phase 5 离线运动学仿真；world/m、rad/rad/s、s/ms；不涉及动力学或硬件。
 */
#include "phase5_test_support.hpp"
using namespace phase5_test;
/** @brief 固定场景测试没有候选搜索或失败重采样。 */
int main(int argc, char** argv) {
    try {
        require(argc == 2, "root");
        const std::filesystem::path root = argv[1];
        ClosedLoopSimulator sim(root);
        for (const std::string name : {"free_space", "environment_avoidance",
                                       "self_collision_avoidance", "joint_limit", "local_trap"}) {
            const auto s = loadScenario(root / "config/fr3/scenarios" / (name + ".yaml"));
            const auto f = sim.run(s, true);
            safe(f);
            integration(f, s.config.dt_s);
            if (name == "joint_limit" || name == "local_trap") {
                require(f.termination == SimulationTermination::SAFE_STALL,
                        "Expected SAFE_STALL: " + name + " got " + terminationName(f.termination));
                require(f.goal_error_inf_rad > s.config.goal_tolerance_rad,
                        "Stall is not reaching goal");
                require(f.intervention_steps > 0, "Safety intervention exists");
                if (name == "joint_limit") {
                    require(f.steps.back().dq_nominal[3] > .01 &&
                                std::abs(f.steps.back().dq_safe[3]) <
                                    s.config.stall_velocity_threshold_rad_s,
                            "Nominal pushes joint4, filter damps it");
                }
            } else {
                require(f.termination == SimulationTermination::GOAL_REACHED,
                        "Fixed goal: " + name + " got " + terminationName(f.termination) + " " +
                            f.reason);
                const auto b = sim.run(s, false);
                if (name == "free_space") {
                    require(b.termination == SimulationTermination::GOAL_REACHED &&
                                f.max_intervention_rad_s < 1e-5,
                            "Free transparency");
                    for (const auto& row : f.steps)
                        require(row.active_constraint_count == 0,
                                "Free no active collision constraints");
                } else {
                    require(
                        f.intervention_steps > 0 && f.dimension_changes > 0 && f.rebuild_count > 1,
                        "Real active-set transitions");
                    require(name == "environment_avoidance" ? b.min_environment_h_m < -.001
                                                            : b.min_self_h_m < -.001,
                            "Baseline clearly violates target margin");
                    require(f.max_slack_mps < .002, "Slack at least 10x below STOP threshold");
                }
            }
            std::cout << name << " " << terminationName(f.termination)
                      << " h_self=" << f.min_self_h_m << " h_env=" << f.min_environment_h_m
                      << " interventions=" << f.intervention_steps << '\n';
        }
        std::cout << "Five fixed scenarios PASS\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
