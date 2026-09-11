/**
 * @file test_phase6_scenarios.cpp
 * @brief 五个固化双臂场景及双频率安全回归。
 * @details Phase 6 固定基座组合模型；统一 world/m、rad/rad/s，不涉及动力学或硬件。
 */
#include "dual_fr3_support.hpp"
using namespace dual_support;
/** @brief 测试不搜索、不移动基座；baseline 与 filtered 共用相同配置。 */
int main(int argc, char** argv) {
    try {
        require(argc == 2, "root");
        const std::filesystem::path root = argv[1];
        ClosedLoopSimulator sim(root);
        for (const std::string name :
             {"dual_free_space", "inter_arm_crossing", "simultaneous_self_interarm",
              "dual_environment", "dual_trap"}) {
            auto s = loadScenario(root / "config/dual_fr3/scenarios" / (name + ".yaml"));
            auto r = sim.run(s);
            safe(r);
            require(r.margin_violation_states == 0, "Fixed margin");
            require(r.termination == (name == "dual_trap" ? SimulationTermination::SAFE_STALL
                                                          : SimulationTermination::GOAL_REACHED),
                    "Expected termination " + name + " " + r.reason);
            if (name == "dual_free_space")
                require(r.max_intervention_rad_s < 1e-5, "14D transparency");
            if (name == "simultaneous_self_interarm")
                require(simultaneous(r), "Simultaneous self + cross active");
            if (name == "dual_environment") {
                bool environment = false;
                for (const auto& row : r.steps)
                    environment = environment || row.category_active[3] > 0;
                require(environment, "Environment active");
            }
            if (name == "inter_arm_crossing") {
                auto b = sim.run(s, false);
                require(b.category_min_h[2] < -.002, "Baseline cross margin violation");
                std::cout << "baseline cross first_margin=" << b.category_first_margin_s[2]
                          << " first_collision=" << b.category_first_collision_s[2]
                          << " min_m=" << b.category_min_m[2] << '\n';
            }
            std::cout << name << " 100Hz " << terminationName(r.termination)
                      << " inter_m=" << r.category_min_m[2] << " min_h=" << r.category_min_h[2]
                      << " path=" << r.joint_path_length_rad
                      << " interventions=" << r.intervention_steps << " rebuild=" << r.rebuild_count
                      << '\n';
            if (name == "inter_arm_crossing" || name == "simultaneous_self_interarm") {
                s.config.dt_s = .005;
                auto high = sim.run(s);
                safe(high);
                require(high.margin_violation_states == 0 &&
                            high.termination == SimulationTermination::GOAL_REACHED,
                        "200Hz safety/goal");
                if (name == "simultaneous_self_interarm")
                    require(simultaneous(high), "200Hz simultaneous");
                std::cout << name << " 200Hz " << terminationName(high.termination)
                          << " min_h=" << high.category_min_h[2]
                          << " path=" << high.joint_path_length_rad
                          << " interventions=" << high.intervention_steps
                          << " rebuild=" << high.rebuild_count << '\n';
            }
        }
        std::cout << "Fixed dual scenarios PASS penetration=0 physical=0 unverified=0\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
