/**
 * @file benchmark_fr3_closed_loop.cpp
 * @brief 重复真实连续轨迹，报告动态活跃集与频率敏感性。
 * @details Phase 5 离线运动学仿真；world/m、rad/rad/s、s/ms；不涉及动力学或硬件。
 */
#include <iomanip>
#include <iostream>

#include "arm_avoidance_sim/closed_loop_simulator.hpp"
using namespace arm_avoidance_sim;
namespace {
void print(const char* name, const std::vector<double>& samples) {
    const auto d = distribution(samples);
    std::cout << name << " avg=" << d.avg << " p50=" << d.p50 << " p95=" << d.p95
              << " p99=" << d.p99 << " max=" << d.max << '\n';
}
}  // namespace
/** @brief 默认每种 dt/场景先完整预热一次，再重跑 5 条真实轨迹，不写 CSV。 */
int main(int argc, char** argv) {
    try {
        const int repeats = argc > 1 ? std::stoi(argv[1]) : 5;
        if (repeats <= 0) throw std::invalid_argument("positive repeats");
        const std::filesystem::path root = ARM_AVOIDANCE_PROJECT_ROOT;
        ClosedLoopSimulator sim(root);
        std::cout << std::setprecision(10);
        for (const std::string name : {"free_space", "environment_avoidance",
                                       "self_collision_avoidance", "joint_limit", "local_trap"})
            for (double dt : {.01, .005}) {
                auto s = loadScenario(root / "config/fr3/scenarios" / (name + ".yaml"));
                s.config.dt_s = dt;
                (void)sim.run(s);
                std::vector<double> safety, full, iters;
                std::size_t rebuild = 0, update = 0, changes = 0, miss1 = 0, miss5 = 0, miss10 = 0,
                            fullmiss5 = 0, fullmiss10 = 0;
                std::size_t stops = 0, penetration = 0, margin = 0, physical = 0, retries = 0;
                std::vector<double> retry_times;
                SimulationResult last;
                for (int trial = 0; trial < repeats; ++trial) {
                    auto r = sim.run(s);
                    stops += r.termination != SimulationTermination::GOAL_REACHED;
                    penetration += r.penetration_states;
                    margin += r.margin_violation_states;
                    physical += r.physical_limit_violations;
                    rebuild += r.rebuild_count;
                    update += r.same_dimension_updates;
                    changes += r.dimension_changes;
                    for (const auto& row : r.steps) {
                        retries += row.numerical.retry_used;
                        if (row.numerical.retry_used)
                            retry_times.push_back(row.safety_filter_time_ms);
                        safety.push_back(row.safety_filter_time_ms);
                        full.push_back(row.step_compute_time_ms);
                        iters.push_back(row.qp_iterations);
                        miss1 += row.safety_filter_time_ms > 1;
                        miss5 += row.safety_filter_time_ms > 5;
                        miss10 += row.safety_filter_time_ms > 10;
                        fullmiss5 += row.step_compute_time_ms > 5;
                        fullmiss10 += row.step_compute_time_ms > 10;
                    }
                    last = std::move(r);
                }
                std::cout << "\nscenario=" << name << " dt_s=" << dt << " repeats=" << repeats
                          << " real_steps=" << safety.size() << '\n';
                print("SafetyFilter_ms", safety);
                print("full_step_without_CSV_ms", full);
                print("iterations", iters);
                print("retry_step_ms", retry_times);
                std::cout << "retry_count=" << retries
                          << " retry_frequency=" << double(retries) / safety.size() << '\n';
                std::cout << "dimension_changes=" << changes << " rebuild_count=" << rebuild
                          << " update_count=" << update
                          << " rebuild_ratio=" << double(rebuild) / safety.size()
                          << " deadline_gt1ms=" << miss1 << " gt5ms=" << miss5
                          << " gt10ms=" << miss10 << " full_gt5ms=" << fullmiss5
                          << " full_gt10ms=" << fullmiss10 << " non_goal_runs=" << stops
                          << " penetration_states=" << penetration
                          << " margin_violations=" << margin << " physical_violations=" << physical
                          << '\n';
                std::cout << "last_trajectory_summary:\n";
                printSummary(last);
            }
        std::cout << "Measured on x86 only; no RK3588 or hard-real-time conclusion.\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
