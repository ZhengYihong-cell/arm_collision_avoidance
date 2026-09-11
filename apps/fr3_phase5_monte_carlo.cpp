/**
 * @file fr3_phase5_monte_carlo.cpp
 * @brief 100 对固定随机起点/目标的无筛选安全层统计。
 * @details Phase 5 离线运动学仿真；world/m、rad/rad/s、s/ms；不涉及动力学或硬件。
 */
#include <array>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>

#include "arm_avoidance/collision/collision_engine.hpp"
#include "arm_avoidance/config/config_loader.hpp"
#include "arm_avoidance/model/pinocchio_robot_model.hpp"
#include "arm_avoidance_sim/closed_loop_simulator.hpp"
using namespace arm_avoidance_sim;
using namespace arm_avoidance;
/** @brief 默认 seed=20260911 samples=100；只重采样起点碰撞，不按仿真结果剔除案例。 */
int main(int argc, char** argv) {
    try {
        const unsigned seed = argc > 1 ? static_cast<unsigned>(std::stoul(argv[1])) : 20260911;
        const int samples = argc > 2 ? std::stoi(argv[2]) : 100;
        if (samples <= 0) throw std::invalid_argument("samples must be positive");
        const std::filesystem::path root = ARM_AVOIDANCE_PROJECT_ROOT, dir = root / "config/fr3";
        auto scenario = loadScenario(dir / "scenarios/free_space.yaml");
        scenario.name = "monte_carlo";
        const auto rc = ConfigLoader::loadRobotConfig(dir / "robot.yaml");
        PinocchioRobotModel model;
        model.initialize(rc.urdf_path);
        FclCollisionEngine collision;
        collision.initialize(model, loadCollisionModelConfig(dir / "collision_model.yaml",
                                                             dir / "collision_pairs.yaml"));
        const auto safety_config = ConfigLoader::loadSafetyConfig(dir / "safety.yaml");
        std::mt19937 rng(seed);
        auto sample = [&] {
            Eigen::VectorXd q(model.nq());
            for (Eigen::Index j = 0; j < q.size(); ++j)
                q[j] = std::uniform_real_distribution<double>(
                    model.positionLowerLimits()[j] + 1e-7,
                    model.positionUpperLimits()[j] - 1e-7)(rng);
            return q;
        };
        std::filesystem::create_directories(root / ".cache/phase5");
        std::ofstream csv(root / ".cache/phase5/monte_carlo.csv");
        csv << std::setprecision(17) << "sample_index,seed";
        for (const std::string prefix : {"start_q", "goal_q"})
            for (Eigen::Index j = 0; j < model.nq(); ++j) csv << ',' << prefix << j + 1 << "_rad";
        csv << ",unfiltered_termination,filtered_termination,unfiltered_collision_bool,filtered_"
               "collision_bool,unfiltered_min_self_m,filtered_min_self_m,filtered_min_self_h_m,"
               "filtered_goal_error_rad,filtered_max_slack_mps,filtered_time_s,filtered_"
               "interventions,filtered_margin_violation_states,filtered_physical_limit_violations,"
               "filtered_rebuild_count,initial_self_clearance_m,initial_self_h_m,first_violation_"
               "time_s,filtered_reason\n";
        int resamples = 0, unfiltered_collision = 0, filtered_collision = 0, physical = 0,
            margin = 0, initial_margin_inside = 0;
        double maxslack = 0;
        int stop_at_rebuild = 0, stop_at_update = 0, max_iteration_stops = 0, inaccurate_stops = 0;
        std::array<int, 5> counts{};
        ClosedLoopSimulator simulator(root);
        for (int k = 0; k < samples; ++k) {
            while (true) {
                scenario.q_start = sample();
                scenario.q_goal = sample();
                collision.updateRobotState(scenario.q_start);
                if (!collision.queryMinimumSelfDistance().in_collision) break;
                ++resamples;
                if (resamples > 100000) throw std::runtime_error("Initial-state resample limit");
            }
            const double initial_clearance = collision.queryMinimumSelfDistance().distance_m;
            const double initial_h = initial_clearance - safety_config.self_safe_distance_m;
            initial_margin_inside += initial_h < -1e-4;
            const auto b = simulator.run(scenario, false), f = simulator.run(scenario, true);
            unfiltered_collision += b.self_collision_states > 0;
            filtered_collision += f.self_collision_states > 0;
            ++counts[static_cast<int>(f.termination)];
            if (f.termination == SimulationTermination::SAFETY_STOP && !f.steps.empty()) {
                stop_at_rebuild += f.steps.back().qp_rebuilt;
                stop_at_update += !f.steps.back().qp_rebuilt;
                max_iteration_stops += f.reason.find("maximum iterations") != std::string::npos;
                inaccurate_stops += f.reason.find("solved inaccurate") != std::string::npos;
            }
            physical += f.physical_limit_violations > 0;
            margin += f.margin_violation_states > 0;
            maxslack = std::max(maxslack, f.max_slack_mps);
            csv << k << ',' << seed;
            for (const auto* q : {&scenario.q_start, &scenario.q_goal})
                for (Eigen::Index j = 0; j < q->size(); ++j) csv << ',' << (*q)[j];
            std::string reason = f.reason;
            for (auto& c : reason)
                if (c == ',' || c == '\n' || c == '"') c = ' ';
            csv << ',' << terminationName(b.termination) << ',' << terminationName(f.termination)
                << ',' << (b.self_collision_states > 0) << ',' << (f.self_collision_states > 0)
                << ',' << b.min_self_clearance_m << ',' << f.min_self_clearance_m << ','
                << f.min_self_h_m << ',' << f.goal_error_inf_rad << ',' << f.max_slack_mps << ','
                << f.time_s << ',' << f.intervention_steps << ',' << f.margin_violation_states
                << ',' << f.physical_limit_violations << ',' << f.rebuild_count << ','
                << initial_clearance << ',' << initial_h << ',' << f.first_violation_time_s << ','
                << reason << '\n';
            if (f.penetration_states > 0 || f.margin_violation_states > 0 ||
                f.termination == SimulationTermination::SAFETY_STOP)
                (void)writeCsv(root / ".cache/phase5" /
                                   ("monte_carlo_diagnostic_" + std::to_string(k) + ".csv"),
                               f);
            if ((k + 1) % 10 == 0)
                std::cout << "completed=" << k + 1
                          << " unfiltered_collisions=" << unfiltered_collision
                          << " filtered_collisions=" << filtered_collision << '\n'
                          << std::flush;
        }
        csv.close();
        if (!csv) throw std::runtime_error("Monte Carlo CSV failure");
        std::cout << "seed=" << seed << " samples=" << samples
                  << " start_collision_resamples=" << resamples
                  << "\nunfiltered_collision_count=" << unfiltered_collision
                  << " rate=" << double(unfiltered_collision) / samples
                  << "\nfiltered_collision_count=" << filtered_collision
                  << " rate=" << double(filtered_collision) / samples << '\n';
        for (int j = 0; j < 5; ++j)
            std::cout << terminationName(static_cast<SimulationTermination>(j)) << '=' << counts[j]
                      << '\n';
        std::cout << "STOP_at_rebuild=" << stop_at_rebuild << " STOP_at_update=" << stop_at_update
                  << " max_iteration_stops=" << max_iteration_stops
                  << " solved_inaccurate_stops=" << inaccurate_stops << '\n';
        std::cout << "initial_cases_with_h_below_minus_1e_minus4=" << initial_margin_inside
                  << " filtered_cases_with_margin_violation=" << margin
                  << " physical_limit_violations=" << physical << " max_slack_mps=" << maxslack
                  << "\nStatistics of a local safety filter, not global planning success.\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
