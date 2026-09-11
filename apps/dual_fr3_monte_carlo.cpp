/**
 * @file dual_fr3_monte_carlo.cpp
 * @brief 保留全部结果的 100 对双臂随机起终点对照。
 * @details Phase 6 固定基座组合模型；统一 world/m、rad/rad/s，不涉及动力学或硬件。
 */
#include <fstream>

#include "phase6_metrics.hpp"
using namespace dual_support;
/** @brief 固定 seed=20260911；只因初始任一机器人碰撞而重采样，目标和终止结果不筛选。 */
int main(int argc, char** argv) {
    try {
        const std::filesystem::path root = ARM_AVOIDANCE_PROJECT_ROOT;
        const int count = argc > 1 ? std::stoi(argv[1]) : 100;
        require(count >= 100, "At least 100 cases");
        Fixture f(root);
        std::mt19937 rng(20260911);
        ClosedLoopSimulator sim(root);
        Metrics metrics;
        auto s = loadScenario(root / "config/dual_fr3/scenarios/dual_free_space.yaml");
        std::filesystem::create_directories(root / ".cache/phase6");
        std::ofstream csv(root / ".cache/phase6/monte_carlo.csv");
        csv << std::setprecision(17) << "sample_index,seed";
        for (const std::string prefix : {"start_q", "goal_q"})
            for (Eigen::Index j = 0; j < f.system.model->nq(); ++j)
                csv << ',' << prefix << j + 1 << "_rad";
        csv << ",unfiltered_termination,filtered_termination,unfiltered_any_collision,filtered_any_"
               "collision,physical_violations,max_slack,goal_error_rad,time_s";
        for (std::size_t k = 0; k < 4; ++k)
            csv << ",unfiltered_" << categoryName(static_cast<CollisionConstraintCategory>(k))
                << ",filtered_" << categoryName(static_cast<CollisionConstraintCategory>(k))
                << ",min_" << categoryName(static_cast<CollisionConstraintCategory>(k)) << "_h";
        csv << '\n';
        std::array<int, 5> term{};
        std::array<int, collision_category_count> baseline_categories{}, filtered_categories{};
        int resamples = 0, baseline_any = 0, filtered_any = 0, physical = 0, initial_margin = 0;
        double maxslack = 0;
        for (int index = 0; index < count; ++index) {
            while (true) {
                s.q_start = sample(*f.system.model, rng);
                s.q_goal = sample(*f.system.model, rng);
                f.engine.updateRobotState(s.q_start);
                if (!f.engine.queryMinimumSelfDistance().in_collision) break;
                if (++resamples > 100000) throw std::runtime_error("Resample budget");
            }
            bool inside = false;
            for (const auto& d : f.engine.queryActiveDistances(.1))
                inside =
                    inside || DistanceConstraintBuilder{}.build(d, *f.system.model, f.config).h < 0;
            initial_margin += inside;
            const auto b = sim.run(s, false), filtered = sim.run(s, true);
            metrics.add(filtered);
            ++term[static_cast<int>(filtered.termination)];
            baseline_any += b.self_collision_states > 0;
            filtered_any += filtered.self_collision_states > 0;
            physical += filtered.physical_limit_violations;
            maxslack = std::max(maxslack, filtered.max_slack_mps);
            csv << index << ",20260911";
            for (const auto* q : {&s.q_start, &s.q_goal})
                for (Eigen::Index j = 0; j < q->size(); ++j) csv << ',' << (*q)[j];
            csv << ',' << terminationName(b.termination) << ','
                << terminationName(filtered.termination) << ',' << (b.self_collision_states > 0)
                << ',' << (filtered.self_collision_states > 0) << ','
                << filtered.physical_limit_violations << ',' << filtered.max_slack_mps << ','
                << filtered.goal_error_inf_rad << ',' << filtered.time_s;
            for (std::size_t k = 0; k < 4; ++k) {
                baseline_categories[k] += b.category_collision_states[k] > 0;
                filtered_categories[k] += filtered.category_collision_states[k] > 0;
                csv << ',' << (b.category_collision_states[k] > 0) << ','
                    << (filtered.category_collision_states[k] > 0) << ','
                    << filtered.category_min_h[k];
            }
            csv << '\n';
            (void)writeCsv(
                root / ".cache/phase6" / ("monte_carlo_" + std::to_string(index) + "_filtered.csv"),
                filtered);
            if (b.self_collision_states)
                (void)writeCsv(root / ".cache/phase6" /
                                   ("monte_carlo_" + std::to_string(index) + "_unfiltered.csv"),
                               b);
            if ((index + 1) % 10 == 0)
                std::cout << "completed=" << index + 1 << " baseline_collision=" << baseline_any
                          << " filtered_collision=" << filtered_any << std::endl;
        }
        csv.close();
        require(bool(csv), "CSV write");
        std::cout << "seed=20260911 samples=" << count << " collision_start_resamples=" << resamples
                  << " initial_inside_margin=" << initial_margin
                  << " unfiltered_any_collision=" << baseline_any
                  << " filtered_any_collision=" << filtered_any
                  << " physical_violations=" << physical << " max_slack=" << maxslack << '\n';
        for (std::size_t k = 0; k < 5; ++k)
            std::cout << terminationName(static_cast<SimulationTermination>(k)) << '=' << term[k]
                      << '\n';
        for (std::size_t k = 0; k < 4; ++k)
            std::cout << categoryName(static_cast<CollisionConstraintCategory>(k))
                      << " unfiltered_collision_cases=" << baseline_categories[k]
                      << " filtered_collision_cases=" << filtered_categories[k] << '\n';
        metrics.print();
        require(filtered_any == 0 && physical == 0,
                "Dual Monte Carlo hard gate failed; retain all evidence");
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
