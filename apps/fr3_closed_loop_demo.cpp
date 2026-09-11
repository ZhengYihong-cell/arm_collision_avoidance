/**
 * @file fr3_closed_loop_demo.cpp
 * @brief 同一固化场景的有/无过滤闭环对照。
 * @details Phase 5 离线运动学仿真；world/m、rad/rad/s、s/ms；不涉及动力学或硬件。
 */
#include <cmath>
#include <iostream>

#include "arm_avoidance_sim/closed_loop_simulator.hpp"
using namespace arm_avoidance_sim;
/** @brief 参数为场景 YAML，可选 dt；完整 CSV 默认只写入项目 .cache/phase5。 */
int main(int argc, char** argv) {
    try {
        if (argc < 2 || argc > 3)
            throw std::invalid_argument("Usage: fr3_closed_loop_demo scenario.yaml [dt_s]");
        auto s = loadScenario(argv[1]);
        if (argc == 3) s.config.dt_s = std::stod(argv[2]);
        const std::filesystem::path root = ARM_AVOIDANCE_PROJECT_ROOT;
        ClosedLoopSimulator simulator(root);
        std::cout << "Scenario=" << s.name << " dt_s=" << s.config.dt_s
                  << " gain=" << s.controller_gain << "\nStart=" << s.q_start.transpose()
                  << "\nGoal=" << s.q_goal.transpose() << "\nObstacles=" << s.obstacles.size()
                  << '\n';
        for (const auto& o : s.obstacles)
            std::cout << o.id << " position_m=" << o.position_world.transpose()
                      << " size_m=" << o.size.transpose() << '\n';
        auto baseline = simulator.run(s, false), filtered = simulator.run(s, true);
        const auto base = root / ".cache/phase5";
        const std::string stem =
            s.name +
            (argc == 3
                 ? "_" + std::to_string(static_cast<int>(std::lround(1.0 / s.config.dt_s))) + "hz"
                 : "");
        baseline.csv_write_time_ms = writeCsv(base / (stem + "_unfiltered.csv"), baseline);
        filtered.csv_write_time_ms = writeCsv(base / (stem + ".csv"), filtered);
        std::cout << "\nUnfiltered:\n";
        printSummary(baseline);
        std::cout << "\nFiltered:\n";
        printSummary(filtered);
        std::cout << "KINEMATIC CLOSED-LOOP SIMULATION ONLY\nNo FR3 hardware, ROS2, Gazebo or "
                     "dynamics is used.\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
