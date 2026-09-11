/**
 * @file search_phase5_scenarios.cpp
 * @brief 离线固定 seed 场景发现工具；验收只读取输出的固化 YAML，不调用搜索。
 * @details 保持 Phase 4 参数与官方几何，记录候选终止分类；world/m、rad/s。
 */
#include <yaml-cpp/yaml.h>

#include <fstream>
#include <iomanip>

#include "arm_avoidance_sim/closed_loop_simulator.hpp"
#include "fr3_safety_scenarios.hpp"
using namespace phase4_support;
using namespace arm_avoidance_sim;
namespace {
void save(const SimulationScenario& s, const std::filesystem::path& dir) {
    YAML::Node y;
    y["name"] = s.name;
    y["controller_gain"] = s.controller_gain;
    for (Eigen::Index j = 0; j < s.q_start.size(); ++j) {
        y["q_start"].push_back(s.q_start[j]);
        y["q_goal"].push_back(s.q_goal[j]);
    }
    y["obstacles"] = YAML::Node(YAML::NodeType::Sequence);
    for (const auto& o : s.obstacles) {
        YAML::Node n;
        n["id"] = o.id;
        n["type"] = "sphere";
        for (int j = 0; j < 3; ++j) {
            n["position_world_m"].push_back(o.position_world[j]);
            n["size_m"].push_back(o.size[j]);
        }
        for (double v : {0., 0., 0., 1.}) n["orientation_xyzw"].push_back(v);
        y["obstacles"].push_back(n);
    }
    const auto& c = s.config;
    auto n = y["simulation"];
    n["dt_s"] = c.dt_s;
    n["max_time_s"] = c.max_time_s;
    n["goal_tolerance_rad"] = c.goal_tolerance_rad;
    n["goal_velocity_threshold_rad_s"] = c.goal_velocity_threshold_rad_s;
    n["stall_velocity_threshold_rad_s"] = c.stall_velocity_threshold_rad_s;
    n["stall_time_s"] = c.stall_time_s;
    std::filesystem::create_directories(dir);
    std::ofstream out(dir / (s.name + ".yaml"));
    out << "# Offline search seed: 20260911. Acceptance never searches.\n" << y << '\n';
}
bool accepted(const SimulationResult& r) {
    return r.termination == SimulationTermination::GOAL_REACHED && r.penetration_states == 0 &&
           r.margin_violation_states == 0 && r.physical_limit_violations == 0;
}
}  // namespace
/** @brief 参数 root、搜索类别；候选结果写 stdout，成功后只固化候选数据。 */
int main(int argc, char** argv) {
    try {
        require(argc == 3, "root mode");
        const std::filesystem::path root = argv[1], dir = root / "config/fr3/scenarios";
        Fixture f(root);
        ClosedLoopSimulator sim(root);
        std::mt19937 rng(20260911);
        std::normal_distribution<double> normal;
        const std::string mode = argv[2];
        SimulationScenario s;
        s.name = mode;
        s.controller_gain = .4;
        s.config.max_time_s = 40;
        s.config.stall_velocity_threshold_rad_s = .005;
        s.q_start = f.rc.reference_test_configuration;
        s.q_goal = s.q_start;
        if (mode == "free_space") {
            Eigen::VectorXd delta(7);
            delta << .2, .1, -.1, .1, .1, .1, .1;
            s.q_goal += delta;
            const auto r = sim.run(s);
            printSummary(r);
            require(accepted(r) && r.max_intervention_rad_s < 1e-5, "Free candidate");
            save(s, dir);
            return 0;
        }
        if (mode == "joint_limit") {
            s.q_goal[3] = f.model.positionUpperLimits()[3] + .1;
            const auto r = sim.run(s);
            printSummary(r);
            require(r.termination == SimulationTermination::SAFE_STALL &&
                        r.physical_limit_violations == 0,
                    "joint limit candidate");
            save(s, dir);
            return 0;
        }
        if (mode == "local_trap") {
            auto env = loadScenario(dir / "environment_avoidance.yaml");
            s = env;
            s.name = mode;
            s.q_goal = (env.q_start + env.q_goal) * .5;
            const auto r = sim.run(s);
            printSummary(r);
            if (r.termination == SimulationTermination::SAFE_STALL && r.penetration_states == 0 &&
                r.margin_violation_states == 0) {
                save(s, dir);
                return 0;
            }
            throw std::runtime_error("Trap midpoint did not stall");
        }
        int attempted = 0;
        for (int candidate = 0; candidate < 30000; ++candidate) {
            f.engine.clearObstacles();
            s.obstacles.clear();
            if (mode == "environment_avoidance") {
                s.q_start = f.rc.reference_test_configuration;
                for (int j = 0; j < 7; ++j) s.q_goal[j] = s.q_start[j] + normal(rng) * .65;
            } else {
                s.q_start = sample(f.model, rng);
                for (int j = 0; j < 7; ++j) s.q_goal[j] = s.q_start[j] + normal(rng) * .9;
            }
            const auto lo = (f.model.positionLowerLimits().array() + .08).matrix().eval(),
                       hi = (f.model.positionUpperLimits().array() - .08).matrix().eval();
            if ((s.q_start.array() < lo.array()).any() || (s.q_start.array() > hi.array()).any() ||
                (s.q_goal.array() < lo.array()).any() || (s.q_goal.array() > hi.array()).any())
                continue;
            f.engine.updateRobotState(s.q_start);
            if (f.engine.queryMinimumSelfDistance().distance_m < .055) continue;
            f.engine.updateRobotState(s.q_goal);
            if (f.engine.queryMinimumSelfDistance().distance_m < .055) continue;
            if (mode == "environment_avoidance") {
                const auto& p = f.cc.primitives.back();
                f.engine.updateRobotState((s.q_start + s.q_goal) * .5);
                Eigen::Vector3d direction(normal(rng), normal(rng), normal(rng));
                direction.normalize();
                Obstacle o;
                o.id = "fixed_environment_sphere";
                o.size = {.025, 0, 0};
                o.position_world = f.engine.primitivePoseWorld(p.id).position_world +
                                   direction * (p.radius_m + .025 + .015);
                s.obstacles = {o};
                f.engine.setObstacles(s.obstacles);
                f.engine.updateRobotState(s.q_start);
                if (f.engine.queryMinimumEnvironmentDistance().distance_m < .05) continue;
                f.engine.updateRobotState(s.q_goal);
                if (f.engine.queryMinimumEnvironmentDistance().distance_m < .05) continue;
            }
            double minself = 1, minenv = 1;
            for (int j = 0; j <= 60; ++j) {
                f.engine.updateRobotState(s.q_start + (s.q_goal - s.q_start) * (j / 60.));
                minself = std::min(minself, f.engine.queryMinimumSelfDistance().distance_m);
                minenv = std::min(minenv, f.engine.queryMinimumEnvironmentDistance().distance_m);
            }
            if (mode == "environment_avoidance" ? (minself < .025 || minenv > .025)
                                                : (minself > .016 || minself < .003))
                continue;
            ++attempted;
            const auto b = sim.run(s, false);
            const auto a = sim.run(s, true);
            std::cout << "candidate=" << candidate << " attempted=" << attempted
                      << " baseline_minself=" << b.min_self_clearance_m
                      << " baseline_minenv=" << b.min_environment_clearance_m
                      << " filtered=" << terminationName(a.termination) << " reason=" << a.reason
                      << " err=" << a.goal_error_inf_rad << " h=" << a.min_self_h_m << ","
                      << a.min_environment_h_m << "\n"
                      << std::flush;
            if (!accepted(a)) continue;
            if (mode == "environment_avoidance" ? b.min_environment_h_m >= -.001
                                                : b.min_self_h_m >= -.001)
                continue;
            auto faster = s;
            faster.config.dt_s = .005;
            const auto second = sim.run(faster);
            if (!accepted(second)) {
                std::cout << "200Hz reject " << terminationName(second.termination) << "\n";
                continue;
            }
            save(s, dir);
            std::cout << "SUCCESS_FIXED " << mode << " candidate=" << candidate
                      << " attempts=" << attempted << "\n";
            printSummary(b);
            printSummary(a);
            return 0;
        }
        throw std::runtime_error("Search exhausted");
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
