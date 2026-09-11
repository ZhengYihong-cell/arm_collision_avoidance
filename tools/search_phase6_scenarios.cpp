/**
 * @file search_phase6_scenarios.cpp
 * @brief 仅离线生成固定双臂场景和光滑距离样本。
 * @details Phase 6 固定基座组合模型；统一 world/m、rad/rad/s，不涉及动力学或硬件。
 */
#include <yaml-cpp/yaml.h>

#include <fstream>
#include <iomanip>

#include "dual_fr3_support.hpp"
using namespace dual_support;
namespace {
YAML::Node vector(const Eigen::VectorXd& v) {
    YAML::Node n;
    for (Eigen::Index j = 0; j < v.size(); ++j) n.push_back(v[j]);
    return n;
}
void save(const std::filesystem::path& root, const SimulationScenario& s) {
    YAML::Node y;
    y["name"] = s.name;
    y["robot_config_directory"] = "..";
    y["q_start"] = vector(s.q_start);
    y["q_goal"] = vector(s.q_goal);
    y["controller_gain"] = s.controller_gain;
    auto c = y["simulation"];
    c["dt_s"] = s.config.dt_s;
    c["max_time_s"] = s.config.max_time_s;
    c["goal_tolerance_rad"] = s.config.goal_tolerance_rad;
    c["goal_velocity_threshold_rad_s"] = s.config.goal_velocity_threshold_rad_s;
    c["stall_velocity_threshold_rad_s"] = s.config.stall_velocity_threshold_rad_s;
    c["stall_time_s"] = s.config.stall_time_s;
    y["obstacles"] = YAML::Node(YAML::NodeType::Sequence);
    for (const auto& o : s.obstacles) {
        YAML::Node n;
        n["id"] = o.id;
        n["type"] = o.type == ObstacleType::SPHERE ? "sphere" : "box";
        n["position_world_m"] = vector(o.position_world);
        n["size_m"] = vector(o.size);
        n["orientation_xyzw"] = vector(o.orientation_world.coeffs());
        y["obstacles"].push_back(n);
    }
    YAML::Emitter e;
    e.SetDoublePrecision(17);
    e << y;
    std::ofstream out(root / "config/dual_fr3/scenarios" / (s.name + ".yaml"));
    out << e.c_str() << '\n';
    std::cout << "SAVED " << s.name << std::endl;
}
}  // namespace
/** @brief 固定 seed 的离线发现工具；测试/benchmark 仅读取固化结果，不调用本程序。 */
int main(int argc, char** argv) {
    try {
        require(argc == 2, "root");
        const std::filesystem::path root = argv[1];
        Fixture f(root);
        auto& model = *f.system.model;
        auto& composite = dynamic_cast<CompositeRobotModel&>(model);
        std::mt19937 rng(20260911);
        YAML::Node gradients;
        gradients["seed"] = 20260911;
        std::set<std::pair<std::string, std::string>> used;
        std::map<std::string, CollisionShapeType> types;
        for (const auto& p : f.system.collision.primitives) types[p.id] = p.type;
        for (int trial = 0; used.size() < 20 && trial < 10000; ++trial) {
            const auto q = sample(model, rng);
            f.engine.updateRobotState(q);
            if (f.engine.queryMinimumSelfDistance().in_collision) continue;
            for (const auto& d : f.engine.queryActiveDistances(.1)) {
                if (d.category != CollisionConstraintCategory::INTER_ARM || d.distance_m <= .01 ||
                    d.distance_m >= .1 || types[d.object_a] != CollisionShapeType::SPHERE ||
                    types[d.object_b] != CollisionShapeType::SPHERE ||
                    used.count({d.object_a, d.object_b}))
                    continue;
                const auto l = DistanceConstraintBuilder{}.build(d, model, f.config);
                if (!l.valid ||
                    l.gradient.head(composite.instances()[0].config.model->nv()).norm() < 1e-4 ||
                    l.gradient.tail(composite.instances()[1].config.model->nv()).norm() < 1e-4)
                    continue;
                YAML::Node n;
                n["q"] = vector(q);
                n["a"] = d.object_a;
                n["b"] = d.object_b;
                gradients["samples"].push_back(n);
                used.emplace(d.object_a, d.object_b);
                if (used.size() == 20) break;
            }
        }
        require(used.size() == 20, "Find 20 sphere pairs");
        YAML::Emitter emitter;
        emitter.SetDoublePrecision(17);
        emitter << gradients;
        std::ofstream(root / "config/dual_fr3/gradient_samples.yaml") << emitter.c_str() << '\n';
        auto settings = loadScenario(root / "config/fr3/scenarios/free_space.yaml");
        SimulationScenario s = settings;
        s.robot_config_directory = root / "config/dual_fr3";
        s.q_start = f.system.reference_q;
        s.q_goal = s.q_start;
        for (const auto& i : composite.instances())
            s.q_goal.segment(i.q_offset, i.config.model->nq()).array() += .08;
        s.name = "dual_free_space";
        ClosedLoopSimulator sim(root);
        auto free = sim.run(s);
        safe(free);
        require(free.termination == SimulationTermination::GOAL_REACHED, "Free goal");
        save(root, s);
        for (const std::string name : {"environment_avoidance", "local_trap"}) {
            const auto single = loadScenario(root / "config/fr3/scenarios" / (name + ".yaml"));
            s = single;
            s.robot_config_directory = root / "config/dual_fr3";
            s.name = name == "local_trap" ? "dual_trap" : "dual_environment";
            s.q_start = f.system.reference_q;
            s.q_goal = f.system.reference_q;
            const auto& first = composite.instances().front();
            s.q_start.segment(first.q_offset, first.config.model->nq()) = single.q_start;
            s.q_goal.segment(first.q_offset, first.config.model->nq()) = single.q_goal;
            const auto& other = composite.instances().back();
            s.q_goal.segment(other.q_offset, other.config.model->nq()).array() += .08;
            for (auto& o : s.obstacles) {
                o.position_world =
                    first.config.base_pose_world.orientation_world * o.position_world +
                    first.config.base_pose_world.position_world;
                o.orientation_world =
                    first.config.base_pose_world.orientation_world * o.orientation_world;
            }
            auto result = sim.run(s);
            safe(result);
            std::cout << s.name << " " << terminationName(result.termination) << std::endl;
            save(root, s);
        }
        bool crossing = false, many = false;
        for (int trial = 0; trial < 3000 && (!crossing || !many); ++trial) {
            s = settings;
            s.name = "candidate";
            s.robot_config_directory = root / "config/dual_fr3";
            s.q_start = f.system.reference_q;
            s.q_goal = f.system.reference_q;
            for (std::size_t k = 0; k < composite.instances().size(); ++k) {
                const auto& i = composite.instances()[k];
                for (Eigen::Index j = 0; j < i.config.model->nq(); ++j) {
                    double width = trial < 500 ? .9 : 1.5;
                    s.q_goal[i.q_offset + j] +=
                        std::uniform_real_distribution<double>(-width, width)(rng);
                    if (trial >= 100)
                        s.q_start[i.q_offset + j] +=
                            std::uniform_real_distribution<double>(-.5, .5)(rng);
                }
                s.q_start[i.q_offset] += (k == 0 ? .2 : -.2);
                s.q_goal[i.q_offset] =
                    (k == 0 ? -1 : 1) * std::uniform_real_distribution<double>(.3, 1.3)(rng);
            }
            if (!model.isWithinPositionLimits(s.q_start) || !model.isWithinPositionLimits(s.q_goal))
                continue;
            bool valid = true;
            for (const auto* q : {&s.q_start, &s.q_goal}) {
                f.engine.updateRobotState(*q);
                for (const auto& d : f.engine.queryActiveDistances(.1))
                    if (signedClearance(d) -
                            (d.category == CollisionConstraintCategory::INTER_ARM ? .03 : .02) <
                        .005)
                        valid = false;
            }
            if (!valid) continue;
            const auto baseline = sim.run(s, false);
            if (baseline.category_min_h[2] >= -.002) continue;
            const auto filtered = sim.run(s, true);
            std::cout << "trial=" << trial << " base_cross_h=" << baseline.category_min_h[2]
                      << " filtered=" << terminationName(filtered.termination)
                      << " self_cross=" << simultaneous(filtered)
                      << " min_h=" << filtered.category_min_h[2] << std::endl;
            if (filtered.termination != SimulationTermination::GOAL_REACHED ||
                filtered.penetration_states || filtered.physical_limit_violations ||
                filtered.margin_violation_states)
                continue;
            if (!crossing) {
                s.name = "inter_arm_crossing";
                save(root, s);
                crossing = true;
            }
            if (!many && simultaneous(filtered)) {
                s.name = "simultaneous_self_interarm";
                save(root, s);
                many = true;
            }
        }
        require(crossing && many, "Could not find required fixed scenarios");
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
