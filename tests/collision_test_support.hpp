/**
 * @file collision_test_support.hpp
 * @brief 仅测试使用的固定随机采样、独立穷举遍历与断言。
 * @details 初始化负责分配与配置，周期查询复用几何；位置和距离单位 m，姿态局部到 world，法向 B ->
 * A。 不计算 Jacobian/CBF/QP，不声明硬实时；错误输入显式抛出，实例不可并发共享。
 */
#pragma once
#include <iostream>
#include <map>
#include <random>
#include <stdexcept>

#include "arm_avoidance/collision/collision_engine.hpp"
#include "arm_avoidance/config/config_loader.hpp"
#include "arm_avoidance/model/pinocchio_robot_model.hpp"
#include "collision/fcl_adapter.hpp"
namespace test_support {
using namespace arm_avoidance;
inline void require(bool b, const std::string& msg) {
    if (!b) throw std::runtime_error(msg);
}
template <class E = std::invalid_argument, class F>
void rejects(F f) {
    bool yes = false;
    try {
        f();
    } catch (const E&) {
        yes = true;
    }
    require(yes, "Expected exception");
}
struct Fixture {
    RobotModelConfig rc;
    CollisionModelConfig cc;
    PinocchioRobotModel model;
    FclCollisionEngine engine;
    explicit Fixture(const std::filesystem::path& root) {
        rc = ConfigLoader::loadRobotConfig(root / "config/fr3/robot.yaml");
        cc = loadCollisionModelConfig(root / "config/fr3/collision_model.yaml",
                                      root / "config/fr3/collision_pairs.yaml");
        model.initialize(rc.urdf_path);
        engine.initialize(model, cc);
        engine.updateRobotState(rc.reference_test_configuration);
    }
};
inline Eigen::VectorXd sample(const RobotModel& model, std::mt19937& rng) {
    Eigen::VectorXd q(model.nq());
    for (Eigen::Index j = 0; j < q.size(); ++j)
        q[j] = std::uniform_real_distribution<double>(model.positionLowerLimits()[j] + 1e-7,
                                                      model.positionUpperLimits()[j] - 1e-7)(rng);
    return q;
}
inline std::string key(const DistanceResult& d) { return d.object_a + "|" + d.object_b; }
/** @brief 仅测试 oracle；所有 N² 窄相遍历局限在该 helper，不被正式后端调用。 */
struct Oracle {
    Fixture& fixture;
    CollisionPairFilter filter;
    std::vector<std::unique_ptr<fcl::CollisionObjectd>> robot;
    std::vector<std::pair<std::string, std::unique_ptr<fcl::CollisionObjectd>>> environment;
    explicit Oracle(Fixture& f) : fixture(f), filter(f.cc.disabled_pairs) {
        for (const auto& p : f.cc.primitives)
            robot.push_back(std::make_unique<fcl::CollisionObjectd>(detail::geometry(p)));
    }
    void sync() {
        for (std::size_t j = 0; j < robot.size(); ++j) {
            const auto& p = fixture.cc.primitives[j];
            const auto pose = detail::transform(fixture.model.framePoseWorld(p.frame_name)) *
                              detail::transform(p.local_pose);
            robot[j]->setTransform(pose);
            robot[j]->computeAABB();
        }
    }
    std::vector<DistanceResult> all() {
        sync();
        std::vector<DistanceResult> out;
        for (std::size_t j = 0; j < robot.size(); ++j) {
            const auto& a = fixture.cc.primitives[j];
            for (std::size_t k = j + 1; k < robot.size(); ++k) {
                const auto& b = fixture.cc.primitives[k];
                if (!filter.allows(a.owner_link, b.owner_link)) continue;
                const bool swap = b.id < a.id;
                auto d = detail::narrowDistance(*robot[swap ? k : j], *robot[swap ? j : k]);
                d.object_a = swap ? b.id : a.id;
                d.object_b = swap ? a.id : b.id;
                d.is_self_collision = true;
                out.push_back(d);
            }
            for (const auto& b : environment) {
                auto d = detail::narrowDistance(*robot[j], *b.second);
                d.object_a = a.id;
                d.object_b = b.first;
                out.push_back(d);
            }
        }
        return out;
    }
};
inline void printResult(const DistanceResult& d) {
    std::cout << "distance_m=" << d.distance_m << " pair=" << d.object_a << " / " << d.object_b
              << " owners=" << d.owner_link_a << " / " << d.owner_link_b
              << "\nnearest_A=" << d.nearest_point_a_world.transpose()
              << "\nnearest_B=" << d.nearest_point_b_world.transpose()
              << "\nnormal_B_to_A=" << d.normal_world.transpose()
              << " normal_valid=" << d.normal_valid
              << " nearest_points_valid=" << d.nearest_points_valid
              << " collision=" << d.in_collision << " penetration_m=" << d.penetration_depth_m
              << '\n';
}
}  // namespace test_support
