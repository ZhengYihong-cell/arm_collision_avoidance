/**
 * @file fr3_collision_info.cpp
 * @brief 打印实际官方 primitive inventory 和参考姿态距离。
 * @details 初始化负责分配与配置，周期查询复用几何；位置和距离单位 m，姿态局部到 world，法向 B ->
 * A。 不计算 Jacobian/CBF/QP，不声明硬实时；错误输入显式抛出，实例不可并发共享。
 */
#include <iomanip>
#include <iostream>

#include "arm_avoidance/collision/collision_engine.hpp"
#include "arm_avoidance/config/config_loader.hpp"
#include "arm_avoidance/model/pinocchio_robot_model.hpp"
using namespace arm_avoidance;
namespace {
void print(const DistanceResult& d) {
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
}  // namespace
/** @brief 可从任意 cwd 用绝对项目路径运行，只执行距离查询。 */
int main(int argc, char** argv) {
    try {
        const std::filesystem::path root = argc > 1 ? argv[1] : ARM_AVOIDANCE_PROJECT_ROOT;
        const auto rc = ConfigLoader::loadRobotConfig(root / "config/fr3/robot.yaml");
        const auto cc = loadCollisionModelConfig(root / "config/fr3/collision_model.yaml",
                                                 root / "config/fr3/collision_pairs.yaml");
        PinocchioRobotModel model;
        model.initialize(rc.urdf_path);
        FclCollisionEngine engine;
        engine.initialize(model, cc);
        engine.updateRobotState(rc.reference_test_configuration);
        std::size_t spheres = 0, cylinders = 0;
        for (const auto& p : cc.primitives) {
            spheres += p.type == CollisionShapeType::SPHERE;
            cylinders += p.type == CollisionShapeType::CYLINDER;
        }
        std::cout << std::setprecision(12)
                  << "========================================\nFR3 Collision Model "
                     "Information\n========================================\n"
                  << "Collision config: " << (root / "config/fr3/collision_model.yaml").string()
                  << "\nModel: " << cc.source_robot << " / Arm3R\nUpstream: " << cc.upstream_tag
                  << " " << cc.upstream_commit << "\nSC URDF SHA256: " << cc.sc_urdf_sha256
                  << "\nSafety inflation: " << cc.safety_inflation_m << " m (already included)\n"
                  << "Primitives: " << cc.primitives.size() << " spheres=" << spheres
                  << " cylinders=" << cylinders << '\n';
        for (const auto& p : cc.primitives)
            std::cout << p.id << " owner=" << p.owner_link << " frame=" << p.frame_name
                      << " shape=" << (p.type == CollisionShapeType::SPHERE ? "sphere" : "cylinder")
                      << " radius=" << p.radius_m << " length=" << p.length_m << '\n';
        const auto effective = effectiveDisabledPairs(cc);
        std::cout << "Collision semantics: "
                  << (cc.pair_source_type == "official_srdf" ? "Official SRDF"
                                                             : cc.pair_source_type)
                  << "\nSRDF path: " << cc.srdf_path.string() << "\nSRDF SHA256: " << cc.srdf_sha256
                  << "\nOfficial disabled owner-pair count: " << cc.disabled_pairs.size()
                  << "\nEffective disabled owner-pair count: " << effective.size()
                  << "\nEffective disabled pairs (same-owner automatic):\n";
        for (const auto& p : effective)
            std::cout << p.link_a << " / " << p.link_b << " reason=" << p.reason << '\n';
        std::cout << "Reference self minimum (closest enabled pair):\n";
        print(engine.queryMinimumSelfDistance());
        for (const auto& d : engine.queryActiveDistances(0)) {
            std::cout << "Reference self contact:\n";
            print(d);
        }
        Obstacle box;
        box.id = "test_box";
        box.type = ObstacleType::BOX;
        box.size = Eigen::Vector3d(.15, .2, .25);
        box.position_world = Eigen::Vector3d(.65, 0, .5);
        engine.setObstacles({box});
        std::cout << "Environment box center=[.65,0,.5], size=[.15,.2,.25] m:\n";
        print(engine.queryMinimumEnvironmentDistance());
        std::cout << "Active pairs at .10 m: " << engine.queryActiveDistances(.10).size()
                  << "\nRuntime mesh loading: NO\nNo CBF/QP/control executed.\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
