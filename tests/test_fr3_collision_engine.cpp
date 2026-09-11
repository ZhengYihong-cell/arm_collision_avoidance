/**
 * @file test_fr3_collision_engine.cpp
 * @brief FR3 变换、初始化契约、环境更新与参考姿态验收。
 * @details 初始化负责分配与配置，周期查询复用几何；位置和距离单位 m，姿态局部到 world，法向 B ->
 * A。 不计算 Jacobian/CBF/QP，不声明硬实时；错误输入显式抛出，实例不可并发共享。
 */
#include <iomanip>

#include "collision_test_support.hpp"
using namespace test_support;
int main(int argc, char** argv) {
    try {
        require(argc == 2, "Expected project root");
        Fixture f(argv[1]);
        require(f.engine.robotPrimitiveCount() == 30, "Official inventory 30");
        require(f.cc.safety_inflation_m == .03 && effectiveDisabledPairs(f.cc).size() == 20,
                "Unchanged inflation and official SRDF semantics");
        const auto reference = f.engine.queryMinimumSelfDistance();
        std::cout << std::setprecision(12) << "Reference self result:\n";
        printResult(reference);
        const auto zero_active = f.engine.queryActiveDistances(0);
        for (const auto& pair : zero_active) {
            std::cout << "Reference contact: ";
            printResult(pair);
            const auto a = f.engine.primitivePoseWorld(pair.object_a).position_world;
            const auto b = f.engine.primitivePoseWorld(pair.object_b).position_world;
            std::cout << "Reference contact center distance=" << (a - b).norm() << " m\n";
        }
        require(!reference.in_collision && reference.distance_m > 0 && zero_active.empty(),
                "Reference q must be collision-free with official semantics; inspect enabled pair "
                "before proceeding");
        double max_position = 0, max_rotation = 0;
        std::mt19937 rng(301);
        for (int n = 0; n < 50; ++n) {
            f.engine.updateRobotState(sample(f.model, rng));
            for (const auto& p : f.cc.primitives) {
                const auto expected = detail::transform(f.model.framePoseWorld(p.frame_name)) *
                                      detail::transform(p.local_pose);
                const auto actual = detail::transform(f.engine.primitivePoseWorld(p.id));
                max_position =
                    std::max(max_position, (expected.translation() - actual.translation()).norm());
                max_rotation = std::max(max_rotation, (expected.linear() - actual.linear()).norm());
            }
        }
        require(max_position < 1e-10 && max_rotation < 1e-10, "Primitive transforms");
        std::cout << "Transform validation: 50 q x 30 primitives, max_position=" << max_position
                  << " max_rotation=" << max_rotation << '\n';
        f.engine.updateRobotState(f.rc.reference_test_configuration);
        Obstacle o;
        o.id = "probe";
        o.size = Eigen::Vector3d(.02, 0, 0);
        o.position_world = Eigen::Vector3d(10, 10, 10);
        f.engine.setObstacles({o});
        const auto far = f.engine.queryMinimumEnvironmentDistance();
        require(far.distance_m > 10 && std::abs(f.engine.queryMinimumDistance().distance_m -
                                                reference.distance_m) < 1e-9,
                "Far environment unchanged minimum");
        // 放在 link0 端球的外侧，半径 .09，间隙 .005，独立几何预期。
        const auto point = f.engine.primitivePoseWorld("link0_sc_sphere_2").position_world;
        o.position_world = point - Eigen::Vector3d(.09 + .02 + .005, 0, 0);
        f.engine.updateObstacle(o);
        auto near = f.engine.queryMinimumEnvironmentDistance();
        const auto boundary = f.engine.queryActiveDistances(near.distance_m);
        require(std::any_of(boundary.begin(), boundary.end(),
                            [&](const auto& d) {
                                return d.object_a == near.object_a && d.object_b == near.object_b;
                            }),
                "Inclusive activation boundary");
        require(near.object_b == o.id && near.owner_link_a == "link0" &&
                    std::abs(near.distance_m - .005) < 1e-7,
                "Near sphere known link and gap");
        o.position_world.x() -= .1;
        f.engine.updateObstacle(o);
        const auto moved = f.engine.queryMinimumEnvironmentDistance();
        require(moved.distance_m > near.distance_m + .09, "Manager move changes distance");
        std::cout << "Environment deterministic: far=" << far.distance_m
                  << " near=" << near.distance_m << " moved=" << moved.distance_m << " PASS\n";
        rejects([&] { f.engine.setObstacles({o, o}); });
        require(f.engine.environmentPrimitiveCount() == 1,
                "Duplicate failure preserves environment");
        const auto valid = o;
        o.orientation_world.coeffs().setZero();
        rejects([&] { f.engine.updateObstacle(o); });
        o = valid;
        o.size.x() = .03;
        rejects([&] { f.engine.updateObstacle(o); });
        o = valid;
        o.id = "missing";
        rejects([&] { f.engine.updateObstacle(o); });
        require(f.engine.removeObstacle("probe") && !f.engine.removeObstacle("probe"), "Removal");
        require(std::isinf(f.engine.queryMinimumEnvironmentDistance().distance_m),
                "Empty after remove");
        Obstacle box;
        box.id = "box";
        box.type = ObstacleType::BOX;
        box.size = Eigen::Vector3d(.2, .3, .4);
        box.position_world = Eigen::Vector3d(3, 0, 0);
        Obstacle cap;
        cap.id = "capsule";
        cap.type = ObstacleType::CAPSULE;
        cap.size = Eigen::Vector3d(.1, .3, 0);
        cap.position_world = Eigen::Vector3d(0, 3, 0);
        f.engine.setObstacles({box, cap});
        require(std::isfinite(f.engine.queryMinimumEnvironmentDistance().distance_m),
                "Box/capsule query");
        f.engine.clearObstacles();
        const auto empty = f.engine.queryMinimumEnvironmentDistance();
        require(f.engine.environmentPrimitiveCount() == 0 && std::isinf(empty.distance_m) &&
                    empty.object_a.empty() && !empty.normal_valid,
                "Empty environment explicit");
        rejects([&] { f.engine.queryActiveDistances(-1); });
        rejects([&] { f.engine.queryActiveDistances(std::numeric_limits<double>::quiet_NaN()); });
        FclCollisionEngine fresh;
        rejects<std::logic_error>([&] { fresh.queryMinimumDistance(); });
        fresh.initialize(f.model, f.cc);
        rejects<std::logic_error>([&] { fresh.queryMinimumSelfDistance(); });
        auto bad = f.cc;
        bad.primitives[0].frame_name = "missing";
        rejects([&] { f.engine.initialize(f.model, bad); });
        require(f.engine.ready(), "Failed reload preserves old engine");
        rejects([&] { f.engine.updateRobotState(Eigen::VectorXd::Zero(3)); });
        rejects<std::logic_error>([&] { f.engine.queryMinimumSelfDistance(); });
        f.engine.updateRobotState(f.rc.reference_test_configuration);
        std::cout << "Environment lifecycle, exceptions, reference checks PASS\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
