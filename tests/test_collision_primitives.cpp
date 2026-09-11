/**
 * @file test_collision_primitives.cpp
 * @brief FCL 多形状解析距离、交换对称性与穿透方向验收。
 * @details 初始化负责分配与配置，周期查询复用几何；位置和距离单位 m，姿态局部到 world，法向 B ->
 * A。 不计算 Jacobian/CBF/QP，不声明硬实时；错误输入显式抛出，实例不可并发共享。
 */
#include <iomanip>

#include "collision_test_support.hpp"
using namespace test_support;
int main() {
    try {
        CollisionPrimitive sphere;
        sphere.radius_m = .1;
        CollisionPrimitive box;
        box.type = CollisionShapeType::BOX;
        box.size_m = Eigen::Vector3d(.2, .2, .2);
        CollisionPrimitive cylinder;
        cylinder.type = CollisionShapeType::CYLINDER;
        cylinder.radius_m = .1;
        cylinder.length_m = .4;
        for (const auto& p : std::vector<CollisionPrimitive>{sphere, box, cylinder}) {
            Pose3d pa, pb;
            pa.position_world = Eigen::Vector3d(.2, -.3, .4);
            pb.position_world = pa.position_world + Eigen::Vector3d(.35, 0, 0);
            fcl::CollisionObjectd a(detail::geometry(p), detail::transform(pa)),
                b(detail::geometry(sphere), detail::transform(pb));
            const auto ab = detail::narrowDistance(a, b), ba = detail::narrowDistance(b, a);
            require(std::abs(ab.distance_m - .15) < 1e-7, "Analytic primitive distance");
            require(std::abs(ab.distance_m - ba.distance_m) < 1e-9, "Symmetric distance");
            require(ab.nearest_points_valid && ba.nearest_points_valid && ab.normal_valid &&
                        ba.normal_valid,
                    "Separated witnesses valid");
            require((ab.nearest_point_a_world - ba.nearest_point_b_world).norm() < 1e-7 &&
                        (ab.nearest_point_b_world - ba.nearest_point_a_world).norm() < 1e-7,
                    "Swapped witnesses");
            require((ab.normal_world + ba.normal_world).norm() < 1e-7 &&
                        ab.normal_world.isApprox(-Eigen::Vector3d::UnitX(), 1e-7),
                    "B -> A normal");
        }
        Pose3d pb;
        pb.position_world.x() = .15;
        fcl::CollisionObjectd a(detail::geometry(sphere)),
            b(detail::geometry(sphere), detail::transform(pb));
        const auto d = detail::narrowDistance(a, b), swap = detail::narrowDistance(b, a);
        require(d.in_collision && d.distance_m == 0 && std::abs(d.penetration_depth_m - .05) < 1e-8,
                "Sphere penetration .05");
        require(d.normal_valid && d.normal_world.isApprox(-Eigen::Vector3d::UnitX(), 1e-8),
                "Penetration B -> A");
        require((d.normal_world + swap.normal_world).norm() < 1e-8, "Penetration swapped normal");
        require(!d.nearest_points_valid, "Contact not advertised as separated witnesses");
        std::cout << "sphere/sphere, sphere/box, cylinder/sphere: distances, swapped witnesses, B "
                     "-> A PASS\n";
        std::cout << std::setprecision(12) << "Overlapping spheres: ";
        printResult(d);
        b.setTransform(a.getTransform());
        b.computeAABB();
        const auto concentric = detail::narrowDistance(a, b);
        require(concentric.in_collision && !concentric.normal_valid,
                "Concentric sphere normal explicitly invalid");
        Pose3d bad;
        bad.orientation_world.coeffs().setZero();
        rejects([&] { detail::transform(bad); });
        bad.orientation_world = Eigen::Quaterniond(2, 0, 0, 0);
        require(detail::transform(bad).linear().isIdentity(), "Normalize quaternion");
        sphere.radius_m = -1;
        rejects([&] { detail::geometry(sphere); });
        CollisionPairFilter filter({{"a", "b", "direct neighbors"}});
        require(!filter.allows("a", "a") && !filter.allows("a", "b") && !filter.allows("b", "a") &&
                    filter.allows("a", "c"),
                "Owner symmetric filter");
        rejects([&] { CollisionPairFilter invalid({{"a", "b", ""}}); });
        std::cout << "Primitive and pair-filter checks PASS\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
