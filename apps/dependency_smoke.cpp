/**
 * @file dependency_smoke.cpp
 * @brief Phase 1 的 Eigen、FCL、Pinocchio、yaml-cpp 和 OsqpEigen 真实依赖检查。
 * @details 输入为内置向量、两个半径 0.1 m 的球和 YAML 文本；输出检查报告及退出码。
 * FCL 最近点通过理论值和反向调用核实 A/B 顺序，法向量严格为 world frame 的 B -> A。
 * 本程序使用核心 DistanceResult，但不实现 RobotModel、CBF 或碰撞避障 QP。
 * 坐标和距离为 m，法向量无量纲；不属于实时循环，允许启动、分配和终端 I/O。
 */
#include <OsqpEigen/OsqpEigen.h>
#include <fcl/geometry/shape/sphere.h>
#include <fcl/narrowphase/collision_object.h>
#include <fcl/narrowphase/distance.h>
#include <yaml-cpp/yaml.h>

#include <Eigen/Core>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <pinocchio/multibody.hpp>
#include <stdexcept>
#include <string>

#include "arm_avoidance/common/types.hpp"

namespace {

/** @brief 使用运行时检查而非 assert，保证 RelWithDebInfo 的 NDEBUG 不会跳过验收。 */
void require(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

/** @brief 计算平移球体的真实 FCL 距离，并核实对象顺序、最近点和 B -> A 方向。
 * @return world frame 下的球体距离结果，距离单位 m。
 */
arm_avoidance::DistanceResult checkFcl() {
    constexpr double tolerance = 1e-6;
    auto sphere_a = std::make_shared<fcl::Sphered>(0.1);
    auto sphere_b = std::make_shared<fcl::Sphered>(0.1);
    fcl::Transform3d pose_a = fcl::Transform3d::Identity();
    fcl::Transform3d pose_b = fcl::Transform3d::Identity();
    pose_b.translation() = Eigen::Vector3d(0.3, 0.0, 0.0);
    fcl::CollisionObjectd object_a(sphere_a, pose_a);
    fcl::CollisionObjectd object_b(sphere_b, pose_b);

    fcl::DistanceRequestd request;
    request.enable_nearest_points = true;
    fcl::DistanceResultd result;
    const double distance = fcl::distance(&object_a, &object_b, request, result);
    require(std::isfinite(distance) && std::abs(distance - 0.1) < tolerance,
            "FCL sphere surface distance differs from 0.1 m");
    require(std::abs(result.min_distance - distance) < tolerance,
            "FCL return value and result.min_distance disagree");

    const Eigen::Vector3d expected_a(0.1, 0.0, 0.0);
    const Eigen::Vector3d expected_b(0.2, 0.0, 0.0);
    // 同时核对几何指针和世界坐标，避免把 FCL 的对象顺序当作未经验证的假设。
    require(result.o1 == sphere_a.get() && result.o2 == sphere_b.get(),
            "FCL object identity order differs from input A/B order");
    require((result.nearest_points[0] - expected_a).norm() < tolerance,
            "FCL nearest point 0 is not the expected world point on A");
    require((result.nearest_points[1] - expected_b).norm() < tolerance,
            "FCL nearest point 1 is not the expected world point on B");

    fcl::DistanceResultd reversed;
    fcl::distance(&object_b, &object_a, request, reversed);
    require(reversed.o1 == sphere_b.get() && reversed.o2 == sphere_a.get() &&
                (reversed.nearest_points[0] - expected_b).norm() < tolerance &&
                (reversed.nearest_points[1] - expected_a).norm() < tolerance,
            "FCL reversed query did not preserve nearest-point input order");

    arm_avoidance::DistanceResult output;
    output.object_a = "sphere_a";
    output.object_b = "sphere_b";
    output.distance_m = distance;
    output.nearest_point_a_world = result.nearest_points[0];
    output.nearest_point_b_world = result.nearest_points[1];
    const Eigen::Vector3d delta = output.nearest_point_a_world - output.nearest_point_b_world;
    const double length = delta.norm();
    // 先检查退化距离，再归一化，避免公共方向契约出现 NaN。
    require(std::isfinite(length) && length > tolerance, "Degenerate FCL nearest points");
    output.normal_world = delta / length;
    require((output.normal_world - Eigen::Vector3d(-1.0, 0.0, 0.0)).norm() < tolerance,
            "FCL normal violates the B -> A convention");
    return output;
}

}  // namespace

/** @brief 依次执行五项真实检查，任一异常或检查失败均返回非零退出码。 */
int main() {
    std::cout << "========================================\n"
                 "arm_collision_avoidance dependency smoke\n"
                 "========================================\n\n";
    try {
        const Eigen::Vector3d a(1.0, 2.0, 3.0);
        const Eigen::Vector3d b(3.0, 2.0, 1.0);
        require(
            (a + b).isApprox(Eigen::Vector3d::Constant(4.0)) && std::abs(a.dot(b) - 10.0) < 1e-12,
            "Eigen vector operations failed");
        std::cout << "Eigen             : OK\n";

        const auto distance = checkFcl();
        std::cout << "FCL               : OK\n";

        const pinocchio::Model model;
        require(model.nq == 0 && model.nv == 0, "Pinocchio empty Model construction failed");
        std::cout << "Pinocchio         : OK\n";

        const YAML::Node yaml = YAML::Load("test:\n  value: 123\n");
        require(yaml["test"]["value"].as<int>() == 123, "yaml-cpp parsing failed");
        std::cout << "yaml-cpp          : OK\n";

        OsqpEigen::Solver solver;
        require(!solver.isInitialized(), "OsqpEigen unexpectedly initialized a QP");
        std::cout << "OsqpEigen         : OK\n";

        std::cout << std::fixed << std::setprecision(6)
                  << "\nFCL sphere distance\n-------------------\n"
                  << "expected           : " << 0.1 << " m\n"
                  << "actual             : " << distance.distance_m << " m\n"
                  << "nearest A          : [" << distance.nearest_point_a_world.transpose() << "]\n"
                  << "nearest B          : [" << distance.nearest_point_b_world.transpose() << "]\n"
                  << "normal B -> A      : [" << distance.normal_world.transpose() << "]\n"
                  << "nearest order      : A/B and reversed B/A verified\n\n"
                  << "ALL CHECKS PASSED\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "CHECK FAILED: " << error.what() << '\n';
        return 1;
    }
}
