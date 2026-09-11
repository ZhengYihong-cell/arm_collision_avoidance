/**
 * @file distance_constraint_builder.cpp
 * @brief 刚体表面 witness point 的一阶距离变化率。
 * @details Phase 4 局部速度安全层；空间量使用 world/m，关节使用 rad/rad/s，计时 ms。
 * 不执行轨迹积分或机器人控制，不承诺硬实时。
 */
#include "arm_avoidance/safety/distance_constraint_builder.hpp"

#include <cmath>
namespace arm_avoidance {
DistanceLinearization DistanceConstraintBuilder::build(const DistanceResult& d,
                                                       const RobotModel& model,
                                                       const SafetyConfig& config) const {
    DistanceLinearization out;
    out.distance_result = d;
    out.gradient = Eigen::RowVectorXd::Zero(model.nv());
    out.signed_clearance_m = signedClearance(d);
    out.safe_distance_m = d.category == CollisionConstraintCategory::INTER_ARM
                              ? config.inter_arm_safe_distance_m
                              : (d.is_self_collision ? config.self_safe_distance_m
                                                     : config.environment_safe_distance_m);
    out.h = out.signed_clearance_m - out.safe_distance_m;
    out.recovery_mode = d.in_collision;
    if (!d.normal_valid || (!d.in_collision && !d.nearest_points_valid) ||
        !d.normal_world.allFinite() || std::abs(d.normal_world.norm() - 1.0) > 1e-6 ||
        !d.nearest_point_a_world.allFinite() || !d.nearest_point_b_world.allFinite() ||
        !std::isfinite(d.distance_m) || d.distance_m < 0 || !std::isfinite(d.penetration_depth_m) ||
        d.penetration_depth_m < 0 || !(d.object_a_is_robot || d.object_b_is_robot) ||
        d.is_self_collision != (d.object_a_is_robot && d.object_b_is_robot))
        return out;
    // 在光滑且唯一最近点处，最短距离对表面切向 witness 变化的一阶偏导为零。
    // 包络定理因此允许固定当前两个表面局部见证点，只取它们的刚体速度。
    // 不需要把最近点搜索过程对 q 再求导；非光滑/多重最近点时不宣称该导数唯一。
    // 穿透时 FCL 保存接触位置：这里计算的是接触法向分离速度，不是光滑穿透深度梯度。
    auto jacobian = [&](bool robot, const std::string& owner,
                        const Eigen::Vector3d& world) -> Eigen::MatrixXd {
        if (!robot) return Eigen::MatrixXd::Zero(3, model.nv());
        if (owner.empty() || !model.frameExists(owner))
            throw std::invalid_argument("Invalid robot endpoint owner");
        const auto pose = model.framePoseWorld(owner);
        const Eigen::Vector3d local =
            pose.orientation_world.conjugate() * (world - pose.position_world);
        return model.pointJacobianWorld(owner, local);
    };
    out.gradient = d.normal_world.transpose() *
                   (jacobian(d.object_a_is_robot, d.owner_link_a, d.nearest_point_a_world) -
                    jacobian(d.object_b_is_robot, d.owner_link_b, d.nearest_point_b_world));
    out.valid = out.gradient.allFinite() && std::isfinite(out.h);
    return out;
}
}  // namespace arm_avoidance
