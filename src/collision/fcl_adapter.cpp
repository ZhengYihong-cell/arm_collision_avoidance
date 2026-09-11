/**
 * @file fcl_adapter.cpp
 * @brief 解析形状、world 最近点与穿透的 FCL 适配。
 * @details 初始化负责分配与配置，周期查询复用几何；位置和距离单位 m，姿态局部到 world，法向 B ->
 * A。 不计算 Jacobian/CBF/QP，不声明硬实时；错误输入显式抛出，实例不可并发共享。
 */
#include "fcl_adapter.hpp"

#include <cmath>
#include <stdexcept>
namespace arm_avoidance::detail {
fcl::Transform3d transform(const Pose3d& pose) {
    const auto& q = pose.orientation_world;
    if (!pose.position_world.allFinite() || !q.coeffs().allFinite() || !std::isfinite(q.norm()) ||
        q.norm() < 1e-12)
        throw std::invalid_argument("Invalid pose/quaternion");
    auto t = fcl::Transform3d::Identity();
    t.linear() = q.normalized().toRotationMatrix();
    t.translation() = pose.position_world;
    return t;
}
std::shared_ptr<fcl::CollisionGeometryd> geometry(const CollisionPrimitive& p) {
    const auto positive = [](double x) { return std::isfinite(x) && x > 0; };
    if (p.type == CollisionShapeType::BOX) {
        if (!p.size_m.allFinite() || (p.size_m.array() <= 0).any())
            throw std::invalid_argument("Invalid box size");
        return std::make_shared<fcl::Boxd>(p.size_m);
    }
    if (!positive(p.radius_m)) throw std::invalid_argument("Invalid radius");
    if (p.type == CollisionShapeType::SPHERE) return std::make_shared<fcl::Sphered>(p.radius_m);
    if (!positive(p.length_m)) throw std::invalid_argument("Invalid cylinder/capsule length");
    if (p.type == CollisionShapeType::CYLINDER)
        return std::make_shared<fcl::Cylinderd>(p.radius_m, p.length_m);
    if (p.type == CollisionShapeType::CAPSULE)
        return std::make_shared<fcl::Capsuled>(p.radius_m, p.length_m);
    throw std::invalid_argument("Unsupported shape enum");
}
DistanceResult narrowDistance(const fcl::CollisionObjectd& a, const fcl::CollisionObjectd& b) {
    DistanceResult out;
    fcl::DistanceRequestd request(true, false, 0, 0, 1e-9, fcl::GST_LIBCCD);
    fcl::DistanceResultd result;
    fcl::distance(&a, &b, request, result);
    if (!std::isfinite(result.min_distance)) throw std::runtime_error("Nonfinite FCL distance");
    if (result.min_distance > 0) {
        out.distance_m = result.min_distance;
        out.nearest_point_a_world = result.nearest_points[0];
        out.nearest_point_b_world = result.nearest_points[1];
        if (!out.nearest_point_a_world.allFinite() || !out.nearest_point_b_world.allFinite())
            throw std::runtime_error("Invalid FCL witness points");
        const Eigen::Vector3d delta = out.nearest_point_a_world - out.nearest_point_b_world;
        if (delta.norm() > 1e-12) {
            out.normal_world = delta.normalized();
            out.normal_valid = true;
        }
        out.nearest_points_valid = true;
        return out;
    }
    fcl::CollisionRequestd collision_request(8, true);
    collision_request.gjk_solver_type = fcl::GST_LIBCCD;
    collision_request.gjk_tolerance = 1e-9;
    fcl::CollisionResultd contacts;
    fcl::collide(&a, &b, collision_request, contacts);
    out.distance_m = 0;
    if (!contacts.isCollision()) {
        // 数值接触边界：没有可靠接触和法向，不把未初始化 witness 当作表面点。
        return out;
    }
    out.in_collision = true;
    if (contacts.numContacts() == 0)
        throw std::runtime_error("FCL collision has no contact evidence");
    std::size_t best = 0;
    for (std::size_t i = 1; i < contacts.numContacts(); ++i)
        if (contacts.getContact(i).penetration_depth > contacts.getContact(best).penetration_depth)
            best = i;
    const auto& contact = contacts.getContact(best);
    if (!std::isfinite(contact.penetration_depth) || contact.penetration_depth < 0 ||
        !contact.pos.allFinite())
        throw std::runtime_error("Invalid FCL contact");
    out.penetration_depth_m = contact.penetration_depth;
    out.nearest_point_a_world = contact.pos;
    out.nearest_point_b_world = contact.pos;
    // 接触位置直接来自 FCL，但不是两个分离表面的最近点；有效性标志保持 false。
    if (contact.normal.allFinite() && contact.normal.norm() > 1e-12) {
        out.normal_world =
            contact.o1 == a.collisionGeometry().get() ? -contact.normal : contact.normal;
        out.normal_world.normalize();
        out.normal_valid = true;
    }
    if (a.collisionGeometry()->getNodeType() == fcl::GEOM_SPHERE &&
        b.collisionGeometry()->getNodeType() == fcl::GEOM_SPHERE &&
        (a.getTranslation() - b.getTranslation()).norm() < 1e-12) {
        out.normal_valid = false;
        out.normal_world.setZero();
    }
    return out;
}
}  // namespace arm_avoidance::detail
