/**
 * @file collision_model_config.cpp
 * @brief 解析碰撞 YAML 与规范化无向禁用对。
 * @details 初始化负责分配与配置，周期查询复用几何；位置和距离单位 m，姿态局部到 world，法向 B ->
 * A。 不计算 Jacobian/CBF/QP，不声明硬实时；错误输入显式抛出，实例不可并发共享。
 */
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <stdexcept>

#include "arm_avoidance/collision/collision_model.hpp"
namespace arm_avoidance {
CollisionPairFilter::CollisionPairFilter(const std::vector<DisabledCollisionPair>& pairs) {
    for (const auto& p : pairs) {
        if (p.link_a.empty() || p.link_b.empty() || p.reason.empty())
            throw std::invalid_argument("Disabled pair requires owners and reason");
        disabled_.insert(std::minmax(p.link_a, p.link_b));
    }
}
bool CollisionPairFilter::allows(const std::string& a, const std::string& b) const {
    return a != b && disabled_.count(std::minmax(a, b)) == 0;
}
namespace {
Eigen::Vector3d vector3(const YAML::Node& n) {
    if (!n.IsSequence() || n.size() != 3) throw std::invalid_argument("Expected vector3");
    Eigen::Vector3d v(n[0].as<double>(), n[1].as<double>(), n[2].as<double>());
    if (!v.allFinite()) throw std::invalid_argument("Nonfinite vector3");
    return v;
}
}  // namespace
CollisionModelConfig loadCollisionModelConfig(const std::filesystem::path& path,
                                              const std::filesystem::path& pairs) {
    const auto yaml = YAML::LoadFile(path.string());
    const auto source = yaml["source"];
    CollisionModelConfig c;
    c.source_robot = source["robot"].as<std::string>();
    c.upstream_tag = source["upstream_tag"].as<std::string>();
    c.upstream_commit = source["upstream_commit"].as<std::string>();
    c.sc_urdf_sha256 = source["generated_sc_urdf_sha256"].as<std::string>();
    c.safety_inflation_m = source["safety_inflation_m"].as<double>();
    if (!source["coarse_geometry"].as<bool>() || source["mesh_geometry"].as<bool>() ||
        !std::isfinite(c.safety_inflation_m) || c.safety_inflation_m < 0)
        throw std::invalid_argument("Invalid collision provenance");
    if (!yaml["collision_objects"].IsSequence())
        throw std::invalid_argument("Expected collision_objects sequence");
    for (const auto& n : yaml["collision_objects"]) {
        CollisionPrimitive p;
        p.id = n["id"].as<std::string>();
        p.owner_link = n["owner_link"].as<std::string>();
        p.frame_name = n["frame"].as<std::string>();
        const auto type = n["type"].as<std::string>();
        if (type == "sphere")
            p.type = CollisionShapeType::SPHERE;
        else if (type == "cylinder")
            p.type = CollisionShapeType::CYLINDER;
        else if (type == "box")
            p.type = CollisionShapeType::BOX;
        else if (type == "capsule")
            p.type = CollisionShapeType::CAPSULE;
        else
            throw std::invalid_argument("Unknown collision shape: " + type);
        p.local_pose.position_world = vector3(n["local_position"]);
        const auto q = n["local_orientation_xyzw"];
        if (!q.IsSequence() || q.size() != 4)
            throw std::invalid_argument("Expected xyzw quaternion");
        p.local_pose.orientation_world = Eigen::Quaterniond(q[3].as<double>(), q[0].as<double>(),
                                                            q[1].as<double>(), q[2].as<double>());
        if (p.type == CollisionShapeType::BOX)
            p.size_m = vector3(n["size"]);
        else {
            p.radius_m = n["radius"].as<double>();
            if (p.type != CollisionShapeType::SPHERE) p.length_m = n["length"].as<double>();
        }
        c.primitives.push_back(p);
    }
    const auto disabled = YAML::LoadFile(pairs.string())["disabled_pairs"];
    if (!disabled.IsSequence()) throw std::invalid_argument("Expected disabled_pairs sequence");
    for (const auto& n : disabled)
        c.disabled_pairs.push_back({n["link_a"].as<std::string>(), n["link_b"].as<std::string>(),
                                    n["reason"].as<std::string>()});
    (void)CollisionPairFilter(c.disabled_pairs);
    return c;
}
}  // namespace arm_avoidance
