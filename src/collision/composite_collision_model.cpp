/**
 * @file composite_collision_model.cpp
 * @brief 复制原始 primitive 描述与官方实例内过滤语义。
 * @details Phase 6 固定基座组合模型；统一 world/m、rad/rad/s，不涉及动力学或硬件。
 */
#include "arm_avoidance/collision/composite_collision_model.hpp"

#include <stdexcept>
namespace arm_avoidance {
CollisionModelConfig buildCompositeCollisionConfig(
    const std::vector<CollisionInstanceConfig>& instances) {
    if (instances.empty()) throw std::invalid_argument("Empty collision instances");
    CollisionModelConfig out = instances.front().collision;
    out.primitives.clear();
    out.disabled_pairs.clear();
    out.source_robot = "composite";
    std::set<std::string> names;
    for (const auto& instance : instances) {
        if (instance.name.empty() || instance.name.find('/') != std::string::npos ||
            !names.insert(instance.name).second)
            throw std::invalid_argument("Invalid collision instance");
        const auto prefix = instance.name + "/";
        for (auto p : instance.collision.primitives) {
            p.id = prefix + p.id;
            p.owner_link = prefix + p.owner_link;
            p.frame_name = prefix + p.frame_name;
            p.robot_instance = instance.name;
            p.self_category = instance.self_category;
            out.primitives.push_back(std::move(p));
        }
        // 官方 SRDF 只作用于同一实例；绝不把删除 namespace 后的跨臂 owner 对送入单臂过滤器。
        for (const auto& p : instance.collision.disabled_pairs)
            out.disabled_pairs.push_back({prefix + p.link_a, prefix + p.link_b, p.reason});
    }
    return out;
}
}  // namespace arm_avoidance
