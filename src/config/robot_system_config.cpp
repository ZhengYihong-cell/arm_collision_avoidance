/**
 * @file robot_system_config.cpp
 * @brief 从 YAML 加载固定安装实例及校验固化过滤表。
 * @details Phase 6 固定基座组合模型；统一 world/m、rad/rad/s，不涉及动力学或硬件。
 */
#include "arm_avoidance/config/robot_system_config.hpp"

#include <yaml-cpp/yaml.h>

#include "arm_avoidance/collision/composite_collision_model.hpp"
#include "arm_avoidance/config/config_loader.hpp"
#include "arm_avoidance/model/composite_robot_model.hpp"
#include "arm_avoidance/model/pinocchio_robot_model.hpp"
namespace arm_avoidance {
LoadedRobotSystem loadRobotSystem(const std::filesystem::path& dir) {
    LoadedRobotSystem out;
    if (!std::filesystem::exists(dir / "robot_system.yaml")) {
        const auto rc = ConfigLoader::loadRobotConfig(dir / "robot.yaml");
        out.model = std::make_unique<PinocchioRobotModel>();
        out.model->initialize(rc.urdf_path);
        out.collision =
            loadCollisionModelConfig(dir / "collision_model.yaml", dir / "collision_pairs.yaml");
        out.tip_frames = {rc.tip_frame};
        out.reference_q = rc.reference_test_configuration;
        return out;
    }
    const auto y = YAML::LoadFile((dir / "robot_system.yaml").string());
    std::vector<RobotInstanceConfig> instances;
    std::vector<CollisionInstanceConfig> collisions;
    std::vector<Eigen::VectorXd> references;
    if (!y["instances"].IsSequence()) throw std::invalid_argument("Expected ordered instances");
    for (const auto& n : y["instances"]) {
        RobotInstanceConfig i;
        i.name = n["name"].as<std::string>();
        const auto path = dir / n["model_config"].as<std::string>();
        const auto rc = ConfigLoader::loadRobotConfig(path);
        i.model = std::make_shared<PinocchioRobotModel>();
        i.model->initialize(rc.urdf_path);
        auto p = n["base_pose_world"]["position"].as<std::vector<double>>(),
             q = n["base_pose_world"]["orientation_xyzw"].as<std::vector<double>>();
        if (p.size() != 3 || q.size() != 4) throw std::invalid_argument("Invalid base dimensions");
        i.base_pose_world = {Eigen::Vector3d(p[0], p[1], p[2]),
                             Eigen::Quaterniond(q[3], q[0], q[1], q[2])};
        const auto label = n["self_category"].as<std::string>();
        auto cat = CollisionConstraintCategory::SELF;
        if (label == "SELF_LEFT")
            cat = CollisionConstraintCategory::SELF_LEFT;
        else if (label == "SELF_RIGHT")
            cat = CollisionConstraintCategory::SELF_RIGHT;
        else if (label != "SELF")
            throw std::invalid_argument("Invalid self category");
        collisions.push_back({i.name,
                              loadCollisionModelConfig(path.parent_path() / "collision_model.yaml",
                                                       path.parent_path() / "collision_pairs.yaml"),
                              cat});
        out.tip_frames.push_back(i.name + "/" + rc.tip_frame);
        references.push_back(rc.reference_test_configuration);
        instances.push_back(std::move(i));
    }
    auto model = std::make_unique<CompositeRobotModel>();
    model->initialize(instances);
    out.reference_q.resize(model->nq());
    for (std::size_t k = 0; k < references.size(); ++k)
        out.reference_q.segment(model->instances()[k].q_offset, references[k].size()) =
            references[k];
    out.model = std::move(model);
    out.collision = buildCompositeCollisionConfig(collisions);
    // 固化 YAML 必须与从官方单模型 SRDF 逐实例展开的集合完全相同，拒绝额外 cross-arm 禁用。
    const auto pairs = YAML::LoadFile((dir / "collision_pairs.yaml").string());
    std::set<std::tuple<std::string, std::string, std::string>> expected, actual;
    for (const auto& p : out.collision.disabled_pairs)
        expected.emplace(p.link_a, p.link_b, p.reason);
    for (const auto& p : pairs["disabled_pairs"])
        if (!actual
                 .emplace(p["link_a"].as<std::string>(), p["link_b"].as<std::string>(),
                          p["reason"].as<std::string>())
                 .second)
            throw std::invalid_argument("Duplicate composite disabled pair");
    const auto source = pairs["source"];
    if (source["upstream_tag"].as<std::string>() != out.collision.upstream_tag ||
        source["upstream_commit"].as<std::string>() != out.collision.upstream_commit ||
        source["srdf_sha256"].as<std::string>() != out.collision.srdf_sha256)
        throw std::invalid_argument("Composite SRDF provenance mismatch");
    if (expected != actual ||
        pairs["source"]["inter_arm"].as<std::string>() != "all enabled by default")
        throw std::invalid_argument("Composite SRDF expansion mismatch");
    return out;
}
}  // namespace arm_avoidance
