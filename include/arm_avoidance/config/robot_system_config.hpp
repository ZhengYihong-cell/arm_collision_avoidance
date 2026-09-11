/**
 * @file robot_system_config.hpp
 * @brief 单模型或多实例的统一初始化入口。
 * @details Phase 6 固定基座组合模型；统一 world/m、rad/rad/s，不涉及动力学或硬件。
 */
#pragma once
#include <memory>

#include "arm_avoidance/collision/collision_model.hpp"
#include "arm_avoidance/model/robot_model.hpp"
namespace arm_avoidance {
/** @brief 初始化产物；不包含安全策略，周期中不读取配置。 */
struct LoadedRobotSystem {
    std::unique_ptr<RobotModel> model;
    CollisionModelConfig collision;
    std::vector<std::string> tip_frames;
    Eigen::VectorXd reference_q;
};
/** @brief 目录含 robot_system.yaml 时构造组合模型，否则加载原 robot.yaml。 */
LoadedRobotSystem loadRobotSystem(const std::filesystem::path& config_directory);
}  // namespace arm_avoidance
