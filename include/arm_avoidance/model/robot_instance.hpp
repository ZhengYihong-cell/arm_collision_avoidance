/**
 * @file robot_instance.hpp
 * @brief 组合模型的固定安装位姿与自由度布局。
 * @details Phase 6 固定基座组合模型；统一 world/m、rad/rad/s，不涉及动力学或硬件。
 */
#pragma once
#include <memory>

#include "arm_avoidance/model/robot_model.hpp"
namespace arm_avoidance {
/** @brief 每个实例必须持有独立、已初始化的可变运动学缓存。 */
struct RobotInstanceConfig {
    std::string name;
    std::shared_ptr<RobotModel> model;
    Pose3d base_pose_world;
};
/** @brief 初始化确定的全局 q/v 切片；基座不增加自由度。 */
struct RobotInstance {
    RobotInstanceConfig config;
    Eigen::Index q_offset = 0, v_offset = 0;
};
}  // namespace arm_avoidance
