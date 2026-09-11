/**
 * @file robot_model_config.hpp
 * @brief 机器人模型启动配置的数据契约。
 * @details 输入为 ConfigLoader 解析的 YAML，输出给模型初始化、信息程序和 benchmark。
 * urdf_path 解析为绝对文件系统路径；base/tip 指定模型 frame 名称。
 * 参考配置的旋转关节单位 rad，不表示 actual state 或官方 home pose；位姿仍遵守 world/m。
 * 仅在非实时初始化阶段解析、分配字符串和向量，周期内复用模型而非重复加载配置。
 */
#pragma once
#include <Eigen/Core>
#include <filesystem>
#include <string>
namespace arm_avoidance {
/** @brief 与机器人型号无关的模型配置；不将 FR3 参数硬编码进后端。 */
struct RobotModelConfig {
    std::string name;                 ///< 配置机器人名称。
    std::string model_type;           ///< 硬件型号标签，例如 Arm3R。
    std::filesystem::path urdf_path;  ///< 相对于 YAML 所在目录解析后的绝对模型路径。
    std::string base_frame;           ///< 基座 frame 名称，须在加载后验证。
    std::string tip_frame;            ///< 末端 frame 名称，须在加载后验证。
    Eigen::VectorXd reference_test_configuration;  ///< 测试配置，旋转关节 rad；不是实际反馈。
};
}  // namespace arm_avoidance
