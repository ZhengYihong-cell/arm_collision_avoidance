/**
 * @file config_loader.hpp
 * @brief yaml-cpp 的启动阶段配置读取封装。
 * @details 输入为 YAML 文件路径或内存文本，输出为 YAML::Node。
 * 供 RobotModel、CollisionEngine、SafetyFilter 初始化使用；
 * 已提供模型路径解析和 Phase 4 safety/solver 必需参数验证。
 * 解析本身无空间坐标；未来配置须遵守 world、m、rad、rad/s、s、ms 约定。
 * 不属于实时循环：文件 I/O、解析和动态分配只能在初始化或显式重配置阶段执行。
 */
#pragma once

#include <yaml-cpp/yaml.h>

#include <string>

#include "arm_avoidance/config/robot_model_config.hpp"
#include "arm_avoidance/config/safety_config.hpp"

namespace arm_avoidance {

/** @brief 无全局状态的 YAML 读取接口，保留 yaml-cpp 原始异常及诊断信息。 */
class ConfigLoader {
   public:
    /** @brief 读取并严格校验 Phase 4 safety/solver YAML；缺字段不静默补默认值。 */
    static SafetyConfig loadSafetyConfig(const std::filesystem::path& path);
    /** @brief 解析机器人配置，将 URDF 相对路径按 YAML 所在目录解析为绝对路径。
     * @param path YAML 文件路径；相对的 YAML 参数本身按调用者 cwd 定位。
     * @return 已检查必需字段与有限参考配置的模型配置。
     * @throws std::invalid_argument 字段为空、参考配置非有限或模型文件不存在。
     * @throws YAML::Exception YAML 内容类型或语法错误。
     */
    [[nodiscard]] static RobotModelConfig loadRobotConfig(const std::filesystem::path& path);

    /** @brief 读取并解析 YAML 文件。
     * @param path 配置文件路径。
     * @return YAML 根节点；通用节点不代替 loadRobotConfig/loadSafetyConfig 的业务校验。
     * @throws YAML::Exception 文件无法读取或 YAML 语法无效。
     */
    [[nodiscard]] static YAML::Node loadFile(const std::string& path);

    /** @brief 解析内存 YAML，便于启动时配置和不涉及文件 I/O 的测试。
     * @param text YAML 文本。
     * @return YAML 根节点。
     * @throws YAML::Exception YAML 语法无效。
     */
    [[nodiscard]] static YAML::Node loadString(const std::string& text);
};

}  // namespace arm_avoidance
