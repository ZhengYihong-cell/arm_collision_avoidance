/**
 * @file config_loader.cpp
 * @brief 实现启动阶段的 YAML 解析转发。
 * @details 输入为配置文件路径或 YAML 文本，输出 YAML::Node；由 ConfigLoader
 * 提供给未来模型、碰撞、安全和求解器初始化。无空间坐标运算，业务单位仍由配置模式约束。
 * 本文件不属于实时循环，允许启动阶段文件 I/O 和解析分配；不缓存伪配置或吞掉异常。
 */
#include "arm_avoidance/config/config_loader.hpp"

#include <cmath>
#include <stdexcept>
#include <vector>

namespace arm_avoidance {

RobotModelConfig ConfigLoader::loadRobotConfig(const std::filesystem::path& path) {
    const auto yaml_path = std::filesystem::absolute(path).lexically_normal();
    const auto node = YAML::LoadFile(yaml_path.string())["robot"];
    RobotModelConfig result;
    result.name = node["name"].as<std::string>();
    result.model_type = node["model_type"].as<std::string>();
    result.base_frame = node["base_frame"].as<std::string>();
    result.tip_frame = node["tip_frame"].as<std::string>();
    const auto urdf = node["urdf"].as<std::string>();
    if (result.name.empty() || result.model_type.empty() || result.base_frame.empty() ||
        result.tip_frame.empty() || urdf.empty()) {
        throw std::invalid_argument("Robot configuration fields must not be empty");
    }
    // 基准是 YAML 的所在目录，而不是程序运行目录；绝对路径也自然保留。
    result.urdf_path = (yaml_path.parent_path() / urdf).lexically_normal();
    if (!std::filesystem::is_regular_file(result.urdf_path)) {
        throw std::invalid_argument("Robot URDF does not exist: " + result.urdf_path.string());
    }
    const auto values = node["reference_test_configuration"].as<std::vector<double>>();
    if (values.empty()) throw std::invalid_argument("Reference test configuration is empty");
    result.reference_test_configuration.resize(static_cast<Eigen::Index>(values.size()));
    for (std::size_t i = 0; i < values.size(); ++i) {
        if (!std::isfinite(values[i])) throw std::invalid_argument("Reference q must be finite");
        result.reference_test_configuration(static_cast<Eigen::Index>(i)) = values[i];
    }
    return result;
}

YAML::Node ConfigLoader::loadFile(const std::string& path) {
    // 保留解析器提供的错误位置，避免把坏配置伪装为默认安全参数。
    return YAML::LoadFile(path);
}

YAML::Node ConfigLoader::loadString(const std::string& text) { return YAML::Load(text); }

void SolverConfig::validate() const {
    if (!std::isfinite(candidate_feasibility_tolerance) || candidate_feasibility_tolerance <= 0 ||
        retry_max_iterations <= 0)
        throw std::invalid_argument("Invalid candidate/retry policy");
    if (max_iterations <= 0 || !std::isfinite(eps_abs) || eps_abs <= 0 || !std::isfinite(eps_rel) ||
        eps_rel <= 0)
        throw std::invalid_argument("Invalid solver configuration");
}
void SafetyConfig::validate() const {
    if (!std::isfinite(inter_arm_safe_distance_m) || inter_arm_safe_distance_m <= 0 ||
        inter_arm_safe_distance_m > activation_distance_m)
        throw std::invalid_argument("Invalid inter-arm distance");
    for (double v :
         {activation_distance_m, self_safe_distance_m, environment_safe_distance_m, cbf_alpha,
          joint_limit_margin_rad, joint_limit_alpha, slack_weight, stop_slack_threshold_mps})
        if (!std::isfinite(v)) throw std::invalid_argument("Safety parameters must be finite");
    if (self_safe_distance_m < 0 || environment_safe_distance_m < 0 ||
        activation_distance_m <= self_safe_distance_m ||
        activation_distance_m <= environment_safe_distance_m || cbf_alpha <= 0 ||
        joint_limit_margin_rad < 0 || joint_limit_alpha <= 0 || slack_weight <= 0 ||
        stop_slack_threshold_mps < 0)
        throw std::invalid_argument("Invalid safety configuration");
    solver.validate();
}
SafetyConfig ConfigLoader::loadSafetyConfig(const std::filesystem::path& path) {
    const auto y = YAML::LoadFile(path.string());
    const auto s = y["safety"], solver = y["solver"];
    SafetyConfig c;
    if (s["inter_arm_safe_distance_m"])
        c.inter_arm_safe_distance_m = s["inter_arm_safe_distance_m"].as<double>();
    c.activation_distance_m = s["activation_distance_m"].as<double>();
    c.self_safe_distance_m = s["self_safe_distance_m"].as<double>();
    c.environment_safe_distance_m = s["environment_safe_distance_m"].as<double>();
    c.cbf_alpha = s["cbf_alpha"].as<double>();
    c.joint_limit_margin_rad = s["joint_limit_margin_rad"].as<double>();
    c.joint_limit_alpha = s["joint_limit_alpha"].as<double>();
    c.slack_weight = s["slack_weight"].as<double>();
    c.stop_slack_threshold_mps = s["stop_slack_threshold_mps"].as<double>();
    c.use_slack = s["use_slack"].as<bool>();
    c.solver.warm_start = solver["warm_start"].as<bool>();
    c.solver.max_iterations = solver["max_iterations"].as<int>();
    c.solver.eps_abs = solver["eps_abs"].as<double>();
    c.solver.eps_rel = solver["eps_rel"].as<double>();
    // 独立数值策略文件；旧 safety.yaml 和其安全数学保持字节不变。
    const auto runtime_path = path.parent_path() / "solver_runtime.yaml";
    if (std::filesystem::exists(runtime_path)) {
        const auto runtime = YAML::LoadFile(runtime_path.string())["solver"];
        c.solver.candidate_feasibility_tolerance =
            runtime["candidate_feasibility_tolerance"].as<double>();
        c.solver.robust_retry = runtime["robust_retry"].as<bool>();
        c.solver.retry_max_iterations = runtime["retry_max_iterations"].as<int>();
    }
    c.validate();
    return c;
}

}  // namespace arm_avoidance
