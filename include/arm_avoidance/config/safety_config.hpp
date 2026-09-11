/**
 * @file safety_config.hpp
 * @brief 安全参数与通用求解参数。
 * @details Phase 4 局部速度安全层；空间量使用 world/m，关节使用 rad/rad/s，计时 ms。
 * 不执行轨迹积分或机器人控制，不承诺硬实时。
 */
#pragma once
namespace arm_avoidance {
/** @brief 通用 OSQP 初始工程参数；并非最终调优参数。 */
struct SolverConfig {
    double candidate_feasibility_tolerance = 1e-5;
    bool robust_retry = true;
    int retry_max_iterations = 400;
    bool warm_start = true;
    int max_iterations = 100;
    double eps_abs = 1e-5;
    double eps_rel = 1e-5;
    /** @brief 拒绝非有限、非正容差与非法迭代次数。 */
    void validate() const;
};
/** @brief 官方膨胀包络之外的 CBF margin，不能等同于真实外壳间距。 */
struct SafetyConfig {
    double activation_distance_m = 0.10;
    double self_safe_distance_m = 0.02;
    double environment_safe_distance_m = 0.03;
    double inter_arm_safe_distance_m = 0.03;  ///< 官方膨胀包络之间的额外 margin。
    double cbf_alpha = 5.0;
    double joint_limit_margin_rad = 0.05;
    double joint_limit_alpha = 5.0;
    bool use_slack = true;
    double slack_weight = 1000000.0;
    double stop_slack_threshold_mps = 0.02;
    SolverConfig solver;
    /** @brief 参数非法抛 invalid_argument，初始化与显式配置时调用。 */
    void validate() const;
};
}  // namespace arm_avoidance
