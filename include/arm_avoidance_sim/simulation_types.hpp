/**
 * @file simulation_types.hpp
 * @brief 闭环场景、逐步证据与终止分类。
 * @details Phase 5 离线运动学仿真；world/m、rad/rad/s、s/ms；不涉及动力学或硬件。
 */
#pragma once
#include <array>
#include <filesystem>

#include "arm_avoidance/common/types.hpp"
namespace arm_avoidance_sim {
using arm_avoidance::NominalCommand;
using arm_avoidance::Obstacle;
using arm_avoidance::RobotState;
using arm_avoidance::SafetyStatus;
/** @brief 明确区分到达、局部停滞、停止与非法积分，不用 bool 隐藏原因。 */
enum class SimulationTermination { GOAL_REACHED, SAFE_STALL, SAFETY_STOP, TIMEOUT, INVALID_STATE };
/** @brief YAML 指定的步长、时限和低速判据。 */
struct SimulationConfig {
    double dt_s = .01, max_time_s = 40, goal_tolerance_rad = .02,
           goal_velocity_threshold_rad_s = .02;
    double stall_velocity_threshold_rad_s = .01, stall_time_s = .5;
    /** @brief 所有数值有限且为正，否则抛异常。 */
    void validate() const;
};
/** @brief 固化场景；目标允许超出物理限位以验收保护，但起点须合法。 */
struct SimulationScenario {
    std::filesystem::path robot_config_directory;  ///< 空值沿用单 FR3，其他模型由 YAML 显式指定。
    std::string name;
    Eigen::VectorXd q_start, q_goal;
    std::vector<Obstacle> obstacles;
    double controller_gain = .5;
    SimulationConfig config;
};
/** @brief 当前姿态真实 FCL 有符号最小距离；penetration 为所有碰撞对最大深度。 */
struct ClearanceSnapshot {
    std::array<double, arm_avoidance::collision_category_count> category_m = [] {
        std::array<double, arm_avoidance::collision_category_count> x;
        x.fill(std::numeric_limits<double>::infinity());
        return x;
    }();
    std::array<double, arm_avoidance::collision_category_count> category_h = category_m;
    std::array<bool, arm_avoidance::collision_category_count> category_collision{};
    std::vector<Eigen::Vector3d> tip_positions_world;
    double self_m = std::numeric_limits<double>::infinity();
    double environment_m = std::numeric_limits<double>::infinity();
    double self_h_m = std::numeric_limits<double>::infinity();
    double environment_h_m = std::numeric_limits<double>::infinity();
    double penetration_depth_m = 0;
    bool self_collision = false, environment_collision = false;
    Eigen::Vector3d tip_position_world = Eigen::Vector3d::Zero();
};
/** @brief q/dq_actual 是调用前状态，q_next 和 post_* 证据是尝试积分后状态；STOP 时不积分。 */
struct SimulationStepLog {
    arm_avoidance::SafetyDiagnostics numerical;  ///< 仅保存数值标量，不复制 CBF 向量。
    std::array<std::size_t, arm_avoidance::collision_category_count> category_active{};
    std::vector<std::string> active_pair_categories;
    arm_avoidance::TimingStats stage_timing;
    std::size_t qp_variables = 0, qp_rows = 0;
    std::size_t step = 0;
    double time_s = 0;
    Eigen::VectorXd q, q_next, dq_actual, dq_nominal, dq_safe;
    SafetyStatus safety_status = SafetyStatus::SAFE;
    bool filter_enabled = true, integrated = false, solver_success = false, qp_rebuilt = false;
    std::size_t active_constraint_count = 0;
    ClearanceSnapshot post;
    double max_slack_mps = 0, goal_error_inf_rad = 0, intervention_norm_rad_s = 0;
    int qp_iterations = 0;
    double safety_filter_time_ms = 0, step_compute_time_ms = 0;
    std::string reason;
};
/** @brief 整条轨迹摘要；最小距离/穿透检查包含起点和每个实际积分后姿态。 */
struct SimulationResult {
    std::array<double, arm_avoidance::collision_category_count> category_min_m =
        ClearanceSnapshot{}.category_m;
    std::array<double, arm_avoidance::collision_category_count> category_min_h =
        ClearanceSnapshot{}.category_m;
    std::array<double, arm_avoidance::collision_category_count> category_first_margin_s =
        ClearanceSnapshot{}.category_m;
    std::array<double, arm_avoidance::collision_category_count> category_first_collision_s =
        ClearanceSnapshot{}.category_m;
    std::array<std::size_t, arm_avoidance::collision_category_count> category_collision_states{};
    SimulationTermination termination = SimulationTermination::TIMEOUT;
    std::string reason;
    bool filtered = true;
    Eigen::VectorXd final_q;
    std::vector<SimulationStepLog> steps;
    double time_s = 0, goal_error_inf_rad = 0;
    double goal_reaching_time_s = std::numeric_limits<double>::infinity();
    double joint_path_length_rad = 0, tip_path_length_m = 0;
    double min_self_clearance_m = std::numeric_limits<double>::infinity();
    double min_environment_clearance_m = std::numeric_limits<double>::infinity();
    double min_self_h_m = std::numeric_limits<double>::infinity();
    double min_environment_h_m = std::numeric_limits<double>::infinity();
    double first_violation_time_s = std::numeric_limits<double>::infinity();
    double first_penetration_time_s = std::numeric_limits<double>::infinity();
    double max_penetration_depth_m = 0, max_slack_mps = 0, max_intervention_rad_s = 0,
           mean_intervention_rad_s = 0;
    std::size_t intervention_steps = 0, self_collision_states = 0, environment_collision_states = 0,
                penetration_states = 0;
    std::size_t margin_violation_states = 0, physical_limit_violations = 0, dimension_changes = 0,
                rebuild_count = 0, same_dimension_updates = 0;
    double csv_write_time_ms = 0;
};
/** @brief 读取完整场景 YAML；不动态搜索，不读取或覆盖 Phase 4 safety.yaml。 */
SimulationScenario loadScenario(const std::filesystem::path&);
/** @brief 枚举的稳定英文日志名称。 */
const char* terminationName(SimulationTermination);
/** @brief CSV 在轨迹完成后写出；不计入 step，返回耗时 ms，路径由调用者决定。 */
double writeCsv(const std::filesystem::path&, const SimulationResult&);
/** @brief 输出分位数、deadline 和轨迹摘要，不执行仿真。 */
void printSummary(const SimulationResult&);
/** @brief 非空序列的统计量；空序列全部为零。 */
struct Distribution {
    double avg = 0, p50 = 0, p95 = 0, p99 = 0, max = 0;
};
/** @brief 排序副本计算分位数，供离线统计。 */
Distribution distribution(std::vector<double>);
}  // namespace arm_avoidance_sim
