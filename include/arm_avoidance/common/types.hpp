/**
 * @file types.hpp
 * @brief 避障核心各模块共享的数据契约。
 * @details 输入为机器人实际状态、上层期望速度和障碍物；输出为距离信息与安全层结果。
 * RobotModel、CollisionEngine、CBF、QpSolver 和 SafetyFilter 通过这些类型交换数据。
 * 三维位置、最近点和法向量均属于 world frame；旋转关节使用 rad、rad/s，
 * 长度使用 m，状态时间戳使用 s，性能统计使用 ms。
 * 这些类型未来进入实时循环：动态维度不等于允许每周期 resize，向量、字符串和容器
 * 必须在初始化阶段规划容量并复用；本阶段不承诺无动态分配或硬实时。
 */
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <limits>
#include <string>
#include <vector>

#include "arm_avoidance/common/collision_category.hpp"
#include "arm_avoidance/common/qp_diagnostics.hpp"

namespace arm_avoidance {

/** @brief 三维 frame 在 world 中的位姿，不暴露具体运动学后端的 SE3 类型。
 * @details 输入为 RobotModel 的 frame 查询，输出供应用和未来几何更新使用。
 * position_world 是 frame 原点的世界位置（m）；orientation_world 使用 Eigen::Quaterniond，
 * 表示 frame 局部坐标到 world 的旋转（无量纲单位四元数）。
 * 此固定大小类型可用于未来实时循环，不进行动态分配或大型对象初始化。
 */
struct Pose3d {
    Eigen::Vector3d position_world = Eigen::Vector3d::Zero();  ///< frame 原点的 world 位置，m。
    Eigen::Quaterniond orientation_world = Eigen::Quaterniond::Identity();  ///< 局部到 world。
};

/** @brief 传感器或控制器提供的实际机器人状态（actual robot state）。
 * @details q/dq 不是目标位置、规划器速度或安全过滤后的速度。不得用 command 覆盖它们。
 * q 的维度是模型 nq，dq 的维度是模型 nv；固定基座普通旋转关节链通常 nq == nv。
 * 移动基座、四元数或特殊关节的配置表达与单位须由后续模型适配层明确扩展。
 */
struct RobotState {
    double stamp_s = 0.0;  ///< 实际状态采样时间，s；时钟来源由输入适配层统一。
    Eigen::VectorXd q;     ///< 实际关节位置；普通旋转关节为 rad，默认空向量。
    Eigen::VectorXd dq;    ///< 实际关节速度；普通旋转关节为 rad/s，维度 nv。
};

/** @brief 上层大脑或规划器在没有碰撞安全层时希望执行的原始速度。
 * @details dq_nominal 与实际 dq 分离，由 SafetyFilter 转换为 dq_safe。
 */
struct NominalCommand {
    Eigen::VectorXd dq_nominal;  ///< 原始期望关节速度，旋转关节为 rad/s，维度 nv。
};

/** @brief 通用障碍物几何类别；Phase 3 使用解析 FCL primitives。 */
enum class ObstacleType {
    SPHERE,  ///< 球体。
    BOX,     ///< 长方体。
    CAPSULE  ///< 胶囊体。
};

/** @brief 环境障碍物的通用描述，尚未包含具体碰撞后端。
 * @details size：SPHERE=[半径,0,0]，BOX=[全长x,全长y,全长z]，CAPSULE=[半径,圆柱段长,0]（局部 z
 * 轴）。 orientation_world 表示局部坐标到 world 的旋转，使用时须为有效单位四元数。
 */
struct Obstacle {
    std::string id;  ///< 稳定的障碍物标识，初始化后实时更新应保持不变。
    ObstacleType type = ObstacleType::SPHERE;  ///< 几何类别，默认值不代表有效障碍物。
    Eigen::Vector3d position_world = Eigen::Vector3d::Zero();  ///< world 中的位置，m。
    Eigen::Quaterniond orientation_world = Eigen::Quaterniond::Identity();  ///< 局部到 world。
    Eigen::Vector3d size = Eigen::Vector3d::Zero();  ///< 几何尺寸，m；零尺寸尚不可用。
};

/** @brief 一对碰撞对象的距离、最近点与固定方向的法向量。
 * @details normal_world 严格定义为 B -> A：n = (p_A - p_B) / ||p_A - p_B||。
 * 后续距离变化率使用 d_dot = n^T (v_A - v_B)，不得改变方向约定。
 * 最近点重合时不得自动 normalized()，零法向量表示尚未得到有效方向；
 * 退化接触用 normal_valid=false 标记。默认 +inf 表示没有有效 pair，不是安全证明。
 * 分离时 distance_m 非负，碰撞时为 0，penetration_depth_m 独立记录穿透深度。
 * 穿透时 nearest_points_valid=false，最近点字段保存 FCL 接触位置，不能当成分离表面见证点。
 */
struct DistanceResult {
    CollisionConstraintCategory category = CollisionConstraintCategory::SELF;  ///< 显式实例类别。
    std::string object_a;                                         ///< 对象 A 的稳定标识。
    std::string object_b;                                         ///< 对象 B 的稳定标识。
    double distance_m = std::numeric_limits<double>::infinity();  ///< 表面距离，m。
    Eigen::Vector3d nearest_point_a_world = Eigen::Vector3d::Zero();  ///< A 上最近点，m。
    Eigen::Vector3d nearest_point_b_world = Eigen::Vector3d::Zero();  ///< B 上最近点，m。
    Eigen::Vector3d normal_world = Eigen::Vector3d::Zero();  ///< world 中的 B -> A 单位方向。
    bool in_collision = false;          ///< FCL 是否检测到接触/碰撞。
    double penetration_depth_m = 0.0;   ///< 正穿透深度，接触边界可为零，m。
    bool normal_valid = false;          ///< 是否有可靠的 B -> A 单位法向。
    bool nearest_points_valid = false;  ///< 分离时 FCL 表面最近点是否有效。
    std::string owner_link_a;           ///< 机器人 owner link，环境对象为空。
    std::string owner_link_b;           ///< 机器人 owner link，环境对象为空。
    bool object_a_is_robot = false;     ///< 显式端点归属，不根据顺序猜测。
    bool object_b_is_robot = false;     ///< 环境端点 Jacobian 为零。
    bool is_self_collision = false;  ///< 两端均属于机器人（含跨实例）；具体类别见 category。
};

/** @brief Phase 4 局部约束状态；不表示连续时间或真实硬件安全证明。 */
enum class SafetyStatus {
    SAFE,      ///< 无活跃碰撞约束且 QP 成功。
    WARNING,   ///< 活跃分离约束且 slack 未超阈值。
    CRITICAL,  ///< 接触恢复且求解成功/slack 未超阈值。
    STOP       ///< 失败或超阈值；过滤器输出零速度。
};

/** @brief 单次循环各阶段耗时，单位均为 ms；默认零不是已测性能数据。 */
struct TimingStats {
    double fk_ms = 0.0;         ///< 正运动学耗时。
    double collision_ms = 0.0;  ///< 碰撞距离查询耗时。
    double jacobian_ms = 0.0;   ///< Jacobian 耗时。
    double qp_ms = 0.0;         ///< QP 求解耗时。
    double total_ms = 0.0;      ///< 安全过滤总耗时。
};

/** @brief 安全层单次调用输入，明确区分反馈状态和原始期望命令。 */
struct SafetyInput {
    RobotState robot_state;          ///< actual robot state。
    NominalCommand nominal_command;  ///< nominal command。
};

/** @brief 单条 CBF 的数值验收证据；独立于 builder，避免类型循环依赖。 */
struct CbfDiagnostic {
    Eigen::RowVectorXd gradient;
    double lower_bound = 0.0;
    double h = 0.0;
    double safe_distance_m = 0.0;
    double slack_mps = 0.0;
    bool recovery_mode = false;
};
/** @brief 求解与拒绝原因；STOP 时约束诊断描述求解候选，不代表零速满足 CBF。 */
struct SafetyDiagnostics {
    std::string primary_solver_status, retry_solver_status;
    int primary_iterations = 0, retry_iterations = 0;
    bool retry_used = false, candidate_verified = false;
    QpSolutionQuality solution_quality = QpSolutionQuality::NO_SOLUTION;
    QpAcceptedFrom accepted_from = QpAcceptedFrom::NONE;
    CandidateVerification primary_verification, verification;
    double primary_ms = 0, retry_ms = 0;
    double primary_primal_residual = 0, primary_dual_residual = 0;
    double retry_primal_residual = 0, retry_dual_residual = 0;
    bool solver_success = false;
    bool qp_candidate_available = false;  ///< 候选解有限且维度正确，失败时也可供诊断。
    std::string qp_status;
    int qp_iterations = 0;
    bool qp_rebuilt = false;
    double qp_setup_update_ms = 0.0;
    double qp_solve_ms = 0.0;
    double cbf_build_ms = 0.0;
    double qp_build_ms = 0.0;
    double max_cbf_slack_mps = 0.0;
    double nominal_safe_velocity_error_norm = 0.0;
    double max_qp_violation = 0.0;
    std::string reason;
    std::vector<CbfDiagnostic> cbf_constraints;
};

/** @brief 单次过滤结果；默认 SAFE/+inf 是历史字段初值，必须检查 step 结果及诊断。 */
struct SafetyOutput {
    SafetyDiagnostics diagnostics;  ///< 可审计的候选约束与求解状态。
    Eigen::VectorXd dq_safe;  ///< 安全过滤后的速度，旋转关节 rad/s；默认空向量。
    double minimum_distance_m = std::numeric_limits<double>::infinity();  ///< 最小距离，m。
    SafetyStatus status = SafetyStatus::SAFE;  ///< 数据初值，尚不是实际判定结果。
    std::vector<DistanceResult> active_constraints;  ///< 活跃约束对应的距离证据。
    TimingStats timing;  ///< 实际测量后写入的各阶段耗时，ms。
};

}  // namespace arm_avoidance
