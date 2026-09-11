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
 * @details dq_nominal 与实际 dq 分离，未来由 SafetyFilter 转换为 dq_safe。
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
    bool is_self_collision = false;  ///< true 表示机器人内部对象对，不表示已穿透。
};

/** @brief 未来安全过滤器的结果等级；本阶段未定义等级判断阈值。 */
enum class SafetyStatus {
    SAFE,      ///< 未来安全约束满足。
    WARNING,   ///< 未来进入预警区。
    CRITICAL,  ///< 未来进入临界区。
    STOP       ///< 未来要求上层按控制器约定停止。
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

/** @brief 未来 SafetyFilter 的输出数据契约。
 * @details 默认 SAFE 和 +inf 仅为用户规定的字段初值，不代表执行过安全检查。
 * 只有未来成功执行且经过验证的 step() 输出才能作为 safe command；Phase 1 的
 * step() 始终抛出 logic_error，因此默认构造对象绝不能直接用于驱动硬件。
 */
struct SafetyOutput {
    Eigen::VectorXd dq_safe;  ///< 安全过滤后的速度，旋转关节 rad/s；默认空向量。
    double minimum_distance_m = std::numeric_limits<double>::infinity();  ///< 最小距离，m。
    SafetyStatus status = SafetyStatus::SAFE;  ///< 数据初值，尚不是实际判定结果。
    std::vector<DistanceResult> active_constraints;  ///< 活跃约束对应的距离证据。
    TimingStats timing;  ///< 实际测量后写入的各阶段耗时，ms。
};

}  // namespace arm_avoidance
