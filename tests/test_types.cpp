/**
 * @file test_types.cpp
 * @brief 检查核心数据默认值、动态自由度与三类状态/命令的独立性。
 * @details 输入为合成的 7、14、15 维数据，输出测试结果和退出码；调用 common types
 * 及 CbfConstraint，不加载机器人或求解避障问题。空间量均为 world，长度 m，
 * 旋转关节 rad/rad/s，时间 s，性能 ms。属于离线单元测试，允许分配和 I/O。
 */
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

#include "arm_avoidance/common/types.hpp"
#include "arm_avoidance/safety/cbf_constraint.hpp"

namespace {

/** @brief 即使定义 NDEBUG 也保持检查有效，失败时提供明确原因。 */
void require(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

/** @brief 验证所有关键默认值，防止未初始化的 Eigen 固定向量进入接口。 */
void checkDefaults() {
    const arm_avoidance::RobotState state;
    require(state.stamp_s == 0.0 && state.q.size() == 0 && state.dq.size() == 0,
            "RobotState defaults");
    require(arm_avoidance::NominalCommand{}.dq_nominal.size() == 0, "NominalCommand defaults");

    const arm_avoidance::DistanceResult distance;
    require(std::isinf(distance.distance_m) && distance.distance_m > 0.0,
            "DistanceResult default must be positive infinity");
    require(distance.object_a.empty() && distance.object_b.empty() &&
                distance.nearest_point_a_world.isZero() &&
                distance.nearest_point_b_world.isZero() && distance.normal_world.isZero() &&
                distance.normal_world.allFinite() && !distance.is_self_collision,
            "DistanceResult must not normalize coincident default points");

    const arm_avoidance::TimingStats timing;
    require(timing.fk_ms == 0.0 && timing.collision_ms == 0.0 && timing.jacobian_ms == 0.0 &&
                timing.qp_ms == 0.0 && timing.total_ms == 0.0,
            "TimingStats defaults");

    const arm_avoidance::SafetyOutput output;
    require(output.dq_safe.size() == 0 && std::isinf(output.minimum_distance_m) &&
                output.minimum_distance_m > 0.0 &&
                output.status == arm_avoidance::SafetyStatus::SAFE &&
                output.active_constraints.empty() && output.timing.total_ms == 0.0,
            "SafetyOutput defaults (not a safety certificate)");

    const arm_avoidance::Obstacle obstacle;
    require(obstacle.id.empty() && obstacle.type == arm_avoidance::ObstacleType::SPHERE &&
                obstacle.position_world.isZero() && obstacle.size.isZero() &&
                obstacle.orientation_world.isApprox(Eigen::Quaterniond::Identity()),
            "Obstacle deterministic defaults");
    const arm_avoidance::CbfConstraint constraint;
    require(constraint.gradient.size() == 0 && constraint.lower_bound == 0.0,
            "CbfConstraint defaults");
}

/** @brief 对同一状态对象先后使用 7、14、15 维，验证没有单臂维度假设。 */
void checkDynamicDimensions() {
    arm_avoidance::RobotState state;
    arm_avoidance::NominalCommand nominal;
    arm_avoidance::SafetyOutput output;
    for (const Eigen::Index dof : {7, 14, 15}) {
        state.q = Eigen::VectorXd::Zero(dof);
        state.dq = Eigen::VectorXd::Constant(dof, 0.1);
        nominal.dq_nominal = Eigen::VectorXd::Constant(dof, 0.2);
        output.dq_safe = Eigen::VectorXd::Zero(dof);
        require(state.q.size() == dof && state.dq.size() == dof &&
                    nominal.dq_nominal.size() == dof && output.dq_safe.size() == dof,
                "Dynamic DOF resizing failed");
        arm_avoidance::SafetyInput input{state, nominal};
        input.nominal_command.dq_nominal(0) = 0.7;
        require(std::abs(input.robot_state.dq(0) - 0.1) < 1e-12 &&
                    std::abs(nominal.dq_nominal(0) - 0.2) < 1e-12 && output.dq_safe.isZero(),
                "actual, nominal and safe command storage must stay distinct");
    }
    // 为未来 nq != nv 的模型保留表达能力，但不在本阶段实现浮动基座算法。
    state.q = Eigen::VectorXd::Zero(8);
    state.dq = Eigen::VectorXd::Zero(7);
    require(state.q.size() == 8 && state.dq.size() == 7, "nq/nv must remain independent");
}

/** @brief 只验证距离数据的 B -> A 约定，不实现 CBF 构造。 */
void checkNormalConvention() {
    arm_avoidance::DistanceResult distance;
    distance.nearest_point_a_world = Eigen::Vector3d(0.1, 0.0, 0.0);
    distance.nearest_point_b_world = Eigen::Vector3d(0.2, 0.0, 0.0);
    const auto delta = (distance.nearest_point_a_world - distance.nearest_point_b_world).eval();
    require(delta.norm() > 1e-12, "Test fixture must not have coincident nearest points");
    distance.normal_world = delta / delta.norm();
    require(distance.normal_world.isApprox(Eigen::Vector3d(-1.0, 0.0, 0.0)), "B -> A normal");
}

}  // namespace

/** @brief 运行数据契约测试，任何错误返回非零。 */
int main() {
    try {
        checkDefaults();
        checkDynamicDimensions();
        checkNormalConvention();
        std::cout << "Types: defaults, 7/14/15 DOF, nq/nv, command separation, B -> A: PASSED\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Types FAILED: " << error.what() << '\n';
        return 1;
    }
}
