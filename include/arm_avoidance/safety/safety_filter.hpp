/**
 * @file safety_filter.hpp
 * @brief 未来在线避障核心的统一入口，目前为明确不可执行的 Phase 1 框架。
 * @details 输入为 actual RobotState、NominalCommand 和障碍物；未来输出 dq_safe、
 * 距离证据与计时信息，并协调 RobotModel、CollisionEngine、CBF 和 QpSolver。
 * 三维量均为 world frame，长度 m，旋转关节 rad/rad/s，时间 s，耗时 ms。
 * 未来 step 属于实时循环，初始化、文件解析和工作区分配必须提前完成，禁止每周期
 * 重建大型对象。当前异常只用于暴露未实现状态，不能作为未来实时失败处理机制。
 */
#pragma once

#include <string>

#include "arm_avoidance/common/types.hpp"

namespace arm_avoidance {

/** @brief Phase 1 安全层占位入口；任何算法操作都会明确拒绝，绝不伪造安全速度。 */
class SafetyFilter {
   public:
    /** @brief 构造未就绪的框架，不创建机器人模型或 QP。 */
    SafetyFilter() = default;

    /** @brief 保留初始化入口，本阶段不加载算法配置。
     * @param configuration_path 未来安全层配置路径。
     * @throws std::logic_error 固定为 Not implemented in Phase 1。
     */
    void initialize(const std::string& configuration_path);

    /** @brief 当前始终返回 false，防止把框架误认为可用安全算法。 */
    [[nodiscard]] bool ready() const noexcept;

    /** @brief 保留障碍物更新入口，本阶段不创建或更新任何 FCL 几何。
     * @param obstacles world frame 障碍物快照。
     * @throws std::logic_error 固定为 Not implemented in Phase 1。
     */
    void updateObstacles(const std::vector<Obstacle>& obstacles);

    /** @brief 保留一次安全过滤入口，本阶段不产生 dq_safe。
     * @param input 实际状态与原始期望命令，二者不得混用。
     * @return 仅未来已实现的算法才能返回有效 SafetyOutput。
     * @throws std::logic_error 固定为 Not implemented in Phase 1。
     */
    [[nodiscard]] SafetyOutput step(const SafetyInput& input);
};

}  // namespace arm_avoidance
