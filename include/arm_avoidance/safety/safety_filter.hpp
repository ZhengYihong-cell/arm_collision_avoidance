/**
 * @file safety_filter.hpp
 * @brief 一次局部 CBF-QP 速度过滤的统一入口。
 * @details Phase 4 局部速度安全层；空间量使用 world/m，关节使用 rad/rad/s，计时 ms。
 * 不执行轨迹积分或机器人控制，不承诺硬实时。
 */
#pragma once
#include <memory>
#include <string>

#include "arm_avoidance/collision/collision_engine.hpp"
#include "arm_avoidance/solver/qp_solver.hpp"
namespace arm_avoidance {
/** @brief 独占模型、碰撞与求解器；非线程安全，不执行轨迹/控制。 */
class SafetyFilter {
   public:
    /** @brief 创建未初始化过滤器。 */
    SafetyFilter();
    /** @brief 按依赖顺序释放 solver、collision、model。 */
    ~SafetyFilter();
    /** @brief 加载同目录 robot/collision_model/collision_pairs/safety.yaml；参数指向 safety.yaml。
     */
    void initialize(const std::string& safety_yaml);
    /** @brief 依赖注入：转移已初始化模型/engine 所有权，engine
     * 必须引用传入模型且同源；用于适配与故障测试。 */
    void initialize(std::unique_ptr<RobotModel>, std::unique_ptr<CollisionEngine>,
                    std::unique_ptr<QpSolver>, const SafetyConfig&);
    /** @brief 初始化成功才为 true。 */
    bool ready() const noexcept;
    /** @brief 显式快照更新；同 ID/类型/尺寸只更新 pose，集合变化才重建几何，step 内不调用。 */
    void updateObstacles(const std::vector<Obstacle>&);
    /** @brief 校验输入并过滤；运行错误返回 STOP+Zero(nv)，未初始化抛 logic_error。 */
    SafetyOutput step(const SafetyInput&);

   private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}  // namespace arm_avoidance
