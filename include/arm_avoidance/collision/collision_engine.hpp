/**
 * @file collision_engine.hpp
 * @brief 机器人自碰撞与环境碰撞距离查询的抽象接口。
 * @details 输入为已初始化的 RobotModel、其更新后的几何位姿以及障碍物快照；输出为
 * 最小距离或活跃对象对的 DistanceResult，供未来 CBF 和 SafetyFilter 使用。
 * 所有最近点和法向量为 world frame，距离 m，法向量严格 B -> A。
 * initialize 负责一次性构建几何、pair 和 broad phase；周期中的更新和查询必须复用它们，
 * 不得重复创建整个 FCL 世界。输出容器和对象标识也需预分配；本阶段没有 FCL 机器人实现。
 */
#pragma once

#include "arm_avoidance/common/types.hpp"
#include "arm_avoidance/model/robot_model.hpp"

namespace arm_avoidance {

/** @brief 与机器人型号无关的碰撞后端契约，仅定义初始化、更新和查询边界。 */
class CollisionEngine {
   public:
    /** @brief 安全销毁碰撞后端；销毁与释放内存只在非实时阶段执行。 */
    virtual ~CollisionEngine() = default;

    /** @brief 初始化碰撞模型和障碍物集合，不在实时循环中调用。
     * @param model 已就绪的机器人模型；其生命周期必须覆盖碰撞后端的使用期。
     * @param obstacles 初始化障碍物快照，尺寸语义将在后续配置规范中定义。
     */
    virtual void initialize(const RobotModel& model, const std::vector<Obstacle>& obstacles) = 0;

    /** @brief 返回碰撞后端是否初始化成功。 */
    [[nodiscard]] virtual bool ready() const noexcept = 0;

    /** @brief 根据已更新运动学的同一个模型刷新几何位姿，不重建碰撞世界。 */
    virtual void updateRobotGeometry(const RobotModel& model) = 0;

    /** @brief 更新已登记障碍物的 world 位姿。
     * @details 周期内保持 id、类型、尺寸和容量不变；集合拓扑变化需显式非实时重配置。
     */
    virtual void updateObstacles(const std::vector<Obstacle>& obstacles) = 0;

    /** @brief 将最小距离写入可复用输出；退化法向量与失败策略须由未来后端显式处理。
     * @param result 调用者拥有的输出，不得把尚未查询的 +inf 当作安全结论。
     */
    virtual void queryMinimumDistance(DistanceResult& result) = 0;

    /** @brief 查询阈值内的碰撞对象对，保留自碰撞标记和 A/B 顺序。
     * @param activation_distance_m 激活距离阈值，m。
     * @param results 可复用输出容器；未来后端须规定容量上限与溢出行为。
     */
    virtual void queryActiveDistances(double activation_distance_m,
                                      std::vector<DistanceResult>& results) = 0;
};

}  // namespace arm_avoidance
