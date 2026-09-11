/**
 * @file collision_engine.hpp
 * @brief 机器人无关碰撞查询契约及 FCL 后端 Pimpl。
 * @details 初始化负责分配与配置，周期查询复用几何；位置和距离单位 m，姿态局部到 world，法向 B ->
 * A。 不计算 Jacobian/CBF/QP，不声明硬实时；错误输入显式抛出，实例不可并发共享。
 */
#pragma once
#include <memory>

#include "arm_avoidance/collision/collision_model.hpp"
#include "arm_avoidance/model/robot_model.hpp"
namespace arm_avoidance {
/** @brief 通用距离层接口；无合法 pair 返回 +inf、空 ID 和无效法向。 */
class CollisionEngine {
   public:
    /** @brief 循环外销毁后端。 */
    virtual ~CollisionEngine() = default;
    /** @brief 初始化；模型生命周期必须覆盖 engine，之后不能独立更新/重载此模型。 */
    virtual void initialize(RobotModel& model, const CollisionModelConfig& config) = 0;
    /** @brief 是否已初始化；首次查询仍需 updateRobotState。 */
    virtual bool ready() const noexcept = 0;
    /** @brief 更新 FK、所有对象变换/AABB 和 robot manager；不重建几何。 */
    virtual void updateRobotState(const Eigen::VectorXd& q) = 0;
    /** @brief 替换全部环境几何；显式非实时重配置，重复 ID 抛出。 */
    virtual void setObstacles(const std::vector<Obstacle>& obstacles) = 0;
    /** @brief 仅更新已存在障碍物的 world 位姿；尺寸/类型改变必须 setObstacles。 */
    virtual void updateObstacle(const Obstacle& obstacle) = 0;
    /** @brief 注销并删除指定障碍物，缺失返回 false；非实时集合操作。 */
    virtual bool removeObstacle(const std::string& id) = 0;
    /** @brief 清空环境集合及 manager；非实时操作。 */
    virtual void clearObstacles() = 0;
    /** @brief 查询经 owner filter 过滤的最小自距离。 */
    virtual DistanceResult queryMinimumSelfDistance() const = 0;
    /** @brief 查询 robot-environment 最小距离，A 始终为机器人。 */
    virtual DistanceResult queryMinimumEnvironmentDistance() const = 0;
    /** @brief 返回自距离与环境距离中较小者。 */
    virtual DistanceResult queryMinimumDistance() const = 0;
    /** @brief 返回阈值内所有合法 primitive pairs，包含全部碰撞，threshold 必须有限非负。 */
    virtual std::vector<DistanceResult> queryActiveDistances(double threshold_m) const = 0;
    /** @brief 真实 narrow phase 查询指定合法 pair，保留 A/B 顺序；拒绝禁用/未知/环境环境对象对。 */
    virtual DistanceResult queryObjectPairDistance(const std::string& a,
                                                   const std::string& b) const = 0;
    /** @brief 查询实际 FCL 对象位姿快照，用于诊断/变换验收；不暴露后端类型。 */
    virtual Pose3d primitivePoseWorld(const std::string& id) const = 0;
    /** @brief 已登记机器人 primitive 数量。 */
    virtual std::size_t robotPrimitiveCount() const = 0;
    /** @brief 已登记环境 primitive 数量。 */
    virtual std::size_t environmentPrimitiveCount() const = 0;
    /** @brief 兼容可复用单结果调用。 */
    void queryMinimumDistance(DistanceResult& result) const { result = queryMinimumDistance(); }
    /** @brief 可复用容器形式；当前实现仍可能分配，未承诺零分配。 */
    void queryActiveDistances(double threshold, std::vector<DistanceResult>& results) const {
        results = queryActiveDistances(threshold);
    }
};
/** @brief DynamicAABBTree 双 manager 后端，初始化后复用几何与对象。 */
class FclCollisionEngine final : public CollisionEngine {
   public:
    /** @brief 创建未初始化后端。 */
    FclCollisionEngine();
    /** @brief 按显式类别过滤的树最小距离查询；不做穷举。 */
    DistanceResult queryMinimumCategory(CollisionConstraintCategory) const;
    /** @brief 释放 manager 后再释放其对象。 */
    ~FclCollisionEngine() override;
    FclCollisionEngine(const FclCollisionEngine&) = delete;
    FclCollisionEngine& operator=(const FclCollisionEngine&) = delete;
    using CollisionEngine::queryActiveDistances;
    using CollisionEngine::queryMinimumDistance;
    /** @copydoc CollisionEngine::initialize */
    void initialize(RobotModel&, const CollisionModelConfig&) override;
    /** @copydoc CollisionEngine::ready */
    bool ready() const noexcept override;
    /** @copydoc CollisionEngine::updateRobotState */
    void updateRobotState(const Eigen::VectorXd&) override;
    /** @copydoc CollisionEngine::setObstacles */
    void setObstacles(const std::vector<Obstacle>&) override;
    /** @copydoc CollisionEngine::updateObstacle */
    void updateObstacle(const Obstacle&) override;
    /** @copydoc CollisionEngine::removeObstacle */
    bool removeObstacle(const std::string&) override;
    /** @copydoc CollisionEngine::clearObstacles */
    void clearObstacles() override;
    /** @copydoc CollisionEngine::queryMinimumSelfDistance */
    DistanceResult queryMinimumSelfDistance() const override;
    /** @copydoc CollisionEngine::queryMinimumEnvironmentDistance */
    DistanceResult queryMinimumEnvironmentDistance() const override;
    /** @copydoc CollisionEngine::queryMinimumDistance */
    DistanceResult queryMinimumDistance() const override;
    /** @copydoc CollisionEngine::queryActiveDistances */
    std::vector<DistanceResult> queryActiveDistances(double) const override;
    /** @copydoc CollisionEngine::queryObjectPairDistance */
    DistanceResult queryObjectPairDistance(const std::string&, const std::string&) const override;
    /** @copydoc CollisionEngine::primitivePoseWorld */
    Pose3d primitivePoseWorld(const std::string&) const override;
    /** @copydoc CollisionEngine::robotPrimitiveCount */
    std::size_t robotPrimitiveCount() const override;
    /** @copydoc CollisionEngine::environmentPrimitiveCount */
    std::size_t environmentPrimitiveCount() const override;

   private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    Impl& checked() const;
};
}  // namespace arm_avoidance
