/**
 * @file composite_robot_model.hpp
 * @brief 复用多个固定基座 RobotModel 的通用组合模型。
 * @details Phase 6 固定基座组合模型；统一 world/m、rad/rad/s，不涉及动力学或硬件。
 */
#pragma once
#include <unordered_map>

#include "arm_avoidance/model/robot_instance.hpp"
namespace arm_avoidance {
/** @brief 实例数量与自由度动态，统一命名空间与 global world Jacobian。 */
class CompositeRobotModel final : public RobotModel {
   public:
    /** @brief 创建尚未连接实例的组合模型。 */
    CompositeRobotModel() = default;
    /** @brief 禁止复制共享可变 FK 缓存；实例生命周期只经移动转移。 */
    CompositeRobotModel(const CompositeRobotModel&) = delete;
    CompositeRobotModel& operator=(const CompositeRobotModel&) = delete;
    /** @brief 在初始化阶段转移缓存和元数据所有权。 */
    CompositeRobotModel(CompositeRobotModel&&) = default;
    CompositeRobotModel& operator=(CompositeRobotModel&&) = default;
    /** @brief 组合模型需使用实例初始化；此单 URDF 入口显式拒绝。 */
    void initialize(const std::filesystem::path&) override;
    /** @brief 循环外连接独立已初始化模型；失败保留原模型，成功后须更新 q。 */
    void initialize(const std::vector<RobotInstanceConfig>&);
    /** @brief 只读实例顺序及 q/v offset。 */
    const std::vector<RobotInstance>& instances() const;
    /** @copydoc RobotModel::initialized */
    bool initialized() const noexcept override { return !instances_.empty(); }
    /** @copydoc RobotModel::nq */
    Eigen::Index nq() const override;
    /** @copydoc RobotModel::nv */
    Eigen::Index nv() const override;
    /** @copydoc RobotModel::jointNames */
    const std::vector<std::string>& jointNames() const override;
    /** @copydoc RobotModel::frameNames */
    const std::vector<std::string>& frameNames() const override;
    /** @copydoc RobotModel::positionLowerLimits */
    const Eigen::VectorXd& positionLowerLimits() const override;
    /** @copydoc RobotModel::positionUpperLimits */
    const Eigen::VectorXd& positionUpperLimits() const override;
    /** @copydoc RobotModel::velocityLimits */
    const Eigen::VectorXd& velocityLimits() const override;
    /** @copydoc RobotModel::isWithinPositionLimits */
    bool isWithinPositionLimits(const Eigen::VectorXd&, double tolerance = 1e-9) const override;
    using RobotModel::frameJacobianWorld;
    using RobotModel::pointJacobianWorld;
    using RobotModel::updateKinematics;
    /** @copydoc RobotModel::updateKinematics */
    void updateKinematics(const Eigen::VectorXd&) override;
    /** @copydoc RobotModel::frameExists */
    bool frameExists(const std::string&) const override;
    /** @copydoc RobotModel::framePoseWorld */
    Pose3d framePoseWorld(const std::string&) const override;
    /** @copydoc RobotModel::frameJacobianWorld */
    void frameJacobianWorld(const std::string&, Eigen::Ref<Eigen::MatrixXd>) const override;
    /** @copydoc RobotModel::pointJacobianWorld */
    void pointJacobianWorld(const std::string&, const Eigen::Vector3d&,
                            Eigen::Ref<Eigen::MatrixXd>) const override;

   private:
    struct Frame {
        std::size_t instance;
        std::string local;
    };
    std::vector<RobotInstance> instances_;
    std::vector<std::string> joints_, frames_;
    std::unordered_map<std::string, Frame> frame_map_;
    Eigen::VectorXd lower_, upper_, velocity_;
    bool updated_ = false;
    void requireInitialized() const;
    const Frame& frame(const std::string&) const;
};
}  // namespace arm_avoidance
