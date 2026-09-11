/**
 * @file pinocchio_robot_model.hpp
 * @brief Pinocchio 固定基座运动学后端的公开声明。
 * @details 输入 URDF 和 nq 维实际配置，输出 RobotModel 规定的限位、Pose3d 与 Jacobian，
 * 由信息程序、单元测试、benchmark 和未来安全层调用。实现细节由 Pimpl 隐藏。
 * frame 位姿局部到 world，长度 m、旋转关节 rad/rad/s；Jacobian 上线速度下角速度。
 * 解析和 Model/Data 分配只发生在 initialize；周期更新复用缓存。预分配重载避免输出
 * 分配；该对象内部缓存可变，不支持并发调用，不宣称硬实时。
 */
#pragma once
#include <memory>

#include "arm_avoidance/model/robot_model.hpp"
namespace arm_avoidance {
/** @brief 持有独立 Model/Data 缓存的固定基座后端，无机器人型号或自由度常量。 */
class PinocchioRobotModel final : public RobotModel {
   public:
    /** @brief 构造未初始化对象，不加载模型。 */
    PinocchioRobotModel();
    /** @brief 在非实时阶段释放隐藏的模型与缓存。 */
    ~PinocchioRobotModel() override;
    /** @brief 禁止隐式复制大型 Model/Data。 */
    PinocchioRobotModel(const PinocchioRobotModel&) = delete;
    /** @brief 禁止隐式复制赋值大型模型。 */
    PinocchioRobotModel& operator=(const PinocchioRobotModel&) = delete;
    /** @brief 在循环外解析 URDF 并建立 Data 和 frame 缓存，不创建 GeometryModel。
     * @details 重初始化失败保留旧模型，成功后必须重新 updateKinematics 才能查询位姿。
     */
    void initialize(const std::filesystem::path& urdf_path) override;
    /** @brief 返回是否持有成功初始化的模型。 */
    [[nodiscard]] bool initialized() const noexcept override;
    /** @brief 返回配置空间维度。 */
    [[nodiscard]] Eigen::Index nq() const override;
    /** @brief 返回速度空间维度。 */
    [[nodiscard]] Eigen::Index nv() const override;
    /** @brief 返回非零速度 DOF 的活动关节名称。 */
    [[nodiscard]] const std::vector<std::string>& jointNames() const override;
    /** @brief 返回初始化时缓存的全部 frame 名称。 */
    [[nodiscard]] const std::vector<std::string>& frameNames() const override;
    /** @brief 返回模型位置下限，nq 维。 */
    [[nodiscard]] const Eigen::VectorXd& positionLowerLimits() const override;
    /** @brief 返回模型位置上限，nq 维。 */
    [[nodiscard]] const Eigen::VectorXd& positionUpperLimits() const override;
    /** @brief 返回模型速度限值幅值，nv 维。 */
    [[nodiscard]] const Eigen::VectorXd& velocityLimits() const override;
    /** @brief 按逐配置坐标的上下界检查 q，非法维度、非有限值或负容差抛异常。 */
    [[nodiscard]] bool isWithinPositionLimits(const Eigen::VectorXd& q,
                                              double tolerance = 1e-9) const override;
    using RobotModel::frameJacobianWorld;
    using RobotModel::pointJacobianWorld;
    using RobotModel::updateKinematics;
    /** @brief 执行 FK 和 frame placements，标记关节 Jacobian 缓存需刷新。 */
    void updateKinematics(const Eigen::VectorXd& q) override;
    /** @brief 从初始化好的名称缓存检查 frame 存在性。 */
    [[nodiscard]] bool frameExists(const std::string& frame_name) const override;
    /** @brief 返回世界位姿并归一化 Eigen 四元数，不暴露 SE3。 */
    [[nodiscard]] Pose3d framePoseWorld(const std::string& frame_name) const override;
    /** @brief 写入 frame 原点、world 坐标轴的 6 x nv Jacobian。 */
    void frameJacobianWorld(const std::string& frame_name,
                            Eigen::Ref<Eigen::MatrixXd> result) const override;
    /** @brief 写入 frame 局部固定点的 3 x nv world 平移 Jacobian。 */
    void pointJacobianWorld(const std::string& frame_name, const Eigen::Vector3d& point_in_frame,
                            Eigen::Ref<Eigen::MatrixXd> result) const override;

   private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    void requireInitialized() const;
    void validateConfiguration(const Eigen::VectorXd& q) const;
};
}  // namespace arm_avoidance
