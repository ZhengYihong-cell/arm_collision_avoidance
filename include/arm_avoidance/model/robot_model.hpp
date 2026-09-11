/**
 * @file robot_model.hpp
 * @brief 与机器人及运动学后端无关的模型抽象接口。
 * @details 初始化输入为 URDF 路径，周期输入为实际配置 q；输出活动关节信息、限位、
 * Pose3d、frame 及点 Jacobian，供应用和未来安全层调用。本公共接口只使用 Eigen、STL
 * 和项目类型，不暴露 Pinocchio Model/Data/SE3/FrameIndex。
 * world 为固定基座模型根坐标系；组合模型则为所有实例共用的全局安装坐标系；位置 m、旋转关节
 * rad/rad/s，q 与 dq 维度为 nq/nv。 初始化在实时循环之外；周期更新不得解析 URDF
 * 或重建大型对象。按值 MatrixXd 接口会
 * 分配，重复查询应使用预分配输出重载；本阶段不宣称硬实时或全部依赖内部零分配。
 */
#pragma once
#include <filesystem>
#include <stdexcept>
#include <string>
#include <vector>

#include "arm_avoidance/common/types.hpp"
namespace arm_avoidance {
/** @brief 通用固定基座运动学模型契约，nq 与 nv 独立，不假定 7DOF。 */
class RobotModel {
   public:
    /** @brief 在循环外销毁具体后端。 */
    virtual ~RobotModel() = default;
    /** @brief 解析模型并分配缓存；失败必须显式报错。 */
    virtual void initialize(const std::filesystem::path& urdf_path) = 0;
    /** @brief 查询初始化状态；未初始化时唯一允许直接返回 false 的状态接口。 */
    [[nodiscard]] virtual bool initialized() const noexcept = 0;
    /** @brief 返回配置空间维度 nq，要求已初始化。 */
    [[nodiscard]] virtual Eigen::Index nq() const = 0;
    /** @brief 返回速度/切空间维度 nv，要求已初始化。 */
    [[nodiscard]] virtual Eigen::Index nv() const = 0;
    /** @brief 返回具有速度自由度的活动关节名，排除 universe 和 fixed joints。
     * @details 多自由度关节仍只有一个名称，故一般 jointNames().size() 不等于 nv。
     */
    [[nodiscard]] virtual const std::vector<std::string>& jointNames() const = 0;
    /** @brief 返回模型全部 frame 名称，用于离线检查；引用有效期至重初始化。 */
    [[nodiscard]] virtual const std::vector<std::string>& frameNames() const = 0;
    /** @brief 返回模型真实配置下限（nq 维），普通旋转关节 rad。 */
    [[nodiscard]] virtual const Eigen::VectorXd& positionLowerLimits() const = 0;
    /** @brief 返回模型真实配置上限（nq 维），普通旋转关节 rad。 */
    [[nodiscard]] virtual const Eigen::VectorXd& positionUpperLimits() const = 0;
    /** @brief 返回真实速度限值幅值（nv 维），普通旋转关节 rad/s。 */
    [[nodiscard]] virtual const Eigen::VectorXd& velocityLimits() const = 0;
    /** @brief 检查 q 是否在含边界的逐配置坐标限位内。
     * @param q 有限的 nq 维配置，不是 nominal command。
     * @param tolerance 有限且非负的限位比较容差，单位与配置分量一致。
     * @throws std::invalid_argument 维度、有限性或容差无效。
     * @details 这是位置限位检查，不等同于四元数流形合法性或碰撞安全验证。
     */
    [[nodiscard]] virtual bool isWithinPositionLimits(const Eigen::VectorXd& q,
                                                      double tolerance = 1e-9) const = 0;
    /** @brief 更新实际配置对应的 FK 和 frame placements；检查维度和有限性。
     * @details 不自动夹紧 q，也不把位置限位判定混入纯 FK；使用者应单独检查限位。
     * @throws std::logic_error 未初始化。
     * @throws std::invalid_argument q 的维度或有限性错误。
     */
    virtual void updateKinematics(const Eigen::VectorXd& q) = 0;
    /** @brief 检查 frame 是否存在；未初始化抛 logic_error。 */
    [[nodiscard]] virtual bool frameExists(const std::string& frame_name) const = 0;
    /** @brief 返回 frame 原点位置和归一化姿态，局部到 world；要求至少更新一次 q。
     * @throws std::invalid_argument frame 不存在。
     * @throws std::logic_error 模型未初始化或 FK 尚未更新。
     */
    [[nodiscard]] virtual Pose3d framePoseWorld(const std::string& frame_name) const = 0;
    /** @brief 返回 6 x nv Jacobian：上三行为 frame 原点线速度，下三行为角速度，world 轴。
     * @details 按值接口分配输出；实时风格查询可使用下方预分配重载。
     */
    [[nodiscard]] Eigen::MatrixXd frameJacobianWorld(const std::string& frame_name) const {
        Eigen::MatrixXd result(6, nv());
        frameJacobianWorld(frame_name, result);
        return result;
    }
    /** @brief 将 frame Jacobian 写入预分配的 6 x nv 输出，禁止隐式 resize。 */
    virtual void frameJacobianWorld(const std::string& frame_name,
                                    Eigen::Ref<Eigen::MatrixXd> result) const = 0;
    /** @brief 返回固定在 frame 局部点的 3 x nv 平移 Jacobian，满足 v_world=J*dq。
     * @param point_in_frame frame 局部坐标中的固定点，m，不是 world 最近点。
     * @details 按值接口会分配结果；输出使用 world 坐标轴。
     */
    [[nodiscard]] Eigen::MatrixXd pointJacobianWorld(const std::string& frame_name,
                                                     const Eigen::Vector3d& point_in_frame) const {
        Eigen::MatrixXd result(3, nv());
        pointJacobianWorld(frame_name, point_in_frame, result);
        return result;
    }
    /** @brief 将局部固定点的 world 平移 Jacobian 写入预分配 3 x nv 缓冲区。 */
    virtual void pointJacobianWorld(const std::string& frame_name,
                                    const Eigen::Vector3d& point_in_frame,
                                    Eigen::Ref<Eigen::MatrixXd> result) const = 0;
    /** @brief Phase 1 状态接口的兼容别名。 */
    [[nodiscard]] bool ready() const noexcept { return initialized(); }
    /** @brief Phase 1 自由度接口的兼容别名，明确对应 nv。 */
    [[nodiscard]] Eigen::Index dof() const { return nv(); }
    /** @brief Phase 1 配置维度接口的兼容别名，对应 nq。 */
    [[nodiscard]] Eigen::Index configurationSize() const { return nq(); }
    /** @brief Phase 1 位置下限接口的兼容别名。 */
    [[nodiscard]] const Eigen::VectorXd& jointPositionLowerLimits() const {
        return positionLowerLimits();
    }
    /** @brief Phase 1 位置上限接口的兼容别名。 */
    [[nodiscard]] const Eigen::VectorXd& jointPositionUpperLimits() const {
        return positionUpperLimits();
    }
    /** @brief 用实际状态更新位置运动学；额外检查 dq 维度和有限性，不计算动力学。 */
    void updateKinematics(const RobotState& state) {
        if (state.dq.size() != nv() || !state.dq.allFinite()) {
            throw std::invalid_argument("RobotState dq must be finite and have size nv");
        }
        updateKinematics(state.q);
    }
    /** @brief Phase 1 世界点接口的显式适配；先转为 frame 局部点，再计算同一物理点 Jacobian。
     * @param point_world 当前 world 点，m；不得与新接口 point_in_frame 混用。
     */
    void pointLinearJacobianWorld(const std::string& frame_name, const Eigen::Vector3d& point_world,
                                  Eigen::Ref<Eigen::MatrixXd> result) const {
        const auto pose = framePoseWorld(frame_name);
        const Eigen::Vector3d local =
            pose.orientation_world.conjugate() * (point_world - pose.position_world);
        pointJacobianWorld(frame_name, local, result);
    }
};
}  // namespace arm_avoidance
