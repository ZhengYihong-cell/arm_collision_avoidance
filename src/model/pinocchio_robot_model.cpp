/**
 * @file pinocchio_robot_model.cpp
 * @brief 实现通用固定基座 URDF 加载、FK 与世界轴 Jacobian。
 * @details 输入 URDF、实际配置和 frame 局部点；输出模型限位、Pose3d、frame/point Jacobian。
 * 调用 Pinocchio 运动学与 URDF parser，供 RobotModel 客户端使用；不调用碰撞或 mesh API。
 * world 为 URDF 固定根，m/rad/rad/s；Jacobian 前三行线速度、后三行角速度。
 * initialize 分配 Model/Data、名称缓存与 6 x nv 暂存；周期只更新缓存，禁止重复解析。
 * 返回矩阵重载可分配；预分配重载复用空间，内部缓存不支持多线程共享调用。
 */
#include "arm_avoidance/model/pinocchio_robot_model.hpp"

#include <cmath>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/multibody.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <stdexcept>
#include <unordered_map>

#include "arm_avoidance/common/math_utils.hpp"

namespace arm_avoidance {
struct PinocchioRobotModel::Impl {
    pinocchio::Model model;
    std::unique_ptr<pinocchio::Data> data;
    std::vector<std::string> joint_names;
    std::vector<std::string> frame_names;
    std::unordered_map<std::string, pinocchio::FrameIndex> frame_indices;
    Eigen::Matrix<double, 6, Eigen::Dynamic> frame_scratch;
    bool kinematics_updated = false;
    bool jacobians_updated = false;

    pinocchio::FrameIndex frameIndex(const std::string& name) const {
        const auto it = frame_indices.find(name);
        if (it == frame_indices.end()) throw std::invalid_argument("Unknown frame: " + name);
        return it->second;
    }
    void requireKinematics() const {
        if (!kinematics_updated)
            throw std::logic_error("Call updateKinematics before pose/Jacobian queries");
    }
};

PinocchioRobotModel::PinocchioRobotModel() = default;
PinocchioRobotModel::~PinocchioRobotModel() = default;

void PinocchioRobotModel::initialize(const std::filesystem::path& urdf_path) {
    if (!std::filesystem::is_regular_file(urdf_path)) {
        throw std::invalid_argument("URDF is not a regular file: " + urdf_path.string());
    }
    // 先在候选对象中完成初始化，防止坏 URDF 破坏现有可用模型。
    auto next = std::make_unique<Impl>();
    pinocchio::urdf::buildModel(urdf_path.string(), next->model);
    next->data = std::make_unique<pinocchio::Data>(next->model);
    for (pinocchio::JointIndex i = 1; i < next->model.joints.size(); ++i) {
        if (next->model.joints[i].nv() > 0) next->joint_names.push_back(next->model.names[i]);
    }
    next->frame_names.reserve(next->model.frames.size());
    next->frame_indices.reserve(next->model.frames.size());
    for (pinocchio::FrameIndex i = 0; i < next->model.frames.size(); ++i) {
        const auto& name = next->model.frames[i].name;
        if (!next->frame_indices.emplace(name, i).second) {
            throw std::invalid_argument("Ambiguous duplicate frame name: " + name);
        }
        next->frame_names.push_back(name);
    }
    next->frame_scratch.setZero(6, next->model.nv);
    impl_ = std::move(next);
}

bool PinocchioRobotModel::initialized() const noexcept { return static_cast<bool>(impl_); }
void PinocchioRobotModel::requireInitialized() const {
    if (!initialized()) throw std::logic_error("RobotModel is not initialized");
}
Eigen::Index PinocchioRobotModel::nq() const {
    requireInitialized();
    return impl_->model.nq;
}
Eigen::Index PinocchioRobotModel::nv() const {
    requireInitialized();
    return impl_->model.nv;
}
const std::vector<std::string>& PinocchioRobotModel::jointNames() const {
    requireInitialized();
    return impl_->joint_names;
}
const std::vector<std::string>& PinocchioRobotModel::frameNames() const {
    requireInitialized();
    return impl_->frame_names;
}
const Eigen::VectorXd& PinocchioRobotModel::positionLowerLimits() const {
    requireInitialized();
    return impl_->model.lowerPositionLimit;
}
const Eigen::VectorXd& PinocchioRobotModel::positionUpperLimits() const {
    requireInitialized();
    return impl_->model.upperPositionLimit;
}
const Eigen::VectorXd& PinocchioRobotModel::velocityLimits() const {
    requireInitialized();
    return impl_->model.velocityLimit;
}
void PinocchioRobotModel::validateConfiguration(const Eigen::VectorXd& q) const {
    requireInitialized();
    if (q.size() != impl_->model.nq || !q.allFinite()) {
        throw std::invalid_argument("Configuration must be finite and have size nq");
    }
}
bool PinocchioRobotModel::isWithinPositionLimits(const Eigen::VectorXd& q, double tolerance) const {
    validateConfiguration(q);
    if (!std::isfinite(tolerance) || tolerance < 0.0) {
        throw std::invalid_argument("Limit tolerance must be finite and nonnegative");
    }
    return ((q.array() >= impl_->model.lowerPositionLimit.array() - tolerance) &&
            (q.array() <= impl_->model.upperPositionLimit.array() + tolerance))
        .all();
}
void PinocchioRobotModel::updateKinematics(const Eigen::VectorXd& q) {
    validateConfiguration(q);
    impl_->kinematics_updated = false;
    impl_->jacobians_updated = false;
    pinocchio::forwardKinematics(impl_->model, *impl_->data, q);
    pinocchio::updateFramePlacements(impl_->model, *impl_->data);
    impl_->kinematics_updated = true;
}
bool PinocchioRobotModel::frameExists(const std::string& frame_name) const {
    requireInitialized();
    return impl_->frame_indices.count(frame_name) != 0;
}
Pose3d PinocchioRobotModel::framePoseWorld(const std::string& frame_name) const {
    requireInitialized();
    const auto index = impl_->frameIndex(frame_name);
    impl_->requireKinematics();
    const auto& placement = impl_->data->oMf[index];
    Pose3d pose;
    pose.position_world = placement.translation();
    pose.orientation_world = Eigen::Quaterniond(placement.rotation()).normalized();
    return pose;
}
void PinocchioRobotModel::frameJacobianWorld(const std::string& frame_name,
                                             Eigen::Ref<Eigen::MatrixXd> result) const {
    requireInitialized();
    const auto index = impl_->frameIndex(frame_name);
    impl_->requireKinematics();
    if (result.rows() != 6 || result.cols() != nv()) {
        throw std::invalid_argument("Frame Jacobian output must be preallocated as 6 x nv");
    }
    if (!impl_->jacobians_updated) {
        // 无 q 重载复用已由 FK 更新的 placements；同一 q 的后续查询不重复构造关节 Jacobian。
        pinocchio::computeJointJacobians(impl_->model, *impl_->data);
        impl_->jacobians_updated = true;
    }
    // getFrameJacobian 只填写相关祖先关节列，先清零避免上一次查询的非祖先列残留。
    result.setZero();
    // LOCAL_WORLD_ALIGNED 的参考点是 frame 原点、坐标轴是 world；WORLD 的线速度
    // 参考点位于 world 原点，不能替代本接口。当前 Pinocchio 的行序恰为线速度在前。
    static_assert(pinocchio::Motion::LINEAR == 0 && pinocchio::Motion::ANGULAR == 3);
    pinocchio::getFrameJacobian(impl_->model, *impl_->data, index, pinocchio::LOCAL_WORLD_ALIGNED,
                                result);
}
void PinocchioRobotModel::pointJacobianWorld(const std::string& frame_name,
                                             const Eigen::Vector3d& point_in_frame,
                                             Eigen::Ref<Eigen::MatrixXd> result) const {
    requireInitialized();
    if (!point_in_frame.allFinite() || result.rows() != 3 || result.cols() != nv()) {
        throw std::invalid_argument("Point must be finite; output must be preallocated as 3 x nv");
    }
    frameJacobianWorld(frame_name, impl_->frame_scratch);
    const auto index = impl_->frameIndex(frame_name);
    const Eigen::Vector3d r_world = impl_->data->oMf[index].rotation() * point_in_frame;
    // v_point = v_origin + omega x r。叉乘交换顺序变号：omega x r = -r x omega，
    // 而 skew(r)*omega = r x omega，所以平移 Jacobian 必须减去 skew(r)*J_angular。
    // r 只旋转局部偏移，不包含 frame 原点平移，否则会重复计入参考点移动。
    result = impl_->frame_scratch.topRows<3>();
    result.noalias() -= skew(r_world) * impl_->frame_scratch.bottomRows<3>();
}
}  // namespace arm_avoidance
