/**
 * @file composite_robot_model.cpp
 * @brief 连接局部 FK/Jacobian 并转换为同一全局世界坐标。
 * @details Phase 6 固定基座组合模型；统一 world/m、rad/rad/s，不涉及动力学或硬件。
 */
#include "arm_avoidance/model/composite_robot_model.hpp"

#include <cmath>
#include <set>
namespace arm_avoidance {
void CompositeRobotModel::requireInitialized() const {
    if (!initialized()) throw std::logic_error("Composite not initialized");
}
void CompositeRobotModel::initialize(const std::filesystem::path&) {
    throw std::invalid_argument("Composite requires instance configuration");
}
void CompositeRobotModel::initialize(const std::vector<RobotInstanceConfig>& configs) {
    if (configs.empty()) throw std::invalid_argument("Empty composite");
    CompositeRobotModel candidate;
    std::set<std::string> names;
    std::set<const RobotModel*> models;
    Eigen::Index nq = 0, nv = 0;
    for (const auto& c : configs) {
        if (c.name.empty() || c.name.find('/') != std::string::npos ||
            !names.insert(c.name).second || !c.model || c.model.get() == this ||
            !c.model->initialized() || !models.insert(c.model.get()).second)
            throw std::invalid_argument("Invalid/duplicate instance or shared mutable model");
        if (!c.base_pose_world.position_world.allFinite() ||
            !c.base_pose_world.orientation_world.coeffs().allFinite() ||
            std::abs(c.base_pose_world.orientation_world.norm() - 1) > 1e-9)
            throw std::invalid_argument("Invalid fixed base pose");
        const std::size_t index = candidate.instances_.size();
        candidate.instances_.push_back({c, nq, nv});
        for (const auto& j : c.model->jointNames()) candidate.joints_.push_back(c.name + "/" + j);
        for (const auto& f : c.model->frameNames()) {
            const auto name = c.name + "/" + f;
            if (!candidate.frame_map_.emplace(name, Frame{index, f}).second)
                throw std::invalid_argument("Duplicate frame");
            candidate.frames_.push_back(name);
        }
        nq += c.model->nq();
        nv += c.model->nv();
    }
    candidate.lower_.resize(nq);
    candidate.upper_.resize(nq);
    candidate.velocity_.resize(nv);
    for (const auto& i : candidate.instances_) {
        candidate.lower_.segment(i.q_offset, i.config.model->nq()) =
            i.config.model->positionLowerLimits();
        candidate.upper_.segment(i.q_offset, i.config.model->nq()) =
            i.config.model->positionUpperLimits();
        candidate.velocity_.segment(i.v_offset, i.config.model->nv()) =
            i.config.model->velocityLimits();
    }
    *this = std::move(candidate);
}
const std::vector<RobotInstance>& CompositeRobotModel::instances() const {
    requireInitialized();
    return instances_;
}
Eigen::Index CompositeRobotModel::nq() const {
    requireInitialized();
    return lower_.size();
}
Eigen::Index CompositeRobotModel::nv() const {
    requireInitialized();
    return velocity_.size();
}
const std::vector<std::string>& CompositeRobotModel::jointNames() const {
    requireInitialized();
    return joints_;
}
const std::vector<std::string>& CompositeRobotModel::frameNames() const {
    requireInitialized();
    return frames_;
}
const Eigen::VectorXd& CompositeRobotModel::positionLowerLimits() const {
    requireInitialized();
    return lower_;
}
const Eigen::VectorXd& CompositeRobotModel::positionUpperLimits() const {
    requireInitialized();
    return upper_;
}
const Eigen::VectorXd& CompositeRobotModel::velocityLimits() const {
    requireInitialized();
    return velocity_;
}
bool CompositeRobotModel::isWithinPositionLimits(const Eigen::VectorXd& q, double tol) const {
    requireInitialized();
    if (q.size() != nq() || !q.allFinite() || !std::isfinite(tol) || tol < 0)
        throw std::invalid_argument("Invalid composite q/tolerance");
    return (q.array() >= lower_.array() - tol).all() && (q.array() <= upper_.array() + tol).all();
}
void CompositeRobotModel::updateKinematics(const Eigen::VectorXd& q) {
    requireInitialized();
    updated_ = false;
    if (q.size() != nq() || !q.allFinite()) throw std::invalid_argument("Invalid composite q");
    for (const auto& i : instances_)
        i.config.model->updateKinematics(
            Eigen::VectorXd(q.segment(i.q_offset, i.config.model->nq())));
    updated_ = true;
}
bool CompositeRobotModel::frameExists(const std::string& name) const {
    requireInitialized();
    return frame_map_.count(name) != 0;
}
const CompositeRobotModel::Frame& CompositeRobotModel::frame(const std::string& name) const {
    requireInitialized();
    auto it = frame_map_.find(name);
    if (it == frame_map_.end()) throw std::invalid_argument("Unknown namespaced frame: " + name);
    if (!updated_) throw std::logic_error("Composite FK not updated");
    return it->second;
}
Pose3d CompositeRobotModel::framePoseWorld(const std::string& name) const {
    const auto& f = frame(name);
    const auto& i = instances_[f.instance].config;
    const auto local = i.model->framePoseWorld(f.local);
    return {i.base_pose_world.orientation_world * local.position_world +
                i.base_pose_world.position_world,
            (i.base_pose_world.orientation_world * local.orientation_world).normalized()};
}
void CompositeRobotModel::frameJacobianWorld(const std::string& name,
                                             Eigen::Ref<Eigen::MatrixXd> out) const {
    const auto& f = frame(name);
    const auto& i = instances_[f.instance];
    if (out.rows() != 6 || out.cols() != nv())
        throw std::invalid_argument("Composite frame Jacobian dimensions");
    const auto local = i.config.model->frameJacobianWorld(f.local);
    const auto R = i.config.base_pose_world.orientation_world.toRotationMatrix();
    out.setZero();
    // 单模型 Jacobian 的线速度定义在 frame 原点，角速度与线速度均在局部 base/world 轴表达。
    // 固定安装基座只旋转这两个三维速度，不增加基座自由度，也不加入
    // t×omega：后者会错误地改变速度参考点。 全局列顺序由 v_offset
    // 指定，其余实例列必须精确为零；不硬编码实例数或 7 自由度。
    out.block(0, i.v_offset, 3, i.config.model->nv()) = R * local.topRows(3);
    out.block(3, i.v_offset, 3, i.config.model->nv()) = R * local.bottomRows(3);
}
void CompositeRobotModel::pointJacobianWorld(const std::string& name, const Eigen::Vector3d& point,
                                             Eigen::Ref<Eigen::MatrixXd> out) const {
    const auto& f = frame(name);
    const auto& i = instances_[f.instance];
    if (out.rows() != 3 || out.cols() != nv() || !point.allFinite())
        throw std::invalid_argument("Composite point Jacobian input");
    // point 是 frame 局部固定点，不能再施加 base translation；只旋转局部模型给出的点速度。
    const auto local = i.config.model->pointJacobianWorld(f.local, point);
    out.setZero();
    out.block(0, i.v_offset, 3, i.config.model->nv()) =
        i.config.base_pose_world.orientation_world.toRotationMatrix() * local;
}
}  // namespace arm_avoidance
