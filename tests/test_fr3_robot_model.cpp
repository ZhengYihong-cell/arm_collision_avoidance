/**
 * @file test_fr3_robot_model.cpp
 * @brief 验证官方 FR3 的模型信息、限位、FK 及中心有限差分 Jacobian。
 * @details 输入为机器人配置和固化官方 URDF，输出逐列误差、最大误差与异常契约结果。
 * 调用 ConfigLoader/PinocchioRobotModel/skew；不调用碰撞、CBF、QP 或机器人控制。
 * frame 位姿与导数为 world 轴，点输入明确为 frame 局部 m；转角 rad，epsilon 为 rad。
 * 属于离线测试，允许矩阵分配和多次 FK，不作为实时性能数据。
 */
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>

#include "arm_avoidance/common/math_utils.hpp"
#include "arm_avoidance/config/config_loader.hpp"
#include "arm_avoidance/model/pinocchio_robot_model.hpp"

namespace {
/** @brief 不受 NDEBUG 影响的运行时检查。 */
void require(bool ok, const std::string& message) {
    if (!ok) throw std::runtime_error(message);
}
/** @brief 验证准确异常类型，不能把任意异常当作正确拒绝。 */
template <typename Exception, typename Function>
void expectThrow(Function&& function, const std::string& message) {
    bool caught = false;
    try {
        function();
    } catch (const Exception&) {
        caught = true;
    }
    require(caught, message);
}
/** @brief 针对全部关节验证 frame 原点、角速度和局部偏移点 Jacobian，容差 1e-6。 */
void checkFiniteDifference(arm_avoidance::PinocchioRobotModel& model, const Eigen::VectorXd& q,
                           const std::string& frame, const Eigen::Vector3d& point) {
    constexpr double epsilon = 1e-7;
    constexpr double tolerance = 1e-6;
    model.updateKinematics(q);
    const auto pose0 = model.framePoseWorld(frame);
    const auto analytic = model.frameJacobianWorld(frame);
    const auto analytic_point = model.pointJacobianWorld(frame, point);
    require(analytic.rows() == 6 && analytic.cols() == model.nv() && analytic.allFinite(),
            "Frame Jacobian shape/finiteness");
    require(analytic_point.rows() == 3 && analytic_point.cols() == model.nv() &&
                analytic_point.allFinite(),
            "Point Jacobian shape/finiteness");
    Eigen::VectorXd linear_error(model.nv()), point_error(model.nv()), angular_error(model.nv());
    for (Eigen::Index i = 0; i < model.nv(); ++i) {
        Eigen::VectorXd plus = q, minus = q;
        plus(i) += epsilon;
        minus(i) -= epsilon;
        model.updateKinematics(plus);
        const auto p = model.framePoseWorld(frame);
        model.updateKinematics(minus);
        const auto m = model.framePoseWorld(frame);
        const Eigen::Vector3d numeric = (p.position_world - m.position_world) / (2.0 * epsilon);
        const Eigen::Vector3d p_point = p.position_world + p.orientation_world * point;
        const Eigen::Vector3d m_point = m.position_world + m.orientation_world * point;
        const Eigen::Vector3d numeric_point = (p_point - m_point) / (2.0 * epsilon);
        // R_dot * R^T 对应 world 角速度的叉乘矩阵；取反对称部分减小浮点对称误差。
        const Eigen::Matrix3d omega =
            ((p.orientation_world.toRotationMatrix() - m.orientation_world.toRotationMatrix()) /
             (2.0 * epsilon)) *
            pose0.orientation_world.toRotationMatrix().transpose();
        const Eigen::Vector3d numeric_angular(0.5 * (omega(2, 1) - omega(1, 2)),
                                              0.5 * (omega(0, 2) - omega(2, 0)),
                                              0.5 * (omega(1, 0) - omega(0, 1)));
        linear_error(i) = (numeric - analytic.topRows<3>().col(i)).norm();
        point_error(i) = (numeric_point - analytic_point.col(i)).norm();
        angular_error(i) = (numeric_angular - analytic.bottomRows<3>().col(i)).norm();
    }
    model.updateKinematics(q);
    std::cout << std::scientific << std::setprecision(9) << "FD frame: " << frame
              << ", epsilon=" << epsilon << ", tolerance=" << tolerance << '\n'
              << "Frame linear column errors: [" << linear_error.transpose() << "]\n"
              << "Frame linear max error: " << linear_error.maxCoeff() << '\n'
              << "Point column errors: [" << point_error.transpose() << "]\n"
              << "Point max error: " << point_error.maxCoeff() << '\n'
              << "Frame angular column errors: [" << angular_error.transpose() << "]\n"
              << "Frame angular max error: " << angular_error.maxCoeff() << '\n';
    require(linear_error.maxCoeff() < tolerance, "Frame origin finite difference failed");
    require(point_error.maxCoeff() < tolerance, "Local point finite difference failed");
    require(angular_error.maxCoeff() < tolerance, "Frame angular finite difference failed");
}
}  // namespace

/** @brief 运行 FR3 专属验收；期望常量只存在于测试，不进入通用模型实现。 */
int main(int argc, char* argv[]) {
    try {
        require(argc == 2, "Expected robot.yaml path");
        const auto config = arm_avoidance::ConfigLoader::loadRobotConfig(argv[1]);
        require(config.urdf_path.is_absolute(), "Config URDF path must be absolute");
        arm_avoidance::PinocchioRobotModel model;
        require(!model.initialized(), "Default model state");
        expectThrow<std::logic_error>([&] { (void)model.nq(); }, "Uninitialized nq");
        expectThrow<std::logic_error>([&] { model.updateKinematics(Eigen::VectorXd()); },
                                      "Uninitialized FK");
        expectThrow<std::logic_error>([&] { (void)model.framePoseWorld("link8"); },
                                      "Uninitialized pose");
        expectThrow<std::logic_error>([&] { (void)model.frameJacobianWorld("link8"); },
                                      "Uninitialized Jacobian");
        model.initialize(config.urdf_path);
        require(model.initialized() && model.nq() == 7 && model.nv() == 7, "FR3 nq/nv must be 7");
        const std::vector<std::string> names{"joint1", "joint2", "joint3", "joint4",
                                             "joint5", "joint6", "joint7"};
        require(model.jointNames() == names,
                "Official active joint names differ; do not silently adapt");
        Eigen::VectorXd lower(7), upper(7), velocity(7);
        lower << -2.9007, -1.8361, -2.9007, -3.0770, -2.8763, 0.4398, -3.0508;
        upper << 2.9007, 1.8361, 2.9007, -0.1169, 2.8763, 4.6216, 3.0508;
        velocity << 2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26;
        require((model.positionLowerLimits() - lower).cwiseAbs().maxCoeff() < 1e-9,
                "Official lower limits differ");
        require((model.positionUpperLimits() - upper).cwiseAbs().maxCoeff() < 1e-9,
                "Official upper limits differ");
        require((model.velocityLimits() - velocity).cwiseAbs().maxCoeff() < 1e-9,
                "Official velocity limits differ");
        const Eigen::VectorXd zero = Eigen::VectorXd::Zero(model.nq());
        require(!model.isWithinPositionLimits(zero), "FR3 zero q must be invalid");
        require(zero(3) > model.positionUpperLimits()(3), "joint4 zero exceeds upper bound");
        require(zero(5) < model.positionLowerLimits()(5), "joint6 zero is below lower bound");
        std::cout << "Official joint position/velocity limits: PASS\n"
                  << "Zero q: invalid; joint4: 0 > -0.1169; joint6: 0 < 0.4398\n";
        const auto& q = config.reference_test_configuration;
        require(model.isWithinPositionLimits(q), "Reference test q must be legal");
        require(
            model.isWithinPositionLimits(lower, 0.0) && model.isWithinPositionLimits(upper, 0.0),
            "Inclusive limits");
        require(model.frameExists(config.base_frame) && model.frameExists(config.tip_frame),
                "Configured frames");
        for (int i = 0; i <= 8; ++i)
            require(model.frameExists("link" + std::to_string(i)), "Missing link0..link8");
        expectThrow<std::logic_error>([&] { (void)model.framePoseWorld(config.tip_frame); },
                                      "Pose before first FK must fail");
        model.updateKinematics(q);
        const auto pose = model.framePoseWorld(config.tip_frame);
        require(pose.position_world.allFinite() && pose.orientation_world.coeffs().allFinite(),
                "Finite FK pose");
        require(std::abs(pose.orientation_world.norm() - 1.0) < 1e-12, "Normalized quaternion");
        const Eigen::Vector3d point(0.02, -0.01, 0.03);
        checkFiniteDifference(model, q, config.tip_frame, point);
        // 额外验证中间 link，避免实现只对末端或所有列都有贡献的情况正确。
        checkFiniteDifference(model, q, "link3", point);
        Eigen::MatrixXd workspace(6, model.nv());
        model.frameJacobianWorld(config.tip_frame, workspace);
        model.frameJacobianWorld("link3", workspace);
        require(workspace.rightCols(4).isZero(1e-12), "Nonancestor columns must be cleared");
        Eigen::MatrixXd point_buffer(3, model.nv());
        model.pointJacobianWorld(config.tip_frame, point, point_buffer);
        require(point_buffer.isApprox(model.pointJacobianWorld(config.tip_frame, point), 1e-12),
                "Buffered point result");
        const auto current_pose = model.framePoseWorld(config.tip_frame);
        model.pointLinearJacobianWorld(
            config.tip_frame, current_pose.position_world + current_pose.orientation_world * point,
            point_buffer);
        require(point_buffer.isApprox(model.pointJacobianWorld(config.tip_frame, point), 1e-12),
                "Legacy world-point adapter");
        require(model.pointJacobianWorld(config.tip_frame, Eigen::Vector3d::Zero())
                    .isApprox(model.frameJacobianWorld(config.tip_frame).topRows<3>(), 1e-12),
                "Zero local point equals origin");
        expectThrow<std::invalid_argument>(
            [&] { model.updateKinematics(Eigen::VectorXd::Zero(6)); }, "Wrong q dimension");
        expectThrow<std::invalid_argument>(
            [&] { (void)model.isWithinPositionLimits(Eigen::VectorXd::Zero(8)); },
            "Limit wrong q dimension");
        auto nan_q = q;
        nan_q(0) = std::numeric_limits<double>::quiet_NaN();
        expectThrow<std::invalid_argument>([&] { model.updateKinematics(nan_q); },
                                           "NaN q rejected");
        expectThrow<std::invalid_argument>([&] { (void)model.isWithinPositionLimits(q, -1.0); },
                                           "Negative tolerance rejected");
        expectThrow<std::invalid_argument>([&] { (void)model.framePoseWorld("missing_frame"); },
                                           "Unknown pose frame");
        expectThrow<std::invalid_argument>([&] { (void)model.frameJacobianWorld("missing_frame"); },
                                           "Unknown Jacobian frame");
        expectThrow<std::invalid_argument>(
            [&] { (void)model.pointJacobianWorld("missing_frame", point); }, "Unknown point frame");
        Eigen::MatrixXd wrong(3, 2);
        expectThrow<std::invalid_argument>(
            [&] { model.pointJacobianWorld(config.tip_frame, point, wrong); },
            "Wrong output shape");
        expectThrow<std::invalid_argument>(
            [&] { model.initialize(config.urdf_path.parent_path() / "missing.urdf"); },
            "Missing URDF");
        require(model.initialized() &&
                    model.framePoseWorld(config.tip_frame).position_world.allFinite(),
                "Failed reload preserves old model");
        model.initialize(config.urdf_path);
        expectThrow<std::logic_error>([&] { (void)model.framePoseWorld(config.tip_frame); },
                                      "Successful reload invalidates old FK");
        const Eigen::Vector3d a(1.0, -2.0, 3.0), b(-0.5, 4.0, 2.0);
        require((arm_avoidance::skew(a) * b).isApprox(a.cross(b), 1e-14),
                "skew cross-product identity");
        require(arm_avoidance::skew(a).transpose().isApprox(-arm_avoidance::skew(a)),
                "skew antisymmetry");
        const arm_avoidance::Pose3d default_pose;
        require(default_pose.position_world.isZero() &&
                    default_pose.orientation_world.isApprox(Eigen::Quaterniond::Identity()),
                "Pose3d defaults");
        std::cout << "Reference q legal; nq=7 nv=7; FK finite; frame=6x7 point=3x7\n"
                  << "skew, exception contracts, cache lifecycle, intermediate link: PASS\n"
                  << "FR3 ROBOT MODEL CHECKS PASSED\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "FR3 model test FAILED: " << error.what() << '\n';
        return 1;
    }
}
