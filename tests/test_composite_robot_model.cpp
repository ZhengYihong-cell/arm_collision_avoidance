/**
 * @file test_composite_robot_model.cpp
 * @brief 双臂及旋转基座下全维 FK/Jacobian 中心差分。
 * @details Phase 6 固定基座组合模型；统一 world/m、rad/rad/s，不涉及动力学或硬件。
 */
#include <iomanip>

#include "dual_fr3_support.hpp"
using namespace dual_support;
namespace {
void fd(CompositeRobotModel& model, const Eigen::VectorXd& q, const std::string& name,
        Eigen::Index offset, Eigen::Index size) {
    constexpr double eps = 1e-7;
    model.updateKinematics(q);
    const auto pose = model.framePoseWorld(name);
    const auto J = model.frameJacobianWorld(name);
    const Eigen::Vector3d point(.023, -.019, .031);
    const auto JP = model.pointJacobianWorld(name, point);
    double linear = 0, angular = 0, point_error = 0;
    for (Eigen::Index j = 0; j < model.nv(); ++j) {
        auto plus = q, minus = q;
        plus[j] += eps;
        minus[j] -= eps;
        model.updateKinematics(plus);
        const auto p = model.framePoseWorld(name);
        model.updateKinematics(minus);
        const auto m = model.framePoseWorld(name);
        Eigen::Vector3d v = (p.position_world - m.position_world) / (2 * eps);
        const Eigen::Matrix3d w =
            ((p.orientation_world.toRotationMatrix() - m.orientation_world.toRotationMatrix()) /
             (2 * eps)) *
            pose.orientation_world.toRotationMatrix().transpose();
        Eigen::Vector3d omega((w(2, 1) - w(1, 2)) / 2, (w(0, 2) - w(2, 0)) / 2,
                              (w(1, 0) - w(0, 1)) / 2);
        Eigen::Vector3d vp = (p.position_world + p.orientation_world * point - m.position_world -
                              m.orientation_world * point) /
                             (2 * eps);
        linear = std::max(linear, (v - J.topRows(3).col(j)).norm());
        angular = std::max(angular, (omega - J.bottomRows(3).col(j)).norm());
        point_error = std::max(point_error, (vp - JP.col(j)).norm());
        if (j < offset || j >= offset + size)
            require(J.col(j).isZero(0) && JP.col(j).isZero(0) && v.isZero(1e-9),
                    "Other instance block zero");
    }
    require(std::max({linear, angular, point_error}) < 1e-6, "Composite FD");
    model.updateKinematics(q);
    std::cout << std::setprecision(12) << name << " linear=" << linear << " angular=" << angular
              << " point=" << point_error << '\n';
}
}  // namespace
/** @brief 布局、命名空间、缓存隔离及非单位 yaw 均验证。 */
int main(int argc, char** argv) {
    try {
        require(argc == 2, "root");
        Fixture f(argv[1]);
        auto& m = dynamic_cast<CompositeRobotModel&>(*f.system.model);
        require(m.nq() == 14 && m.nv() == 14 && m.jointNames().size() == 14, "14 dimensions");
        std::set<std::string> names(m.jointNames().begin(), m.jointNames().end());
        require(names.size() == 14, "Unique joints");
        for (const auto& i : m.instances()) {
            require(m.positionLowerLimits().segment(i.q_offset, i.config.model->nq()) ==
                        i.config.model->positionLowerLimits(),
                    "Limits concatenated");
            fd(m, f.system.reference_q, i.config.name + "/link8", i.v_offset, i.config.model->nv());
        }
        require((m.framePoseWorld("left/link5").position_world -
                 m.framePoseWorld("right/link5").position_world)
                        .norm() > .6,
                "Distinct frame instances");
        rejects([&] { (void)m.framePoseWorld("unknown/link5"); });
        rejects([&] { m.updateKinematics(Eigen::VectorXd::Zero(13)); });
        auto badq = f.system.reference_q;
        badq[0] = std::numeric_limits<double>::quiet_NaN();
        rejects([&] { m.updateKinematics(badq); });
        std::vector<RobotInstanceConfig> configs;
        for (const auto& i : m.instances()) configs.push_back(i.config);
        auto duplicate = configs;
        duplicate.back().name = duplicate.front().name;
        rejects([&] {
            CompositeRobotModel bad;
            bad.initialize(duplicate);
        });
        duplicate = configs;
        duplicate.back().model = duplicate.front().model;
        rejects([&] {
            CompositeRobotModel bad;
            bad.initialize(duplicate);
        });
        configs.back().base_pose_world.position_world = Eigen::Vector3d(.2, -.4, .15);
        configs.back().base_pose_world.orientation_world =
            Eigen::AngleAxisd(std::acos(-1.) / 2, Eigen::Vector3d::UnitZ());
        m.initialize(configs);
        m.updateKinematics(f.system.reference_q);
        for (const auto& i : m.instances()) {
            const auto local = i.config.model->framePoseWorld("link8");
            const auto pose = m.framePoseWorld(i.config.name + "/link8");
            require((pose.position_world -
                     (i.config.base_pose_world.orientation_world * local.position_world +
                      i.config.base_pose_world.position_world))
                            .norm() < 1e-12,
                    "Base pose composition");
            fd(m, f.system.reference_q, i.config.name + "/link8", i.v_offset, i.config.model->nv());
        }
        // 单实例也必须可组合，防止代码暗中假定实例数为二。
        configs.resize(1);
        CompositeRobotModel single;
        single.initialize(configs);
        require(single.nv() == 7, "Generic instance count");
        std::cout << "Composite model PASS\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
