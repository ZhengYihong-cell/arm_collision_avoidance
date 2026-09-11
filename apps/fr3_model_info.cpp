/**
 * @file fr3_model_info.cpp
 * @brief 打印由官方 FR3 URDF 实际加载的模型、限位和运动学信息。
 * @details 输入为机器人 YAML 路径，输出实际 nq/nv、关节表、参考配置合法性、位姿、
 * Jacobian 维度与单周期 ms；调用 ConfigLoader、PinocchioRobotModel 和 Stopwatch。
 * 位姿在 world，位置 m、转角 rad、速度限值 rad/s，四元数打印顺序 w,x,y,z。
 * 属于离线诊断，不是控制周期；允许配置解析、模型初始化和输出，不能据此宣称硬实时。
 */
#include <iomanip>
#include <iostream>
#include <stdexcept>

#include "arm_avoidance/common/timing.hpp"
#include "arm_avoidance/config/config_loader.hpp"
#include "arm_avoidance/model/pinocchio_robot_model.hpp"

/** @brief 加载参数指定的模型，任何配置、维度或 frame 错误返回非零。 */
int main(int argc, char* argv[]) {
    try {
        if (argc != 2) throw std::invalid_argument("Usage: fr3_model_info <robot.yaml>");
        const auto config = arm_avoidance::ConfigLoader::loadRobotConfig(argv[1]);
        arm_avoidance::PinocchioRobotModel model;
        model.initialize(config.urdf_path);
        const auto& q = config.reference_test_configuration;
        const bool legal = model.isWithinPositionLimits(q);
        if (!legal || !model.frameExists(config.base_frame) ||
            !model.frameExists(config.tip_frame)) {
            throw std::invalid_argument("Invalid reference configuration or configured frame");
        }
        std::cout << "========================================\nFR3 Robot Model Information\n"
                     "========================================\n"
                  << std::fixed << std::setprecision(9) << "URDF: " << config.urdf_path.string()
                  << '\n'
                  << "Model: " << config.name << " / " << config.model_type << '\n'
                  << "nq: " << model.nq() << "\nnv: " << model.nv() << '\n'
                  << "Joint list (position rad, velocity rad/s)\n";
        // 本信息应用面向已核实的 FR3 单自由度关节；后端本身没有该假设。
        if (model.nq() != model.nv() ||
            static_cast<Eigen::Index>(model.jointNames().size()) != model.nv()) {
            throw std::invalid_argument("This joint table requires one-coordinate, one-DOF joints");
        }
        for (Eigen::Index i = 0; i < model.nv(); ++i) {
            std::cout << model.jointNames()[static_cast<std::size_t>(i)]
                      << "  q_min=" << model.positionLowerLimits()(i)
                      << "  q_max=" << model.positionUpperLimits()(i)
                      << "  velocity_limit=" << model.velocityLimits()(i) << '\n';
        }
        std::cout << "Reference test q: [" << q.transpose() << "] rad\n"
                  << "Reference q within limits: " << std::boolalpha << legal << '\n'
                  << "Zero q within limits: "
                  << model.isWithinPositionLimits(Eigen::VectorXd::Zero(model.nq())) << '\n'
                  << "Base frame: " << config.base_frame << " (exists)\n"
                  << "Tip frame: " << config.tip_frame << " (exists)\n";
        Eigen::MatrixXd frame_jacobian(6, model.nv()), point_jacobian(3, model.nv());
        const Eigen::Vector3d point(0.02, -0.01, 0.03);
        arm_avoidance::Stopwatch total;
        model.updateKinematics(q);
        const double fk_ms = total.elapsedMilliseconds();
        const auto pose = model.framePoseWorld(config.tip_frame);
        arm_avoidance::Stopwatch jacobian_time;
        model.frameJacobianWorld(config.tip_frame, frame_jacobian);
        model.pointJacobianWorld(config.tip_frame, point, point_jacobian);
        const double jacobian_ms = jacobian_time.elapsedMilliseconds();
        const double total_ms = total.elapsedMilliseconds();
        std::cout << "Tip position world: [" << pose.position_world.transpose() << "] m\n"
                  << "Tip quaternion (w,x,y,z): [" << pose.orientation_world.w() << ' '
                  << pose.orientation_world.x() << ' ' << pose.orientation_world.y() << ' '
                  << pose.orientation_world.z() << "]\n"
                  << "Tip Jacobian: " << frame_jacobian.rows() << " x " << frame_jacobian.cols()
                  << '\n'
                  << "Point in tip frame: [" << point.transpose() << "] m\n"
                  << "Point Jacobian: " << point_jacobian.rows() << " x " << point_jacobian.cols()
                  << '\n'
                  << "Single-cycle FK: " << fk_ms << " ms\n"
                  << "Single-cycle Jacobian queries: " << jacobian_ms << " ms\n"
                  << "Single-cycle FK + pose + both Jacobians: " << total_ms << " ms\n"
                  << "Key frames:";
        for (int i = 0; i <= 8; ++i) {
            const auto name = "link" + std::to_string(i);
            if (!model.frameExists(name))
                throw std::runtime_error("Missing expected FR3 frame: " + name);
            std::cout << ' ' << name;
        }
        std::cout << "\nNo collision, CBF, QP or control executed.\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "FR3 model info FAILED: " << error.what() << '\n';
        return 1;
    }
}
