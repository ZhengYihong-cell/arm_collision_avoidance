/**
 * @file test_fr3_model_asset.cpp
 * @brief 验证项目固化的官方 FR3 资产可独立加载。
 * @details 输入 robot.yaml 路径，读取项目普通 URDF 文件，验证关节标识和模型 nq/nv；
 * 调用 ConfigLoader 与 PinocchioRobotModel，不使用 ROS、ament、cache 或 mesh 运行时。
 * 模型位置 m、旋转关节 rad，world 为 URDF 根；本测试离线执行，允许文件 I/O 与模型分配。
 */
#include <fstream>
#include <iostream>
#include <iterator>
#include <stdexcept>

#include "arm_avoidance/config/config_loader.hpp"
#include "arm_avoidance/model/pinocchio_robot_model.hpp"

/** @brief 校验独立文件和活动关节，失败返回非零。 */
int main(int argc, char* argv[]) {
    try {
        if (argc != 2) throw std::invalid_argument("Expected robot.yaml path");
        const auto c = arm_avoidance::ConfigLoader::loadRobotConfig(argv[1]);
        if (std::filesystem::is_symlink(c.urdf_path) ||
            std::filesystem::file_size(c.urdf_path) == 0) {
            throw std::runtime_error("URDF must be a nonempty regular file, not a cache symlink");
        }
        std::ifstream stream(c.urdf_path);
        const std::string xml((std::istreambuf_iterator<char>(stream)),
                              std::istreambuf_iterator<char>());
        if (xml.find("<robot name=\"fr3\">") == std::string::npos)
            throw std::runtime_error("Unexpected robot name");
        for (int i = 1; i <= 7; ++i) {
            if (xml.find("name=\"joint" + std::to_string(i) + "\"") == std::string::npos) {
                throw std::runtime_error("Missing expected active joint");
            }
        }
        arm_avoidance::PinocchioRobotModel model;
        model.initialize(c.urdf_path);
        if (model.nq() != 7 || model.nv() != 7 || model.jointNames().size() != 7)
            throw std::runtime_error("Arm3R DOF mismatch");
        for (std::size_t i = 0; i < model.jointNames().size(); ++i) {
            if (model.jointNames()[i] != "joint" + std::to_string(i + 1))
                throw std::runtime_error("Arm3R joint order mismatch");
        }
        std::cout << "FR3 asset: standalone URDF, joint1..joint7, nq=7 nv=7: PASS\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "FR3 asset FAILED: " << error.what() << '\n';
        return 1;
    }
}
