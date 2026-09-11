/**
 * @file benchmark_composite_robot_model.cpp
 * @brief 相同调用方式下单臂与组合模型的运动学成本对比。
 * @details Phase 6 固定基座组合模型；统一 world/m、rad/rad/s，不涉及动力学或硬件。
 */
#include <iomanip>
#include <map>

#include "arm_avoidance/common/timing.hpp"
#include "dual_fr3_support.hpp"
using namespace dual_support;
namespace {
std::map<std::string, double> measure(LoadedRobotSystem& s, int count) {
    auto& m = *s.model;
    auto q = s.reference_q;
    std::vector<Eigen::MatrixXd> buffers;
    for (std::size_t i = 0; i < s.tip_frames.size(); ++i)
        buffers.push_back(Eigen::MatrixXd::Zero(3, m.nv()));
    m.updateKinematics(q);
    std::map<std::string, double> result;
    Stopwatch timer;
    double checksum = 0;
    for (int j = 0; j < count; ++j) {
        q[0] += 1e-9;
        m.updateKinematics(q);
    }
    result["updateKinematics_us"] = timer.elapsedMilliseconds() * 1000 / count;
    timer.reset();
    for (int j = 0; j < count; ++j)
        for (const auto& tip : s.tip_frames) checksum += m.framePoseWorld(tip).position_world.x();
    result["all_tip_framePose_us"] = timer.elapsedMilliseconds() * 1000 / count;
    timer.reset();
    for (int j = 0; j < count; ++j)
        for (std::size_t k = 0; k < s.tip_frames.size(); ++k) {
            m.pointJacobianWorld(s.tip_frames[k], Eigen::Vector3d(.02, -.01, .03), buffers[k]);
            checksum += buffers[k](0, 0);
        }
    result["all_tip_pointJacobian_us"] = timer.elapsedMilliseconds() * 1000 / count;
    std::cout << "checksum=" << checksum << '\n';
    return result;
}
}  // namespace
/** @brief 两组均预热，不包含模型加载；双臂查询两个 tip，单臂查询一个。 */
int main(int argc, char** argv) {
    try {
        int count = argc > 1 ? std::stoi(argv[1]) : 100000;
        require(count > 0, "Positive count");
        const std::filesystem::path root = ARM_AVOIDANCE_PROJECT_ROOT;
        auto single = loadRobotSystem(root / "config/fr3"),
             dual = loadRobotSystem(root / "config/dual_fr3");
        (void)measure(single, 1000);
        (void)measure(dual, 1000);
        auto a = measure(single, count), b = measure(dual, count);
        std::cout << std::setprecision(12) << "iterations=" << count << '\n';
        for (const auto& item : a)
            std::cout << item.first << " single=" << item.second << " dual=" << b.at(item.first)
                      << " ratio=" << b.at(item.first) / item.second << '\n';
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
