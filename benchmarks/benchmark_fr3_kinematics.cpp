/**
 * @file benchmark_fr3_kinematics.cpp
 * @brief 测量单线程 FR3 运动学的稳态耗时分布。
 * @details 输入为可选 YAML 路径（缺省使用构建时项目配置），输出四类查询的平均、最小、
 * 最大和 p50/p95/p99 毫秒；调用 ConfigLoader、RobotModel 和 Stopwatch。
 * 参考 q 为 rad，局部偏移点 m，输出位姿/Jacobian 使用 world 轴；该程序是离线 benchmark。
 * Model/Data 仅加载一次，输出矩阵和样本数组提前分配，每组预热 1000 次、测量 10000 次。
 * 不在循环里解析模型，不用多线程加速；结果仅代表当前开发机，不代表 RK3588 或硬实时。
 */
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <stdexcept>
#include <vector>

#include "arm_avoidance/common/timing.hpp"
#include "arm_avoidance/config/config_loader.hpp"
#include "arm_avoidance/model/pinocchio_robot_model.hpp"

namespace {
/** @brief 运行一类串行查询；样本分配和排序均在计时循环外。 */
template <typename Function>
void measure(const std::string& name, Function&& operation, volatile double& checksum) {
    constexpr std::size_t warmup = 1000, iterations = 10000;
    std::vector<double> samples(iterations);
    for (std::size_t i = 0; i < warmup; ++i) checksum = checksum + operation();
    for (std::size_t i = 0; i < iterations; ++i) {
        arm_avoidance::Stopwatch timer;
        const double value = operation();
        samples[i] = timer.elapsedMilliseconds();
        checksum = checksum + value;  // 消费查询结果，避免基准被编译器当成无用运算。
    }
    const double average = std::accumulate(samples.begin(), samples.end(), 0.0) / samples.size();
    std::sort(samples.begin(), samples.end());
    const auto percentile = [&](double fraction) {
        return samples[static_cast<std::size_t>(std::ceil(fraction * samples.size())) - 1];
    };
    std::cout << name << " average=" << average << " min=" << samples.front()
              << " max=" << samples.back() << " p50=" << percentile(0.50)
              << " p95=" << percentile(0.95) << " p99=" << percentile(0.99) << " ms\n";
}
}  // namespace

/** @brief 完成四组预热与测量，初始化或数值错误返回非零。 */
int main(int argc, char* argv[]) {
    try {
        if (argc > 2) throw std::invalid_argument("Usage: benchmark_fr3_kinematics [robot.yaml]");
        Eigen::setNbThreads(1);
        const auto config = arm_avoidance::ConfigLoader::loadRobotConfig(
            argc == 2 ? argv[1] : ARM_AVOIDANCE_DEFAULT_ROBOT_CONFIG);
        arm_avoidance::PinocchioRobotModel model;
        model.initialize(config.urdf_path);
        const auto& q = config.reference_test_configuration;
        if (!model.isWithinPositionLimits(q) || !model.frameExists(config.tip_frame)) {
            throw std::invalid_argument("Invalid benchmark configuration");
        }
        Eigen::MatrixXd j(6, model.nv()), jp(3, model.nv());
        const Eigen::Vector3d point(0.02, -0.01, 0.03);
        volatile double checksum = 0.0;
        std::cout << std::fixed << std::setprecision(9) << "FR3 Kinematics Benchmark\n"
                  << "Platform: x86-64 development machine; NOT RK3588 results\n"
                  << "Threads: 1; warmup: 1000 per case; samples: 10000 per case\n"
                  << "Units: ms; preallocated Jacobian outputs; initialization excluded\n";
        measure(
            "FK",
            [&] {
                model.updateKinematics(q);
                return q(0);
            },
            checksum);
        measure(
            "FK + frame pose",
            [&] {
                model.updateKinematics(q);
                return model.framePoseWorld(config.tip_frame).position_world.sum();
            },
            checksum);
        measure(
            "FK + Jacobian",
            [&] {
                model.updateKinematics(q);
                model.frameJacobianWorld(config.tip_frame, j);
                return j.sum();
            },
            checksum);
        measure(
            "FK + point Jacobian",
            [&] {
                model.updateKinematics(q);
                model.pointJacobianWorld(config.tip_frame, point, jp);
                return jp.sum();
            },
            checksum);
        if (!std::isfinite(checksum)) throw std::runtime_error("Non-finite benchmark result");
        std::cout << "Checksum: " << checksum
                  << "\nNo hard-real-time or ARM64 performance claim.\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Benchmark FAILED: " << error.what() << '\n';
        return 1;
    }
}
