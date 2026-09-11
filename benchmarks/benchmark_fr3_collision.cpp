/**
 * @file benchmark_fr3_collision.cpp
 * @brief 单线程两种姿态序列的碰撞周期性能测量，排除资产解析。
 * @details 初始化负责分配与配置，周期查询复用几何；位置和距离单位 m，姿态局部到 world，法向 B ->
 * A。 不计算 Jacobian/CBF/QP，不声明硬实时；错误输入显式抛出，实例不可并发共享。
 */
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <random>

#include "arm_avoidance/collision/collision_engine.hpp"
#include "arm_avoidance/config/config_loader.hpp"
#include "arm_avoidance/model/pinocchio_robot_model.hpp"
using namespace arm_avoidance;
/** @brief 在 x86 开发机真实测量，不能推断 RK3588 或硬实时上界。 */
int main(int argc, char** argv) {
    try {
        const std::filesystem::path root = argc > 1 ? argv[1] : ARM_AVOIDANCE_PROJECT_ROOT;
        const auto rc = ConfigLoader::loadRobotConfig(root / "config/fr3/robot.yaml");
        const auto cc = loadCollisionModelConfig(root / "config/fr3/collision_model.yaml",
                                                 root / "config/fr3/collision_pairs.yaml");
        PinocchioRobotModel model;
        model.initialize(rc.urdf_path);
        FclCollisionEngine engine;
        engine.initialize(model, cc);
        Obstacle box;
        box.id = "box";
        box.type = ObstacleType::BOX;
        box.size = Eigen::Vector3d(.15, .2, .25);
        box.position_world = Eigen::Vector3d(.65, 0, .5);
        Obstacle sphere;
        sphere.id = "sphere";
        sphere.size = Eigen::Vector3d(.08, 0, 0);
        sphere.position_world = Eigen::Vector3d(-.4, .2, .5);
        Obstacle capsule;
        capsule.id = "capsule";
        capsule.type = ObstacleType::CAPSULE;
        capsule.size = Eigen::Vector3d(.05, .2, 0);
        capsule.position_world = Eigen::Vector3d(.2, -.5, .4);
        engine.setObstacles({box, sphere, capsule});
        std::mt19937 rng(20260911);
        std::vector<Eigen::VectorXd> sequence(256, Eigen::VectorXd(model.nq()));
        for (auto& q : sequence)
            for (Eigen::Index j = 0; j < q.size(); ++j)
                q[j] = std::uniform_real_distribution<double>(
                    model.positionLowerLimits()[j] + 1e-7,
                    model.positionUpperLimits()[j] - 1e-7)(rng);
        double checksum = 0;
        std::vector<double> times(10000);
        const std::vector<std::string> cases = {
            "update",     "self_min", "environment_min", "update+self", "update+self+environment",
            "active(.10)"};
        std::cout << std::fixed << std::setprecision(9)
                  << "FR3 Collision Benchmark\nPlatform: x86-64 development machine; NOT "
                     "RK3588\nThreads=1 warmup=1000 samples=10000 per case/mode; "
                     "units=ms\nrobot_primitives="
                  << engine.robotPrimitiveCount()
                  << " environment_primitives=" << engine.environmentPrimitiveCount()
                  << "\nInitialization/geometry allocation excluded; active result allocations "
                     "included.\n";
        for (bool random : {false, true}) {
            std::cout << "Mode="
                      << (random ? "fixed_random_sequence_256_seed_20260911" : "reference_q")
                      << '\n';
            for (std::size_t c = 0; c < cases.size(); ++c) {
                std::size_t active_total = 0, active_max = 0;
                for (std::size_t n = 0; n < 11000; ++n) {
                    const auto& q =
                        random ? sequence[n % sequence.size()] : rc.reference_test_configuration;
                    if (c == 1 || c == 2 || c == 5)
                        engine.updateRobotState(q);  // query-only 的更新不计时。
                    auto start = std::chrono::steady_clock::now();
                    if (c == 0 || c == 3 || c == 4) engine.updateRobotState(q);
                    if (c == 1 || c == 3 || c == 4)
                        checksum += engine.queryMinimumSelfDistance().distance_m;
                    if (c == 2 || c == 4)
                        checksum += engine.queryMinimumEnvironmentDistance().distance_m;
                    if (c == 5) {
                        const auto active = engine.queryActiveDistances(.10);
                        checksum += static_cast<double>(active.size());
                        if (n >= 1000) {
                            active_total += active.size();
                            active_max = std::max(active_max, active.size());
                        }
                    }
                    const auto stop = std::chrono::steady_clock::now();
                    if (n >= 1000)
                        times[n - 1000] =
                            std::chrono::duration<double, std::milli>(stop - start).count();
                }
                double sum = 0;
                for (double x : times) sum += x;
                std::sort(times.begin(), times.end());
                auto percentile = [&](double p) {
                    return times[static_cast<std::size_t>(std::ceil(p * times.size())) - 1];
                };
                std::cout << cases[c] << " average=" << sum / times.size()
                          << " p50=" << percentile(.5) << " p95=" << percentile(.95)
                          << " p99=" << percentile(.99) << " max=" << times.back() << '\n';
                if (c == 5)
                    std::cout << "active_pair_count_average="
                              << static_cast<double>(active_total) / 10000 << " max=" << active_max
                              << '\n';
            }
        }
        std::cout << "Checksum=" << checksum << "\nNo hard-real-time guarantee.\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
