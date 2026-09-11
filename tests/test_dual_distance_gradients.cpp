/**
 * @file test_dual_distance_gradients.cpp
 * @brief 20 个固化光滑跨臂 pair 的全 14 列 FCL 中心差分。
 * @details Phase 6 固定基座组合模型；统一 world/m、rad/rad/s，不涉及动力学或硬件。
 */
#include <yaml-cpp/yaml.h>

#include <iomanip>

#include "dual_fr3_support.hpp"
using namespace dual_support;
/** @brief 固定 sphere-sphere 光滑样本，无测试时搜索或按误差过滤。 */
int main(int argc, char** argv) {
    try {
        require(argc == 2, "root");
        Fixture f(argv[1]);
        const auto data = YAML::LoadFile(
            (std::filesystem::path(argv[1]) / "config/dual_fr3/gradient_samples.yaml").string());
        double maxerror = 0, sum = 0, column_sum = 0;
        std::size_t count = 0;
        constexpr double eps = 1e-7;
        for (const auto& item : data["samples"]) {
            auto vec = item["q"].as<std::vector<double>>();
            Eigen::VectorXd q = Eigen::Map<Eigen::VectorXd>(vec.data(), vec.size());
            const auto a = item["a"].as<std::string>(), b = item["b"].as<std::string>();
            f.engine.updateRobotState(q);
            const auto d = f.engine.queryObjectPairDistance(a, b);
            require(d.category == CollisionConstraintCategory::INTER_ARM && d.distance_m > .01 &&
                        d.distance_m < .1 && !d.in_collision,
                    "Smooth separated sample");
            const auto l = DistanceConstraintBuilder{}.build(d, *f.system.model, f.config);
            require(l.valid, "Gradient valid");
            double error = 0;
            for (Eigen::Index j = 0; j < f.system.model->nv(); ++j) {
                auto p = q, m = q;
                p[j] += eps;
                m[j] -= eps;
                f.engine.updateRobotState(p);
                double dp = f.engine.queryObjectPairDistance(a, b).distance_m;
                f.engine.updateRobotState(m);
                double dm = f.engine.queryObjectPairDistance(a, b).distance_m;
                const double column_error = std::abs((dp - dm) / (2 * eps) - l.gradient[j]);
                column_sum += column_error;
                error = std::max(error, column_error);
            }
            require(error < 1e-5, "Cross-arm FD failed");
            sum += error;
            maxerror = std::max(maxerror, error);
            ++count;
            // 用原始真实 FCL pair 核对两块符号：+JA^T n 分离，+JB^T n 靠近。
            f.engine.updateRobotState(q);
            const auto JA = f.system.model->pointJacobianWorld(
                d.owner_link_a,
                f.system.model->framePoseWorld(d.owner_link_a).orientation_world.conjugate() *
                    (d.nearest_point_a_world -
                     f.system.model->framePoseWorld(d.owner_link_a).position_world));
            const auto JB = f.system.model->pointJacobianWorld(
                d.owner_link_b,
                f.system.model->framePoseWorld(d.owner_link_b).orientation_world.conjugate() *
                    (d.nearest_point_b_world -
                     f.system.model->framePoseWorld(d.owner_link_b).position_world));
            Eigen::VectorXd away = JA.transpose() * d.normal_world,
                            closing = JB.transpose() * d.normal_world;
            require(away.norm() > 1e-4 && closing.norm() > 1e-4, "Both nonzero blocks");
            f.engine.updateRobotState(q + 1e-5 * away);
            require(f.engine.queryObjectPairDistance(a, b).distance_m > d.distance_m,
                    "Left separation FCL");
            f.engine.updateRobotState(q + 1e-5 * closing);
            require(f.engine.queryObjectPairDistance(a, b).distance_m < d.distance_m,
                    "Right closing FCL");
            f.engine.updateRobotState(q - 1e-5 * closing);
            require(f.engine.queryObjectPairDistance(a, b).distance_m > d.distance_m,
                    "Right separation FCL");
        }
        require(count >= 20, "20 samples");
        std::cout << std::setprecision(12) << "valid_samples=" << count << " epsilon=" << eps
                  << " max_error=" << maxerror
                  << " mean_column_error=" << column_sum / (count * f.system.model->nv())
                  << " mean_sample_max_error=" << sum / count << " block_signs_FCL=PASS\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
