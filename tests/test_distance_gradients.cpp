/**
 * @file test_distance_gradients.cpp
 * @brief 真实 FCL exact-pair 与 Pinocchio 距离梯度七列中心差分。
 * @details Phase 4 局部速度安全层；空间量使用 world/m，关节使用 rad/rad/s，计时 ms。
 * 不执行轨迹积分或机器人控制，不承诺硬实时。
 */
#include <iomanip>

#include "fr3_safety_scenarios.hpp"
using namespace phase4_support;
namespace {
Eigen::RowVectorXd fd(Fixture& f, const Eigen::VectorXd& q, const DistanceResult& pair) {
    Eigen::RowVectorXd result(f.model.nv());
    for (Eigen::Index j = 0; j < q.size(); ++j) {
        Eigen::VectorXd a = q, b = q;
        a[j] += 1e-7;
        b[j] -= 1e-7;
        f.engine.updateRobotState(a);
        const auto plus = f.engine.queryObjectPairDistance(pair.object_a, pair.object_b);
        f.engine.updateRobotState(b);
        const auto minus = f.engine.queryObjectPairDistance(pair.object_a, pair.object_b);
        require(
            !plus.in_collision && !minus.in_collision && plus.normal_valid && minus.normal_valid,
            "FD remains separated exact pair");
        result[j] = (plus.distance_m - minus.distance_m) / 2e-7;
    }
    f.engine.updateRobotState(q);
    return result;
}
}  // namespace
/** @brief 固定球球光滑族覆盖至少 20 个随机 q/pair；不靠放大容差排除失败。 */
int main(int argc, char** argv) {
    try {
        require(argc == 2, "root argument");
        Fixture f(argv[1]);
        std::cout << std::setprecision(12);
        std::mt19937 rng(20260911);
        CollisionPairFilter filter(f.cc.disabled_pairs);
        int count = 0;
        double sum = 0, maxerr = 0;
        for (int attempt = 0; attempt < 10000 && count < 20; ++attempt) {
            const int before_count = count;
            const auto q = sample(f.model, rng);
            f.engine.updateRobotState(q);
            for (std::size_t i = 0; i < f.cc.primitives.size() && count == before_count; ++i)
                for (std::size_t j = i + 1; j < f.cc.primitives.size() && count == before_count;
                     ++j) {
                    const auto& a = f.cc.primitives[i];
                    const auto& b = f.cc.primitives[j];
                    // 球球在分离且中心不重合时有唯一光滑最近点；此选择在计算误差前完成。
                    if (a.type != CollisionShapeType::SPHERE ||
                        b.type != CollisionShapeType::SPHERE ||
                        !filter.allows(a.owner_link, b.owner_link))
                        continue;
                    const auto d = f.engine.queryObjectPairDistance(a.id, b.id);
                    if (d.in_collision || d.distance_m <= .01 || d.distance_m >= .10) continue;
                    const auto l = DistanceConstraintBuilder{}.build(d, f.model, f.sc);
                    require(l.valid, "self linearization valid");
                    const Eigen::RowVectorXd error = (l.gradient - fd(f, q, d)).cwiseAbs();
                    require(error.maxCoeff() < 1e-5, "smooth sphere self FD failure");
                    if (count == 0) {
                        const Eigen::VectorXd direction = l.gradient.transpose();
                        require(direction.squaredNorm() > 1e-8, "self direction nonzero");
                        f.engine.updateRobotState(q + 1e-5 * direction);
                        const double separated =
                            f.engine.queryObjectPairDistance(a.id, b.id).distance_m;
                        f.engine.updateRobotState(q - 1e-5 * direction);
                        const double closing =
                            f.engine.queryObjectPairDistance(a.id, b.id).distance_m;
                        require(separated > d.distance_m && closing < d.distance_m,
                                "self physical signs");
                        std::cout << "self physical separation_delta=" << separated - d.distance_m
                                  << " closing_delta=" << closing - d.distance_m << " PASS\n";
                        f.engine.updateRobotState(q);
                    }
                    sum += error.sum();
                    maxerr = std::max(maxerr, error.maxCoeff());
                    ++count;
                    std::cout << "self sample=" << count << " pair=" << a.id << "/" << b.id
                              << " d=" << d.distance_m << " max_abs=" << error.maxCoeff() << "\n";
                }
        }
        require(count == 20, "20 smooth self samples");
        std::cout << "self count=" << count << " max=" << maxerr
                  << " mean_all_140_columns=" << sum / (20 * 7)
                  << " witness_switch=0 (a priori separated sphere family)\n";
        const auto s = environmentScene(f);
        const auto l = DistanceConstraintBuilder{}.build(s.pair, f.model, f.sc);
        const Eigen::RowVectorXd error = (l.gradient - fd(f, s.q, s.pair)).cwiseAbs();
        require(error.maxCoeff() < 1e-5, "environment FD all columns");
        std::cout << "environment pair=" << s.pair.object_a << "/" << s.pair.object_b
                  << " d=" << s.pair.distance_m << "\nper_joint_abs=" << error
                  << " max=" << error.maxCoeff() << "\n";
        const auto reversed = f.engine.queryObjectPairDistance(s.pair.object_b, s.pair.object_a);
        require(!reversed.object_a_is_robot && reversed.object_b_is_robot, "swapped metadata");
        const auto reverse_l = DistanceConstraintBuilder{}.build(reversed, f.model, f.sc);
        require(reverse_l.valid && (reverse_l.gradient - l.gradient).norm() < 1e-10,
                "endpoint order invariant gradient");
        require((reverse_l.gradient - fd(f, s.q, reversed)).cwiseAbs().maxCoeff() < 1e-5,
                "swapped FD");
        const Eigen::VectorXd sep = l.gradient.transpose();
        require((l.gradient * sep)[0] > 0, "positive separation derivative");
        f.engine.updateRobotState(s.q + 1e-5 * sep);
        const double up =
            f.engine.queryObjectPairDistance(s.pair.object_a, s.pair.object_b).distance_m;
        f.engine.updateRobotState(s.q - 1e-5 * sep);
        const double down =
            f.engine.queryObjectPairDistance(s.pair.object_a, s.pair.object_b).distance_m;
        require(up > s.pair.distance_m && down < s.pair.distance_m, "physical distance signs");
        std::cout << "physical separation delta=" << up - s.pair.distance_m
                  << " closing delta=" << down - s.pair.distance_m << " PASS\n";
        rejects([&] { f.engine.queryObjectPairDistance("bad", "bad"); });
        rejects(
            [&] { f.engine.queryObjectPairDistance("link0_sc_sphere_1", "link1_sc_sphere_1"); });
        rejects([&] { f.engine.queryObjectPairDistance(s.pair.object_a, s.pair.object_a); });
        std::cout << "Distance gradient acceptance PASS\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << "\n";
        return 1;
    }
}
