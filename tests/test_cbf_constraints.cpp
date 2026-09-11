/**
 * @file test_cbf_constraints.cpp
 * @brief CBF 符号、配置拒绝与穿透线性化契约。
 * @details Phase 4 局部速度安全层；空间量使用 world/m，关节使用 rad/rad/s，计时 ms。
 * 不执行轨迹积分或机器人控制，不承诺硬实时。
 */
#include <fstream>

#include "fr3_safety_scenarios.hpp"
using namespace phase4_support;
/** @brief 不依赖求解器的代数验收。 */
int main(int argc, char** argv) {
    try {
        require(argc == 2, "root");
        Fixture f(argv[1]);
        DistanceLinearization d;
        d.gradient = Eigen::RowVectorXd::Ones(7);
        d.valid = true;
        d.h = .02;
        require(std::abs(CbfConstraintBuilder{}.build(d, f.sc).lower_bound + .1) < 1e-14,
                "h .02 -> -.1");
        d.h = -.01;
        require(std::abs(CbfConstraintBuilder{}.build(d, f.sc).lower_bound - .05) < 1e-14,
                "h -.01 -> +.05");
        d.valid = false;
        rejects([&] { CbfConstraintBuilder{}.build(d, f.sc); });
        DistanceResult p;
        p.in_collision = true;
        p.penetration_depth_m = .01;
        p.distance_m = 0;
        require(signedClearance(p) == -.01, "negative penetration");
        auto c = f.sc;
        c.cbf_alpha = 0;
        rejects([&] { c.validate(); });
        c = f.sc;
        c.activation_distance_m = .02;
        rejects([&] { c.validate(); });
        c = f.sc;
        c.joint_limit_margin_rad = -1;
        rejects([&] { c.validate(); });
        c = f.sc;
        c.slack_weight = 0;
        rejects([&] { c.validate(); });
        c = f.sc;
        c.environment_safe_distance_m = std::numeric_limits<double>::quiet_NaN();
        rejects([&] { c.validate(); });
        c = f.sc;
        c.solver.eps_rel = 0;
        rejects([&] { c.validate(); });
        c = f.sc;
        c.solver.max_iterations = 0;
        rejects([&] { c.validate(); });
        c = f.sc;
        c.joint_limit_margin_rad = 10;
        require(!jointVelocityBounds(f.model, f.rc.reference_test_configuration, c).valid,
                "impossible bounds");
        for (int j : {3, 5}) {
            auto q = f.rc.reference_test_configuration;
            q[j] = j == 3 ? f.model.positionUpperLimits()[j] - .01
                          : f.model.positionLowerLimits()[j] + .01;
            const auto b = jointVelocityBounds(f.model, q, f.sc);
            require(b.valid, "joint damper valid");
            require(j == 3 ? b.upper[j] < 0 : b.lower[j] > 0,
                    "outside safe margin requires return velocity");
            std::cout << "joint=" << j + 1 << " lower=" << b.lower[j] << " upper=" << b.upper[j]
                      << "\n";
        }
        std::cout << "CBF algebra/configuration/joint-bound tests PASS\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << "\n";
        return 1;
    }
}
