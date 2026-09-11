/**
 * @file fr3_safety_scenarios.hpp
 * @brief 离线测试、演示、基准共享的确定性场景搜索；不进入在线循环。
 * @details Phase 4 局部速度安全层；空间量使用 world/m，关节使用 rad/rad/s，计时 ms。
 * 不执行轨迹积分或机器人控制，不承诺硬实时。
 */
#pragma once
#include <algorithm>
#include <iostream>
#include <random>

#include "arm_avoidance/collision/collision_engine.hpp"
#include "arm_avoidance/config/config_loader.hpp"
#include "arm_avoidance/model/pinocchio_robot_model.hpp"
#include "arm_avoidance/safety/cbf_constraint_builder.hpp"
#include "arm_avoidance/safety/distance_constraint_builder.hpp"
#include "arm_avoidance/safety/safety_filter.hpp"
#include "arm_avoidance/safety/safety_qp_builder.hpp"
namespace phase4_support {
using namespace arm_avoidance;
/** @brief NDEBUG 下仍有效的验收断言。 */
inline void require(bool v, const std::string& s) {
    if (!v) throw std::runtime_error(s);
}
/** @brief 异常契约断言。 */
template <class E = std::invalid_argument, class F>
void rejects(F f) {
    bool caught = false;
    try {
        f();
    } catch (const E&) {
        caught = true;
    }
    require(caught, "Expected exception");
}
/** @brief 真实官方资产与 FCL/Pinocchio 的离线 fixture。 */
struct Fixture {
    RobotModelConfig rc;
    CollisionModelConfig cc;
    SafetyConfig sc;
    PinocchioRobotModel model;
    FclCollisionEngine engine;
    explicit Fixture(const std::filesystem::path& root) {
        const auto dir = root / "config/fr3";
        rc = ConfigLoader::loadRobotConfig(dir / "robot.yaml");
        cc = loadCollisionModelConfig(dir / "collision_model.yaml", dir / "collision_pairs.yaml");
        sc = ConfigLoader::loadSafetyConfig(dir / "safety.yaml");
        model.initialize(rc.urdf_path);
        engine.initialize(model, cc);
        engine.updateRobotState(rc.reference_test_configuration);
    }
};
/** @brief 真实机械限位内部固定 RNG 采样。 */
inline Eigen::VectorXd sample(const RobotModel& m, std::mt19937& rng) {
    Eigen::VectorXd q(m.nq());
    for (Eigen::Index j = 0; j < q.size(); ++j)
        q[j] = std::uniform_real_distribution<double>(m.positionLowerLimits()[j] + 1e-7,
                                                      m.positionUpperLimits()[j] - 1e-7)(rng);
    return q;
}
/** @brief 将实际 q 与 nominal 分开构造，actual dq 保持零。 */
inline SafetyInput input(const Eigen::VectorXd& q, const Eigen::VectorXd& nominal) {
    return {{0, q, Eigen::VectorXd::Zero(q.size())}, {nominal}};
}
/** @brief 单次搜索结果，后续计时只复用静态输入。 */
struct Scene {
    Eigen::VectorXd q;
    std::vector<Obstacle> obstacles;
    DistanceResult pair;
};
/** @brief 在参考姿态搜索球形环境，精确 .04 m 球球间隙、唯一最小 pair、1~5 激活。 */
inline Scene environmentScene(Fixture& f) {
    Scene s;
    s.q = f.rc.reference_test_configuration;
    f.engine.updateRobotState(s.q);
    std::mt19937 rng(20260911);
    std::normal_distribution<double> normal;
    for (auto p = f.cc.primitives.rbegin(); p != f.cc.primitives.rend(); ++p) {
        if (p->type != CollisionShapeType::SPHERE) continue;
        for (int attempt = 0; attempt < 1000; ++attempt) {
            Eigen::Vector3d dir(normal(rng), normal(rng), normal(rng));
            dir.normalize();
            Obstacle o;
            o.id = "phase4_static_sphere";
            o.size = {.015, 0, 0};
            o.position_world = f.engine.primitivePoseWorld(p->id).position_world +
                               dir * (p->radius_m + .015 + .04);
            f.engine.setObstacles({o});
            const auto d = f.engine.queryMinimumEnvironmentDistance();
            if (d.object_a != p->id || std::abs(d.distance_m - .04) > 1e-8 || !d.normal_valid)
                continue;
            const auto active = f.engine.queryActiveDistances(.10);
            if (active.empty() || active.size() > 5) continue;
            bool unique = true;
            for (const auto& other : active)
                if (other.object_a != d.object_a && other.distance_m < d.distance_m + 1e-4)
                    unique = false;
            const auto lin = DistanceConstraintBuilder{}.build(d, f.model, f.sc);
            if (!unique || !lin.valid || lin.gradient.norm() < .1) continue;
            s.obstacles = {o};
            s.pair = d;
            return s;
        }
    }
    throw std::runtime_error("No deterministic environment scene");
}
/** @brief 从固定序列搜索真实 self near 或穿透，不修改任何官方 enabled pair。 */
inline Scene selfScene(Fixture& f, bool penetration = false, bool many = false) {
    f.engine.clearObstacles();
    std::mt19937 rng(20260911);
    for (int attempt = 0; attempt < 20000; ++attempt) {
        auto q = sample(f.model, rng);
        f.engine.updateRobotState(q);
        const auto d = f.engine.queryMinimumSelfDistance();
        if (penetration && d.in_collision) return {q, {}, d};
        if (penetration || d.in_collision || d.distance_m < .025 || d.distance_m > .075) continue;
        const auto active = f.engine.queryActiveDistances(.10);
        if (many && active.size() < 10) continue;
        if (std::any_of(active.begin(), active.end(),
                        [](const auto& a) { return !a.normal_valid; }))
            continue;
        const auto lin = DistanceConstraintBuilder{}.build(d, f.model, f.sc);
        if (!lin.valid || lin.gradient.norm() < .1) continue;
        const auto bounds = jointVelocityBounds(f.model, q, f.sc);
        if (!bounds.valid || (bounds.lower.array() > 0).any() || (bounds.upper.array() < 0).any())
            continue;
        return {q, {}, d};
    }
    throw std::runtime_error("No deterministic self scene");
}
/** @brief 固定当前场景，再为最小 pair 构造违反 CBF 的 nominal；离线使用。 */
inline Eigen::VectorXd closingNominal(Fixture& f, const Scene& s) {
    f.engine.setObstacles(s.obstacles);
    f.engine.updateRobotState(s.q);
    const auto d = f.engine.queryObjectPairDistance(s.pair.object_a, s.pair.object_b);
    const auto l = DistanceConstraintBuilder{}.build(d, f.model, f.sc);
    return -l.gradient.transpose() *
           ((f.sc.cbf_alpha * std::max(0.0, l.h) + .1) / l.gradient.squaredNorm());
}
/** @brief 独立检查输出实际速度、全部 CBF 和 joint bounds。 */
inline void verifyAccepted(const SafetyOutput& o, const SafetyInput& in, const RobotModel& model,
                           const SafetyConfig& c) {
    require(o.status != SafetyStatus::STOP, "Unexpected STOP: " + o.diagnostics.reason);
    require(o.diagnostics.solver_success, "Solver success");
    const auto b = jointVelocityBounds(model, in.robot_state.q, c);
    require((o.dq_safe.array() >= b.lower.array() - 1e-5).all() &&
                (o.dq_safe.array() <= b.upper.array() + 1e-5).all(),
            "Hard joint bounds");
    for (const auto& row : o.diagnostics.cbf_constraints) {
        require(row.slack_mps >= 0, "Nonnegative slack");
        require((row.gradient * o.dq_safe)[0] + row.slack_mps >= row.lower_bound - 1e-5,
                "Every CBF must hold");
    }
}
/** @brief 仅供诊断展示的状态名。 */
inline const char* statusName(SafetyStatus s) {
    switch (s) {
        case SafetyStatus::SAFE:
            return "SAFE";
        case SafetyStatus::WARNING:
            return "WARNING";
        case SafetyStatus::CRITICAL:
            return "CRITICAL";
        case SafetyStatus::STOP:
            return "STOP";
    }
    return "UNKNOWN";
}
}  // namespace phase4_support
