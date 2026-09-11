/**
 * @file test_safety_filter.cpp
 * @brief 真实机器人端到端约束验收与依赖注入的 fail-safe 测试。
 * @details Phase 4 局部速度安全层；空间量使用 world/m，关节使用 rad/rad/s，计时 ms。
 * 不执行轨迹积分或机器人控制，不承诺硬实时。
 */
#include <iomanip>

#include "fr3_safety_scenarios.hpp"
using namespace phase4_support;
namespace {
/** @brief 测试专用故障求解器，生产接口不添加 debug 开关。 */
class FailedSolver final : public QpSolver {
    QpResult solve(const QpProblem&) override {
        QpResult r;
        r.status = "injected failure";
        return r;
    }
};
/** @brief 验证 filter 不会信任后端虚假的 success。 */
class LyingSolver final : public QpSolver {
    QpResult solve(const QpProblem& p) override {
        QpResult r;
        r.success = true;
        r.solution = Eigen::VectorXd::Constant(p.q.size(), 100);
        return r;
    }
};
/** @brief 只篡改证据有效位，其余操作委托真实 FCL。 */
class InvalidNormalEngine final : public CollisionEngine {
    FclCollisionEngine engine;

   public:
    void initialize(RobotModel& m, const CollisionModelConfig& c) override {
        engine.initialize(m, c);
    }
    bool ready() const noexcept override { return engine.ready(); }
    void updateRobotState(const Eigen::VectorXd& q) override { engine.updateRobotState(q); }
    void setObstacles(const std::vector<Obstacle>& o) override { engine.setObstacles(o); }
    void updateObstacle(const Obstacle& o) override { engine.updateObstacle(o); }
    bool removeObstacle(const std::string& id) override { return engine.removeObstacle(id); }
    void clearObstacles() override { engine.clearObstacles(); }
    DistanceResult queryMinimumSelfDistance() const override {
        return engine.queryMinimumSelfDistance();
    }
    DistanceResult queryMinimumEnvironmentDistance() const override {
        return engine.queryMinimumEnvironmentDistance();
    }
    DistanceResult queryMinimumDistance() const override { return engine.queryMinimumDistance(); }
    std::vector<DistanceResult> queryActiveDistances(double) const override {
        auto d = engine.queryMinimumSelfDistance();
        d.in_collision = true;
        d.distance_m = 0;
        d.penetration_depth_m = .01;
        d.normal_valid = false;
        d.nearest_points_valid = false;
        return {d};
    }
    DistanceResult queryObjectPairDistance(const std::string& a,
                                           const std::string& b) const override {
        return engine.queryObjectPairDistance(a, b);
    }
    Pose3d primitivePoseWorld(const std::string& id) const override {
        return engine.primitivePoseWorld(id);
    }
    std::size_t robotPrimitiveCount() const override { return engine.robotPrimitiveCount(); }
    std::size_t environmentPrimitiveCount() const override {
        return engine.environmentPrimitiveCount();
    }
};
void initializeInjected(SafetyFilter& filter, Fixture& f, std::unique_ptr<CollisionEngine> e,
                        std::unique_ptr<QpSolver> s, const SafetyConfig& c) {
    auto m = std::make_unique<PinocchioRobotModel>();
    m->initialize(f.rc.urdf_path);
    e->initialize(*m, f.cc);
    filter.initialize(std::move(m), std::move(e), std::move(s), c);
}
void stopped(const SafetyOutput& o, const std::string& name) {
    require(o.status == SafetyStatus::STOP && o.dq_safe.size() == 7 && o.dq_safe.isZero(0),
            name + " must STOP and zero");
    std::cout << name << " STOP reason=" << o.diagnostics.reason << "\n";
}
}  // namespace
/** @brief 所有断言验证实际输出或独立物理查询，不只检查实现内部标记。 */
int main(int argc, char** argv) {
    try {
        require(argc == 2, "root");
        Fixture f(argv[1]);
        SafetyFilter filter;
        filter.initialize((std::filesystem::path(argv[1]) / "config/fr3/safety.yaml").string());
        require(filter.ready(), "ready");
        std::cout << std::setprecision(12);
        auto in = input(f.rc.reference_test_configuration, Eigen::VectorXd::Constant(7, .1));
        auto out = filter.step(in);
        verifyAccepted(out, in, f.model, f.sc);
        require(out.status == SafetyStatus::SAFE &&
                    (out.dq_safe - in.nominal_command.dq_nominal).norm() < 1e-5,
                "reference SAFE unchanged");
        const auto env = environmentScene(f);
        filter.updateObstacles(env.obstacles);
        const Eigen::VectorXd nominal = closingNominal(f, env);
        in = input(env.q, nominal);
        out = filter.step(in);
        std::cout << "environment status=" << statusName(out.status)
                  << " reason=" << out.diagnostics.reason
                  << " iter=" << out.diagnostics.qp_iterations
                  << " residual=" << out.diagnostics.max_qp_violation << "\n";
        verifyAccepted(out, in, f.model, f.sc);
        require(out.status == SafetyStatus::WARNING && (out.dq_safe - nominal).norm() > .01,
                "environment changes violating nominal");
        // 用更严格容差的独立 solver 实例交叉检查最优目标；再用单约束解析投影给出下界。
        std::vector<CbfConstraint> rows;
        for (const auto& d : out.active_constraints)
            rows.push_back(CbfConstraintBuilder{}.build(
                DistanceConstraintBuilder{}.build(d, f.model, f.sc), f.sc));
        const auto p =
            buildSafetyQp(nominal, jointVelocityBounds(f.model, env.q, f.sc), rows, f.sc);
        SolverConfig strict = f.sc.solver;
        strict.max_iterations = 10000;
        strict.eps_abs = 1e-9;
        strict.eps_rel = 1e-9;
        OsqpEigenQpSolver oracle(strict);
        const auto optimum = oracle.solve(p);
        require(optimum.success, "strict QP reference");
        Eigen::VectorXd accepted(p.q.size());
        accepted.head(7) = out.dq_safe;
        for (std::size_t j = 0; j < rows.size(); ++j)
            accepted[7 + j] = out.diagnostics.cbf_constraints[j].slack_mps;
        auto objective = [&](const Eigen::VectorXd& x) { return .5 * x.dot(p.P * x) + p.q.dot(x); };
        const double objective_error = std::abs(objective(accepted) - objective(optimum.solution));
        require(objective_error < 1e-5, "minimum-change QP objective");
        std::cout << "environment active=" << rows.size() << " objective_error=" << objective_error
                  << " max_slack=" << out.diagnostics.max_cbf_slack_mps << "\n";
        const auto lin = DistanceConstraintBuilder{}.build(env.pair, f.model, f.sc);
        f.engine.updateRobotState(env.q + 1e-4 * out.dq_safe);
        const double actual = signedClearance(f.engine.queryObjectPairDistance(env.pair.object_a,
                                                                               env.pair.object_b)) -
                              f.sc.environment_safe_distance_m;
        const double predicted = lin.h + 1e-4 * (lin.gradient * out.dq_safe)[0];
        require(std::abs(actual - predicted) < 1e-7, "one-step physical FCL vs derivative");
        std::cout << "one-step actual_h=" << actual << " predicted_h=" << predicted
                  << " error=" << std::abs(actual - predicted) << "\n";
        f.engine.updateRobotState(env.q);
        Eigen::VectorXd away = .1 * lin.gradient.transpose();
        in = input(env.q, away);
        for (const auto& r : rows)
            require((r.gradient * away)[0] >= r.lower_bound, "away nominal satisfies every CBF");
        out = filter.step(in);
        verifyAccepted(out, in, f.model, f.sc);
        require((out.dq_safe - away).norm() < 1e-5, "safe away nominal unchanged");
        std::cout << "safe-away error=" << (out.dq_safe - away).norm() << "\n";
        // 同一几何快照 pose 更新及错误锁存。
        auto moved = env.obstacles;
        moved[0].position_world.x() += .001;
        filter.updateObstacles(moved);
        verifyAccepted(filter.step(input(env.q, Eigen::VectorXd::Zero(7))),
                       input(env.q, Eigen::VectorXd::Zero(7)), f.model, f.sc);
        auto bad = moved;
        bad[0].orientation_world.coeffs().setZero();
        rejects([&] { filter.updateObstacles(bad); });
        stopped(filter.step(in), "invalid obstacle snapshot");
        filter.updateObstacles(env.obstacles);
        const auto self = selfScene(f);
        filter.updateObstacles({});
        in = input(self.q, closingNominal(f, self));
        out = filter.step(in);
        std::cout << "self near status=" << statusName(out.status)
                  << " reason=" << out.diagnostics.reason
                  << " iter=" << out.diagnostics.qp_iterations
                  << " residual=" << out.diagnostics.max_qp_violation << "\n";
        verifyAccepted(out, in, f.model, f.sc);
        require((out.dq_safe - in.nominal_command.dq_nominal).norm() > .01,
                "self nominal modified");
        std::cout << "self active=" << out.active_constraints.size()
                  << " slack=" << out.diagnostics.max_cbf_slack_mps << "\n";
        const auto collision = selfScene(f, true);
        in = input(collision.q, Eigen::VectorXd::Zero(7));
        out = filter.step(in);
        require(out.status == SafetyStatus::CRITICAL || out.status == SafetyStatus::STOP,
                "penetration cannot be SAFE/WARNING");
        bool recovery = false;
        for (const auto& d : f.engine.queryActiveDistances(.1))
            if (d.in_collision && d.normal_valid) {
                const auto l = DistanceConstraintBuilder{}.build(d, f.model, f.sc);
                const auto r = CbfConstraintBuilder{}.build(l, f.sc);
                require(l.recovery_mode && r.lower_bound > 0,
                        "contact recovery positive separation requested");
                recovery = true;
            }
        require(recovery, "real penetration contact available");
        if (out.status == SafetyStatus::CRITICAL)
            verifyAccepted(out, in, f.model, f.sc);
        else
            stopped(out, "penetration");
        std::cout << "penetration status=" << statusName(out.status)
                  << " slack=" << out.diagnostics.max_cbf_slack_mps << "\n";
        for (int joint : {3, 5}) {
            auto q = f.rc.reference_test_configuration;
            Eigen::VectorXd vel = Eigen::VectorXd::Zero(7);
            q[joint] = joint == 3 ? f.model.positionUpperLimits()[joint] - .01
                                  : f.model.positionLowerLimits()[joint] + .01;
            vel[joint] = joint == 3 ? 1 : -1;
            in = input(q, vel);
            out = filter.step(in);
            // 完整真实几何可能在此姿态穿透；STOP 是合法抑制，但另用通用 QP 验证 damper
            // 的主动回退解。
            if (out.status != SafetyStatus::STOP)
                verifyAccepted(out, in, f.model, f.sc);
            else
                stopped(out, "joint limit collision scene");
            require(joint == 3 ? out.dq_safe[joint] <= 1e-5 : out.dq_safe[joint] >= -1e-5,
                    "filter rejects approaching mechanical limit");
            const auto bounds = jointVelocityBounds(f.model, q, f.sc);
            OsqpEigenQpSolver solver;
            const auto r = solver.solve(buildSafetyQp(vel, bounds, {}, f.sc));
            require(r.success, "isolated joint damper QP");
            require(joint == 3 ? r.solution[joint] <= -.2 + 1e-5 : r.solution[joint] >= .2 - 1e-5,
                    "active return inside safe boundary");
            std::cout << "joint=" << joint + 1 << " filter_status=" << statusName(out.status)
                      << " output=" << out.dq_safe[joint] << " isolated_qp=" << r.solution[joint]
                      << "\n";
        }
        in = input(f.rc.reference_test_configuration, Eigen::VectorXd::Ones(7));
        auto invalid = in;
        invalid.robot_state.q[0] = std::numeric_limits<double>::quiet_NaN();
        stopped(filter.step(invalid), "NaN q");
        invalid = in;
        invalid.robot_state.dq.resize(6);
        stopped(filter.step(invalid), "dq dimension");
        invalid = in;
        invalid.nominal_command.dq_nominal[0] = std::numeric_limits<double>::infinity();
        stopped(filter.step(invalid), "nominal inf");
        invalid = in;
        invalid.robot_state.q[3] = f.model.positionUpperLimits()[3] + .001;
        stopped(filter.step(invalid), "physical position limit");
        SafetyFilter injected;
        initializeInjected(injected, f, std::make_unique<InvalidNormalEngine>(),
                           std::make_unique<OsqpEigenQpSolver>(), f.sc);
        stopped(injected.step(in), "invalid normal");
        initializeInjected(injected, f, std::make_unique<FclCollisionEngine>(),
                           std::make_unique<FailedSolver>(), f.sc);
        stopped(injected.step(in), "QP failure");
        initializeInjected(injected, f, std::make_unique<FclCollisionEngine>(),
                           std::make_unique<LyingSolver>(), f.sc);
        stopped(injected.step(in), "QP invalid successful candidate");
        auto c = f.sc;
        c.joint_limit_margin_rad = 10;
        initializeInjected(injected, f, std::make_unique<FclCollisionEngine>(),
                           std::make_unique<OsqpEigenQpSolver>(), c);
        stopped(injected.step(in), "impossible joint bounds");
        // 降低 rho 与阈值仅用于覆盖 slack STOP，生产 YAML 保持指定初值。
        c = f.sc;
        c.slack_weight = 1;
        c.stop_slack_threshold_mps = 1e-8;
        initializeInjected(injected, f, std::make_unique<FclCollisionEngine>(),
                           std::make_unique<OsqpEigenQpSolver>(), c);
        injected.updateObstacles(env.obstacles);
        in = input(env.q, nominal);
        out = injected.step(in);
        stopped(out, "excess slack");
        require(out.diagnostics.max_cbf_slack_mps > c.stop_slack_threshold_mps,
                "slack triggered stop");
        std::cout << "SafetyFilter end-to-end and failure tests PASS\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << "\n";
        return 1;
    }
}
