/**
 * @file benchmark_fr3_safety_filter.cpp
 * @brief 按约束数量拆分各层与重建路径的真实计时。
 * @details Phase 4 局部速度安全层；空间量使用 world/m，关节使用 rad/rad/s，计时 ms。
 * 不执行轨迹积分或机器人控制，不承诺硬实时。
 */
#include <iomanip>
#include <numeric>

#include "arm_avoidance/common/timing.hpp"
#include "fr3_safety_scenarios.hpp"
using namespace phase4_support;
namespace {
constexpr int warmup = 1000, samples = 10000;
struct Stats {
    std::vector<double> values;
    void add(double v, int i) {
        if (i >= warmup) values.push_back(v);
    }
    void print(const std::string& name, const std::string& unit = "ms") {
        std::sort(values.begin(), values.end());
        auto p = [&](double quantile) {
            return values[static_cast<std::size_t>(quantile * (values.size() - 1))];
        };
        std::cout << name << " " << unit
                  << " avg=" << std::accumulate(values.begin(), values.end(), 0.0) / values.size()
                  << " p50=" << p(.5) << " p95=" << p(.95) << " p99=" << p(.99)
                  << " max=" << values.back() << "\n";
    }
};
void run(Fixture& f, const std::filesystem::path& root, const Scene& s, const std::string& name) {
    f.engine.setObstacles(s.obstacles);
    f.engine.updateRobotState(s.q);
    const auto active = f.engine.queryActiveDistances(.1);
    const Eigen::VectorXd nominal =
        active.empty() ? Eigen::VectorXd::Constant(7, .1) : closingNominal(f, s);
    std::vector<DistanceLinearization> linear;
    for (const auto& d : active)
        linear.push_back(DistanceConstraintBuilder{}.build(d, f.model, f.sc));
    std::vector<CbfConstraint> rows;
    for (const auto& d : linear) rows.push_back(CbfConstraintBuilder{}.build(d, f.sc));
    const auto bounds = jointVelocityBounds(f.model, s.q, f.sc);
    const auto qp = buildSafetyQp(nominal, bounds, rows, f.sc);
    // 每次目标 rebuild 前先求解另一维度的实际 QP；目标 setup/update 耗时单独统计。
    auto alternate_rows = rows;
    // 添加一条冗余可行的零梯度诊断行来触发变维；两种问题都保留全部真实 CBF。
    CbfConstraint redundant;
    redundant.gradient = Eigen::RowVectorXd::Zero(7);
    redundant.lower_bound = -1;
    alternate_rows.push_back(redundant);
    const auto alternate = buildSafetyQp(nominal, bounds, alternate_rows, f.sc);
    OsqpEigenQpSolver warm_solver(f.sc.solver), rebuild_solver(f.sc.solver);
    SafetyFilter filter;
    filter.initialize((root / "config/fr3/safety.yaml").string());
    filter.updateObstacles(s.obstacles);
    const auto in = input(s.q, nominal);
    Stats linear_time, cbf_time, build_time, warm_solve, warm_update, rebuild_setup, rebuild_solve,
        full, iterations, slack;
    int warm_fail = 0, rebuild_fail = 0, full_stop = 0;
    double checksum = 0;
    const auto cold = warm_solver.solve(qp);
    std::cout << "\nworkload=" << name << " constraints=" << rows.size() << " warmup=" << warmup
              << " samples=" << samples << " cold_status=" << cold.status
              << " cold_iterations=" << cold.iterations << "\n";
    for (int j = 0; j < warmup + samples; ++j) {
        Stopwatch timer;
        std::vector<DistanceLinearization> candidate;
        candidate.reserve(active.size());
        for (const auto& d : active)
            candidate.push_back(DistanceConstraintBuilder{}.build(d, f.model, f.sc));
        linear_time.add(timer.elapsedMilliseconds(), j);
        timer.reset();
        std::vector<CbfConstraint> cbf;
        cbf.reserve(candidate.size());
        for (const auto& d : candidate) cbf.push_back(CbfConstraintBuilder{}.build(d, f.sc));
        cbf_time.add(timer.elapsedMilliseconds(), j);
        timer.reset();
        const auto built = buildSafetyQp(nominal, bounds, cbf, f.sc);
        build_time.add(timer.elapsedMilliseconds(), j);
        checksum += built.P.sum();
        const auto w = warm_solver.solve(qp);
        warm_solve.add(w.solve_ms, j);
        warm_update.add(w.setup_update_ms, j);
        (void)rebuild_solver.solve(alternate);
        const auto b = rebuild_solver.solve(qp);
        require(b.rebuilt, "dimension-change benchmark must rebuild");
        rebuild_setup.add(b.setup_update_ms, j);
        rebuild_solve.add(b.solve_ms, j);
        timer.reset();
        const auto o = filter.step(in);
        full.add(timer.elapsedMilliseconds(), j);
        if (j >= warmup) {
            warm_fail += !w.success;
            rebuild_fail += !b.success;
            full_stop += o.status == SafetyStatus::STOP;
        }
        iterations.add(o.diagnostics.qp_iterations, j);
        slack.add(o.diagnostics.max_cbf_slack_mps, j);
        if (o.status != SafetyStatus::STOP) verifyAccepted(o, in, f.model, f.sc);
    }
    linear_time.print("distance_linearization");
    cbf_time.print("cbf_construction");
    build_time.print("qp_build");
    warm_solve.print("qp_warm_solve");
    warm_update.print("qp_same_dimension_update");
    rebuild_setup.print("qp_dimension_change_setup");
    rebuild_solve.print("qp_after_rebuild_solve");
    full.print("full_step");
    iterations.print("iterations_count", "count");
    slack.print("slack", "mps");
    std::cout << "warm_failures=" << warm_fail << " rebuild_failures=" << rebuild_fail
              << " full_STOP=" << full_stop << " checksum=" << checksum << "\n";
}
}  // namespace
/** @brief 场景搜索、YAML/URDF 加载全部在计时循环前完成；无隐藏约束删减。 */
int main(int argc, char** argv) {
    try {
        const std::filesystem::path root = argc > 1 ? argv[1] : ARM_AVOIDANCE_PROJECT_ROOT;
        Fixture f(root);
        std::cout << std::setprecision(9);
        const auto env = environmentScene(f);
        const auto many = selfScene(f, false, true);
        run(f, root, {f.rc.reference_test_configuration, {}, {}}, "zero");
        run(f, root, env, "one_to_five");
        run(f, root, many, "many");
        std::cout << "Fixed-state repeated inputs; no hard-real-time guarantee.\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << "\n";
        return 1;
    }
}
