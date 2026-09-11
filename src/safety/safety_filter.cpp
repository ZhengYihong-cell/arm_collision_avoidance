/**
 * @file safety_filter.cpp
 * @brief 组合距离梯度、CBF、限位与通用 QP 并执行 fail-safe。
 * @details Phase 4 局部速度安全层；空间量使用 world/m，关节使用 rad/rad/s，计时 ms。
 * 不执行轨迹积分或机器人控制，不承诺硬实时。
 */
#include "arm_avoidance/safety/safety_filter.hpp"

#include <algorithm>
#include <cmath>
#include <set>

#include "arm_avoidance/common/timing.hpp"
#include "arm_avoidance/config/config_loader.hpp"
#include "arm_avoidance/model/pinocchio_robot_model.hpp"
#include "arm_avoidance/safety/cbf_constraint_builder.hpp"
#include "arm_avoidance/safety/distance_constraint_builder.hpp"
#include "arm_avoidance/safety/safety_candidate_verifier.hpp"
#include "arm_avoidance/safety/safety_qp_builder.hpp"
namespace arm_avoidance {
struct SafetyFilter::Impl {
    std::unique_ptr<RobotModel> model;
    std::unique_ptr<CollisionEngine> collision;
    std::unique_ptr<QpSolver> solver;
    SafetyConfig config;
    DistanceConstraintBuilder distance_builder;
    CbfConstraintBuilder cbf_builder;
    std::vector<Obstacle> obstacles;
    bool obstacles_valid = true;
};
SafetyFilter::SafetyFilter() = default;
SafetyFilter::~SafetyFilter() = default;
bool SafetyFilter::ready() const noexcept { return static_cast<bool>(impl_); }
void SafetyFilter::initialize(const std::string& path) {
    const auto dir = std::filesystem::path(path).parent_path();
    const auto config = ConfigLoader::loadSafetyConfig(path);
    const auto rc = ConfigLoader::loadRobotConfig(dir / "robot.yaml");
    auto model = std::make_unique<PinocchioRobotModel>();
    model->initialize(rc.urdf_path);
    auto collision = std::make_unique<FclCollisionEngine>();
    collision->initialize(*model, loadCollisionModelConfig(dir / "collision_model.yaml",
                                                           dir / "collision_pairs.yaml"));
    initialize(std::move(model), std::move(collision),
               std::make_unique<OsqpEigenQpSolver>(config.solver), config);
}
void SafetyFilter::initialize(std::unique_ptr<RobotModel> model,
                              std::unique_ptr<CollisionEngine> collision,
                              std::unique_ptr<QpSolver> solver, const SafetyConfig& config) {
    config.validate();
    if (!model || !model->initialized() || !collision || !collision->ready() || !solver)
        throw std::invalid_argument("SafetyFilter requires initialized dependencies");
    // 每个活动关节必须只有一个 q/v 分量；nq==nv 本身不足以排除多自由度关节。
    if (model->nq() != model->nv() ||
        static_cast<Eigen::Index>(model->jointNames().size()) != model->nv())
        throw std::invalid_argument("Phase 4 requires scalar revolute/prismatic nq==nv model");
    auto p = std::make_unique<Impl>();
    p->model = std::move(model);
    p->collision = std::move(collision);
    p->solver = std::move(solver);
    p->config = config;
    impl_ = std::move(p);
}
void SafetyFilter::updateObstacles(const std::vector<Obstacle>& obstacles) {
    if (!impl_) throw std::logic_error("SafetyFilter not initialized");
    auto& i = *impl_;
    // 更新中异常可能留下部分 pose；锁存 invalid，直到一个完整快照更新成功。
    i.obstacles_valid = false;
    bool same = obstacles.size() == i.obstacles.size();
    std::set<std::string> ids;
    for (const auto& o : obstacles) {
        if (!ids.insert(o.id).second) throw std::invalid_argument("Duplicate obstacle ID");
        const auto it = std::find_if(i.obstacles.begin(), i.obstacles.end(),
                                     [&](const auto& old) { return old.id == o.id; });
        same = same && it != i.obstacles.end() && it->type == o.type && it->size == o.size;
    }
    if (same)
        for (const auto& o : obstacles) i.collision->updateObstacle(o);
    else
        i.collision->setObstacles(obstacles);
    i.obstacles = obstacles;
    i.obstacles_valid = true;
}
SafetyOutput SafetyFilter::step(const SafetyInput& input) {
    if (!impl_) throw std::logic_error("SafetyFilter not initialized");
    auto& i = *impl_;
    const auto n = i.model->nv();
    SafetyOutput out;
    out.status = SafetyStatus::STOP;
    out.dq_safe = Eigen::VectorXd::Zero(n);
    Stopwatch total, stage;
    const auto& q = input.robot_state.q;
    const auto& dq = input.robot_state.dq;
    const auto& nominal = input.nominal_command.dq_nominal;
    try {
        if (!i.obstacles_valid) throw std::invalid_argument("Incomplete obstacle update");
        if (q.size() != i.model->nq() || dq.size() != n || nominal.size() != n || !q.allFinite() ||
            !dq.allFinite() || !nominal.allFinite() || !std::isfinite(input.robot_state.stamp_s) ||
            !i.model->isWithinPositionLimits(q, 0))
            throw std::invalid_argument("Invalid robot state/nominal command");
        // actual dq 只做完整性检查；第一阶位置 CBF 不使用测量 dq 构造加速度约束。
        const auto bounds = jointVelocityBounds(*i.model, q, i.config);
        if (!bounds.valid) throw std::invalid_argument("Impossible joint-limit velocity bounds");
        stage.reset();
        i.collision->updateRobotState(q);
        out.timing.fk_ms = stage.elapsedMilliseconds();
        stage.reset();
        out.active_constraints = i.collision->queryActiveDistances(i.config.activation_distance_m);
        out.minimum_distance_m = i.collision->queryMinimumDistance().distance_m;
        out.timing.collision_ms = stage.elapsedMilliseconds();
        std::vector<DistanceLinearization> linear;
        linear.reserve(out.active_constraints.size());
        stage.reset();
        for (const auto& d : out.active_constraints) {
            linear.push_back(i.distance_builder.build(d, *i.model, i.config));
            if (!linear.back().valid)
                throw std::invalid_argument("Invalid normal/distance linearization: " + d.object_a +
                                            " / " + d.object_b);
        }
        out.timing.jacobian_ms = stage.elapsedMilliseconds();
        stage.reset();
        std::vector<CbfConstraint> cbf;
        cbf.reserve(linear.size());
        bool recovery = false;
        for (const auto& d : linear) {
            cbf.push_back(i.cbf_builder.build(d, i.config));
            recovery = recovery || d.recovery_mode;
            out.diagnostics.cbf_constraints.push_back(
                {d.gradient, cbf.back().lower_bound, d.h, d.safe_distance_m, 0, d.recovery_mode});
        }
        out.diagnostics.cbf_build_ms = stage.elapsedMilliseconds();
        stage.reset();
        const auto problem = buildSafetyQp(nominal, bounds, cbf, i.config);
        out.diagnostics.qp_build_ms = stage.elapsedMilliseconds();
        stage.reset();
        auto result = i.solver->solve(problem);
        auto& diag = out.diagnostics;
        diag.primary_ms = stage.elapsedMilliseconds();
        diag.primary_solver_status = result.status;
        diag.primary_iterations = result.iterations;
        diag.qp_rebuilt = result.rebuilt;
        diag.primary_primal_residual = result.primal_residual;
        diag.primary_dual_residual = result.dual_residual;
        const auto m = static_cast<Eigen::Index>(cbf.size());
        const auto verify = [&](const QpResult& candidate) {
            if (!candidate.has_candidate || candidate.solution.size() != problem.q.size())
                return CandidateVerification{};
            const Eigen::VectorXd slacks = i.config.use_slack
                                               ? Eigen::VectorXd(candidate.solution.tail(m))
                                               : Eigen::VectorXd{};
            return verifySafetyCandidate(candidate.solution.head(n), slacks, cbf, bounds, i.config);
        };
        const auto eligible = [](const QpResult& candidate) {
            return candidate.solver_status == QpSolverStatus::SOLVED ||
                   candidate.solver_status == QpSolverStatus::SOLVED_INACCURATE ||
                   candidate.solver_status == QpSolverStatus::MAX_ITERATIONS;
        };
        diag.verification = verify(result);
        diag.primary_verification = diag.verification;
        const bool numerical = result.solver_status == QpSolverStatus::SOLVED_INACCURATE ||
                               result.solver_status == QpSolverStatus::MAX_ITERATIONS;
        if (!diag.verification.accepted && numerical && i.config.solver.robust_retry) {
            diag.retry_used = true;
            Stopwatch retry;
            result = i.solver->solveCold(problem, i.config.solver.retry_max_iterations);
            diag.retry_ms = retry.elapsedMilliseconds();
            diag.retry_solver_status = result.status;
            diag.retry_iterations = result.iterations;
            diag.retry_primal_residual = result.primal_residual;
            diag.retry_dual_residual = result.dual_residual;
            diag.verification = verify(result);
        }
        out.timing.qp_ms = stage.elapsedMilliseconds();
        diag.candidate_verified = diag.verification.accepted;
        diag.solver_success = eligible(result) && diag.candidate_verified;
        diag.solution_quality = result.solver_status == QpSolverStatus::INFEASIBLE
                                    ? QpSolutionQuality::INFEASIBLE
                                    : (result.solver_status == QpSolverStatus::NO_SOLUTION
                                           ? QpSolutionQuality::NO_SOLUTION
                                           : QpSolutionQuality::NUMERICAL_FAILURE);
        diag.qp_iterations = result.iterations;
        // 重建计数保留主求解语义；retry 的冷启动另由 retry_used 记录。
        diag.qp_setup_update_ms = result.setup_update_ms;
        diag.qp_solve_ms = result.solve_ms;
        diag.max_qp_violation = qpMaxViolation(problem, result.solution);
        diag.qp_status = result.status;
        diag.qp_candidate_available = result.has_candidate &&
                                      result.solution.size() == problem.q.size() &&
                                      result.solution.allFinite();
        if (diag.qp_candidate_available)
            for (Eigen::Index k = 0; k < m; ++k) {
                const double slack = i.config.use_slack ? result.solution[n + k] : 0;
                // 仅旧诊断显示投影至零；接受门使用上方未投影的原始 slack。
                diag.cbf_constraints[k].slack_mps = std::max(0.0, slack);
                diag.max_cbf_slack_mps = std::max(diag.max_cbf_slack_mps, std::max(0.0, slack));
            }
        if (!diag.solver_success)
            throw std::runtime_error("QP candidate rejected/status=" + result.status);
        const bool optimal = result.solver_status == QpSolverStatus::SOLVED;
        diag.solution_quality =
            optimal ? QpSolutionQuality::OPTIMAL : QpSolutionQuality::FEASIBLE_SUBOPTIMAL;
        diag.accepted_from = diag.retry_used
                                 ? (optimal ? QpAcceptedFrom::RETRY_OPTIMAL
                                            : QpAcceptedFrom::RETRY_VERIFIED_SUBOPTIMAL)
                                 : (optimal ? QpAcceptedFrom::PRIMARY_OPTIMAL
                                            : QpAcceptedFrom::PRIMARY_VERIFIED_SUBOPTIMAL);
        out.dq_safe = result.solution.head(n);
        out.status = cbf.empty() ? SafetyStatus::SAFE
                                 : (recovery ? SafetyStatus::CRITICAL : SafetyStatus::WARNING);
        diag.reason = optimal ? "accepted optimal / " + result.status
                              : "accepted feasible suboptimal / " + result.status;
    } catch (const std::exception& e) {
        out.status = SafetyStatus::STOP;
        out.dq_safe.setZero();
        out.diagnostics.reason = e.what();
    }
    if (nominal.size() == n && nominal.allFinite())
        out.diagnostics.nominal_safe_velocity_error_norm = (out.dq_safe - nominal).norm();
    out.timing.total_ms = total.elapsedMilliseconds();
    return out;
}
}  // namespace arm_avoidance
