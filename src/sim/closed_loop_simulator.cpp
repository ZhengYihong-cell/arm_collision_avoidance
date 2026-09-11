/**
 * @file closed_loop_simulator.cpp
 * @brief Euler 步后真实 FCL 复核和严格 STOP 终止。
 * @details Phase 5 离线运动学仿真；world/m、rad/rad/s、s/ms；不涉及动力学或硬件。
 */
#include "arm_avoidance_sim/closed_loop_simulator.hpp"

#include <algorithm>
#include <cmath>

#include "arm_avoidance/collision/collision_engine.hpp"
#include "arm_avoidance/common/timing.hpp"
#include "arm_avoidance/config/config_loader.hpp"
#include "arm_avoidance/model/pinocchio_robot_model.hpp"
#include "arm_avoidance/safety/distance_linearization.hpp"
#include "arm_avoidance_sim/joint_space_attractor.hpp"
namespace arm_avoidance_sim {
using namespace arm_avoidance;
namespace {
ClearanceSnapshot snapshot(FclCollisionEngine& collision, PinocchioRobotModel& model,
                           const Eigen::VectorXd& q, const SafetyConfig& config,
                           const std::string& tip) {
    collision.updateRobotState(q);
    ClearanceSnapshot s;
    const auto self = collision.queryMinimumSelfDistance(),
               env = collision.queryMinimumEnvironmentDistance();
    s.self_m = signedClearance(self);
    s.environment_m = signedClearance(env);
    s.self_collision = self.in_collision;
    s.environment_collision = env.in_collision;
    // Phase 3 minimum 的非负零距离可早停；穿透时须枚举全部接触才能取最深 signed clearance。
    if (s.self_collision || s.environment_collision)
        for (const auto& d : collision.queryActiveDistances(0)) {
            if (d.is_self_collision)
                s.self_m = std::min(s.self_m, signedClearance(d));
            else
                s.environment_m = std::min(s.environment_m, signedClearance(d));
            s.penetration_depth_m = std::max(s.penetration_depth_m, d.penetration_depth_m);
        }
    s.self_h_m = s.self_m - config.self_safe_distance_m;
    s.environment_h_m = s.environment_m - config.environment_safe_distance_m;
    s.tip_position_world = model.framePoseWorld(tip).position_world;
    return s;
}
void accumulate(SimulationResult& r, const ClearanceSnapshot& s, double time) {
    r.min_self_clearance_m = std::min(r.min_self_clearance_m, s.self_m);
    r.min_environment_clearance_m = std::min(r.min_environment_clearance_m, s.environment_m);
    r.min_self_h_m = std::min(r.min_self_h_m, s.self_h_m);
    r.min_environment_h_m = std::min(r.min_environment_h_m, s.environment_h_m);
    r.self_collision_states += s.self_collision;
    r.environment_collision_states += s.environment_collision;
    r.penetration_states += s.penetration_depth_m > 0;
    r.max_penetration_depth_m = std::max(r.max_penetration_depth_m, s.penetration_depth_m);
    if (s.self_h_m < 0 || s.environment_h_m < 0)
        r.first_violation_time_s = std::min(r.first_violation_time_s, time);
    if (s.self_h_m < -1e-4 || s.environment_h_m < -1e-4) ++r.margin_violation_states;
    if (s.penetration_depth_m > 0)
        r.first_penetration_time_s = std::min(r.first_penetration_time_s, time);
}
}  // namespace
ClosedLoopSimulator::ClosedLoopSimulator(std::filesystem::path root) : root_(std::move(root)) {}
SimulationResult ClosedLoopSimulator::run(const SimulationScenario& scenario, bool filtered,
                                          const SafetyStep& injected) const {
    scenario.config.validate();
    const auto dir = root_ / "config/fr3";
    const auto rc = ConfigLoader::loadRobotConfig(dir / "robot.yaml");
    const auto sc = ConfigLoader::loadSafetyConfig(dir / "safety.yaml");
    PinocchioRobotModel model;
    model.initialize(rc.urdf_path);
    if (model.nq() != model.nv() ||
        static_cast<Eigen::Index>(model.jointNames().size()) != model.nv())
        throw std::invalid_argument("Simulation requires scalar nq==nv joints");
    SimulationResult result;
    result.filtered = filtered;
    result.final_q = scenario.q_start;
    const auto n = model.nv();
    if (scenario.q_start.size() != n || scenario.q_goal.size() != n ||
        !scenario.q_start.allFinite() || !scenario.q_goal.allFinite() ||
        !model.isWithinPositionLimits(scenario.q_start, 0)) {
        result.termination = SimulationTermination::INVALID_STATE;
        result.reason = "Invalid initial q/goal";
        return result;
    }
    JointSpaceAttractor controller(scenario.controller_gain, model.velocityLimits());
    FclCollisionEngine collision;
    collision.initialize(model, loadCollisionModelConfig(dir / "collision_model.yaml",
                                                         dir / "collision_pairs.yaml"));
    collision.setObstacles(scenario.obstacles);
    SafetyFilter filter;
    if (filtered && !injected) {
        filter.initialize((dir / "safety.yaml").string());
        filter.updateObstacles(scenario.obstacles);
    }
    Eigen::VectorXd q = scenario.q_start, dq_actual = Eigen::VectorXd::Zero(n);
    auto current = snapshot(collision, model, q, sc, rc.tip_frame);
    accumulate(result, current, 0);
    double still_time = 0;
    std::size_t previous_count = 0;
    bool have_previous = false;
    const auto& c = scenario.config;
    const auto steps = static_cast<std::size_t>(std::floor(c.max_time_s / c.dt_s + 1e-9));
    result.steps.reserve(steps);
    if (filtered && current.penetration_depth_m > 0) {
        result.termination = SimulationTermination::SAFETY_STOP;
        result.reason = "Initial penetration";
    } else
        for (std::size_t k = 0; k < steps; ++k) {
            Stopwatch timer;
            SimulationStepLog log;
            log.step = k;
            log.time_s = k * c.dt_s;
            log.q = q;
            log.q_next = q;
            log.dq_actual = dq_actual;
            log.filter_enabled = filtered;
            if (!q.allFinite() || !model.isWithinPositionLimits(q, 0)) {
                result.termination = SimulationTermination::INVALID_STATE;
                result.reason = "Invalid current q";
                break;
            }
            const RobotState state{log.time_s, q, dq_actual};
            const auto nominal = controller.compute(state, scenario.q_goal);
            log.dq_nominal = nominal.dq_nominal;
            if (filtered) {
                Stopwatch safety_time;
                const auto output =
                    injected ? injected({state, nominal}) : filter.step({state, nominal});
                log.safety_filter_time_ms = safety_time.elapsedMilliseconds();
                log.numerical.primary_solver_status = output.diagnostics.primary_solver_status;
                log.numerical.retry_solver_status = output.diagnostics.retry_solver_status;
                log.numerical.primary_iterations = output.diagnostics.primary_iterations;
                log.numerical.retry_iterations = output.diagnostics.retry_iterations;
                log.numerical.retry_used = output.diagnostics.retry_used;
                log.numerical.candidate_verified = output.diagnostics.candidate_verified;
                log.numerical.solution_quality = output.diagnostics.solution_quality;
                log.numerical.accepted_from = output.diagnostics.accepted_from;
                log.numerical.primary_verification = output.diagnostics.primary_verification;
                log.numerical.verification = output.diagnostics.verification;
                log.numerical.primary_ms = output.diagnostics.primary_ms;
                log.numerical.retry_ms = output.diagnostics.retry_ms;
                log.numerical.primary_primal_residual = output.diagnostics.primary_primal_residual;
                log.numerical.primary_dual_residual = output.diagnostics.primary_dual_residual;
                log.numerical.retry_primal_residual = output.diagnostics.retry_primal_residual;
                log.numerical.retry_dual_residual = output.diagnostics.retry_dual_residual;
                log.dq_safe = output.dq_safe;
                log.safety_status = output.status;
                log.active_constraint_count = output.active_constraints.size();
                log.solver_success = output.diagnostics.solver_success;
                log.qp_iterations = output.diagnostics.qp_iterations;
                log.qp_rebuilt = output.diagnostics.qp_rebuilt;
                log.max_slack_mps = output.diagnostics.max_cbf_slack_mps;
                log.reason = output.diagnostics.reason;
                if (have_previous && previous_count != log.active_constraint_count)
                    ++result.dimension_changes;
                previous_count = log.active_constraint_count;
                have_previous = true;
                if (!output.diagnostics.qp_status.empty()) {
                    result.rebuild_count += log.qp_rebuilt;
                    result.same_dimension_updates += !log.qp_rebuilt;
                }
            } else {
                log.dq_safe = nominal.dq_nominal;
                log.reason = "unfiltered baseline (no QP)";
                log.active_constraint_count =
                    collision.queryActiveDistances(sc.activation_distance_m).size();
            }
            const bool valid_velocity = log.dq_safe.size() == n && log.dq_safe.allFinite();
            if (valid_velocity) log.intervention_norm_rad_s = (log.dq_safe - log.dq_nominal).norm();
            result.intervention_steps += log.intervention_norm_rad_s > 1e-5;
            result.max_intervention_rad_s =
                std::max(result.max_intervention_rad_s, log.intervention_norm_rad_s);
            result.mean_intervention_rad_s += log.intervention_norm_rad_s;
            result.max_slack_mps = std::max(result.max_slack_mps, log.max_slack_mps);
            bool terminate = false;
            if (filtered && log.safety_status == SafetyStatus::STOP) {
                result.termination = SimulationTermination::SAFETY_STOP;
                result.reason = log.reason;
                terminate = true;
            } else if (!valid_velocity) {
                result.termination = SimulationTermination::INVALID_STATE;
                result.reason = "Invalid returned velocity";
                terminate = true;
            } else {
                // 唯一积分操作：不改 dq_safe，不 clamp q。物理限位错误显式失败。
                log.q_next = q + c.dt_s * log.dq_safe;
                if (!log.q_next.allFinite() || !model.isWithinPositionLimits(log.q_next, 0)) {
                    ++result.physical_limit_violations;
                    result.termination = SimulationTermination::INVALID_STATE;
                    result.reason = "Euler result violates physical joint limits; not clamped";
                    terminate = true;
                } else {
                    const auto next = snapshot(collision, model, log.q_next, sc, rc.tip_frame);
                    result.joint_path_length_rad += (log.q_next - q).norm();
                    result.tip_path_length_m +=
                        (next.tip_position_world - current.tip_position_world).norm();
                    q = log.q_next;
                    dq_actual = log.dq_safe;
                    current = next;
                    log.integrated = true;
                    result.time_s = (k + 1) * c.dt_s;
                    accumulate(result, current, result.time_s);
                    if (filtered && current.penetration_depth_m > 0) {
                        result.termination = SimulationTermination::SAFETY_STOP;
                        result.reason = "Post-Euler FCL penetration; history retained";
                        terminate = true;
                    }
                }
            }
            log.post = current;
            log.goal_error_inf_rad = (scenario.q_goal - q).lpNorm<Eigen::Infinity>();
            if (!terminate) {
                const double speed = log.dq_safe.lpNorm<Eigen::Infinity>();
                if (log.goal_error_inf_rad < c.goal_tolerance_rad &&
                    speed < c.goal_velocity_threshold_rad_s) {
                    result.termination = SimulationTermination::GOAL_REACHED;
                    result.goal_reaching_time_s = result.time_s;
                    result.reason = "Goal and velocity tolerance";
                    terminate = true;
                } else {
                    if (speed < c.stall_velocity_threshold_rad_s &&
                        log.goal_error_inf_rad >= c.goal_tolerance_rad)
                        still_time += c.dt_s;
                    else
                        still_time = 0;
                    if (still_time + 1e-12 >= c.stall_time_s) {
                        // 停滞状态描述当前位置已回到安全 margin；历史违反仍完整留在摘要。
                        // 穿透过的 baseline 不能叫 SAFE_STALL；TIMEOUT 只在完整时限耗尽时使用。
                        if (result.penetration_states == 0 && current.self_h_m >= -1e-4 &&
                            current.environment_h_m >= -1e-4) {
                            result.termination = SimulationTermination::SAFE_STALL;
                            result.reason = "Sustained low safe velocity away from goal";
                            terminate = true;
                        }
                    }
                }
            }
            result.steps.push_back(std::move(log));
            result.steps.back().step_compute_time_ms = timer.elapsedMilliseconds();
            if (terminate) break;
        }
    result.final_q = q;
    result.goal_error_inf_rad = (scenario.q_goal - q).lpNorm<Eigen::Infinity>();
    if (!result.steps.empty()) result.mean_intervention_rad_s /= result.steps.size();
    if (result.reason.empty()) result.reason = "Maximum simulated time";
    return result;
}
}  // namespace arm_avoidance_sim
