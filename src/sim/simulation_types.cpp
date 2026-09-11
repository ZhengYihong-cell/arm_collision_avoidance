/**
 * @file simulation_types.cpp
 * @brief 场景解析、带单位 CSV 与轨迹统计。
 * @details Phase 5 离线运动学仿真；world/m、rad/rad/s、s/ms；不涉及动力学或硬件。
 */
#include "arm_avoidance_sim/simulation_types.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>

#include "arm_avoidance/common/timing.hpp"
namespace arm_avoidance_sim {
void SimulationConfig::validate() const {
    for (double v : {dt_s, max_time_s, goal_tolerance_rad, goal_velocity_threshold_rad_s,
                     stall_velocity_threshold_rad_s, stall_time_s})
        if (!std::isfinite(v) || v <= 0)
            throw std::invalid_argument("Simulation parameters must be finite and positive");
    if (max_time_s < dt_s || max_time_s / dt_s > 10000000)
        throw std::invalid_argument("Invalid/oversized simulation horizon");
}
SimulationScenario loadScenario(const std::filesystem::path& path) {
    const auto y = YAML::LoadFile(path.string());
    SimulationScenario s;
    if (y["robot_config_directory"])
        s.robot_config_directory = (std::filesystem::absolute(path).parent_path() /
                                    y["robot_config_directory"].as<std::string>())
                                       .lexically_normal();
    s.name = y["name"].as<std::string>();
    auto vector = [](const YAML::Node& n) {
        const auto v = n.as<std::vector<double>>();
        Eigen::VectorXd out(v.size());
        for (std::size_t j = 0; j < v.size(); ++j) out[j] = v[j];
        return out;
    };
    s.q_start = vector(y["q_start"]);
    s.q_goal = vector(y["q_goal"]);
    s.controller_gain = y["controller_gain"].as<double>();
    const auto c = y["simulation"];
    s.config.dt_s = c["dt_s"].as<double>();
    s.config.max_time_s = c["max_time_s"].as<double>();
    s.config.goal_tolerance_rad = c["goal_tolerance_rad"].as<double>();
    s.config.goal_velocity_threshold_rad_s = c["goal_velocity_threshold_rad_s"].as<double>();
    s.config.stall_velocity_threshold_rad_s = c["stall_velocity_threshold_rad_s"].as<double>();
    s.config.stall_time_s = c["stall_time_s"].as<double>();
    s.config.validate();
    if (s.name.empty() || s.q_start.size() == 0 || s.q_start.size() != s.q_goal.size() ||
        !s.q_start.allFinite() || !s.q_goal.allFinite() || !std::isfinite(s.controller_gain) ||
        s.controller_gain <= 0)
        throw std::invalid_argument("Invalid scenario fields");
    if (!y["obstacles"].IsSequence()) throw std::invalid_argument("obstacles must be a sequence");
    for (const auto& node : y["obstacles"]) {
        Obstacle o;
        o.id = node["id"].as<std::string>();
        const auto type = node["type"].as<std::string>();
        if (type == "sphere")
            o.type = arm_avoidance::ObstacleType::SPHERE;
        else if (type == "box")
            o.type = arm_avoidance::ObstacleType::BOX;
        else if (type == "capsule")
            o.type = arm_avoidance::ObstacleType::CAPSULE;
        else
            throw std::invalid_argument("Unknown obstacle type");
        const auto position = vector(node["position_world_m"]), size = vector(node["size_m"]),
                   orientation = vector(node["orientation_xyzw"]);
        if (position.size() != 3 || size.size() != 3 || orientation.size() != 4 ||
            !position.allFinite() || !size.allFinite() || !orientation.allFinite())
            throw std::invalid_argument("Invalid obstacle pose/size dimensions");
        o.position_world = position;
        o.size = size;
        o.orientation_world =
            Eigen::Quaterniond(orientation[3], orientation[0], orientation[1], orientation[2]);
        s.obstacles.push_back(o);
    }
    return s;
}
const char* terminationName(SimulationTermination s) {
    switch (s) {
        case SimulationTermination::GOAL_REACHED:
            return "GOAL_REACHED";
        case SimulationTermination::SAFE_STALL:
            return "SAFE_STALL";
        case SimulationTermination::SAFETY_STOP:
            return "SAFETY_STOP";
        case SimulationTermination::TIMEOUT:
            return "TIMEOUT";
        case SimulationTermination::INVALID_STATE:
            return "INVALID_STATE";
    }
    return "UNKNOWN";
}
namespace {
const char* statusName(SafetyStatus s) {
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
std::string csvText(const std::string& s) {
    std::string out = "\"";
    for (char c : s) {
        if (c == '"') out += '"';
        out += c;
    }
    return out + '"';
}
}  // namespace
double writeCsv(const std::filesystem::path& path, const SimulationResult& r) {
    arm_avoidance::Stopwatch time;
    if (!path.parent_path().empty()) std::filesystem::create_directories(path.parent_path());
    std::ofstream out(path);
    if (!out) throw std::runtime_error("Cannot write CSV: " + path.string());
    out << std::setprecision(17) << "step_index,time_s";
    const Eigen::Index n = r.final_q.size();
    for (const std::string prefix : {"q", "q_next", "dq_actual", "dq_nominal", "dq_safe"})
        for (Eigen::Index j = 0; j < n; ++j)
            out << ',' << prefix << j + 1 << (prefix[0] == 'd' ? "_rad_s" : "_rad");
    out << ",filter_enabled_bool,integrated_bool,safety_status,active_constraint_count,post_min_"
           "self_clearance_m,post_min_environment_clearance_m,post_min_self_h_m,post_min_"
           "environment_h_m,post_penetration_depth_m,post_self_collision_bool,post_environment_"
           "collision_bool,max_slack_mps,qp_iterations,solver_success_bool,qp_rebuilt_bool,post_"
           "tip_x_m,post_tip_y_m,post_tip_z_m,post_goal_error_inf_rad,intervention_norm_rad_s,"
           "safety_filter_time_ms,step_compute_time_ms,reason,primary_solver_status,primary_"
           "iterations,primary_verified,primary_cbf_violation,primary_joint_violation,primary_max_"
           "slack,retry_used,retry_solver_status,retry_iterations,candidate_verified,max_cbf_"
           "violation,max_joint_violation,min_slack,max_slack,quality,accepted_from,primary_ms,"
           "retry_ms,primary_primal_residual,primary_dual_residual,retry_primal_residual,retry_"
           "dual_residual";
    for (std::size_t k = 0; k < arm_avoidance::collision_category_count; ++k) {
        const auto label =
            arm_avoidance::categoryName(static_cast<arm_avoidance::CollisionConstraintCategory>(k));
        out << ",min_" << label << "_m,min_" << label << "_h_m,active_" << label << ",collision_"
            << label;
    }
    const auto tips = r.steps.empty() ? 0 : r.steps.back().post.tip_positions_world.size();
    for (std::size_t k = 0; k < tips; ++k)
        out << ",tip" << k << "_x_m,tip" << k << "_y_m,tip" << k << "_z_m";
    out << ",collision_ms,linearization_ms,qp_ms,qp_variables,qp_rows,active_pair_categories\n";
    for (const auto& row : r.steps) {
        out << row.step << ',' << row.time_s;
        for (const auto* v : {&row.q, &row.q_next, &row.dq_actual, &row.dq_nominal, &row.dq_safe})
            for (Eigen::Index j = 0; j < n; ++j)
                out << ',' << (j < v->size() ? (*v)[j] : std::numeric_limits<double>::quiet_NaN());
        out << ',' << row.filter_enabled << ',' << row.integrated << ','
            << statusName(row.safety_status) << ',' << row.active_constraint_count << ','
            << row.post.self_m << ',' << row.post.environment_m << ',' << row.post.self_h_m << ','
            << row.post.environment_h_m << ',' << row.post.penetration_depth_m << ','
            << row.post.self_collision << ',' << row.post.environment_collision << ','
            << row.max_slack_mps << ',' << row.qp_iterations << ',' << row.solver_success << ','
            << row.qp_rebuilt;
        for (int j = 0; j < 3; ++j) out << ',' << row.post.tip_position_world[j];
        out << ',' << row.goal_error_inf_rad << ',' << row.intervention_norm_rad_s << ','
            << row.safety_filter_time_ms << ',' << row.step_compute_time_ms << ','
            << csvText(row.reason);
        const auto& d = row.numerical;
        out << ',' << csvText(d.primary_solver_status) << ',' << d.primary_iterations << ','
            << d.primary_verification.accepted << ',' << d.primary_verification.max_cbf_violation
            << ',' << d.primary_verification.max_joint_bound_violation << ','
            << d.primary_verification.max_slack << ',' << d.retry_used << ','
            << csvText(d.retry_solver_status) << ',' << d.retry_iterations << ','
            << d.candidate_verified << ',' << d.verification.max_cbf_violation << ','
            << d.verification.max_joint_bound_violation << ',' << d.verification.min_slack << ','
            << d.verification.max_slack << ',' << arm_avoidance::toString(d.solution_quality) << ','
            << arm_avoidance::toString(d.accepted_from) << ',' << d.primary_ms << ',' << d.retry_ms
            << ',' << d.primary_primal_residual << ',' << d.primary_dual_residual << ','
            << d.retry_primal_residual << ',' << d.retry_dual_residual;
        for (std::size_t k = 0; k < arm_avoidance::collision_category_count; ++k)
            out << ',' << row.post.category_m[k] << ',' << row.post.category_h[k] << ','
                << row.category_active[k] << ',' << row.post.category_collision[k];
        for (const auto& tip : row.post.tip_positions_world)
            for (int j = 0; j < 3; ++j) out << ',' << tip[j];
        std::string categories;
        for (const auto& item : row.active_pair_categories) {
            if (!categories.empty()) categories += ';';
            categories += item;
        }
        out << ',' << row.stage_timing.collision_ms << ',' << row.stage_timing.jacobian_ms << ','
            << row.stage_timing.qp_ms << ',' << row.qp_variables << ',' << row.qp_rows << ','
            << csvText(categories) << '\n';
    }
    out.close();
    if (!out) throw std::runtime_error("CSV write failed");
    return time.elapsedMilliseconds();
}
Distribution distribution(std::vector<double> v) {
    if (v.empty()) return {};
    std::sort(v.begin(), v.end());
    auto p = [&](double q) { return v[static_cast<std::size_t>(q * (v.size() - 1))]; };
    return {std::accumulate(v.begin(), v.end(), 0.0) / v.size(), p(.5), p(.95), p(.99), v.back()};
}
void printSummary(const SimulationResult& r) {
    std::vector<double> safety, full, iterations;
    std::size_t one = 0, five = 0, ten = 0;
    for (const auto& s : r.steps) {
        safety.push_back(s.safety_filter_time_ms);
        full.push_back(s.step_compute_time_ms);
        iterations.push_back(s.qp_iterations);
        one += s.safety_filter_time_ms > 1;
        five += s.safety_filter_time_ms > 5;
        ten += s.safety_filter_time_ms > 10;
    }
    for (std::size_t k = 0; k < arm_avoidance::collision_category_count; ++k)
        std::cout << arm_avoidance::categoryName(
                         static_cast<arm_avoidance::CollisionConstraintCategory>(k))
                  << " min_m=" << r.category_min_m[k] << " min_h=" << r.category_min_h[k]
                  << " collision_states=" << r.category_collision_states[k]
                  << " first_margin_s=" << r.category_first_margin_s[k]
                  << " first_collision_s=" << r.category_first_collision_s[k] << '\n';
    const auto a = distribution(safety), b = distribution(full), i = distribution(iterations);
    std::cout << std::setprecision(10) << "termination=" << terminationName(r.termination)
              << " reason=" << r.reason << " time_s=" << r.time_s
              << " goal_error_rad=" << r.goal_error_inf_rad
              << "\nmin_self_m=" << r.min_self_clearance_m
              << " min_environment_m=" << r.min_environment_clearance_m
              << " min_self_h_m=" << r.min_self_h_m
              << " min_environment_h_m=" << r.min_environment_h_m
              << "\nself_collision_states=" << r.self_collision_states
              << " environment_collision_states=" << r.environment_collision_states
              << " penetration_states=" << r.penetration_states
              << " margin_below_minus_1e_minus4_states=" << r.margin_violation_states
              << " first_violation_time_s=" << r.first_violation_time_s
              << " first_penetration_time_s=" << r.first_penetration_time_s
              << " physical_limit_violations=" << r.physical_limit_violations
              << "\njoint_path_rad=" << r.joint_path_length_rad
              << " tip_path_m=" << r.tip_path_length_m << " interventions=" << r.intervention_steps
              << " max_intervention_rad_s=" << r.max_intervention_rad_s
              << " mean_intervention_rad_s=" << r.mean_intervention_rad_s
              << " max_slack_mps=" << r.max_slack_mps
              << "\ndimension_changes=" << r.dimension_changes
              << " rebuild_count=" << r.rebuild_count
              << " same_dimension_updates=" << r.same_dimension_updates << " rebuild_ratio="
              << (r.steps.empty() ? 0.0 : static_cast<double>(r.rebuild_count) / r.steps.size())
              << "\niterations avg=" << i.avg << " p95=" << i.p95 << " p99=" << i.p99
              << " max=" << i.max << "\nSafetyFilter_ms avg=" << a.avg << " p50=" << a.p50
              << " p95=" << a.p95 << " p99=" << a.p99 << " max=" << a.max
              << "\nfull_step_without_CSV_ms avg=" << b.avg << " p50=" << b.p50 << " p95=" << b.p95
              << " p99=" << b.p99 << " max=" << b.max << "\ndeadline_misses_gt1ms=" << one
              << " gt5ms=" << five << " gt10ms=" << ten << " csv_write_ms=" << r.csv_write_time_ms
              << "\n";
}
}  // namespace arm_avoidance_sim
