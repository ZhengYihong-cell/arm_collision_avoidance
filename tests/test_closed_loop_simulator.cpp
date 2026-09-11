/**
 * @file test_closed_loop_simulator.cpp
 * @brief 严格 STOP、无二次限幅、输入/目标判据与 CSV 契约。
 * @details Phase 5 离线运动学仿真；world/m、rad/rad/s、s/ms；不涉及动力学或硬件。
 */
#include <fstream>

#include "arm_avoidance/config/config_loader.hpp"
#include "arm_avoidance_sim/joint_space_attractor.hpp"
#include "phase5_test_support.hpp"
using namespace phase5_test;
using namespace arm_avoidance;
/** @brief 用显式依赖注入覆盖不常见错误分支，不修改生产 SafetyFilter。 */
int main(int argc, char** argv) {
    try {
        require(argc == 2, "root");
        const std::filesystem::path root = argv[1];
        auto s = loadScenario(root / "config/fr3/scenarios/free_space.yaml");
        ClosedLoopSimulator sim(root);
        JointSpaceAttractor nominal(2, Eigen::Vector3d(1, 2, 3));
        RobotState state{0, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};
        require((nominal.compute(state, Eigen::Vector3d(1, -2, 3)).dq_nominal -
                 Eigen::Vector3d(1, -2, 3))
                    .isZero(0),
                "Generic 3d P and real limit clipping");
        int calls = 0;
        const Eigen::VectorXd velocity = Eigen::VectorXd::Constant(s.q_start.size(), .01);
        auto stop = [&](const SafetyInput& in) {
            ++calls;
            SafetyOutput out;
            out.dq_safe = velocity;
            out.status = calls == 3 ? SafetyStatus::STOP : SafetyStatus::SAFE;
            out.diagnostics.solver_success = calls != 3;
            out.diagnostics.reason = "fault, \"injected\"";
            require(in.robot_state.q.allFinite(), "state delivered");
            return out;
        };
        const auto r = sim.run(s, true, stop);
        require(r.termination == SimulationTermination::SAFETY_STOP && calls == 3 &&
                    r.steps.size() == 3,
                "Immediate STOP termination");
        require(!r.steps.back().integrated && std::abs(r.time_s - 2 * s.config.dt_s) < 1e-12,
                "STOP advances neither state nor time");
        require((r.final_q - s.q_start - 2 * s.config.dt_s * velocity).norm() < 1e-13,
                "STOP does not integrate even nonzero injected output");
        integration(r, s.config.dt_s);
        const auto csv = std::filesystem::temp_directory_path() / "arm_phase5_schema_test.csv";
        writeCsv(csv, r);
        std::ifstream file(csv);
        std::string header((std::istreambuf_iterator<char>(file)), {});
        for (const std::string field :
             {"time_s", "q1_rad", "q_next1_rad", "dq_actual1_rad_s", "dq_nominal1_rad_s",
              "dq_safe1_rad_s", "post_min_self_h_m", "post_min_environment_clearance_m",
              "post_tip_x_m", "qp_iterations", "step_compute_time_ms", "safety_filter_time_ms"})
            require(header.find(field) != std::string::npos, "CSV field " + field);
        require(header.find("\"fault, \"\"injected\"\"\"") != std::string::npos,
                "CSV quote escaping");
        std::filesystem::remove(csv);
        auto huge = [](const SafetyInput& in) {
            SafetyOutput o;
            o.dq_safe = Eigen::VectorXd::Constant(in.robot_state.q.size(), 10000);
            o.status = SafetyStatus::SAFE;
            return o;
        };
        const auto bad = sim.run(s, true, huge);
        require(bad.termination == SimulationTermination::INVALID_STATE &&
                    bad.physical_limit_violations == 1,
                "Illegal Euler explicit failure");
        require((bad.final_q - s.q_start).isZero(0) && (bad.steps[0].q_next - s.q_start).norm() > 1,
                "Invalid attempted state recorded, never clamped");
        auto invalid = s;
        invalid.q_start[0] = std::numeric_limits<double>::quiet_NaN();
        require(sim.run(invalid).termination == SimulationTermination::INVALID_STATE,
                "Invalid initial state");
        auto crossing = s;
        crossing.config.max_time_s = crossing.config.dt_s;
        crossing.q_goal =
            crossing.q_start + crossing.config.dt_s * Eigen::VectorXd::Constant(7, .1);
        auto fast = [](const SafetyInput& in) {
            SafetyOutput o;
            o.dq_safe = Eigen::VectorXd::Constant(in.robot_state.q.size(), .1);
            o.status = SafetyStatus::SAFE;
            return o;
        };
        require(sim.run(crossing, true, fast).termination == SimulationTermination::TIMEOUT,
                "Fast passage through goal is not goal reached");
        // 固化环境中点是穿透姿态；先保留 10 个真实静止步，再注入一步错误速度。
        auto env = loadScenario(root / "config/fr3/scenarios/environment_avoidance.yaml");
        const Eigen::VectorXd collision_q = (env.q_start + env.q_goal) * .5;
        int history_calls = 0;
        auto collide = [&](const SafetyInput& in) {
            SafetyOutput o;
            o.status = SafetyStatus::SAFE;
            o.dq_safe = Eigen::VectorXd::Zero(in.robot_state.q.size());
            if (++history_calls == 11)
                o.dq_safe = (collision_q - in.robot_state.q) / env.config.dt_s;
            return o;
        };
        const auto penetration = sim.run(env, true, collide);
        require(penetration.termination == SimulationTermination::SAFETY_STOP &&
                    penetration.penetration_states == 1,
                "Post-integration penetration must stop immediately");
        require(penetration.steps.size() == 11 && history_calls == 11 &&
                    penetration.steps.back().post.penetration_depth_m > 0,
                "Ten preceding steps retained, no further integration after penetration");
        std::cout << "Closed loop STOP/no-clamp/actual-feedback/goal-speed/CSV tests PASS\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
