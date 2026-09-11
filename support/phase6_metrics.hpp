/**
 * @file phase6_metrics.hpp
 * @brief 双臂真实轨迹阶段计时和容量指标汇总。
 * @details Phase 6 固定基座组合模型；统一 world/m、rad/rad/s，不涉及动力学或硬件。
 */
#pragma once
#include <iomanip>
#include <map>

#include "dual_fr3_support.hpp"
namespace dual_support {
/** @brief 汇总真实 step，CSV 写盘不计入周期；非最优不计作 STOP。 */
struct Metrics {
    std::map<std::string, std::vector<double>> samples;
    std::size_t steps = 0, retry = 0, retry_success = 0, suboptimal = 0, rebuild = 0, changes = 0,
                stops = 0, accepted = 0;
    /** @brief 添加完整轨迹并检查所有获准候选的安全门。 */
    void add(const SimulationResult& r) {
        changes += r.dimension_changes;
        rebuild += r.rebuild_count;
        for (const auto& row : r.steps) {
            ++steps;
            retry += row.numerical.retry_used;
            retry_success += row.numerical.retry_used && row.safety_status != SafetyStatus::STOP;
            suboptimal += row.numerical.solution_quality == QpSolutionQuality::FEASIBLE_SUBOPTIMAL;
            stops += row.safety_status == SafetyStatus::STOP;
            if (row.safety_status != SafetyStatus::STOP) {
                require(row.numerical.candidate_verified, "Unverified accepted candidate");
                ++accepted;
            }
            samples["CollisionEngine_ms"].push_back(row.stage_timing.fk_ms +
                                                    row.stage_timing.collision_ms);
            samples["distance_linearization_ms"].push_back(row.stage_timing.jacobian_ms);
            samples["QP_ms"].push_back(row.stage_timing.qp_ms);
            samples["SafetyFilter_ms"].push_back(row.safety_filter_time_ms);
            samples["full_closed_loop_ms"].push_back(row.step_compute_time_ms);
            samples["active_total"].push_back(row.active_constraint_count);
            samples["qp_variables"].push_back(row.qp_variables);
            samples["qp_rows"].push_back(row.qp_rows);
            for (std::size_t k = 0; k < collision_category_count; ++k)
                samples[std::string("active_") +
                        categoryName(static_cast<CollisionConstraintCategory>(k))]
                    .push_back(row.category_active[k]);
            if (row.numerical.retry_used)
                samples["retry_step_ms"].push_back(row.safety_filter_time_ms);
        }
    }
    /** @brief 报告 avg/p50/p95/p99/max 与毫秒 deadline，空类别显式 n=0。 */
    void print() const {
        std::cout << std::setprecision(12) << "primary_solves=" << steps
                  << " accepted_verified=" << accepted << " verified_suboptimal=" << suboptimal
                  << " retry=" << retry << " retry_success=" << retry_success
                  << " retry_failure=" << retry - retry_success << " STOP_steps=" << stops
                  << " dimension_changes=" << changes << " rebuild=" << rebuild
                  << " rebuild_ratio=" << (steps ? double(rebuild) / steps : 0) << '\n';
        for (const auto& pair : samples) {
            const auto d = distribution(pair.second);
            std::size_t one = 0, five = 0, ten = 0;
            for (double x : pair.second) {
                one += x > 1;
                five += x > 5;
                ten += x > 10;
            }
            std::cout << pair.first << " n=" << pair.second.size() << " avg=" << d.avg
                      << " p50=" << d.p50 << " p95=" << d.p95 << " p99=" << d.p99
                      << " max=" << d.max;
            if (pair.first.find("_ms") != std::string::npos)
                std::cout << " gt1ms=" << one << " gt5ms=" << five << " gt10ms=" << ten;
            std::cout << '\n';
        }
    }
};
}  // namespace dual_support
