/**
 * @file phase5_test_support.hpp
 * @brief 固化场景和可复用断言，不含随机场景搜索。
 * @details Phase 5 离线运动学仿真；world/m、rad/rad/s、s/ms；不涉及动力学或硬件。
 */
#pragma once
#include <iostream>

#include "arm_avoidance_sim/closed_loop_simulator.hpp"
namespace phase5_test {
using namespace arm_avoidance_sim;
/** @brief Release 构建仍执行的验收断言。 */
inline void require(bool b, const std::string& message) {
    if (!b) throw std::runtime_error(message);
}
/** @brief 普通闭环场景逐状态核验离散安全，不通过更改返回距离掩盖越界。 */
inline void safe(const SimulationResult& r) {
    require(r.penetration_states == 0, "No penetration");
    require(r.margin_violation_states == 0, "h >= -1e-4");
    require(r.physical_limit_violations == 0, "Physical limits");
    for (const auto& s : r.steps) {
        require(s.post.penetration_depth_m == 0, "Every post-step penetration zero");
        require(s.post.self_h_m >= -1e-4 && s.post.environment_h_m >= -1e-4,
                "Every post-step h bound");
    }
}
/** @brief 不修改输出的 Euler 与实际速度反馈检查。 */
inline void integration(const SimulationResult& r, double dt) {
    for (std::size_t k = 0; k < r.steps.size(); ++k) {
        const auto& row = r.steps[k];
        if (row.integrated)
            require((row.q_next - (row.q + dt * row.dq_safe)).norm() < 1e-13,
                    "Exact unclamped Euler");
        if (k == 0)
            require(row.dq_actual.isZero(0), "Initial dq actual zero");
        else
            require((row.dq_actual - r.steps[k - 1].dq_safe).norm() < 1e-13,
                    "Feedback previous actual safe velocity");
    }
}
}  // namespace phase5_test
