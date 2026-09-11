/**
 * @file dual_fr3_support.hpp
 * @brief 双臂离线测试及诊断共享的初始化和断言。
 * @details Phase 6 固定基座组合模型；统一 world/m、rad/rad/s，不涉及动力学或硬件。
 */
#pragma once
#include <iostream>
#include <random>

#include "arm_avoidance/collision/collision_engine.hpp"
#include "arm_avoidance/config/config_loader.hpp"
#include "arm_avoidance/config/robot_system_config.hpp"
#include "arm_avoidance/model/composite_robot_model.hpp"
#include "arm_avoidance/safety/cbf_constraint_builder.hpp"
#include "arm_avoidance/safety/distance_constraint_builder.hpp"
#include "arm_avoidance/safety/safety_filter.hpp"
#include "arm_avoidance_sim/closed_loop_simulator.hpp"
namespace dual_support {
using namespace arm_avoidance;
using namespace arm_avoidance_sim;
/** @brief 不受 NDEBUG 影响的离线断言。 */
inline void require(bool ok, const std::string& why) {
    if (!ok) throw std::runtime_error(why);
}
/** @brief 只接受指定异常。 */
template <class E = std::invalid_argument, class F>
void rejects(F f) {
    bool caught = false;
    try {
        f();
    } catch (const E&) {
        caught = true;
    }
    require(caught, "Expected rejection");
}
/** @brief 独立模型和 FCL，不被生产控制循环调用。 */
struct Fixture {
    LoadedRobotSystem system;
    SafetyConfig config;
    FclCollisionEngine engine;
    explicit Fixture(const std::filesystem::path& root)
        : system(loadRobotSystem(root / "config/dual_fr3")),
          config(ConfigLoader::loadSafetyConfig(root / "config/dual_fr3/safety.yaml")) {
        engine.initialize(*system.model, system.collision);
        engine.updateRobotState(system.reference_q);
    }
};
/** @brief 真实物理限位内均匀采样；所有坐标维度来自模型。 */
inline Eigen::VectorXd sample(const RobotModel& model, std::mt19937& rng) {
    Eigen::VectorXd q(model.nq());
    for (Eigen::Index j = 0; j < q.size(); ++j)
        q[j] = std::uniform_real_distribution<double>(model.positionLowerLimits()[j] + 1e-7,
                                                      model.positionUpperLimits()[j] - 1e-7)(rng);
    return q;
}
/** @brief 提取全轨迹每类活跃计数，以及是否存在同时 self/inter-arm。 */
inline bool simultaneous(const SimulationResult& r) {
    for (const auto& row : r.steps)
        if (row.category_active[2] && (row.category_active[0] || row.category_active[1]))
            return true;
    return false;
}
/** @brief 验证候选安全门与每步物理结果；初始 margin 单独报告。 */
inline void safe(const SimulationResult& r) {
    require(r.penetration_states == 0 && r.physical_limit_violations == 0, "Physical safety");
    for (const auto& row : r.steps)
        if (row.safety_status != SafetyStatus::STOP)
            require(row.numerical.candidate_verified, "Every accepted candidate verified");
}
}  // namespace dual_support
