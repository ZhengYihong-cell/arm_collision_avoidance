/**
 * @file closed_loop_simulator.hpp
 * @brief 仅运动学闭环，安全输出不经二次修改。
 * @details Phase 5 离线运动学仿真；world/m、rad/rad/s、s/ms；不涉及动力学或硬件。
 */
#pragma once
#include <functional>

#include "arm_avoidance/safety/safety_filter.hpp"
#include "arm_avoidance_sim/simulation_types.hpp"
namespace arm_avoidance_sim {
/** @brief 每次 run 创建独立模型/过滤器，保证 baseline 与 filtered 不共享暖启动状态。 */
class ClosedLoopSimulator {
   public:
    /** @brief root 为源码工程路径；初始化只保存位置，run 才读取固化模型配置。 */
    explicit ClosedLoopSimulator(std::filesystem::path root);
    /** @brief 测试/适配注入接口，空 callback 使用真实 Phase 4；只能替换安全提供者，不能二次改输出。
     */
    using SafetyStep =
        std::function<arm_avoidance::SafetyOutput(const arm_avoidance::SafetyInput&)>;
    /** @brief 同一场景可开启/关闭安全层；STOP 立即结束，baseline 仍真实查 FCL。 */
    SimulationResult run(const SimulationScenario&, bool filtered = true,
                         const SafetyStep& injected = {}) const;

   private:
    std::filesystem::path root_;
};
}  // namespace arm_avoidance_sim
