/**
 * @file timing.hpp
 * @brief 基于单调时钟的轻量级性能计时工具。
 * @details 输入为构造或 reset 时刻，输出为从该时刻起经过的 ms。
 * 未来由 RobotModel、CollisionEngine、Jacobian 和 QP 调用以填充 TimingStats。
 * 本工具不处理空间坐标；耗时统一为 ms，不替代 RobotState 的 s 时间戳。
 * 可用于未来实时循环，不执行动态分配或大型对象初始化；调用开销仍需在目标板实测。
 */
#pragma once

#include <chrono>

namespace arm_avoidance {

/** @brief 只保存起始时刻的计时器，使用 steady_clock 避免系统校时导致负耗时。 */
class Stopwatch {
   public:
    /** @brief 从构造时刻开始计时。 */
    Stopwatch() noexcept : start_(Clock::now()) {}

    /** @brief 将计时起点更新为当前单调时刻。 */
    void reset() noexcept { start_ = Clock::now(); }

    /** @brief 返回经过的毫秒数，保留亚毫秒精度且不修改起始时刻。
     * @return 非负耗时，单位 ms。
     */
    [[nodiscard]] double elapsedMilliseconds() const noexcept {
        return std::chrono::duration<double, std::milli>(Clock::now() - start_).count();
    }

   private:
    using Clock = std::chrono::steady_clock;
    Clock::time_point start_;
};

}  // namespace arm_avoidance
