/**
 * @file safety_filter.cpp
 * @brief 为 Phase 1 安全层保留明确的未实现行为。
 * @details 输入为配置路径、world 障碍物或实际状态加期望速度；输出只有 ready=false
 * 或 logic_error，不返回任何 safe command。未来会调用模型、碰撞、CBF、QP 模块。
 * 单位契约为 m、rad、rad/s、s、ms，当前不进行坐标或数值变换。
 * 未来属于实时控制入口，但本阶段抛异常仅为阻止误用；后续实时实现须预分配并设计
 * 显式失败状态，禁止在周期内重复初始化大型对象。
 */
#include "arm_avoidance/safety/safety_filter.hpp"

#include <stdexcept>

namespace arm_avoidance {

void SafetyFilter::initialize(const std::string& /*configuration_path*/) {
    throw std::logic_error("Not implemented in Phase 1");
}

bool SafetyFilter::ready() const noexcept { return false; }

void SafetyFilter::updateObstacles(const std::vector<Obstacle>& /*obstacles*/) {
    throw std::logic_error("Not implemented in Phase 1");
}

SafetyOutput SafetyFilter::step(const SafetyInput& /*input*/) {
    // 返回零速度或缩放名义速度都不能证明安全，因此宁可明确阻止框架被当作控制算法。
    throw std::logic_error("Not implemented in Phase 1");
}

}  // namespace arm_avoidance
