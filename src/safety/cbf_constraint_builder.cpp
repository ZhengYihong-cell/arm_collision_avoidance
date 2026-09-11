/**
 * @file cbf_constraint_builder.cpp
 * @brief CBF 下界符号的唯一实现。
 * @details Phase 4 局部速度安全层；空间量使用 world/m，关节使用 rad/rad/s，计时 ms。
 * 不执行轨迹积分或机器人控制，不承诺硬实时。
 */
#include "arm_avoidance/safety/cbf_constraint_builder.hpp"

#include <cmath>
#include <stdexcept>
namespace arm_avoidance {
CbfConstraint CbfConstraintBuilder::build(const DistanceLinearization& d,
                                          const SafetyConfig& c) const {
    if (!d.valid || !d.gradient.allFinite() || !std::isfinite(d.h) || !std::isfinite(c.cbf_alpha) ||
        c.cbf_alpha <= 0)
        throw std::invalid_argument("Invalid CBF linearization/configuration");
    return {d.gradient,        -c.cbf_alpha * d.h, d.h,
            d.safe_distance_m, d.recovery_mode,    d.distance_result};
}
}  // namespace arm_avoidance
