/**
 * @file cbf_constraint.hpp
 * @brief 速度级 CBF 线性不等式。
 * @details Phase 4 局部速度安全层；空间量使用 world/m，关节使用 rad/rad/s，计时 ms。
 * 不执行轨迹积分或机器人控制，不承诺硬实时。
 */
#pragma once
#include "arm_avoidance/common/types.hpp"
namespace arm_avoidance {
/** @brief gradient*dq >= lower_bound；slack 由 QP 构造层显式添加。 */
struct CbfConstraint {
    Eigen::RowVectorXd gradient;
    double lower_bound = 0.0;
    double h = 0.0;
    double safe_distance_m = 0.0;
    bool recovery_mode = false;
    DistanceResult distance_result;
};
}  // namespace arm_avoidance
