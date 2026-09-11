/**
 * @file distance_linearization.hpp
 * @brief 分离距离导数与接触法向恢复的显式区分。
 * @details Phase 4 局部速度安全层；空间量使用 world/m，关节使用 rad/rad/s，计时 ms。
 * 不执行轨迹积分或机器人控制，不承诺硬实时。
 */
#pragma once
#include "arm_avoidance/common/types.hpp"
namespace arm_avoidance {
/** @brief 保持 Phase 3 非负 distance/depth 字段，提供有符号 clearance（m）。 */
inline double signedClearance(const DistanceResult& d) {
    return d.in_collision ? -d.penetration_depth_m : d.distance_m;
}
/** @brief gradient 为 1 x nv；穿透时仅代表接触法向相对分离速度。 */
struct DistanceLinearization {
    DistanceResult distance_result;
    double signed_clearance_m = 0.0;
    double safe_distance_m = 0.0;
    double h = 0.0;
    Eigen::RowVectorXd gradient;
    bool recovery_mode = false;
    bool valid = false;
};
}  // namespace arm_avoidance
