/**
 * @file math_utils.hpp
 * @brief 运动学使用的固定大小数学工具。
 * @details 输入为三维向量，输出叉乘矩阵，供 PinocchioRobotModel 的点 Jacobian 与测试调用。
 * 向量必须位于同一坐标系，工具不作隐式 frame 变换；矩阵继承输入单位，位置向量为 m。
 * 可用于未来实时循环，无动态分配，不重复初始化模型或大型对象。
 */
#pragma once
#include <Eigen/Core>
namespace arm_avoidance {
/** @brief 返回反对称矩阵，使 skew(v)*w == v.cross(w)。
 * @param v 任意同坐标系三维向量。
 * @return 3x3 叉乘矩阵；omega.cross(r) = -skew(r)*omega。
 */
[[nodiscard]] inline Eigen::Matrix3d skew(const Eigen::Vector3d& v) noexcept {
    Eigen::Matrix3d result;
    result << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
    return result;
}
}  // namespace arm_avoidance
