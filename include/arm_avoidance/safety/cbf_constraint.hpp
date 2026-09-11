/**
 * @file cbf_constraint.hpp
 * @brief 保存未来 CBF 线性不等式的数据结构，不构造任何 CBF 数学模型。
 * @details 输入为未来 CBF 模块生成的系数和距离证据，输出供 QpSolver 组装约束。
 * 约定 gradient^T * dq_safe >= lower_bound；距离梯度对应的点和法向量来自 world frame，
 * 严格遵守 B -> A。若系数为距离对旋转关节的导数，单位为 m/rad，右端为 m/s。
 * 未来属于实时循环，gradient 和距离证据的字符串须初始化后复用，不能每周期重分配。
 */
#pragma once

#include "arm_avoidance/common/types.hpp"

namespace arm_avoidance {

/** @brief 未经算法构造的约束容器；默认空梯度不构成有效 CBF 约束。 */
struct CbfConstraint {
    Eigen::VectorXd gradient;        ///< 长度 nv 的约束系数，尚不计算距离梯度。
    double lower_bound = 0.0;        ///< 线性不等式右端，距离型约束为 m/s。
    DistanceResult distance_result;  ///< 来源对象对及 B -> A 法向量。
};

}  // namespace arm_avoidance
