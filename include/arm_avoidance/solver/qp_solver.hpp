/**
 * @file qp_solver.hpp
 * @brief 与具体 QP 后端分离的求解器抽象接口。
 * @details 输入为 Hessian、梯度、线性约束及上下界，输出为 solution 和成功标记；
 * 未来由 SafetyFilter 调用、由 OsqpEigen 实现，但 Phase 1 不创建或求解任何避障 QP。
 * 求解器不隐式变换坐标；速度变量采用 rad/s，矩阵和界限的单位由未来问题构造器保证。
 * initialize 在循环外分配工作区并固定稀疏结构；solve 未来进入实时循环，必须复用结构
 * 与输出缓冲区，不允许每周期重建求解器或频繁分配；失败时不得假装返回 safe command。
 */
#pragma once

#include <Eigen/Core>
#include <Eigen/SparseCore>

namespace arm_avoidance {

/** @brief 标准形式 min 0.5*x^T*H*x + g^T*x，约束 lower <= A*x <= upper。 */
class QpSolver {
   public:
    /** @brief 允许通过接口销毁求解器，释放操作只能在实时循环外执行。 */
    virtual ~QpSolver() = default;

    /** @brief 初始化维度和稀疏模式，后续 solve 只更新同模式的数值。
     * @param hessian_pattern n x n 对称正半定 Hessian 的上三角稀疏结构。
     * @param constraint_pattern m x n 约束结构；维度不固定为 7 或 14。
     */
    virtual void initialize(const Eigen::SparseMatrix<double>& hessian_pattern,
                            const Eigen::SparseMatrix<double>& constraint_pattern) = 0;

    /** @brief 返回求解器工作区是否已准备好。 */
    [[nodiscard]] virtual bool ready() const noexcept = 0;

    /** @brief 求解同维度、同稀疏结构的 QP；Phase 1 没有具体实现。
     * @param hessian n x n Hessian 上三角，须满足后端数值契约。
     * @param gradient 长度 n 的目标梯度。
     * @param constraints m x n 线性约束矩阵。
     * @param lower_bounds 长度 m 的下界，可用负无穷表示无下界。
     * @param upper_bounds 长度 m 的上界，可用正无穷表示无上界。
     * @param solution 预分配长度 n 的输出，失败时内容无效，不得下发。
     * @return true 仅表示未来后端确认求解成功；false 表示无可用解。
     */
    [[nodiscard]] virtual bool solve(const Eigen::SparseMatrix<double>& hessian,
                                     const Eigen::Ref<const Eigen::VectorXd>& gradient,
                                     const Eigen::SparseMatrix<double>& constraints,
                                     const Eigen::Ref<const Eigen::VectorXd>& lower_bounds,
                                     const Eigen::Ref<const Eigen::VectorXd>& upper_bounds,
                                     Eigen::Ref<Eigen::VectorXd> solution) = 0;
};

}  // namespace arm_avoidance
