# Phase 5.1 — QP numerical robustness

## 安全可行性与数值最优性

OSQP 的 optimal/solved 判据同时检查 primal/dual 收敛。达到 100 次迭代上限时，
候选可能已经满足原始不等式，而 objective 的最优性还未确认。保留真实 status，
通过独立验证的非最优候选标记 FEASIBLE_SUBOPTIMAL；不能改称 solved。

通用 QpSolver 只处理 P/q/A/l/u，返回有限候选、实际迭代次数、目标、primal/dual residual、
warm_started、rebuilt 和枚举分类，不含机器人语义。SafetyFilter 不信任 success 位，
Solved、SolvedInaccurate 和 MaxIterations 都必须经过同一个独立 `verifySafetyCandidate`。

## 统一接受门

输入原始 dq、未投影 slack、全部原始 CBF rows、真实速度及位置 damper 的交集 bounds。
验证维度、finite、上下界顺序以及 bounds.valid，再按原始单位检查：

- `lower - 1e-5 <= dq <= upper + 1e-5`；
- 每行 `g*dq + slack >= lower_bound - 1e-5`；
- `slack >= -1e-5`；
- `slack <= stop_slack_threshold_mps`，阈值处允许等号，超过即拒绝，绝不额外加 tolerance。

1e-5 是速度不等式的数值验证容差，并非增加或减少几何安全距离。
无 slack 模式传空向量，所有 CBF 直接检查 g*dq。维度错、非有限数据或计算溢出均不获准。
验证保留 raw min/max slack 和最大 CBF/joint violation；旧日志的非负 slack 显示不参与判定。

## 一次确定性重试

仅 SolvedInaccurate/MaxIterations 的主候选未通过验证时触发；缺失候选也视为验证失败。
传递**同一个 const QpProblem**，重新 setup 独立 OsqpEigen 实例，warm_start=false、max_iterations=400。
P、q、A、l、u 逐项不变，eps/rho 策略仍与主求解相同；不改变权重、slack 阈值、任何 CBF 或 active pair。
主求解实例不被替换；下一步按原更新/重建策略继续。重试不会再次触发重试。

重试候选仍经同一验证器。Solved 为 OPTIMAL；验证通过的 inaccurate/max 为 FEASIBLE_SUBOPTIMAL。
明确 primal/dual infeasible 默认 STOP、不重试，不将 infeasibility certificate 当控制速度。
其他错误/无解、Solved 但候选违规、重试未通过也 STOP，输出精确 Zero(nv)。
STOP 是命令级最终失败处理；恢复场景下零速本身不一定满足请求向外分离的 CBF，不宣称它是可行解。

SafetyStatus 仍按约束是否活跃及 recovery 状态给 SAFE/WARNING/CRITICAL，不因非最优就自动 SAFE。
诊断记录两次 solver status、迭代、残差、验证以及 PRIMARY/RETRY 的 OPTIMAL/VERIFIED_SUBOPTIMAL 来源。

## 数值配置与实现范围

`config/fr3/solver_runtime.yaml` 由 loadSafetyConfig 在 safety.yaml 同目录自动读取；缺失时使用同样默认值：
candidate_feasibility_tolerance=1e-5、robust_retry=true、retry_max_iterations=400。
原 `safety.yaml` 字节不变，原 eps_abs/eps_rel/max_iterations 和所有安全数学完全保持。
配置验证拒绝非法容差和迭代次数；注入测试可直接构造 SafetyConfig。

代码仍使用动态维度/稀疏模式 QP，本阶段没有 fixed-capacity 重构。
独立参考工具仅离线读取保存的 q_stop/dq_nominal，以相同配置和原 builder 重建原始 QP，
分别 cold 100/400/10000 迭代并记录全部残差/目标；不向闭环返回参考解。
旧快照 cold 100 不复制旧 warm-start 历史，特别是旧 sample 3 的 update 状态不能当作逐位重放。
实际主求解行为以新完整轨迹日志为准，旧快照用于固定数学问题的对照。

## 测试与复现

原 Phase 4 的 14 项测试保留，其中谎报 success 的候选继续 STOP。
新增 verifier A–I 和额外边界/配置/无 slack 测试，以及真实 FR3 约束上的 solver injection：
inaccurate/max 可行接受，违规候选仅重试一次，重试仍违规 STOP，Solved 违规 STOP，infeasible STOP；
逐项断言 P/q/A/l/u 相等，并验证实际后端 cold setup 无 warm start。

Monte Carlo 原 100 对起终点保存在 tests/data，分析脚本逐字符串核对所有 start/goal/seed 字段，
审计每个接受候选的原始残差，导出所有数值事件、原 14 STOP 对照和剩余 STOP 的离线输入。
原始 CSV 在 .cache/phase5_1，紧凑证据在 docs/phase5_1_logs。完整结果见 phase5_1_acceptance.md。
