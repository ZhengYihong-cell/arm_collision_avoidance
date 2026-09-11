# Phase 4：从碰撞距离到局部速度安全过滤

本阶段实现 `q/dq + dq_nominal → FK/FCL → 距离线性化 → CBF → QP → dq_safe`。
它只回答“当前这一姿态应允许什么关节速度”，没有执行轨迹积分、仿真控制或真机运动。
核心为 C++17 CPU 库，沿用官方 FR3 几何及同版本 SRDF，不引入 ROS runtime。

## 1. 为什么还需要安全层

`dq_nominal` 是上层希望执行的关节速度，例如遥操作或任务控制器的输出。
它不同于传感器测到的实际 `dq`，也不同于安全层输出的 `dq_safe`。
FCL 只告诉我们对象是否碰撞、距离和接触位置；它不会决定哪个关节应减速、反向或保持不动。
要修改速度，需要知道各关节运动对距离的影响，再求一个尽可能接近 nominal 的可行速度。

Phase 4 使用实际 `q` 建立几何，验证实际 `dq` 的维度与有限性。
第一阶位置 CBF 是对待求速度的约束，不需要把当前实测 `dq` 代入右端；保留该字段用于完整状态契约和未来扩展。
没有偷偷引入加速度、力矩或第二阶约束。

## 2. 最近点、点 Jacobian 与法向

分离的两个对象 A/B 在当前姿态有表面见证点 `p_A`、`p_B`，所有三维量均在 world frame。
法向始终是 **B → A**：

\[
n=(p_A-p_B)/\|p_A-p_B\|.
\]

机器人 owner frame 的位姿为 `(R,t)`，把世界见证点转换为当前局部固定点：

\[
p_{local}=R^T(p_{world}-t).
\]

`RobotModel.pointJacobianWorld(owner,p_local)` 给出该点的 `3×nv` 世界平移 Jacobian。
两端各自的速度为 `v_A=J_A dq`、`v_B=J_B dq`。静态环境的 Jacobian 为零。
接口增加 `object_a_is_robot/object_b_is_robot`，所以环境位于 A 或 B 都得到同样物理结果；不能根据返回顺序猜测归属。

\[
\dot d=n^T(v_A-v_B)=n^T(J_A-J_B)\dot q=g\dot q.
\]

`g` 必须是 **1×nv 行向量**。`g*dq>0` 表示分离，`g*dq<0` 表示靠近。
对于自碰撞两端都运动，忽略任意一端的 Jacobian 会得到错误梯度。

最近点会随姿态变化，为什么这里只计算当前局部见证点的刚体速度？
在唯一、光滑最近点处，最短距离对于表面切向见证点变化的一阶偏导为零。
由最小值的包络性质，最优距离的一阶变化只保留两表面的刚体运动项。
因此无需对 FCL 的迭代搜索程序本身求导。这个结论有适用条件：多重最近点、棱边切换、接触退化不保证唯一光滑导数。

`queryObjectPairDistance(a,b)` 保留指定顺序，使用真实 FCL narrow phase，拒绝未知、同对象、官方禁用 self pair 和环境/环境 pair。
有限差分固定这一 exact pair，不能对全局最小距离差分后拿它验证另一个 pair。

## 3. 分离与穿透必须区分

Phase 3 字段保持不变：`distance_m>=0`、`penetration_depth_m>=0`。新增：

\[
d_{signed}=\begin{cases}distance_m,&未碰撞\\-penetration\_depth_m,&碰撞\end{cases}
\]

分离时同时要求有效最近点和法向。穿透时 `nearest_points_valid=false`，两个点字段保存 FCL 接触位置。
若接触法向有效，可在两 owner frame 处计算接触点的相对法向分离速度，设置 `recovery_mode=true`。
这是一条 **contact-normal recovery constraint**，不是严格证明的、全局光滑的 penetration-depth 梯度。
无效法向（如同心退化几何）不能被忽略，SafetyFilter 返回 STOP。

## 4. CBF：从距离余量到速度下界

定义安全余量 `h=d_signed-d_safe`：`h>0` 在设定边界之外，`h=0` 位于边界，`h<0` 已经进入边界以内。
要求

\[
\dot h+\alpha h\ge0\quad\Longrightarrow\quad g\dot q\ge-\alpha h.
\]

例如 `h=.02 m, alpha=5 /s`，允许的最大接近速度是 `.1 m/s`，所以下界为 `-.1 m/s`。
若 `h=-.01 m`，下界变为 `+.05 m/s`，要求主动分离。
越接近边界，允许的接近速度越小；这不是简单把所有关节速度统一缩放。
理想光滑、连续时间、约束始终可满足等假设下，这类不等式可用于前向不变性分析。
当前实现有离散调用、激活窗口、coarse 几何、数值误差和 slack，不能据此宣称全局或真实机器人安全保证。

`DistanceConstraintBuilder` 只做几何线性化，`CbfConstraintBuilder` 只做 `lower=-alpha*h`。
两者不含 QP 求解逻辑。

## 5. 官方 inflation 与初始参数

`config/fr3/safety.yaml` 保留任务指定的初值：activation `.10 m`，self margin `.02 m`，environment margin `.03 m`，
CBF alpha `5 /s`，joint margin `.05 rad`，joint alpha `5 /s`，slack penalty `1e6`，STOP slack `.02 m/s`。
这些是初始工程参数，并非最终最优参数。

官方 coarse collision geometry 已含 `.03 m safety inflation`。self `.02 m` 是在这个膨胀包络之外额外保留的 margin。
不能将 `.03+.02` 简单描述为“真实外壳物理距离 .05 m”；包络近似与每个物体的膨胀方式都会影响这个对应关系。
本阶段不再扩张几何、不改官方禁用对、不用自动白名单掩盖碰撞。

ConfigLoader 对必需字段、有限性、正 alpha/weight/tolerance、非负 margin、activation 大于两类 margin 逐项校验。
错误配置在初始化明确抛出，不能静默降级为默认安全参数。

## 6. 关节限位也是硬约束

真实速度限值 `vmax` 来自 RobotModel/URDF，没有硬编码 FR3 数值。
对于每个标量关节：

\[
l_q=\max(-v_{max},-\alpha_q[q-(q_{min}+margin)]),
\]
\[
u_q=\min(v_{max},\alpha_q[(q_{max}-margin)-q]).
\]

要求 `l_q<=dq<=u_q`。已经越过安全 margin 但仍在机械限位内部时，约束要求向内部运动。
`l_q>u_q` 表示不可能满足，返回 STOP。超出物理位置限位的实际 q 也被拒绝。

这一实现明确限制为 **scalar revolute/prismatic、nq==nv**，并检查活动关节数等于 nv，排除多自由度关节。
当前 FR3 全部为转动关节；配置字段 `joint_limit_margin_rad` 在此按 rad 使用，尚未提供混合平移关节逐关节单位配置。
未来 floating-base humanoid 需要 manifold-aware adapter，不能把四元数配置直接代入逐元素位置 damper。

## 7. QP 为什么能尽量保持原动作

有 m 条活跃 CBF 时，启用 slack 的变量为 `x=[dq;s]`，`s` 有 m 维。

\[
\min\frac12\|\dot q-\dot q_{nominal}\|^2+\frac12\rho\|s\|^2
\]
\[
g_i\dot q+s_i\ge-\alpha h_i,\quad s_i\ge0,\quad l_q\le\dot q\le u_q.
\]

第一项惩罚改动，第二项强烈惩罚违反碰撞速度约束。
若 nominal 已满足全部约束且不需要 slack，最优解就应接近 nominal。
若 nominal 违反约束，QP 在允许的速度空间寻找改动最小的组合，而非只停住某个关节。

OSQP 形式是 `min .5*x^T P x + q^T x, l<=A*x<=u`，因此：

- `P=diag(I,rho*I)`，不是再乘 2。
- 线性项 `q=[-dq_nominal;0]`，与机器人状态符号 q 是不同概念。
- A 的行依次为关节速度界限、CBF、slack 非负界限。
- 常数项 `.5*||dq_nominal||²` 不影响最优解，省略。
- `use_slack=false` 时完全移除 slack 变量与对应行，碰撞约束变为硬约束。

slack 的单位为 m/s，表示允许的法向速度约束缺口。slack 不是安全保证，也不能用来把不可行速度标记成严格无碰撞速度。
关节限位从不放松。slack 超过 `.02 m/s` 直接 STOP。

## 8. 求解器设置与可审计失败

QpSolver 只接受通用 `P,q,A,l,u`，不含 FCL、FR3、link 或 CBF 知识。
OsqpEigen 0.11.2 / OSQP 1.0 后端保存矩阵及向量 buffer，生命周期覆盖库保存的引用。
同维度同稀疏模式优先 update 并 warm start；维度或模式变化重新 setup。
SafetyQpBuilder 显式保留 CBF 梯度的零项，避免数值过零造成无意的模式变化。
约束按稳定 pair ID 排序；活跃集改变可能影响 warm-start 的对应质量，但成功解仍完整复核。

YAML 保留 `warm_start=true,max_iterations=100,eps_abs=eps_rel=1e-5`。
**数值实现选择明确记录**：把 YAML 容差作为对外精度预算，OSQP 内部绝对/相对终止容差都取其 `0.1` 倍，
为多维误差范数及原始单位验收留余量；不开 polishing，避免依赖其 active-set 分支行为。
ADMM 初始 penalty rho 取 `1.0`，每 `10` 步允许自适应更新。此 ADMM rho 与目标 slack_weight 完全不同，不修改目标函数。
默认 penalty/.1、较慢更新曾导致环境用例在 100 步内不能收敛；最终配置仍保留 100 步硬上限。

仅接受 OSQP `Solved`，不接受 `SolvedInaccurate` 或最大迭代终止。
后端和 SafetyFilter 两层都在原始单位复核 `l<=A*x<=u`，最大允许数值违反 `1e-5`。
通用问题没有约束时还验证解有限、状态成功；非凸问题交给 OSQP 的验证拒绝。
容差内负 slack 仅在诊断中投影到零（不改变 dq，只会放宽 CBF），不隐藏超过阈值的 slack。

## 9. 状态、异常与生命周期

| 状态 | 判据 |
| --- | --- |
| SAFE | 没有活跃碰撞约束且 QP 成功；仍可能存在关节限位修正 |
| WARNING | 存在活跃分离约束、成功且 slack 未超阈值 |
| CRITICAL | 有接触恢复约束、成功且 slack 未超阈值 |
| STOP | 无效实际状态/命令/法向、障碍更新失败、不可行关节界限、QP 失败或 slack 超阈值 |

STOP 时始终输出 `Zero(nv)`，绝不回退 nominal。零速度意味着本地过滤器拒绝继续给出运动建议，
**不意味着当前穿透已解除或所有 CBF 被满足**，也不包含控制器减速、通信超时、物理制动策略。
STOP 的约束/slack 字段用于候选求解诊断；`qp_candidate_available=false` 时零 slack 初值不能理解为已求得零 slack。
`solver_success` 与最终状态分离：可能 QP 成功但 slack 过大而 STOP。

默认构造 SafetyOutput 的 SAFE/+inf 是历史数据初值，没有经过 step，不能作为安全证据。
未初始化 SafetyFilter 的 step/updateObstacles 抛 logic_error；初始化后运行错误转为 STOP 并记录 reason。
依赖注入入口转移模型、碰撞器和求解器所有权；调用方必须保证 engine 初始化时引用的正是该模型，不得保留外部更新别名。

`initialize(safety_yaml)` 从同一目录读取四个 YAML，建立唯一模型、FCL 世界、builder 和 solver。
`updateObstacles` 在 step 外调用：同 ID/类型/尺寸只改 pose；集合/尺寸改变才重建环境几何。
如果更新中断可能已有部分位姿改变，因此锁存 invalid，直到完整快照成功更新才解除。
模型/碰撞器不能跨线程共享或绕过 filter 更新。step 不做文件 I/O、URDF 解析、障碍物重建；仍有动态矩阵/容器分配，不承诺硬实时。

## 10. 如何验证与复现

```bash
conda activate arm_avoid
./scripts/build.sh
ctest --test-dir build --output-on-failure
./build/apps/test_distance_gradients "$PWD"
./build/apps/test_safety_filter "$PWD"
./build/apps/fr3_cbf_qp_demo
./build/apps/benchmark_fr3_safety_filter
```

有限差分固定 seed=20260911，20 个不同随机 q 的官方 enabled、分离球球 exact pairs，`.01<d<.10 m`，
步长 `1e-7 rad`，每个样本验证全部七列，绝对误差 `<1e-5`。
球球族在测试误差前预先选择，因为分离且不共心时最近点唯一光滑；没有按误差筛掉失败样本，也没有放大容差。
这份数值验收不代表所有 cylinder 棱边或多重 witness 切换都光滑。未来增加此类样本须显式报告 non-smooth/witness switch。
环境球在参考姿态确定性放置 `.04 m` 间隙，要求唯一最小 pair，正序/反序都验证全部七列。
显式 self 和 environment 的 `+g^T/-g^T` 小步长物理查询验证分离/靠近符号。

端到端测试检验全部活跃约束、joint bounds、实际 FCL `dt=1e-4 s` 与一阶预测，
并覆盖求解器失败、伪成功解、无效法向、错误输入、障碍更新失败和过量 slack。
演示仅三个 one-step 场景，无轨迹积分。

基准每项每场景预热 1000、采样 10000，覆盖零、1~5、多条活跃约束；场景搜索/加载在计时外。
固定状态重复输入会让 warm solve 很快，不能代表运动中不断变化的活跃集。
重建测量在每个目标求解前先添加一条冗余可行诊断行，再切回目标维度；两个 QP 都保留全部真实 CBF，分别报告目标 setup 和随后的 solve；不是只给重建换一个名称。
full step 包含验证、FK/对象更新、活跃距离/最小距离查询、线性化、组装、求解和复核。
性能目标是普通场景 p99<.5 ms、多约束 <1 ms，不是硬验收门槛。
完整结果、日志及提交定位见 [Phase 4 验收](phase4_acceptance.md)。

完成后停在 Phase 4；未实现 Phase 5、轨迹积分、全局规划、动态预测、ROS2/Gazebo/RViz、真机、双臂、人形或 RK3588 部署。
