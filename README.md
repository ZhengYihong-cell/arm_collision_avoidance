# arm_collision_avoidance

面向机器人小脑的 C++17 CPU 避障核心工程，当前为 **Phase 6 — Dual FR3 Unified 14-DOF Collision Avoidance**。
Phase 0/1/2/3/3.1/4 已完成。独立仿真库已将关节空间 nominal、SafetyFilter、Euler 积分和真实 FCL 步后检查组成闭环；不涉及动力学或硬件。

长期路线：Franka FR3 单臂 → 双 FR3 → humanoid dual-arm（人形双臂/腰部）→ RK3588。
FR3 只是第一验证平台，RobotModel 不写死 Franka、7DOF 或 nq==nv。

## 平台与依赖边界

开发环境：Ubuntu 22.04 x86-64，Conda `arm_avoid`，Python 3.11.16、GCC/G++ 15.3.0、
CMake 4.4.3、Ninja 1.13.2、Eigen 5.0.1、FCL 0.7.0、Pinocchio 4.1.0、yaml-cpp 0.8.0、
OsqpEigen 0.11.2 / libosqp 1.0.0。最终平台为 RK3588 ARM64，目前没有板端数据。

核心库实际使用 Eigen、Pinocchio、FCL、yaml-cpp、OsqpEigen/OSQP，无 Python runtime、ROS2、Gazebo、GPU/CUDA
代码依赖。系统 `ros-humble-xacro` 只用于离线生成模型，不写入 environment.yml 或 Conda。
Pinocchio 聚合包原有 SDFormat/gz/coal 传递依赖不等于集成仿真或碰撞；Phase 3 仅调用 FCL 解析形状 API。

## 目录

```text
include/arm_avoidance/common/    types.hpp、timing.hpp、math_utils.hpp
include/arm_avoidance/config/    ConfigLoader、RobotModelConfig、SafetyConfig
include/arm_avoidance/model/     RobotModel、PinocchioRobotModel（Pimpl）
include/arm_avoidance/collision/ CollisionEngine 抽象接口与 FclCollisionEngine
include/arm_avoidance/safety/    距离线性化、CBF、限位/QP 构造、SafetyFilter
include/arm_avoidance/solver/    通用 QpSolver 与 OsqpEigen 后端
src/                           配置、模型、距离和安全层实现
apps/                          dependency_smoke、fr3_model_info
config/fr3/robot.yaml           模型路径和合法 reference_test_configuration
models/fr3/                    固化 URDF、SOURCE、manifest、LICENSE/NOTICE
benchmarks/                    运动学、碰撞距离和安全过滤 benchmark
scripts/                       build/test/clean/fetch_fr3_model
tests/                        数据、基础工具、FR3 运动学和模型资产测试
docs/                         架构、接口、坐标、性能目标、路线与阶段验收
```

## 环境与模型

```bash
# 仅新机器需要；当前机器直接激活已有环境
conda env create -f environment.yml
source ~/miniconda3/etc/profile.d/conda.sh
conda activate arm_avoid
cd /home/zyh/Projects/arm_collision_avoidance
```

官方 URDF 已固化，可直接构建/运行，无需重新生成或 source ROS。
需要重新生成时，先确保系统 Humble xacro 可用，再执行：

```bash
./scripts/fetch_fr3_model.sh
./scripts/fetch_fr3_model.sh --with-sc  # 额外生成 coarse URDF/YAML，不替换运动学模型
```

脚本固定官方 2.9.0 和完整 SHA，通过系统 Python 调用官方 create_urdf.py --no-ee --no-prefix fr3。
临时 ament prefix 只在 `.cache`；生成环境不泄漏到父进程；upstream 源码不修改。
固化 URDF 为普通文件，保留官方 mesh URI 但运动学不加载 mesh。来源见 [SOURCE](models/fr3/SOURCE.md)。

## 构建与验收

```bash
./scripts/clean.sh
./scripts/build.sh
./scripts/test.sh
./build/apps/dependency_smoke
./build/apps/fr3_model_info config/fr3/robot.yaml
./build/apps/benchmark_fr3_kinematics
./build/apps/fr3_collision_info
./build/apps/benchmark_fr3_collision
./build/apps/fr3_cbf_qp_demo
./build/apps/benchmark_fr3_safety_filter
```

build.sh 从 PATH 获取 gcc/g++，显式传给 CMake，无用户依赖路径硬编码，使用 Ninja、
RelWithDebInfo、C++17 和 -Wall/-Wextra/-Wpedantic，无 -Werror。项目只启用 CXX，C 编译器仅记录。
未激活 Conda 时明确报错，环境名不同则 warning。clean.sh 只删除核验过的本工程 build。
所有程序输出到 build/apps，测试使用 CTest，不因 NDEBUG 跳过检查。

配置中的 URDF 路径以 YAML 所在目录为基准。可从任意 cwd 使用绝对 YAML 路径：

```bash
/home/zyh/Projects/arm_collision_avoidance/build/apps/fr3_model_info \
  /home/zyh/Projects/arm_collision_avoidance/config/fr3/robot.yaml
```

benchmark 无参数时使用 CMake 推导的源码配置路径，也可显式传入配置。它只串行测量开发机
运动学，每组预热 1000、采样 10000，使用预分配矩阵，结果不能代表 RK3588 或完整避障链。

## 重要契约

实际 q/dq、名义 dq_nominal、安全 dq_safe 分离。SafetyFilter 载入 `config/fr3/safety.yaml` 后可执行 step；
QP/法向/状态失败或 slack 过量时输出 STOP+零速度，绝不回退 nominal。零速度不构成碰撞恢复或真机制动保证。
FR3 零 q 非法：joint4 超过负上限，joint6 低于正下限；参考配置不称为 official home pose。

frame 位姿为 world，frame Jacobian 为 6×nv、上线速度下角速度，参考点是 frame 原点；
point Jacobian 接收局部固定点并返回 3×nv world 线速度 Jacobian。中心有限差分验证原点、
局部偏移点和角速度，也验证中间 link。详细契约见 [Phase 2](docs/phase2_robot_model.md)。

## 已确认的版本适配

实际 targets：Eigen3::Eigen、fcl、pinocchio::pinocchio、yaml-cpp::yaml-cpp、OsqpEigen::OsqpEigen。
Pinocchio 4.1 使用新头文件 pinocchio/multibody.hpp。CMake 优先查找已安装的 Config 包，避免
旧 FindBoost 的 CMP0167 提示；未替换或降级依赖。FCL 的 x86 target 自带 SSE，ARM64 必须重建
原生依赖，不能直接复制 x86 Conda 二进制。

文档：[架构](docs/architecture.md)、[接口](docs/interfaces.md)、[坐标](docs/coordinate_conventions.md)、
[性能目标](docs/performance_budget.md)、[路线](docs/roadmap.md)、
[Phase 1 验收历史](docs/phase1_acceptance.md)、[Phase 2 实际验收](docs/phase2_acceptance.md)。
本阶段结束后停止，不进入 ROS2/Gazebo、真机、双臂、人形或 RK3588 部署。

Phase 3 的 sphere/cylinder 配置已经固化，可直接运行。官方几何包含 0.03 m 安全膨胀，
coarse 几何必须与官方 SRDF disable_collisions 语义一起使用。原先仅过滤邻接 link 的
语义不完整；目前完整保留 23 条官方定义，实际生效 20 对，参考 q 不碰撞。
距离不是外壳实测间隙，穿透时检查 normal_valid/nearest_points_valid。
详见 [Phase 3 设计](docs/phase3_collision_engine.md) 与 [Phase 3.1 验收](docs/phase3_1_acceptance.md)。

## Phase 4 CBF-QP

[数学与实现说明](docs/phase4_cbf_qp.md) · [完整验收与性能](docs/phase4_acceptance.md)。
法向固定 B→A，距离梯度 `g=nᵀ(JA−JB)`，CBF 为 `g*dq+s>=−alpha*h`。
初始 activation=.10 m，self/environment margin=.02/.03 m；官方包络已含 .03 m inflation，不能直接相加解释成真实外壳距离。

当前 position damper 明确限定 scalar revolute/prismatic nq==nv；FR3 使用 rad/rad/s。
solver 接受通用稀疏 QP，保留 warm start 与维度变化重建，最终在原始单位复核所有约束。
配置与有效数值终止设置、slack 和穿透恢复的局限见上述设计文档。

## Phase 5 闭环运动学仿真

独立 `arm_avoidance_sim` 库，核心与 Phase 4 safety.yaml 保持不变。五个固化场景位于 `config/fr3/scenarios/`。

```bash
./build/apps/fr3_closed_loop_demo config/fr3/scenarios/environment_avoidance.yaml
./build/apps/fr3_closed_loop_demo config/fr3/scenarios/self_collision_avoidance.yaml .005
./build/apps/fr3_phase5_monte_carlo 20260911 100
./build/apps/benchmark_fr3_closed_loop 5
```

结果 CSV 写入 `.cache/phase5/`，不默认提交大日志；使用 `BUILD_KINEMATIC_SIMULATION=OFF` 可关闭仿真构建。
固定环境/self 场景支持 100/200 Hz 对照；局部陷阱与关节限位案例明确分类 SAFE_STALL。
Monte Carlo 中的 SAFETY_STOP 必须保留，不算到达成功。闭环无碰撞统计不构成真机安全证明。
[设计与日志语义](docs/phase5_closed_loop.md) · [完整验收摘要](docs/phase5_acceptance.md)。

## Phase 5.1 数值鲁棒性

统一独立验证所有 dq/slack 候选，区分 OPTIMAL 与 FEASIBLE_SUBOPTIMAL。
SolvedInaccurate / MaxIterations 的可行候选可以使用；不可行候选最多冷启动重试一次（400 次迭代），
仍失败则 STOP/零速度。数值策略位于 `config/fr3/solver_runtime.yaml`；原 safety.yaml、CBF、几何和固定场景保持不变。

```bash
./build/apps/fr3_phase5_monte_carlo 20260911 100
python3 tools/analyze_phase5_1.py .
./build/apps/benchmark_qp_robustness .cache/phase5_1
./build/apps/benchmark_fr3_closed_loop 5
./build/apps/fr3_qp_reference . tests/data/phase5_stop_cases.yaml .cache/phase5_1/old_reference.csv
```

Monte Carlo 逐步 CSV 现在写入 `.cache/phase5_1/`，全部 100 例保留；旧 `.cache/phase5/` 可继续作历史对照。
见 [数值策略](docs/phase5_1_qp_robustness.md) 与 [完整验收、原 14 STOP 对照及性能](docs/phase5_1_acceptance.md)。
Phase 5.1 验收结果作为 Phase 6 的数值策略基线保留。

## Phase 6 — 统一双臂 FR3

一个 CompositeRobotModel、一个 CollisionEngine、一个 SafetyFilter 和包含 14 维关节速度的统一 QP，
同时处理左右 self、inter-arm 和环境约束。固定安装基座位姿来自 `config/dual_fr3/robot_system.yaml`，
两臂复用原官方 URDF/coarse geometry/SRDF。原 5.1 候选验证与重试策略保持。

```bash
./build/apps/dual_fr3_closed_loop_demo config/dual_fr3/scenarios/inter_arm_crossing.yaml
./build/apps/dual_fr3_monte_carlo 100
python3 tools/analyze_phase6.py .
./build/apps/benchmark_dual_fr3_safety_filter 5
./build/apps/benchmark_composite_robot_model 100000
```

五个固化场景在 `config/dual_fr3/scenarios/`，完整 CSV 在 `.cache/phase6/`；
CSV 保留两个 world tip、14D q/nominal/safe、每对 active category、分类型距离与数值诊断。
[架构与坐标约定](docs/phase6_dual_fr3.md)；[完整验收、Monte Carlo、性能和限制](docs/phase6_acceptance.md)。
Phase 6 完成后停止，不进入 ROS/Gazebo、真机、人形或 RK3588。
