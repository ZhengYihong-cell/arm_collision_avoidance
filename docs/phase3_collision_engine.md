# Phase 3：FR3 CollisionEngine / FCL Distance Layer

本阶段实现独立的几何距离层，输入实际 q 和 world 障碍物，输出真实 narrow-phase 距离、
最近点/接触和 active primitive pairs；不调用 point Jacobian，不计算距离导数或安全速度。

## 官方 coarse 资产与膨胀语义

采用 franka_description 2.9.0 固定 SHA 的 fr3/Arm3R；系统 Humble xacro 只用于离线生成。
官方 --with-sc 产生 8 个 *_sc link，共 30 个 primitives（20 sphere、10 cylinder）。
每个官方 capsule 的 1 圆柱+2 球表示原样保留。解析 primitive 的计算量与资源依赖可控，
因此本阶段不用 STL/DAE fine mesh，也不创建 Pinocchio GeometryModel。

默认 safety_distance=.03 m 已加入 coarse 半径，FCL distance 是这些膨胀 envelope 的间距。
运行时既不再次放大，也不再扣除 .03。未来如添加额外 d_safe，它是在已有 envelope 外的 margin。

提取器使用标准库 XML，读取每个 *_sc fixed joint 和 collision origin，相乘后固化到 owner
link 局部坐标。四元数 xyzw 明确转换；link7_sc 的 pi/4 不能漏掉。运行时继续加载 Phase 2
无 *_sc 的 URDF。JSON 形式的输出是合法 YAML，避免给系统生成工具或 Conda 添加依赖。
独立资产测试用旋转矩阵重算组合变换，另将 mesh URI 全部破坏后实际运行，证明无 mesh 依赖。

## 初始化和周期更新

CollisionEngine 保持机器人无关抽象接口，FclCollisionEngine 为具体 Pimpl 后端。初始化保存
RobotModel 引用、验证 frame/ID/尺寸，建立 FCL geometry、CollisionObject、metadata、filter
以及 robot_manager/environment_manager 两棵 DynamicAABBTree。对象地址稳定，manager 先于
被引用对象析构。初始化失败保留原 engine。

周期 updateRobotState(q) 先使旧状态无效，再更新 FK、frame pose、对象 world transform、AABB
及 robot tree；全部成功后才能查询。不解析文件，不重建 geometry/manager。异常后禁止查询
半更新世界，须重新成功 update。共享模型不能被调用者独立更新/重载，实例不支持并发共享。

环境 setObstacles 是集合重配置；重复 ID、冲突 ID、错误尺寸/四元数拒绝。全部预验证再替换，
失败不删除原集合。updateObstacle 只移动已有对象，更新对应 tree 节点；类型/尺寸变化需显式
setObstacles。remove/clear 注销后再销毁，空环境返回 +inf/空 pair。
Sphere size=[r,0,0]，Box=[全长x,全长y,全长z]，Capsule=[r,圆柱段长,0]，局部 z 轴。

## Broad phase 与 narrow phase

DynamicAABBTree 通过包围盒距离下界剪枝，真正被访问的合法叶子 pair 才调用 FCL narrow
phase。owner filter 以无向排序 pair 为键，同 owner 自动忽略，直接父子由离线 URDF 提取。
当前只有 7 对直接相邻禁用项，每项有 reason；没有静默忽略非相邻接触。

Minimum 查询 callback 只将非负最小距离作为 pruning bound，达到零可早停。
Active 查询不能使用不断收紧的 minimum bound，也不能在碰撞时停止；它保持固定 threshold，
仅对包围盒剪枝界增加 1e-12*max(1,threshold) 数值余量并取 nextafter，处理 AABB/narrow-phase
浮点舍入差异与树内部严格小于比较；最终结果仍严格按原始 threshold 过滤，不改变几何或安全 margin，从而包含 threshold==0 的 AABB 重叠
和阈值边界。返回 primitive-level pairs，不把同 owner pair 的多个证据合并。结果按 ID 排序。
生产后端没有 N² narrow-phase；N² oracle 只存在于 tests/collision_test_support.hpp。

500 个固定 seed=20260911 的真实限位随机姿态同时验证 self/environment/combined minimum、
最近 pair identity（允许同距离 tie），以及 threshold 0/.10 的全部 active pair 集合。
由于完整 coarse 随机集均检测到碰撞，额外用未改变尺寸的 link0/link7 子集验证正距离剪枝。
这个子集仅为测试 fixture，不改变正式模型或过滤配置。

## 最近点、法向和穿透

分离时 FCL enable_nearest_points 给出 world 表面点，n=(pA-pB)/norm，严格 B -> A。
碰撞后 distance_m=0，调用 FCL collide(enable_contact) 获取穿透深度与 contact normal；
适配层根据接触对象身份转换方向，不向公共 API 泄漏 FCL 的 A -> B 约定。
选取返回 contacts 中最大深度，单 pair 的 signed distance 可在未来定义为 distance-depth。

穿透时没有唯一的两个“分离表面最近点”，本实现不伪造表面 witness：两个字段存放 FCL
contact position，nearest_points_valid=false；contact normal 可靠时 normal_valid=true。
同心球等法向不唯一的退化情况明确 normal_valid=false。纯数值接触而 FCL 没提供接触证据时，
distance=0、normal/points 无效，不能把默认零向量当有效方向。后续消费端必须处理这些标志。

## 参考姿态的非相邻接触

官方参考测试 q 合法不等于无碰撞。实际 link1_sc_sphere_1 与 link3_sc_sphere_2 的中心距
约 .136030235975 m，半径各 .09 m，和为 .18 m，因此膨胀 envelope 穿透 .043969764025 m。
两球半径在官方 Xacro 中均为 .06+.03；去掉膨胀的这两个 coarse 球间距为 .016030235975 m。
后者只是原始 coarse 球的几何比较，不能解释为真实外壳实测间隙。它说明膨胀足以导致当前接触。
本阶段没有修改半径、参考 q 或非相邻 ignore list。所有随机样本检测到碰撞是如实报告的
coarse/filter 结果，不是算法“安全”结论；具体 owner 接触统计记录在验收日志。

## 性能与下一阶段边界

两模式 benchmark 每项预热 1000、采样 10000、单线程，分别报告 update/self/environment/
组合/active 的均值和百分位。geometry/文件解析只在计时前，active 返回分配和排序计入时间。
不承诺 FCL 内部和结果字符串完全零分配，不承诺硬实时。minimum=0 早停的工作负载限制需
与性能数字一起解释，完整数据见 phase3_acceptance.md；无 RK3588 测量。

Active pairs 提供未来构建 CBF 约束所需的距离和所属 link 信息，但本阶段不连接 Jacobian、
不计算 d_dot 或 n^T(JA-JB)，不实现 CBF、QP、SafetyFilter 控制、ROS2/Gazebo、真机或双臂。

## 上游 API 依据

FCL [broad-phase callback](https://flexible-collision-library.github.io/d6/d34/broadphase__collision__manager_8h_source.html)
定义可更新距离剪枝界；[contact normal](https://flexible-collision-library.github.io/d8/d61/structfcl_1_1ContactPoint.html)
注明从 o1 到 o2。实现还核对本机 FCL 0.7.0 头文件，与本阶段 shape/交换方向测试交叉验证。
