# FR3 / Arm3R 官方模型来源

- Upstream repository：https://github.com/frankarobotics/franka_description.git
- Release/tag：`2.9.0`
- Full commit SHA：`7aeeddc449edf8d62b594f9e36a81da53e7796f9`
- 型号：`fr3 / Arm3R`，没有使用 fr3v2 或 fr3v2_1。
- 生成日期：2026-09-11；完整 UTC 时刻见 `model_manifest.yaml`。
- 官方生成脚本：`scripts/create_urdf.py`。
- 生成命令：`/usr/bin/python3 scripts/create_urdf.py --no-ee --no-prefix fr3`。
- 参数含义：无末端 Hand、无名称前缀、无 Gazebo、无 ros2_control、无 self-collision geometry。
- 固化文件：`generated/fr3.urdf`，为复制的普通文件，不是缓存 symlink。
- SHA256：`8d79beb2ffb27b976d49f025ffdba91ca1d31dedaa4fbd1287261e00c59bf25b`。

## 生成工具边界

使用系统 `/opt/ros/humble/bin/xacro`，包 `ros-humble-xacro` 版本
`2.1.1-1jammy.20260304.195513`。这个 CLI 不提供 `--version`，通过 dpkg 包版本、系统
Python 模块导入和实际展开验证。未向 `arm_avoid` 安装任何 ROS/xacro 依赖，未修改
`environment.yml`。ROS2/xacro **只用于离线模型生成**，不是 `arm_avoidance_core` 的运行依赖。

只在 `.cache/fr3_xacro_prefix/` 建立临时 ament index；包 share symlink 指向已验证的
`.cache/franka_description/franka_description/`。这些环境变量只设置在生成脚本的子进程中。
官方脚本检查物理目录末级名称，因此将此前缓存名 `upstream` 调整为 `franka_description`；
未改动任何 upstream 源文件。`git diff` 和 tracked/untracked 状态检查保持干净；官方脚本
生成的 URDF/SRDF 在 upstream 的 `.gitignore` 中，项目只固化所需 URDF。

官方输出的自动生成注释保留源文件绝对路径，仅为溯源文字，不参与运行时文件查找。
因此在另一目录重新生成时，文件 SHA256 可能因注释中的生成位置变化而不同；manifest
记录的是当前原样固化文件的摘要，没有为了固定 hash 修改官方输出。

## 结构与资源边界

实际活动关节为 `joint1` 到 `joint7`，7 个 revolute。保留官方固定 `base_joint`、
`joint8` 和加速度计附属 frame；它们不计入活动自由度。`link0` 到 `link8` 已核实存在。
没有手工删改固定关节、动力学参数、joint limits 或版权注释。

URDF 仍保留 `package://franka_description/meshes/...` visual/collision 引用。Phase 2
只调用 URDF 模型解析和运动学，不加载 mesh，不构造 GeometryModel、FCL 对象或 broad phase，
故没有复制无关 mesh tree。完整几何资源与碰撞实现留给 Phase 3。

上游 LICENSE 和 NOTICE 原样保存在 `upstream/`。版本、生成条件和摘要见
[model_manifest.yaml](model_manifest.yaml)。运行时只需要固化 URDF 与 C++ 依赖，无需 `.cache`。
