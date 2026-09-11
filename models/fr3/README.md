# FR3 官方模型资产

当前已固化官方 `franka_description` tag `2.9.0` 的 `fr3 / Arm3R` 纯 7DOF 运动学模型：
`generated/fr3.urdf`。来源、生成参数、版本和许可证见 [SOURCE.md](SOURCE.md)。

生成命令在工程根目录执行 `./scripts/fetch_fr3_model.sh`；生成工具是系统 Humble xacro，
仅离线使用。运行 `fr3_model_info`、测试或 benchmark 不需要 ROS/xacro/ament 或 upstream cache。
模型中保留官方 mesh 引用但 Phase 2 不加载几何，不实现碰撞检测。
