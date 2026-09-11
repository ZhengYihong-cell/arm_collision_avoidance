/**
 * @file collision_model.hpp
 * @brief 通用碰撞几何配置与无向 owner pair 过滤。
 * @details 初始化负责分配与配置，周期查询复用几何；位置和距离单位 m，姿态局部到 world，法向 B ->
 * A。 不计算 Jacobian/CBF/QP，不声明硬实时；错误输入显式抛出，实例不可并发共享。
 */
#pragma once
#include <filesystem>
#include <set>
#include <utility>

#include "arm_avoidance/common/types.hpp"
namespace arm_avoidance {
/** @brief 支持的解析几何；圆柱/胶囊沿局部 z，length 是圆柱段长度。 */
enum class CollisionShapeType { SPHERE, CYLINDER, BOX, CAPSULE };
/** @brief 初始化阶段的几何描述；local_pose 字段表达在 frame_name 局部坐标中。 */
struct CollisionPrimitive {
    std::string id;                                        ///< 全局唯一对象标识。
    std::string owner_link;                                ///< self filter 使用的所属 link。
    std::string frame_name;                                ///< RobotModel 已存在的 frame。
    CollisionShapeType type = CollisionShapeType::SPHERE;  ///< 解析形状。
    Pose3d local_pose;  ///< 相对于 frame 的位姿，字段名中的 world 在此表示父 frame。
    double radius_m = 0;                               ///< 球/圆柱/胶囊半径。
    double length_m = 0;                               ///< 圆柱段长度，不含半球。
    Eigen::Vector3d size_m = Eigen::Vector3d::Zero();  ///< Box 三轴全长。
};
/** @brief 显式禁用 owner pair，原因不可为空。 */
struct DisabledCollisionPair {
    std::string link_a;  ///< 第一个 owner。
    std::string link_b;  ///< 第二个 owner。
    std::string reason;  ///< 来源或禁用理由。
};
/** @brief 离线生成、启动读取的碰撞配置；不含 mesh。 */
struct CollisionModelConfig {
    std::vector<CollisionPrimitive> primitives;         ///< 初始化创建的 primitives。
    std::vector<DisabledCollisionPair> disabled_pairs;  ///< 包括直接相邻 links。
    std::string source_robot;                           ///< 来源型号。
    std::string upstream_tag;                           ///< 来源 tag。
    std::string upstream_commit;                        ///< 固定完整 SHA。
    std::string sc_urdf_sha256;                         ///< 原始生成资产哈希。
    double safety_inflation_m = 0;  ///< 已包含的安全膨胀，运行时不可重复添加。
};
/** @brief 使用规范排序 pair 保证 (A,B)==(B,A)，同 owner 自动过滤。 */
class CollisionPairFilter {
   public:
    /** @brief 初始化/验证禁用项，禁止空 owner 或 reason。 */
    explicit CollisionPairFilter(const std::vector<DisabledCollisionPair>& pairs = {});
    /** @brief 返回这个 owner 对是否可以查询。 */
    [[nodiscard]] bool allows(const std::string& a, const std::string& b) const;

   private:
    std::set<std::pair<std::string, std::string>> disabled_;
};
/** @brief 从两个 YAML 文件加载并校验通用描述；仅初始化阶段读取文件。 */
CollisionModelConfig loadCollisionModelConfig(const std::filesystem::path& model,
                                              const std::filesystem::path& pairs);
}  // namespace arm_avoidance
