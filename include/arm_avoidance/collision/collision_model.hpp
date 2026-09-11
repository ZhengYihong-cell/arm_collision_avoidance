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
    std::string robot_instance;  ///< 启动期实例元数据；单模型为空。
    CollisionConstraintCategory self_category = CollisionConstraintCategory::SELF;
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
    std::vector<CollisionPrimitive> primitives;  ///< 初始化创建的 primitives。
    std::vector<DisabledCollisionPair>
        disabled_pairs;            ///< 完整官方语义，可包含没有 primitive 的 link。
    std::string source_robot;      ///< 来源型号。
    std::string upstream_tag;      ///< 来源 tag。
    std::string upstream_commit;   ///< 固定完整 SHA。
    std::string sc_urdf_sha256;    ///< 原始生成资产哈希。
    std::string pair_source_type;  ///< 禁用语义来源，例如 official_srdf。
    std::filesystem::path srdf_path;  ///< 固化 SRDF 来源位置；运行时只作信息展示，不读取 XML。
    std::string srdf_sha256;        ///< 官方 generated SRDF 的字节哈希。
    double safety_inflation_m = 0;  ///< 已包含的安全膨胀，运行时不可重复添加。
};
/** @brief 返回两端均为实际 primitive owner 的禁用对；保留 reason，无几何的 link 不报错。
 * @details 仅在初始化或信息展示时调用；不修改完整配置，保持机器人无关。
 */
std::vector<DisabledCollisionPair> effectiveDisabledPairs(const CollisionModelConfig& config);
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
