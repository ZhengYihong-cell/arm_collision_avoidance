/**
 * @file collision_engine.cpp
 * @brief 基于双 DynamicAABBTree manager 的机器人距离层。
 * @details 初始化负责分配与配置，周期查询复用几何；位置和距离单位 m，姿态局部到 world，法向 B ->
 * A。 不计算 Jacobian/CBF/QP，不声明硬实时；错误输入显式抛出，实例不可并发共享。
 */
#include "arm_avoidance/collision/collision_engine.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_map>
#include <unordered_set>

#include "fcl_adapter.hpp"
namespace arm_avoidance {
namespace {
struct Entry {
    CollisionPrimitive primitive;
    bool robot = true;
    std::unique_ptr<fcl::CollisionObjectd> object;
    fcl::Transform3d local = fcl::Transform3d::Identity();
};
std::unique_ptr<Entry> entry(CollisionPrimitive p, bool robot) {
    auto e = std::make_unique<Entry>();
    e->primitive = std::move(p);
    e->robot = robot;
    e->local = detail::transform(e->primitive.local_pose);
    e->object = std::make_unique<fcl::CollisionObjectd>(detail::geometry(e->primitive), e->local);
    e->object->setUserData(e.get());
    return e;
}
CollisionConstraintCategory category(const Entry& a, const Entry& b) {
    if (!a.robot || !b.robot) return CollisionConstraintCategory::ROBOT_ENVIRONMENT;
    if (a.primitive.robot_instance != b.primitive.robot_instance)
        return CollisionConstraintCategory::INTER_ARM;
    return a.primitive.self_category;
}
CollisionPrimitive obstaclePrimitive(const Obstacle& o) {
    if (o.id.empty() || !o.size.allFinite())
        throw std::invalid_argument("Invalid obstacle ID/size");
    CollisionPrimitive p;
    p.id = o.id;
    p.local_pose = {o.position_world, o.orientation_world};
    if (o.type == ObstacleType::SPHERE) {
        if (o.size.y() != 0 || o.size.z() != 0)
            throw std::invalid_argument("Sphere size must be [radius,0,0]");
        p.type = CollisionShapeType::SPHERE;
        p.radius_m = o.size.x();
    } else if (o.type == ObstacleType::BOX) {
        p.type = CollisionShapeType::BOX;
        p.size_m = o.size;
    } else if (o.type == ObstacleType::CAPSULE) {
        if (o.size.z() != 0) throw std::invalid_argument("Capsule size must be [radius,length,0]");
        p.type = CollisionShapeType::CAPSULE;
        p.radius_m = o.size.x();
        p.length_m = o.size.y();
    } else
        throw std::invalid_argument("Invalid obstacle enum");
    return p;
}
}  // namespace
struct FclCollisionEngine::Impl {
    RobotModel* model = nullptr;
    bool updated = false;
    CollisionPairFilter filter;
    std::vector<std::unique_ptr<Entry>> robot;
    std::unordered_map<std::string, std::unique_ptr<Entry>> environment;
    // managers 最后声明，析构时先释放，防止悬垂对象。
    fcl::DynamicAABBTreeCollisionManagerd robot_manager, environment_manager;
    struct Query {
        const Impl* impl;
        bool active = false;
        double threshold = 0;
        DistanceResult minimum;
        std::vector<DistanceResult> results;
        int category_filter = -1;
    };
    static bool callback(fcl::CollisionObjectd* oa, fcl::CollisionObjectd* ob, void* data,
                         double& bound) {
        auto& q = *static_cast<Query*>(data);
        // Active 查询保持阈值，绝不收紧到单个最近 pair；nextafter 包含 threshold==0 的 AABB 重叠。
        if (q.active)
            bound = std::nextafter(q.threshold + 1e-12 * std::max(1.0, q.threshold),
                                   std::numeric_limits<double>::infinity());
        auto* a = static_cast<Entry*>(oa->getUserData());
        auto* b = static_cast<Entry*>(ob->getUserData());
        const bool self = a->robot && b->robot;
        if (q.category_filter >= 0 && q.category_filter != static_cast<int>(category(*a, *b)))
            return false;
        if (self && !q.impl->filter.allows(a->primitive.owner_link, b->primitive.owner_link))
            return false;
        if ((!a->robot && b->robot) || (self && b->primitive.id < a->primitive.id)) {
            std::swap(a, b);
            std::swap(oa, ob);
        }
        auto result = detail::narrowDistance(*oa, *ob);
        result.category = category(*a, *b);
        result.object_a = a->primitive.id;
        result.object_b = b->primitive.id;
        result.owner_link_a = a->primitive.owner_link;
        result.owner_link_b = b->primitive.owner_link;
        result.is_self_collision = self;
        result.object_a_is_robot = a->robot;
        result.object_b_is_robot = b->robot;
        if (q.active) {
            if (result.in_collision || result.distance_m <= q.threshold)
                q.results.push_back(std::move(result));
            return false;
        }
        if (result.distance_m < q.minimum.distance_m) q.minimum = std::move(result);
        bound = q.minimum.distance_m;
        // 零是非负距离的全局下界；minimum 模式可停止，但 active 模式不能早停。
        return bound == 0;
    }
    void requireState() const {
        if (!updated) throw std::logic_error("Collision state not updated");
    }
};
FclCollisionEngine::FclCollisionEngine() = default;
FclCollisionEngine::~FclCollisionEngine() = default;
FclCollisionEngine::Impl& FclCollisionEngine::checked() const {
    if (!impl_) throw std::logic_error("CollisionEngine not initialized");
    return *impl_;
}
bool FclCollisionEngine::ready() const noexcept { return static_cast<bool>(impl_); }
void FclCollisionEngine::initialize(RobotModel& model, const CollisionModelConfig& config) {
    if (!model.initialized()) throw std::logic_error("RobotModel not initialized");
    if (config.primitives.empty()) throw std::invalid_argument("Empty robot collision model");
    auto candidate = std::make_unique<Impl>();
    candidate->model = &model;
    // 验证完整语义，但只让两端都有 primitive 的 pair 进入 runtime filter。
    (void)CollisionPairFilter(config.disabled_pairs);
    candidate->filter = CollisionPairFilter(effectiveDisabledPairs(config));
    std::unordered_set<std::string> ids;
    for (const auto& p : config.primitives) {
        if (p.id.empty() || p.owner_link.empty() || !ids.insert(p.id).second ||
            !model.frameExists(p.frame_name))
            throw std::invalid_argument("Invalid primitive ID/owner/frame");
        candidate->robot.push_back(entry(p, true));
        candidate->robot_manager.registerObject(candidate->robot.back()->object.get());
    }
    candidate->robot_manager.setup();
    candidate->environment_manager.setup();
    impl_ = std::move(candidate);
}
void FclCollisionEngine::updateRobotState(const Eigen::VectorXd& q) {
    auto& i = checked();
    i.updated = false;
    i.model->updateKinematics(q);
    for (auto& e : i.robot) {
        const auto world =
            detail::transform(i.model->framePoseWorld(e->primitive.frame_name)) * e->local;
        e->object->setTransform(world);
        e->object->computeAABB();
    }
    i.robot_manager.update();
    i.updated = true;
}
void FclCollisionEngine::setObstacles(const std::vector<Obstacle>& obstacles) {
    auto& i = checked();
    std::unordered_map<std::string, std::unique_ptr<Entry>> candidate;
    for (const auto& o : obstacles) {
        for (const auto& e : i.robot)
            if (e->primitive.id == o.id)
                throw std::invalid_argument("Obstacle ID conflicts with robot");
        if (candidate.count(o.id)) throw std::invalid_argument("Duplicate obstacle ID");
        candidate.emplace(o.id, entry(obstaclePrimitive(o), false));
    }
    i.environment_manager.clear();
    i.environment = std::move(candidate);
    for (auto& e : i.environment) i.environment_manager.registerObject(e.second->object.get());
    i.environment_manager.setup();
}
void FclCollisionEngine::updateObstacle(const Obstacle& obstacle) {
    auto& i = checked();
    auto it = i.environment.find(obstacle.id);
    if (it == i.environment.end()) throw std::invalid_argument("Unknown obstacle ID");
    const auto p = obstaclePrimitive(obstacle);
    auto& e = *it->second;
    const auto& old = e.primitive;
    if (p.type != old.type || p.radius_m != old.radius_m || p.length_m != old.length_m ||
        p.size_m != old.size_m)
        throw std::invalid_argument("updateObstacle may only change pose");
    const auto world = detail::transform(p.local_pose);
    e.object->setTransform(world);
    e.object->computeAABB();
    e.primitive.local_pose = p.local_pose;
    i.environment_manager.update(e.object.get());
}
bool FclCollisionEngine::removeObstacle(const std::string& id) {
    auto& i = checked();
    auto it = i.environment.find(id);
    if (it == i.environment.end()) return false;
    i.environment_manager.unregisterObject(it->second->object.get());
    i.environment.erase(it);
    return true;
}
void FclCollisionEngine::clearObstacles() {
    auto& i = checked();
    i.environment_manager.clear();
    i.environment.clear();
}
DistanceResult FclCollisionEngine::queryMinimumCategory(
    CollisionConstraintCategory category) const {
    auto& i = checked();
    i.requireState();
    Impl::Query q{&i, false, 0, {}, {}, static_cast<int>(category)};
    if (category == CollisionConstraintCategory::ROBOT_ENVIRONMENT) {
        if (!i.environment.empty())
            i.robot_manager.distance(&i.environment_manager, &q, Impl::callback);
    } else if (i.robot.size() > 1)
        i.robot_manager.distance(&q, Impl::callback);
    return q.minimum;
}
DistanceResult FclCollisionEngine::queryMinimumSelfDistance() const {
    auto& i = checked();
    i.requireState();
    Impl::Query q{&i, false, 0, {}, {}};
    if (i.robot.size() > 1) i.robot_manager.distance(&q, Impl::callback);
    return q.minimum;
}
DistanceResult FclCollisionEngine::queryMinimumEnvironmentDistance() const {
    auto& i = checked();
    i.requireState();
    Impl::Query q{&i, false, 0, {}, {}};
    if (!i.environment.empty())
        i.robot_manager.distance(&i.environment_manager, &q, Impl::callback);
    return q.minimum;
}
DistanceResult FclCollisionEngine::queryMinimumDistance() const {
    const auto a = queryMinimumSelfDistance(), b = queryMinimumEnvironmentDistance();
    return a.distance_m <= b.distance_m ? a : b;
}
std::vector<DistanceResult> FclCollisionEngine::queryActiveDistances(double threshold) const {
    auto& i = checked();
    i.requireState();
    if (!std::isfinite(threshold) || threshold < 0)
        throw std::invalid_argument("Invalid activation threshold");
    Impl::Query q{&i, true, threshold, {}, {}};
    if (i.robot.size() > 1) i.robot_manager.distance(&q, Impl::callback);
    if (!i.environment.empty())
        i.robot_manager.distance(&i.environment_manager, &q, Impl::callback);
    std::sort(q.results.begin(), q.results.end(), [](const auto& a, const auto& b) {
        return std::tie(a.object_a, a.object_b) < std::tie(b.object_a, b.object_b);
    });
    return q.results;
}
DistanceResult FclCollisionEngine::queryObjectPairDistance(const std::string& aid,
                                                           const std::string& bid) const {
    auto& i = checked();
    i.requireState();
    auto find = [&](const std::string& id) -> const Entry* {
        for (const auto& e : i.robot)
            if (e->primitive.id == id) return e.get();
        const auto it = i.environment.find(id);
        if (it != i.environment.end()) return it->second.get();
        throw std::invalid_argument("Unknown primitive ID: " + id);
    };
    const auto* a = find(aid);
    const auto* b = find(bid);
    const bool self = a->robot && b->robot;
    if (aid == bid || (!a->robot && !b->robot) ||
        (self && !i.filter.allows(a->primitive.owner_link, b->primitive.owner_link)))
        throw std::invalid_argument("Illegal collision pair");
    auto d = detail::narrowDistance(*a->object, *b->object);
    d.category = category(*a, *b);
    d.object_a = aid;
    d.object_b = bid;
    d.owner_link_a = a->primitive.owner_link;
    d.owner_link_b = b->primitive.owner_link;
    d.object_a_is_robot = a->robot;
    d.object_b_is_robot = b->robot;
    d.is_self_collision = self;
    return d;
}
Pose3d FclCollisionEngine::primitivePoseWorld(const std::string& id) const {
    auto& i = checked();
    i.requireState();
    for (const auto& e : i.robot)
        if (e->primitive.id == id)
            return {e->object->getTranslation(), Eigen::Quaterniond(e->object->getRotation())};
    const auto it = i.environment.find(id);
    if (it != i.environment.end())
        return {it->second->object->getTranslation(),
                Eigen::Quaterniond(it->second->object->getRotation())};
    throw std::invalid_argument("Unknown primitive ID");
}
std::size_t FclCollisionEngine::robotPrimitiveCount() const { return checked().robot.size(); }
std::size_t FclCollisionEngine::environmentPrimitiveCount() const {
    return checked().environment.size();
}
}  // namespace arm_avoidance
