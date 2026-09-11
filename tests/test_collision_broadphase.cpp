/**
 * @file test_collision_broadphase.cpp
 * @brief 500 个真实限位随机姿态的 broad-phase 与穷举 oracle 对比。
 * @details 初始化负责分配与配置，周期查询复用几何；位置和距离单位 m，姿态局部到 world，法向 B ->
 * A。 不计算 Jacobian/CBF/QP，不声明硬实时；错误输入显式抛出，实例不可并发共享。
 */
#include <iomanip>

#include "collision_test_support.hpp"
using namespace test_support;
int main(int argc, char** argv) {
    try {
        require(argc == 2, "Expected project root");
        Fixture f(argv[1]);
        Oracle oracle(f);
        std::mt19937 rng(20260911);
        Obstacle sphere;
        sphere.id = "env_sphere";
        sphere.size = Eigen::Vector3d(.07, 0, 0);
        sphere.position_world = Eigen::Vector3d(.4, .2, .45);
        Obstacle box;
        box.id = "env_box";
        box.type = ObstacleType::BOX;
        box.size = Eigen::Vector3d(.1, .2, .3);
        box.position_world = Eigen::Vector3d(-.4, -.3, .4);
        Obstacle capsule;
        capsule.id = "env_capsule";
        capsule.type = ObstacleType::CAPSULE;
        capsule.size = Eigen::Vector3d(.05, .2, 0);
        capsule.position_world = Eigen::Vector3d(.1, -.4, .6);
        f.engine.setObstacles({sphere, box, capsule});
        CollisionPrimitive sp;
        sp.radius_m = .07;
        CollisionPrimitive bp;
        bp.type = CollisionShapeType::BOX;
        bp.size_m = box.size;
        CollisionPrimitive cp;
        cp.type = CollisionShapeType::CAPSULE;
        cp.radius_m = .05;
        cp.length_m = .2;
        for (const auto& pair : std::vector<std::pair<Obstacle, CollisionPrimitive>>{
                 {sphere, sp}, {box, bp}, {capsule, cp}})
            oracle.environment.emplace_back(
                pair.first.id,
                std::make_unique<fcl::CollisionObjectd>(
                    detail::geometry(pair.second),
                    detail::transform({pair.first.position_world, pair.first.orientation_world})));
        int self_collision = 0, environment_collision = 0, positive_self = 0;
        int configurations = 500, first500_self = 0, first500_environment = 0;
        std::map<std::string, int> owner_contacts;
        double max_error = 0;
        std::size_t active_pairs = 0;
        for (int n = 0; n < configurations; ++n) {
            const auto q = sample(f.model, rng);
            require(f.model.isWithinPositionLimits(q), "Sample within real limits");
            f.engine.updateRobotState(q);
            const auto all = oracle.all();
            for (const auto& d : all)
                if (d.is_self_collision && d.in_collision) {
                    const auto a = d.object_a.substr(0, d.object_a.find("_sc"));
                    const auto b = d.object_b.substr(0, d.object_b.find("_sc"));
                    ++owner_contacts[a + "/" + b];
                }
            std::map<std::string, DistanceResult> expected;
            double self_min = std::numeric_limits<double>::infinity(), env_min = self_min;
            for (const auto& d : all) {
                expected.emplace(key(d), d);
                if (d.is_self_collision)
                    self_min = std::min(self_min, d.distance_m);
                else
                    env_min = std::min(env_min, d.distance_m);
            }
            const auto self = f.engine.queryMinimumSelfDistance(),
                       env = f.engine.queryMinimumEnvironmentDistance(),
                       minimum = f.engine.queryMinimumDistance();
            self_collision += self.in_collision;
            positive_self += !self.in_collision && self.distance_m > 0;
            environment_collision += env.in_collision;
            for (const auto& pair : std::vector<std::pair<DistanceResult, double>>{
                     {self, self_min}, {env, env_min}, {minimum, std::min(self_min, env_min)}}) {
                max_error = std::max(max_error, std::abs(pair.first.distance_m - pair.second));
                require(std::abs(pair.first.distance_m - pair.second) < 1e-7,
                        "Minimum distance mismatch q index " + std::to_string(n));
                require(expected.count(key(pair.first)) &&
                            std::abs(expected.at(key(pair.first)).distance_m - pair.second) < 1e-7,
                        "Minimum pair identity/tie mismatch");
            }
            for (double threshold : {0.0, .10}) {
                std::map<std::string, DistanceResult> wanted;
                for (const auto& d : all)
                    if (d.in_collision || d.distance_m <= threshold) wanted.emplace(key(d), d);
                const auto active = f.engine.queryActiveDistances(threshold);
                active_pairs += active.size();
                require(active.size() == wanted.size(),
                        "Active count mismatch at q " + std::to_string(n) + " threshold=" +
                            std::to_string(threshold) + " actual=" + std::to_string(active.size()) +
                            " expected=" + std::to_string(wanted.size()));
                for (const auto& d : active) {
                    const auto it = wanted.find(key(d));
                    require(it != wanted.end(), "Unexpected/duplicate active pair");
                    require(std::abs(d.distance_m - it->second.distance_m) < 1e-7 &&
                                d.in_collision == it->second.in_collision,
                            "Active distance mismatch");
                    wanted.erase(it);
                }
            }
            if (n == 499) {
                first500_self = self_collision;
                first500_environment = environment_collision;
                if (self_collision == 500) {
                    configurations = 2000;
                    std::cout
                        << "First 500 all collide; extending official-model oracle to 2000 q\n";
                }
            }
        }
        for (const auto& p : owner_contacts)
            std::cout << "Full-model collision primitive-pair occurrences " << p.first << "="
                      << p.second << '\n';
        std::cout << std::setprecision(12) << "seed=20260911 configurations=" << configurations
                  << "\nSelf safe=" << configurations - self_collision
                  << " collision=" << self_collision
                  << "\nEnvironment safe=" << configurations - environment_collision
                  << " collision=" << environment_collision
                  << "\nMinimum distance / identity (ties allowed): mismatches=0 max_error="
                  << max_error
                  << "\nActive thresholds 0 and 0.10: mismatches=0 total_returned_pairs="
                  << active_pairs << "\nBroad-phase vs brute-force PASS\n";
        std::cout << "First 500: self safe=" << 500 - first500_self
                  << " collision=" << first500_self
                  << " environment safe=" << 500 - first500_environment
                  << " collision=" << first500_environment
                  << "\nFull official model positive self-distance samples=" << positive_self
                  << '\n';
        require(
            positive_self > 0,
            "STOP: no positive self-distance in full official model; inspect reported owner pairs");
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
