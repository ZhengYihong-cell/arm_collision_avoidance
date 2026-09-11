/**
 * @file test_dual_collision_engine.cpp
 * @brief 500 个双臂姿态的完整过滤穷举与树查询对照。
 * @details Phase 6 固定基座组合模型；统一 world/m、rad/rad/s，不涉及动力学或硬件。
 */
#include <iomanip>
#include <map>

#include "collision/fcl_adapter.hpp"
#include "dual_fr3_support.hpp"
using namespace dual_support;
/** @brief 穷举只在测试内使用；分别核对所有类别最小距离和完整活跃集。 */
int main(int argc, char** argv) {
    try {
        require(argc == 2, "root");
        Fixture f(argv[1]);
        auto& model = *f.system.model;
        const auto& cc = f.system.collision;
        require(cc.primitives.size() == 60, "60 original primitives");
        CollisionPairFilter filter(cc.disabled_pairs);
        auto single = loadCollisionModelConfig(
            std::filesystem::path(argv[1]) / "config/fr3/collision_model.yaml",
            std::filesystem::path(argv[1]) / "config/fr3/collision_pairs.yaml");
        CollisionPairFilter original(single.disabled_pairs);
        std::set<std::string> ids;
        int cross = 0;
        for (const auto& a : cc.primitives) {
            require(ids.insert(a.id).second, "Unique primitive ID");
            for (const auto& b : cc.primitives) {
                if (a.robot_instance != b.robot_instance) {
                    require(filter.allows(a.owner_link, b.owner_link), "Cross pair enabled");
                    ++cross;
                } else {
                    auto strip = [](const std::string& s) { return s.substr(s.find('/') + 1); };
                    require(filter.allows(a.owner_link, b.owner_link) ==
                                original.allows(strip(a.owner_link), strip(b.owner_link)),
                            "Official intra SRDF");
                }
            }
        }
        require(cross == 1800, "900 undirected inter-arm pairs");
        require(filter.allows("left/link1", "right/link3"), "No accidental cross-arm SRDF filter");
        std::vector<std::unique_ptr<fcl::CollisionObjectd>> objects;
        for (const auto& p : cc.primitives)
            objects.push_back(std::make_unique<fcl::CollisionObjectd>(detail::geometry(p)));
        std::mt19937 rng(20260911);
        double maxerror = 0;
        std::array<std::size_t, collision_category_count> coverage{};
        for (int iteration = 0; iteration < 500; ++iteration) {
            const auto q = sample(model, rng);
            require(model.isWithinPositionLimits(q), "Physical sample");
            f.engine.updateRobotState(q);
            for (std::size_t k = 0; k < objects.size(); ++k) {
                const auto& p = cc.primitives[k];
                objects[k]->setTransform(detail::transform(model.framePoseWorld(p.frame_name)) *
                                         detail::transform(p.local_pose));
                objects[k]->computeAABB();
            }
            std::map<std::string, DistanceResult> all;
            std::array<double, collision_category_count> minima;
            minima.fill(std::numeric_limits<double>::infinity());
            for (std::size_t j = 0; j < objects.size(); ++j)
                for (std::size_t k = j + 1; k < objects.size(); ++k) {
                    const auto& a = cc.primitives[j];
                    const auto& b = cc.primitives[k];
                    if (!filter.allows(a.owner_link, b.owner_link)) continue;
                    auto d = detail::narrowDistance(*objects[j], *objects[k]);
                    d.category = a.robot_instance != b.robot_instance
                                     ? CollisionConstraintCategory::INTER_ARM
                                     : a.self_category;
                    d.object_a = a.id;
                    d.object_b = b.id;
                    minima[categoryIndex(d.category)] =
                        std::min(minima[categoryIndex(d.category)], d.distance_m);
                    all.emplace(std::min(a.id, b.id) + "|" + std::max(a.id, b.id), d);
                }
            for (auto cat :
                 {CollisionConstraintCategory::SELF_LEFT, CollisionConstraintCategory::SELF_RIGHT,
                  CollisionConstraintCategory::INTER_ARM}) {
                auto got = f.engine.queryMinimumCategory(cat);
                double error = std::abs(got.distance_m - minima[categoryIndex(cat)]);
                maxerror = std::max(maxerror, error);
                require(error < 1e-7, "Category minimum mismatch");
            }
            auto global = f.engine.queryMinimumSelfDistance();
            require(std::abs(global.distance_m - *std::min_element(minima.begin(), minima.end())) <
                        1e-7,
                    "Global minimum mismatch");
            for (double threshold : {0., .1}) {
                std::map<std::string, DistanceResult> wanted;
                for (const auto& pair : all)
                    if (pair.second.in_collision || pair.second.distance_m <= threshold)
                        wanted.insert(pair);
                auto active = f.engine.queryActiveDistances(threshold);
                require(active.size() == wanted.size(), "Active count mismatch");
                for (const auto& d : active) {
                    const auto key = d.object_a + "|" + d.object_b;
                    require(wanted.count(key), "Missing/unexpected cross pair");
                    const auto& w = wanted.at(key);
                    require(w.category == d.category && w.in_collision == d.in_collision &&
                                std::abs(w.distance_m - d.distance_m) < 1e-7,
                            "Category/distance mismatch");
                    ++coverage[categoryIndex(d.category)];
                    wanted.erase(key);
                }
                require(wanted.empty(), "No pair omitted");
            }
        }
        for (std::size_t k = 0; k < 3; ++k)
            require(coverage[k] > 0, "Every robot category covered");
        std::cout << std::setprecision(12)
                  << "dual_q=500 minimum_mismatch=0 active_mismatch=0 max_error=" << maxerror
                  << " cross_pairs=900\n";
        for (std::size_t k = 0; k < 3; ++k)
            std::cout << categoryName(static_cast<CollisionConstraintCategory>(k))
                      << " active_pair_checks=" << coverage[k] << '\n';
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
