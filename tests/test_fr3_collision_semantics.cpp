/**
 * @file test_fr3_collision_semantics.cpp
 * @brief 独立核对官方 SRDF、YAML 和实际运行过滤，禁止人为添加或遗漏 pair。
 * @details XML 使用 TinyXML2，与离线 ElementTree 提取器独立；YAML 经生产加载器读取。
 * 只验证初始化语义及距离查询，不计算 Jacobian/CBF；距离单位 m，法向仍为 B -> A。
 */
#include <tinyxml2.h>

#include <fstream>
#include <iomanip>

#include "collision_test_support.hpp"
using namespace test_support;
namespace {
using Pair = std::pair<std::string, std::string>;
using PairMap = std::map<Pair, std::string>;
/** @brief TinyXML2 独立读取原始 XML，保留全部 owner 和 reason。 */
PairMap readOfficial(const std::filesystem::path& path) {
    tinyxml2::XMLDocument document;
    require(document.LoadFile(path.string().c_str()) == tinyxml2::XML_SUCCESS,
            "Read official generated SRDF");
    const auto* root = document.FirstChildElement("robot");
    require(root && root->Attribute("name") && std::string(root->Attribute("name")) == "fr3",
            "SRDF robot name");
    PairMap result;
    for (const auto* node = root->FirstChildElement("disable_collisions"); node;
         node = node->NextSiblingElement("disable_collisions")) {
        require(node->Attribute("link1") && node->Attribute("link2") && node->Attribute("reason"),
                "SRDF attributes");
        std::string a = node->Attribute("link1"), b = node->Attribute("link2"),
                    reason = node->Attribute("reason");
        require(!a.empty() && !b.empty() && !reason.empty() && a != b, "Nonempty SRDF entry");
        if (b < a) std::swap(a, b);
        require(result.emplace(Pair{a, b}, reason).second, "No duplicate SRDF pair");
    }
    return result;
}
/** @brief 独立从生产配置建立对照映射，验证输出已规范化且无重复。 */
PairMap readConfig(const std::vector<DisabledCollisionPair>& pairs) {
    PairMap result;
    for (const auto& p : pairs) {
        require(p.link_a < p.link_b, "Canonical YAML pair");
        require(result.emplace(Pair{p.link_a, p.link_b}, p.reason).second,
                "No duplicate YAML pair");
    }
    return result;
}
}  // namespace
/** @brief 完整官方语义一致性、关键 pair 和实际 runtime 排除测试。 */
int main(int argc, char** argv) {
    try {
        require(argc == 2, "Expected project root");
        Fixture f(argv[1]);
        const auto official =
            readOfficial(std::filesystem::path(argv[1]) / "models/fr3/generated/fr3.srdf");
        const auto configured = readConfig(f.cc.disabled_pairs);
        require(official == configured, "Full SRDF/YAML pair+reason mismatch");
        require(f.cc.pair_source_type == "official_srdf", "Official semantics provenance");
        std::set<std::string> owners;
        for (const auto& p : f.cc.primitives) owners.insert(p.owner_link);
        PairMap relevant;
        for (const auto& p : official)
            if (owners.count(p.first.first) && owners.count(p.first.second)) relevant.insert(p);
        const auto effective = readConfig(effectiveDisabledPairs(f.cc));
        require(relevant == effective, "Relevant pair/reason mismatch");
        require(official.size() == 23 && relevant.size() == 20, "Pinned official inventory");
        CollisionPairFilter filter(effectiveDisabledPairs(f.cc));
        for (const Pair& p :
             std::vector<Pair>{{"link1", "link3"}, {"link3", "link5"}, {"link5", "link7"}})
            require(!filter.allows(p.first, p.second) && !filter.allows(p.second, p.first),
                    "Required official Never pair disabled symmetrically");
        for (const Pair& p : std::vector<Pair>{{"link0", "link5"}, {"link1", "link7"}})
            require(!official.count(p) && filter.allows(p.first, p.second) &&
                        filter.allows(p.second, p.first),
                    "Official enabled non-neighbor preserved");
        require(!owners.count("link8") && official.count({"link4", "link8"}) && f.engine.ready(),
                "SRDF owner without geometry accepted");
        // 查询所有有限距离 pair，确认真正 manager callback 应用了完整官方语义。
        std::set<Pair> queried;
        for (const auto& d : f.engine.queryActiveDistances(10.0)) {
            Pair pair{d.owner_link_a, d.owner_link_b};
            if (pair.second < pair.first) std::swap(pair.first, pair.second);
            require(pair.first != pair.second && !official.count(pair),
                    "Runtime queried an official disabled pair");
            queried.insert(pair);
        }
        std::size_t enabled = 0;
        for (auto a = owners.begin(); a != owners.end(); ++a)
            for (auto b = std::next(a); b != owners.end(); ++b)
                if (!official.count({*a, *b})) {
                    ++enabled;
                    require(queried.count({*a, *b}), "Runtime omitted enabled owner pair");
                }
        std::cout << "Official disable_collisions=" << official.size()
                  << " runtime relevant=" << relevant.size() << " enabled owner pairs=" << enabled
                  << "\nFull / relevant YAML vs TinyXML2 SRDF: mismatches=0\n";
        for (const auto& p : official)
            std::cout << p.first.first << " / " << p.first.second << " / " << p.second
                      << " / effective=" << relevant.count(p.first) << '\n';
        const auto reference = f.engine.queryMinimumSelfDistance();
        std::cout << std::setprecision(12) << "Reference closest enabled pair:\n";
        printResult(reference);
        require(!reference.in_collision && reference.distance_m > 0,
                "STOP: official enabled pair collides at reference q");
        require(reference.nearest_points_valid && reference.normal_valid,
                "Separated reference witnesses/normal valid");
        require(reference.owner_link_a != "link1" || reference.owner_link_b != "link3",
                "Old disabled pair excluded");
        std::cout
            << "Key disabled/enabled pairs, absent link8 primitives, runtime filtering: PASS\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
