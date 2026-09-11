/**
 * @file test_foundation.cpp
 * @brief 验证计时器、配置解析和未实现算法的拒绝行为，并编译所有公开接口。
 * @details 输入为 YAML 文件/文本和空框架对象，输出运行时检查结果；调用 Stopwatch、
 * ConfigLoader 和 SafetyFilter，不实现机器人算法。计时单位 ms，无空间计算，
 * 接口仍遵守 world/m/rad/rad/s/s/ms；属于离线测试，允许异常、分配和终端 I/O。
 */
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <type_traits>

#include "arm_avoidance/collision/collision_engine.hpp"
#include "arm_avoidance/common/timing.hpp"
#include "arm_avoidance/config/config_loader.hpp"
#include "arm_avoidance/model/robot_model.hpp"
#include "arm_avoidance/safety/cbf_constraint.hpp"
#include "arm_avoidance/safety/safety_filter.hpp"
#include "arm_avoidance/solver/qp_solver.hpp"

namespace {

/** @brief 提供不会被 NDEBUG 禁用的断言。 */
void require(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

/** @brief 检查调用必须明确拒绝，避免未来改动意外返回伪安全结果。 */
template <typename Function>
void expectUnimplemented(Function&& function) {
    bool rejected = false;
    try {
        function();
    } catch (const std::logic_error& error) {
        rejected = std::string(error.what()) == "Not implemented in Phase 1";
    }
    require(rejected, "Phase 1 algorithm operation must throw the documented logic_error");
}

}  // namespace

/** @brief 运行初始化工具与安全框架契约测试；只判断时钟单调性，不断言性能预算。 */
int main(int argc, char* argv[]) {
    static_assert(std::is_abstract_v<arm_avoidance::RobotModel>);
    static_assert(std::is_abstract_v<arm_avoidance::CollisionEngine>);
    static_assert(std::is_abstract_v<arm_avoidance::QpSolver>);
    try {
        arm_avoidance::Stopwatch watch;
        const double before = watch.elapsedMilliseconds();
        const double after = watch.elapsedMilliseconds();
        require(std::isfinite(before) && before >= 0.0 && after >= before, "Monotonic stopwatch");
        watch.reset();
        require(watch.elapsedMilliseconds() >= 0.0, "Stopwatch reset");

        require(argc == 2, "Expected the source environment.yml fixture path");
        const auto file_yaml = arm_avoidance::ConfigLoader::loadFile(argv[1]);
        require(file_yaml["name"].as<std::string>() == "arm_avoid", "ConfigLoader file YAML");

        const auto yaml = arm_avoidance::ConfigLoader::loadString("test:\n  value: 123\n");
        require(yaml["test"]["value"].as<int>() == 123, "ConfigLoader valid YAML");
        bool malformed_rejected = false;
        try {
            (void)arm_avoidance::ConfigLoader::loadString("test: [unterminated");
        } catch (const YAML::Exception&) {
            malformed_rejected = true;
        }
        require(malformed_rejected, "Malformed YAML must not become default configuration");

        arm_avoidance::SafetyFilter filter;
        require(!filter.ready(), "Phase 1 filter must never claim readiness");
        expectUnimplemented([&filter] { filter.initialize("not_loaded_in_phase_1.yml"); });
        expectUnimplemented([&filter] { filter.updateObstacles({}); });
        expectUnimplemented([&filter] { (void)filter.step({}); });
        require(!filter.ready(), "Rejected operations must not change readiness");

        std::cout << "Foundation: timer, YAML errors, abstract interfaces, fail-explicit filter: "
                     "PASSED\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Foundation FAILED: " << error.what() << '\n';
        return 1;
    }
}
