/**
 * @file benchmark_qp_robustness.cpp
 * @brief 分类统计真实轨迹的主求解与重试耗时。
 * @details Phase 5.1 在原始单位验证候选；不改变安全数学，不承诺硬实时。
 */
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>

#include "arm_avoidance_sim/simulation_types.hpp"
using namespace arm_avoidance_sim;
namespace {
std::vector<std::string> parse(const std::string& line) {
    std::vector<std::string> v;
    std::string field;
    bool quoted = false;
    for (std::size_t i = 0; i < line.size(); ++i) {
        char c = line[i];
        if (c == '"') {
            if (quoted && i + 1 < line.size() && line[i + 1] == '"') {
                field += c;
                ++i;
            } else
                quoted = !quoted;
        } else if (c == ',' && !quoted) {
            v.push_back(field);
            field.clear();
        } else
            field += c;
    }
    v.push_back(field);
    return v;
}
}  // namespace
/** @brief 输入 Monte Carlo 逐步 CSV 目录；不混入文件 IO 时间，空类别报告 n=0。 */
int main(int argc, char** argv) {
    try {
        if (argc != 2) throw std::invalid_argument("usage: benchmark_qp_robustness CSV-directory");
        std::map<std::string, std::vector<double>> groups;
        std::size_t total = 0, retry = 0, success = 0, suboptimal = 0, stops = 0, unverified = 0;
        double maxstep = 0;
        for (const auto& entry : std::filesystem::directory_iterator(argv[1])) {
            if (entry.path().filename().string().find("monte_carlo_diagnostic_") != 0 ||
                entry.path().extension() != ".csv")
                continue;
            std::ifstream file(entry.path());
            std::string line;
            std::getline(file, line);
            auto header = parse(line);
            std::map<std::string, std::size_t> cols;
            for (std::size_t j = 0; j < header.size(); ++j) cols[header[j]] = j;
            while (std::getline(file, line)) {
                auto row = parse(line);
                auto get = [&](const std::string& k) -> const std::string& {
                    return row.at(cols.at(k));
                };
                ++total;
                bool used = get("retry_used") == "1", accepted = get("accepted_from") != "NONE";
                double ms = std::stod(get("safety_filter_time_ms"));
                maxstep = std::max(maxstep, ms);
                groups["all_step_ms"].push_back(ms);
                if (get("accepted_from") == "PRIMARY_OPTIMAL")
                    groups["primary_solved_ms"].push_back(std::stod(get("primary_ms")));
                if (get("accepted_from") == "PRIMARY_VERIFIED_SUBOPTIMAL")
                    groups["primary_verified_suboptimal_ms"].push_back(
                        std::stod(get("primary_ms")));
                if (used) {
                    ++retry;
                    success += accepted;
                    groups["retry_only_ms"].push_back(std::stod(get("retry_ms")));
                    groups["retry_step_ms"].push_back(ms);
                }
                suboptimal += get("quality") == "FEASIBLE_SUBOPTIMAL";
                stops += get("safety_status") == "STOP";
                unverified += accepted && get("candidate_verified") != "1";
            }
        }
        std::cout << std::setprecision(10) << "primary_solves=" << total
                  << " verified_suboptimal_accepts=" << suboptimal << " retry_count=" << retry
                  << " retry_success=" << success << " retry_failure=" << retry - success
                  << " STOP=" << stops << " unverified_accepts=" << unverified
                  << " max_step_ms=" << maxstep
                  << " retry_frequency=" << (total ? double(retry) / total : 0) << '\n';
        for (const std::string key : {"primary_solved_ms", "primary_verified_suboptimal_ms",
                                      "retry_only_ms", "retry_step_ms", "all_step_ms"}) {
            auto& v = groups[key];
            auto d = distribution(v);
            std::size_t one = 0, five = 0, ten = 0;
            for (double x : v) {
                one += x > 1;
                five += x > 5;
                ten += x > 10;
            }
            std::cout << key << " n=" << v.size() << " avg=" << d.avg << " p95=" << d.p95
                      << " p99=" << d.p99 << " max=" << d.max << " gt1ms=" << one
                      << " gt5ms=" << five << " gt10ms=" << ten << '\n';
        }
        return unverified ? 1 : 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
