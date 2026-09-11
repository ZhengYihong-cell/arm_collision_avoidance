cmake_minimum_required(VERSION 3.20)

project(
    arm_collision_avoidance
    VERSION 0.1.0
    LANGUAGES CXX
)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/apps")
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# 工程只编译 C++。保留脚本显式传入的 C 编译器信息，不假装已执行 C 编译器检测。
message(STATUS "CMAKE_C_COMPILER=${CMAKE_C_COMPILER} (recorded; project language is CXX)")
message(STATUS "CMAKE_CXX_COMPILER=${CMAKE_CXX_COMPILER}")

# 传递依赖也优先使用已安装的 Config 包。当前 Boost 提供 BoostConfig.cmake，
# 避免 Pinocchio/coal 的间接查找进入 CMake 4 已移除的 FindBoost 旧模块。
# 未提供 Config 的依赖仍可按 CMake 标准回退到 Find 模块，不更换任何库。
set(CMAKE_FIND_PACKAGE_PREFER_CONFIG TRUE)

find_package(Eigen3 CONFIG REQUIRED)
find_package(fcl CONFIG REQUIRED)
find_package(pinocchio CONFIG REQUIRED)
find_package(yaml-cpp CONFIG REQUIRED)
find_package(OsqpEigen CONFIG REQUIRED)

# 名称已通过当前 Conda package 的 *Targets.cmake 核实，不猜测命名空间。
foreach(dependency IN ITEMS Eigen3::Eigen fcl pinocchio::pinocchio
                            yaml-cpp::yaml-cpp OsqpEigen::OsqpEigen)
    if(NOT TARGET "${dependency}")
        message(FATAL_ERROR "Required imported target was not exported: ${dependency}")
    endif()
    message(STATUS "Verified imported target: ${dependency}")
endforeach()

add_library(arm_avoidance_core STATIC
    src/collision/collision_engine.cpp
    src/collision/fcl_adapter.cpp
    src/config/collision_model_config.cpp
    src/model/pinocchio_robot_model.cpp
    src/model/composite_robot_model.cpp
    src/collision/composite_collision_model.cpp
    src/config/robot_system_config.cpp
    src/config/config_loader.cpp
    src/safety/safety_filter.cpp
    src/safety/safety_candidate_verifier.cpp
    src/safety/distance_constraint_builder.cpp
    src/safety/cbf_constraint_builder.cpp
    src/safety/safety_qp_builder.cpp
    src/solver/qp_solver.cpp
)
add_library(arm_avoidance::core ALIAS arm_avoidance_core)
target_include_directories(arm_avoidance_core PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
)
target_compile_features(arm_avoidance_core PUBLIC cxx_std_17)
# Phase 3 使用 FCL 解析 primitives，Pinocchio 仍只做运动学，无 mesh/ROS runtime。
target_link_libraries(arm_avoidance_core PUBLIC Eigen3::Eigen yaml-cpp::yaml-cpp
    PRIVATE pinocchio::pinocchio fcl OsqpEigen::OsqpEigen)

add_executable(dependency_smoke apps/dependency_smoke.cpp)
target_link_libraries(dependency_smoke PRIVATE
    arm_avoidance::core
    Eigen3::Eigen
    fcl
    pinocchio::pinocchio
    yaml-cpp::yaml-cpp
    OsqpEigen::OsqpEigen
)

add_executable(fr3_model_info apps/fr3_model_info.cpp)
target_link_libraries(fr3_model_info PRIVATE arm_avoidance::core)
add_executable(benchmark_fr3_kinematics benchmarks/benchmark_fr3_kinematics.cpp)
target_link_libraries(benchmark_fr3_kinematics PRIVATE arm_avoidance::core)
target_compile_definitions(benchmark_fr3_kinematics PRIVATE
    ARM_AVOIDANCE_DEFAULT_ROBOT_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/fr3/robot.yaml"
)

include(CTest)
if(BUILD_TESTING)
    add_executable(test_types tests/test_types.cpp)
    target_link_libraries(test_types PRIVATE arm_avoidance::core)
    add_test(NAME types COMMAND test_types)

    add_executable(test_foundation tests/test_foundation.cpp)
    target_link_libraries(test_foundation PRIVATE arm_avoidance::core)
    add_test(NAME foundation COMMAND test_foundation "${CMAKE_CURRENT_SOURCE_DIR}/environment.yml")

    add_test(NAME dependency_smoke COMMAND dependency_smoke)
    add_executable(test_fr3_robot_model tests/test_fr3_robot_model.cpp)
    target_link_libraries(test_fr3_robot_model PRIVATE arm_avoidance::core)
    add_test(NAME fr3_robot_model COMMAND test_fr3_robot_model
        "${CMAKE_CURRENT_SOURCE_DIR}/config/fr3/robot.yaml")
    add_executable(test_fr3_model_asset tests/test_fr3_model_asset.cpp)
    target_link_libraries(test_fr3_model_asset PRIVATE arm_avoidance::core)
    add_test(NAME fr3_model_asset COMMAND test_fr3_model_asset
        "${CMAKE_CURRENT_SOURCE_DIR}/config/fr3/robot.yaml")
endif()

# 编译告警仅附加于本工程目标，不修改第三方导入目标或关闭第三方告警。
set(arm_avoidance_targets arm_avoidance_core dependency_smoke fr3_model_info benchmark_fr3_kinematics)
if(BUILD_TESTING)
    list(APPEND arm_avoidance_targets test_types test_foundation test_fr3_robot_model test_fr3_model_asset)
endif()
foreach(project_target IN LISTS arm_avoidance_targets)
    target_compile_options(${project_target} PRIVATE
        "$<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall;-Wextra;-Wpedantic>"
    )
endforeach()

# Phase 3 距离层应用及测试。
foreach(app IN ITEMS fr3_collision_info benchmark_fr3_collision)
 if(app STREQUAL "fr3_collision_info")
  add_executable(${app} apps/${app}.cpp)
 else()
  add_executable(${app} benchmarks/${app}.cpp)
 endif()
 target_link_libraries(${app} PRIVATE arm_avoidance::core)
 target_compile_definitions(${app} PRIVATE ARM_AVOIDANCE_PROJECT_ROOT="${CMAKE_CURRENT_SOURCE_DIR}")
 target_compile_options(${app} PRIVATE -Wall -Wextra -Wpedantic)
endforeach()
if(BUILD_TESTING)
 foreach(test IN ITEMS collision_primitives fr3_collision_engine collision_broadphase)
  add_executable(test_${test} tests/test_${test}.cpp)
  target_include_directories(test_${test} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
  target_link_libraries(test_${test} PRIVATE arm_avoidance::core fcl)
  target_compile_options(test_${test} PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME ${test} COMMAND test_${test} "${CMAKE_CURRENT_SOURCE_DIR}")
  set_tests_properties(${test} PROPERTIES TIMEOUT 120)
 endforeach()
endif()
if(BUILD_TESTING)
 find_program(ARM_AVOIDANCE_ASSET_PYTHON NAMES python3 REQUIRED)
 add_test(NAME collision_assets COMMAND "${ARM_AVOIDANCE_ASSET_PYTHON}"
  "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_collision_assets.py" "${CMAKE_CURRENT_SOURCE_DIR}"
  "$<TARGET_FILE:fr3_collision_info>")
 set_tests_properties(collision_assets PROPERTIES TIMEOUT 60)
endif()

if(BUILD_TESTING)
 # SRDF 仅由独立测试解析，核心运行时仍只读取固化 YAML。
 find_package(tinyxml2 CONFIG REQUIRED)
 add_executable(test_fr3_collision_semantics tests/test_fr3_collision_semantics.cpp)
 target_include_directories(test_fr3_collision_semantics PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
 target_link_libraries(test_fr3_collision_semantics PRIVATE arm_avoidance::core fcl tinyxml2::tinyxml2)
 target_compile_options(test_fr3_collision_semantics PRIVATE -Wall -Wextra -Wpedantic)
 add_test(NAME fr3_collision_semantics COMMAND test_fr3_collision_semantics "${CMAKE_CURRENT_SOURCE_DIR}")
 set_tests_properties(fr3_collision_semantics PROPERTIES TIMEOUT 30)
endif()

# Phase 4: core APIs remain independent of offline fixture/search helpers.
if(BUILD_TESTING)
 foreach(test IN ITEMS distance_gradients cbf_constraints qp_solver safety_filter safety_candidate_verifier qp_robustness)
  add_executable(test_${test} tests/test_${test}.cpp)
  target_include_directories(test_${test} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/support")
  target_link_libraries(test_${test} PRIVATE arm_avoidance::core)
  target_compile_options(test_${test} PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME ${test} COMMAND test_${test} "${CMAKE_CURRENT_SOURCE_DIR}")
  set_tests_properties(${test} PROPERTIES TIMEOUT 120)
 endforeach()
endif()

foreach(app IN ITEMS fr3_cbf_qp_demo fr3_qp_reference benchmark_fr3_safety_filter)
 if(app STREQUAL "fr3_cbf_qp_demo" OR app STREQUAL "fr3_qp_reference")
  add_executable(${app} apps/${app}.cpp)
 else()
  add_executable(${app} benchmarks/${app}.cpp)
 endif()
 target_include_directories(${app} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/support")
 target_link_libraries(${app} PRIVATE arm_avoidance::core)
 target_compile_definitions(${app} PRIVATE ARM_AVOIDANCE_PROJECT_ROOT="${CMAKE_CURRENT_SOURCE_DIR}")
 target_compile_options(${app} PRIVATE -Wall -Wextra -Wpedantic)
endforeach()

# Phase 5 simulation is an optional, separate library; core never depends on it.
option(BUILD_KINEMATIC_SIMULATION "Build offline kinematic simulation" ON)
if(BUILD_KINEMATIC_SIMULATION)
 add_library(arm_avoidance_sim STATIC src/sim/closed_loop_simulator.cpp
  src/sim/joint_space_attractor.cpp src/sim/simulation_types.cpp)
 target_include_directories(arm_avoidance_sim PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
 target_link_libraries(arm_avoidance_sim PUBLIC arm_avoidance::core)
 target_compile_options(arm_avoidance_sim PRIVATE -Wall -Wextra -Wpedantic)
 add_executable(fr3_closed_loop_demo apps/fr3_closed_loop_demo.cpp)
 target_link_libraries(fr3_closed_loop_demo PRIVATE arm_avoidance_sim)
 target_compile_definitions(fr3_closed_loop_demo PRIVATE ARM_AVOIDANCE_PROJECT_ROOT="${CMAKE_CURRENT_SOURCE_DIR}")
 target_compile_options(fr3_closed_loop_demo PRIVATE -Wall -Wextra -Wpedantic)
endif()
if(BUILD_KINEMATIC_SIMULATION)
 add_executable(search_phase5_scenarios EXCLUDE_FROM_ALL tools/search_phase5_scenarios.cpp)
 target_include_directories(search_phase5_scenarios PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/support")
 target_link_libraries(search_phase5_scenarios PRIVATE arm_avoidance_sim)
 target_compile_options(search_phase5_scenarios PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(BUILD_KINEMATIC_SIMULATION)
 foreach(app IN ITEMS fr3_phase5_monte_carlo benchmark_fr3_closed_loop benchmark_qp_robustness)
  if(app STREQUAL "benchmark_fr3_closed_loop" OR app STREQUAL "benchmark_qp_robustness")
   add_executable(${app} benchmarks/${app}.cpp)
  else()
   add_executable(${app} apps/${app}.cpp)
  endif()
  target_link_libraries(${app} PRIVATE arm_avoidance_sim)
  target_compile_definitions(${app} PRIVATE ARM_AVOIDANCE_PROJECT_ROOT="${CMAKE_CURRENT_SOURCE_DIR}")
  target_compile_options(${app} PRIVATE -Wall -Wextra -Wpedantic)
 endforeach()
endif()

if(BUILD_KINEMATIC_SIMULATION AND BUILD_TESTING)
 foreach(test IN ITEMS closed_loop_simulator phase5_scenarios phase5_discrete_safety)
  add_executable(test_${test} tests/test_${test}.cpp)
  target_link_libraries(test_${test} PRIVATE arm_avoidance_sim)
  target_compile_options(test_${test} PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME ${test} COMMAND test_${test} "${CMAKE_CURRENT_SOURCE_DIR}")
  set_tests_properties(${test} PROPERTIES TIMEOUT 120)
 endforeach()
endif()

# Phase 6 extends the same model/collision/filter/simulation pipeline.
if(BUILD_KINEMATIC_SIMULATION AND BUILD_TESTING)
 foreach(test IN ITEMS composite_robot_model dual_collision_engine dual_distance_gradients dual_safety_filter phase6_scenarios)
  add_executable(test_${test} tests/test_${test}.cpp)
  target_include_directories(test_${test} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/support" "${CMAKE_CURRENT_SOURCE_DIR}/src")
  target_link_libraries(test_${test} PRIVATE arm_avoidance_sim fcl)
  target_compile_options(test_${test} PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME ${test} COMMAND test_${test} "${CMAKE_CURRENT_SOURCE_DIR}")
  set_tests_properties(${test} PROPERTIES TIMEOUT 120)
 endforeach()
endif()

if(BUILD_KINEMATIC_SIMULATION)
 add_executable(search_phase6_scenarios EXCLUDE_FROM_ALL tools/search_phase6_scenarios.cpp)
 add_executable(dual_fr3_closed_loop_demo apps/dual_fr3_closed_loop_demo.cpp)
 foreach(app IN ITEMS search_phase6_scenarios dual_fr3_closed_loop_demo)
  target_include_directories(${app} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/support")
  target_link_libraries(${app} PRIVATE arm_avoidance_sim)
  target_compile_definitions(${app} PRIVATE ARM_AVOIDANCE_PROJECT_ROOT="${CMAKE_CURRENT_SOURCE_DIR}")
  target_compile_options(${app} PRIVATE -Wall -Wextra -Wpedantic)
 endforeach()
endif()

if(BUILD_KINEMATIC_SIMULATION)
 foreach(app IN ITEMS dual_fr3_monte_carlo benchmark_dual_fr3_safety_filter benchmark_composite_robot_model)
  if(app STREQUAL "dual_fr3_monte_carlo")
   add_executable(${app} apps/${app}.cpp)
  else()
   add_executable(${app} benchmarks/${app}.cpp)
  endif()
  target_include_directories(${app} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/support")
  target_link_libraries(${app} PRIVATE arm_avoidance_sim)
  target_compile_definitions(${app} PRIVATE ARM_AVOIDANCE_PROJECT_ROOT="${CMAKE_CURRENT_SOURCE_DIR}")
  target_compile_options(${app} PRIVATE -Wall -Wextra -Wpedantic)
 endforeach()
endif()
