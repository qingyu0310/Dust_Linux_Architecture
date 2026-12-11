cmake_minimum_required(VERSION 3.16)
project(linux_vision LANGUAGES CXX)

# ============================================================================
#
# 编译环境
#
# ============================================================================

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# ============================================================================
#
# Kconfig 功能选择：开关写在 Kconfig 文件里，CMake 只消费 CONFIG_*
#
# 生成物：<build>/kconfig/{.config,kconfig.cmake,autoconf.h}
# KCONFIG_CONFIG 可指定一份已存在的 .config 覆盖 Kconfig 里的 default
#
# ============================================================================

set(KCONFIG_CONFIG "" CACHE FILEPATH
    "已存在的 .config；留空表示直接用 Kconfig 文件里的 default")
set(KCONFIG_OUT "${CMAKE_BINARY_DIR}/kconfig" CACHE PATH "Kconfig 生成目录")
set(KCONFIG_PYTHON "python3" CACHE FILEPATH "运行 scripts/kconfig.py 的解释器")

set(_kconfig_inputs "")
if(KCONFIG_CONFIG)
    if(NOT EXISTS "${KCONFIG_CONFIG}")
        message(FATAL_ERROR "Kconfig configuration file not found: ${KCONFIG_CONFIG}")
    endif()
    set(_kconfig_inputs --config "${KCONFIG_CONFIG}")
endif()

execute_process(
    COMMAND "${KCONFIG_PYTHON}" "${PROJECT_SOURCE_DIR}/scripts/kconfig.py" --kconfig "${PROJECT_SOURCE_DIR}/Kconfig" ${_kconfig_inputs} --out "${KCONFIG_OUT}"
    RESULT_VARIABLE _kconfig_result
    OUTPUT_VARIABLE _kconfig_summary
    ERROR_VARIABLE _kconfig_errors)
if(NOT _kconfig_result EQUAL 0)
    message(FATAL_ERROR "Kconfig 求值失败：\n${_kconfig_summary}${_kconfig_errors}")
endif()
message(STATUS "${_kconfig_summary}")

include("${KCONFIG_OUT}/kconfig.cmake")
include_directories("${KCONFIG_OUT}")
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    add_compile_options(-include "${KCONFIG_OUT}/autoconf.h")
endif()

# ============================================================================
#
# 通用依赖
#
# ============================================================================

find_package(Threads REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)

# ============================================================================
#
# 视觉依赖（CONFIG_DUST_VISION_DETECT）：OpenCV / CUDA / TensorRT
#
# 骨架阶段没有视觉业务，相关符号在 algorithm/Kconfig 中已移除，
# 这里整段不再触发。新增视觉能力时把对应 find_package 段加回来。
#
# ============================================================================

if(CONFIG_DUST_VISION_DETECT)
    message(FATAL_ERROR "Dust vision capability is not part of the Linux skeleton")
endif()

# ============================================================================
#
# 装配：架构层各层
#
# 每层一个 target；可裁的源按 CONFIG_* 决定（开关定义在各层 Kconfig）
#
# ============================================================================

# algorithm：算法能力（头文件 + PID 控制器实现）

add_library(framework_algorithm STATIC
    algorithm/controller/pid/pid.cpp)
if(CONFIG_DUST_FLT_QUATERNION_EKF)
    target_sources(framework_algorithm PRIVATE algorithm/filter/quaternion/quaternion.cpp)
endif()
target_include_directories(framework_algorithm PUBLIC ${PROJECT_SOURCE_DIR})
target_link_libraries(framework_algorithm PUBLIC Eigen3::Eigen)

# topic：线程间数据通道契约（纯头文件）

add_library(framework_topic INTERFACE)
target_include_directories(framework_topic INTERFACE ${PROJECT_SOURCE_DIR})

# core：init 注册与启动（始终编译）+ 按 cmd 层能力裁剪的调试/配置源

add_library(framework_core STATIC
    init/startup/Init_entry.cpp
    init/startup/boot_timing.cpp
    init/signal_handler.cpp
    init/thread/thread_fault.cpp)
if(CONFIG_DUST_CMD_CONFIG)
    target_sources(framework_core PRIVATE cmd/config/config.cpp)
endif()
# 各子目录加入全局 include：业务线程仍然只写 #include "thread.hpp" / "Init_entry.hpp"
target_include_directories(framework_core PUBLIC
    ${PROJECT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/init/startup
    ${CMAKE_CURRENT_SOURCE_DIR}/init/thread)
target_link_libraries(framework_core PUBLIC Threads::Threads yaml-cpp)
target_compile_options(framework_core PRIVATE -Wall -Wextra -Wpedantic)

add_subdirectory(shell)
add_subdirectory(modules)
add_subdirectory(drivers)

# ============================================================================
#
# 装配：业务工程
#
# ============================================================================

add_subdirectory(project)
