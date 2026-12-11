# ============================================================================
#
# modules/CMakeLists.txt —— 设备模块能力
#
# 模块只提供设备能力：不注册线程、不读项目配置
#
# ============================================================================

add_library(framework_modules STATIC
    imu/imu.cpp)
target_include_directories(framework_modules PUBLIC ${PROJECT_SOURCE_DIR})
target_link_libraries(framework_modules PUBLIC framework_core framework_algorithm framework_topic)
