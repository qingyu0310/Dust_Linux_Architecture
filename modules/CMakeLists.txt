# ============================================================================
#
# modules/CMakeLists.txt —— 设备模块能力
#
# 模块只提供设备能力：不注册线程、不读项目配置
# 各模块按 CONFIG_DUST_MOD_DEV_* 累加源文件，最后统一建库
#
# ============================================================================

set(MODULE_SOURCES "")

if(CONFIG_DUST_MOD_DEV_IMU)
    list(APPEND MODULE_SOURCES imu/imu.cpp)
endif()

if(CONFIG_DUST_MOD_DEV_GIMBAL)
    list(APPEND MODULE_SOURCES
        gimbal/gimbal.cpp
        gimbal/tasks/gimbal_guard.cpp
        gimbal/tasks/normal_coop.cpp
        gimbal/tasks/solo_axis.cpp
        gimbal/tasks/small_yaw_calib.cpp
        gimbal/tasks/down_pitch_calib.cpp)
endif()

if(CONFIG_DUST_MOD_DEV_FRICTION)
    list(APPEND MODULE_SOURCES
        friction/feeder.cpp
        friction/friction.cpp)
endif()

if(MODULE_SOURCES)
    add_library(framework_modules STATIC ${MODULE_SOURCES})
    target_include_directories(framework_modules PUBLIC ${PROJECT_SOURCE_DIR})
    target_link_libraries(framework_modules PUBLIC framework_core framework_algorithm framework_topic)
endif()
