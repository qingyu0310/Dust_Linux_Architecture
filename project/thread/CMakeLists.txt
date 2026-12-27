# ============================================================================
#
# project/thread/CMakeLists.txt —— 业务线程装配
#
# 每个线程一个目录 + 自己的 Kconfig 开关；注册源直接进可执行程序
#
# ============================================================================

if(CONFIG_TRD_TEST)
    target_sources(dust_app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/test/trd_test.cpp)
    target_include_directories(dust_app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/test)
endif()

if(CONFIG_TRD_ETHERCAT)
    target_sources(dust_app PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/ethercat/trd_ethercat.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/ethercat/ecat_app.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/ethercat/ecat_boot.cpp)
    target_include_directories(dust_app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/ethercat)
endif()

if(CONFIG_TRD_IMU)
    target_sources(dust_app PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/imu/trd_imu.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/imu/imu_config.cpp)
    target_include_directories(dust_app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/imu)
endif()

if(CONFIG_TRD_CHASSIS)
    target_sources(dust_app PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/chassis/trd_chassis.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/chassis/chassis_config.cpp)
    target_include_directories(dust_app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/chassis)
endif()

if(CONFIG_TRD_GIMBAL)
    target_sources(dust_app PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/gimbal/trd_gimbal.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/gimbal/gimbal_config.cpp)
    target_include_directories(dust_app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/gimbal)
endif()

if(CONFIG_TRD_VISION)
    target_sources(dust_app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/vision/trd_vision.cpp)
    target_include_directories(dust_app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/vision)
endif()

if(CONFIG_TRD_FRICTION)
    target_sources(dust_app PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/friction/trd_friction.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/friction/friction_config.cpp)
    target_include_directories(dust_app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/friction)
endif()
