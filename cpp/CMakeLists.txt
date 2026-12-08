cmake_minimum_required(VERSION 3.20)
project(skywalker_ctrl_sim LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

set(SKYWALKER_ROOT "/home/shm-white/skywalker_ws/skywalker_code" CACHE PATH "Path to skywalker_code repository or archive")

find_package(pybind11 CONFIG REQUIRED)

set(SKYWALKER_SOURCES
    ${SKYWALKER_ROOT}/lib/control/angle.c
    ${SKYWALKER_ROOT}/lib/control/feedforward.c
    ${SKYWALKER_ROOT}/lib/control/feedforward_pid.c
    ${SKYWALKER_ROOT}/lib/control/pid.c
    ${SKYWALKER_ROOT}/lib/control/slew_rate_limiter.c
    ${SKYWALKER_ROOT}/lib/control/motor_velocity.c
    ${SKYWALKER_ROOT}/lib/control/motor_position.c
    ${SKYWALKER_ROOT}/lib/robotics/dual_yaw_motion_allocator.cpp
    ${SKYWALKER_ROOT}/lib/robotics/big_yaw_heading_follower.cpp
    ${SKYWALKER_ROOT}/lib/robotics/swerve.cpp
    ${SKYWALKER_ROOT}/lib/communication/vision_ab_protocol.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/skywalker_bridge.cpp
)

if(EXISTS "${SKYWALKER_ROOT}/lib/robotics/head_imu_vision_controller.cpp")
    list(APPEND SKYWALKER_SOURCES ${SKYWALKER_ROOT}/lib/robotics/head_imu_vision_controller.cpp)
    set(SKYWALKER_HAS_HEAD_IMU_VISION 1)
else()
    list(APPEND SKYWALKER_SOURCES ${SKYWALKER_ROOT}/lib/robotics/inertial_gimbal.cpp)
    set(SKYWALKER_HAS_HEAD_IMU_VISION 0)
endif()

pybind11_add_module(_skywalker_ctrl ${SKYWALKER_SOURCES})

target_include_directories(_skywalker_ctrl PRIVATE
    ${SKYWALKER_ROOT}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/shims
)

target_compile_definitions(_skywalker_ctrl PRIVATE
    CONFIG_SKYWALKER_COMMAND_SERVICE=1
    CONFIG_SKYWALKER_COMMAND_STACK_SIZE=2048
    SKYWALKER_HAS_HEAD_IMU_VISION=${SKYWALKER_HAS_HEAD_IMU_VISION}
)

target_compile_options(_skywalker_ctrl PRIVATE
    -O2
    -Wall
    -Wno-unused-parameter
)

set_target_properties(_skywalker_ctrl PROPERTIES
    LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../sim"
)
