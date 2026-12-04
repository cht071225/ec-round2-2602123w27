cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
# 任务书 2.2 要求 C17
set(CMAKE_C_STANDARD 17)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME ec-round2)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # 板级驱动
    bsp/src/bsp_led.c
    bsp/src/bsp_key.c
    bsp/src/bsp_uart.c
    bsp/src/bsp_usb_cdc.c
    bsp/src/bsp_pwm.c
    # 应用层
    application/src/selfcheck.c
    application/src/servo_map.c
    application/src/joint_cfg.c
    application/src/motion.c
    application/src/interp.c
    application/src/attitude.c
    application/src/telemetry.c
    # 协议层
    protocol/src/crc8.c
    protocol/src/protocol.c
    # 可复用组件
    components/src/mpu6050.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    bsp/inc
    application/inc
    components/inc
    protocol/inc
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# 任务书 2.2：打开 -Wall -Wextra
target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE
    -Wall
    -Wextra
)

# 编译开关：只做舵机方向测试（绕过插补/回零/协议，仅 PWM 往复）
#   cmake --preset Release -DSERVO_DIR_TEST=ON
option(SERVO_DIR_TEST "仅做舵机方向测试：四路 PWM 在 0~180° 匀速往复" OFF)
if(SERVO_DIR_TEST)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE APP_SERVO_DIR_TEST=1)
endif()

# 编译开关：PWM 全量程验证（安全版，关闭输出，舵机不动）
#   cmake --preset Release -DAPP_PWM_RANGE_TEST=ON
option(APP_PWM_RANGE_TEST "验证 PWM 能输出 500~2500us（不使能输出，舵机不动）" OFF)
if(APP_PWM_RANGE_TEST)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE APP_PWM_RANGE_TEST=1)
endif()

# CubeMX 生成的 USB 中间件里有未使用参数（属于厂商代码，不改源码），
# 仅对这两个文件单独关闭该警告，保持整体 0 warning。
set_source_files_properties(
    ${CMAKE_CURRENT_SOURCE_DIR}/USB_DEVICE/App/usbd_cdc_if.c
    ${CMAKE_CURRENT_SOURCE_DIR}/USB_DEVICE/Target/usbd_conf.c
    PROPERTIES COMPILE_OPTIONS "-Wno-unused-parameter"
)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    m          # 插补用到 sqrtf 等数学函数

    # Add user defined libraries
)

# 编译开关：肘关节定点选择（找零位用，其余关节保持零位）
#   cmake --preset Release -DAPP_ELBOW_POS_TEST=ON
option(APP_ELBOW_POS_TEST "肘关节定点选择：按键在 90/105/120/135/150/60/75 之间切换" OFF)
if(APP_ELBOW_POS_TEST)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE APP_ELBOW_POS_TEST=1)
endif()