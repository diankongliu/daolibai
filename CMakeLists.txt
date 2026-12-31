cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME daolibai)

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
    # 用户外设驱动与倒立摆业务层（CubeMX 生成代码不放在这里）
    other/AD/AD.c
    other/Encoder/Encoder.c
    other/Key/Key.c
    other/LED/LED.c
    other/Motor/Motor.c
    other/OLED/OLED.c
    other/OLED/OLED_Data.c
    other/Pendulum/Pendulum.c
    other/PID/PID.c
    other/PWM/PWM.c
    other/RP/RP.c
    other/Serial/Serial.c
    other/State/State.c
    other/Telemetry/Telemetry.c
    other/Timer/Timer.c
)

# 字模文件沿用江协原始大括号写法（每个字模跨两行数据），功能正确，
# 仅关闭该文件的 missing-braces 提示，避免修改原始字模数据。
set_source_files_properties(other/OLED/OLED_Data.c PROPERTIES
    COMPILE_OPTIONS "-Wno-missing-braces"
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    other/AD
    other/Common
    other/Encoder
    other/Key
    other/LED
    other/Motor
    other/OLED
    other/Pendulum
    other/PID
    other/PWM
    other/RP
    other/Serial
    other/State
    other/Telemetry
    other/Timer
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

# OLED_Printf 显示 PID 参数时需要 newlib-nano 的浮点格式化支持。
# 若不链接 _printf_float，%f 输出为空/异常。
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
    -Wl,-u,_printf_float
)

# 生成便于烧录的 HEX/BIN 镜像（ELF 作为调试文件保留在 build 目录）。
add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${CMAKE_BINARY_DIR}/${CMAKE_PROJECT_NAME}.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${CMAKE_BINARY_DIR}/${CMAKE_PROJECT_NAME}.bin
    COMMENT "Generating ${CMAKE_PROJECT_NAME}.hex and ${CMAKE_PROJECT_NAME}.bin"
)
