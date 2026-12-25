cmake_minimum_required(VERSION 3.22)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Debug)
endif()

set(CMAKE_PROJECT_NAME bache6020)
project(bache6020 LANGUAGES C ASM)
add_executable(bache6020)

add_subdirectory(cmake/stm32cubemx)
target_sources(bache6020 PRIVATE
    Application/bache6020.c
    Algorithm/pid.c
    BSP/bsp_can.c
    Device/dji_motor.c
)
target_include_directories(bache6020 PRIVATE Application Algorithm BSP Device)
target_link_libraries(bache6020 stm32cubemx)

# 编译后生成 STM32CubeProgrammer 可以直接下载的 HEX。
add_custom_command(TARGET bache6020 POST_BUILD
    COMMAND "${CMAKE_OBJCOPY}" -O ihex "$<TARGET_FILE:bache6020>"
            "$<TARGET_FILE_DIR:bache6020>/bache6020.hex"
    BYPRODUCTS "${CMAKE_CURRENT_BINARY_DIR}/bache6020.hex"
    VERBATIM
)
