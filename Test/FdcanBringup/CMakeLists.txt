# FDCAN 内部回环自测固件。
#
# 这是一个独立的可执行文件：复用 Core/ 里真实的时钟与外设初始化代码，
# 但自己有 main()，不链接 FreeRTOS，也不参与主固件 BR 的构建。
#
# 编译：
#   cmake -S . -B build/Test-Fdcan -DBR_BUILD_TESTS=ON \
#         -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake
#   cmake --build build/Test-Fdcan --target br_fdcan_bringup
#
# 注意：主固件 BR 也会在同一构建目录里生成，两个 ELF 共用全局的
#       -Wl,-Map=BR.map，以最后链接的为准；只看 .elf 即可。

add_executable(br_fdcan_bringup
    ${CMAKE_CURRENT_SOURCE_DIR}/fdcan_bringup.c

    # 与主固件完全相同的 CubeMX 生成层（唯独不编译 main.c，
    # 因为本固件要有自己的 main()，而时钟配置在这里单独复制了一份）
    ${PROJECT_SOURCE_DIR}/Core/Src/gpio.c
    ${PROJECT_SOURCE_DIR}/Core/Src/fdcan.c
    ${PROJECT_SOURCE_DIR}/Core/Src/usart.c
    ${PROJECT_SOURCE_DIR}/Core/Src/stm32h7xx_it.c
    ${PROJECT_SOURCE_DIR}/Core/Src/stm32h7xx_hal_msp.c
    ${PROJECT_SOURCE_DIR}/Core/Src/stm32h7xx_hal_timebase_tim.c
    ${PROJECT_SOURCE_DIR}/Core/Src/syscalls.c
    ${PROJECT_SOURCE_DIR}/Core/Src/sysmem.c
    ${PROJECT_SOURCE_DIR}/startup_stm32h723xx.s
)

# STM32_Drivers 是 OBJECT 库（HAL + system_stm32h7xx.c），
# stm32cubemx 是提供头文件路径与宏的 INTERFACE 库。
target_link_libraries(br_fdcan_bringup PRIVATE
    stm32cubemx
    STM32_Drivers
)
