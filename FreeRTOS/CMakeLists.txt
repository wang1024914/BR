# FreeRTOS 内核构建封装。
#
# 源码保留在 CubeMX 习惯的 Middlewares/FreeRTOS-Kernel 位置（FreeRTOS-LTS
# 202604.01-LTS / Kernel V11.3.1），本文件只负责把它编译成静态库，供
# User/Application 层的任务代码链接。这样根 CMakeLists.txt 不必再列出
# 内核的每一个 .c 文件。
#
# FreeRTOSConfig.h 位于 User/Config，作为 PUBLIC 包含路径向下传递，
# 内核源码和上层应用都能直接 #include "FreeRTOS.h"。

set(FREERTOS_KERNEL_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../Middlewares/FreeRTOS-Kernel)

add_library(freertos_kernel STATIC)

target_sources(freertos_kernel PRIVATE
    ${FREERTOS_KERNEL_DIR}/tasks.c
    ${FREERTOS_KERNEL_DIR}/queue.c
    ${FREERTOS_KERNEL_DIR}/list.c
    ${FREERTOS_KERNEL_DIR}/timers.c
    ${FREERTOS_KERNEL_DIR}/event_groups.c
    ${FREERTOS_KERNEL_DIR}/stream_buffer.c
    ${FREERTOS_KERNEL_DIR}/portable/GCC/ARM_CM7/r0p1/port.c
    ${FREERTOS_KERNEL_DIR}/portable/MemMang/heap_4.c
)

target_include_directories(freertos_kernel PUBLIC
    ${FREERTOS_KERNEL_DIR}/include
    ${FREERTOS_KERNEL_DIR}/portable/GCC/ARM_CM7/r0p1
    ${PROJECT_SOURCE_DIR}/User/Config
)

# FreeRTOSConfig.h 里用到了 CMSIS 的 __disable_irq()/__BKPT()/SystemCoreClock，
# 需要 CMSIS 与 Core/Inc 的包含路径，通过 stm32cubemx 接口库传递。
target_link_libraries(freertos_kernel PUBLIC stm32cubemx)
