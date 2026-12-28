# BR 用户代码登记表
#
# 约定：本文件是 User/ 下所有源文件的唯一登记入口。
# 新增一个 .c 就登记一行，新增一个带头文件的目录就在下面补一条包含路径，
# 不要依赖通配符（file(GLOB ...)），避免新增文件后忘记重新配置。

target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    Alogorithm/pid.c

    Control/Sky_extension.c
    Control/Sky_gripper.c
    Control/Sky_lift.c
    Control/Sky_pickup.c

    BSP/bsp_can.c
    Control/Chassis_lift.c
    Control/Climb/climb.c

    Config/board_config.c

    Control/Chassis/chassis_control.c
    Control/Chassis/mecanum.c

    Device/Motor/dji_motor.c
    Device/Motor/dm_motor.c
    Device/Motor/dm4310_v12.c
    Device/Motor/dm4340p.c
    Device/Motor/m2006.c
    Device/Motor/rs02_motor.c

    Device/Remote/remote_control.c
    Device/Remote/remote_revice.c

    ../vofa+/vofa.cpp
)

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/Alogorithm
    ${CMAKE_CURRENT_SOURCE_DIR}/BSP
    ${CMAKE_CURRENT_SOURCE_DIR}/Config
    ${CMAKE_CURRENT_SOURCE_DIR}/Control
    ${CMAKE_CURRENT_SOURCE_DIR}/Control/Climb
    ${CMAKE_CURRENT_SOURCE_DIR}/Control/Chassis
    ${CMAKE_CURRENT_SOURCE_DIR}/Device/Motor
    ${CMAKE_CURRENT_SOURCE_DIR}/Device/Remote
    ${CMAKE_CURRENT_SOURCE_DIR}/../vofa+
)

target_link_libraries(${CMAKE_PROJECT_NAME} m)

# FreeRTOS 应用层：只在使用 RTOS 时编译并链接内核
if(BR_START_FREERTOS)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        Application/freertos_start.c
    )

    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/Application
    )

    target_link_libraries(${CMAKE_PROJECT_NAME} freertos_kernel)
endif()
