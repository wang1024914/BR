target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/Alogorithm/pid.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/freertos_start.c
    ${CMAKE_CURRENT_SOURCE_DIR}/BSP/bsp_can.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Config/board_config.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Control/Chassis/chassis_control.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Control/Chassis/mecanum.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Device/Motor/dji_motor.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Device/Remote/remote_revice.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../vofa+/vofa.cpp
)

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/Alogorithm
    ${CMAKE_CURRENT_SOURCE_DIR}/Application
    ${CMAKE_CURRENT_SOURCE_DIR}/BSP
    ${CMAKE_CURRENT_SOURCE_DIR}/Config
    ${CMAKE_CURRENT_SOURCE_DIR}/Control/Chassis
    ${CMAKE_CURRENT_SOURCE_DIR}/Device/Motor
    ${CMAKE_CURRENT_SOURCE_DIR}/Device/Remote
    ${CMAKE_CURRENT_SOURCE_DIR}/../vofa+
)

target_link_libraries(${CMAKE_PROJECT_NAME} m)
