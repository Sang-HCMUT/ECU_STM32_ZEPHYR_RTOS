# SPDX-License-Identifier: Apache-2.0

set(ECU_ROOT ${CMAKE_CURRENT_LIST_DIR}/..)

if(CONFIG_ECU_COMMON)
  zephyr_include_directories(${ECU_ROOT}/common)

  zephyr_library_named(ecu_common)
  zephyr_library_sources(
    ${ECU_ROOT}/common/can_rx_table.c
    ${ECU_ROOT}/common/eps_logic.c
    ${ECU_ROOT}/common/eps_mode.c
    ${ECU_ROOT}/common/abs_logic.c
    ${ECU_ROOT}/common/airbag_logic.c
    ${ECU_ROOT}/common/airbag_state.c
    ${ECU_ROOT}/common/wheel_speed.c
  )
endif()

if(CONFIG_ECU_CAN)
  # Global, so every user of can_rx_table.h sees the same table layout.
  zephyr_compile_definitions(CAN_RX_TABLE_MAX=CONFIG_ECU_CAN_MAX_SUBSCRIPTIONS)
  zephyr_include_directories(${ECU_ROOT}/include)

  zephyr_library_named(ecu_can)
  zephyr_library_sources(${ECU_ROOT}/lib/ecu_can/ecu_can.c)
endif()

if(CONFIG_WHEEL_ENCODER OR CONFIG_HBRIDGE)
  zephyr_include_directories(${ECU_ROOT}/include)
endif()

if(CONFIG_WHEEL_ENCODER)
  zephyr_library_named(drivers__sensor__wheel_encoder)
  zephyr_library_sources(${ECU_ROOT}/drivers/sensor/wheel_encoder/wheel_encoder.c)
endif()

if(CONFIG_HBRIDGE)
  zephyr_library_named(drivers__motor__hbridge)
  zephyr_library_sources(${ECU_ROOT}/drivers/motor/hbridge/hbridge.c)
endif()
