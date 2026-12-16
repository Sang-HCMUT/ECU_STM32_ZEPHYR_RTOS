# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)
# Shared ECU settings first, then this node's prj.conf (which wins)
if(NOT DEFINED CONF_FILE)
  set(CONF_FILE ${CMAKE_CURRENT_LIST_DIR}/../common/ecu_app.conf ${CMAKE_CURRENT_LIST_DIR}/prj.conf)
endif()

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(ecu_airbag)

target_sources(app PRIVATE src/main.c src/mpu6050.c)
