# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)
list(APPEND ZEPHYR_EXTRA_MODULES ${CMAKE_CURRENT_SOURCE_DIR}/../modules/lib/micro-ros-zephyr-module/modules/libmicroros)
list(APPEND ZEPHYR_EXTRA_MODULES ${CMAKE_CURRENT_SOURCE_DIR}/../modules/lib/zscilib)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(blinky)

FILE(GLOB app_sources src/*.c)
target_sources(app PRIVATE src/main.c src/sensor_hub.c src/wifi_manager.c src/device_status.c src/app_fsm.c src/uros_node.c src/uros_allocator.c)
