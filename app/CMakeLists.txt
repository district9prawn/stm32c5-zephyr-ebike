# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.28.0)

list(APPEND BOARD_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(ebike)

target_include_directories(app PRIVATE
	src
	../common
	third_party/o1heap
	third_party/libcanard
)

target_sources(app PRIVATE
	src/main.c
	src/boot_mgr.c
	src/cyphal_can.c
	src/cyphal_ota.c
	src/cyphal_shell.c
	third_party/o1heap/o1heap.c
	third_party/libcanard/canard.c
)
