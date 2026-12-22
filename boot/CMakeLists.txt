# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.28.0)

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

if(NOT DEFINED ARM_TOOLCHAIN_DIR)
	set(ARM_TOOLCHAIN_DIR "/home/glai/zephyr-sdk-1.0.1/gnu/arm-zephyr-eabi/bin")
endif()

set(CMAKE_C_COMPILER   "${ARM_TOOLCHAIN_DIR}/arm-zephyr-eabi-gcc")
set(CMAKE_OBJCOPY      "${ARM_TOOLCHAIN_DIR}/arm-zephyr-eabi-objcopy")
set(CMAKE_SIZE         "${ARM_TOOLCHAIN_DIR}/arm-zephyr-eabi-size")

project(stm32c552_boot C)

set(WORKSPACE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/..")

add_executable(ebike_boot.elf
	src/startup_stm32c552.c
	src/boot_crc.c
	src/boot_flash.c
	src/boot_main.c
)

target_include_directories(ebike_boot.elf PRIVATE
	src
	"${WORKSPACE_ROOT}/common"
	"${WORKSPACE_ROOT}/modules/hal/cmsis_6/CMSIS/Core/Include"
	"${WORKSPACE_ROOT}/modules/hal/stm32/stm32cube/stm32c5xx/dfp/Include"
	"${WORKSPACE_ROOT}/modules/hal/stm32/stm32cube/stm32c5xx/drivers/ll"
)

target_compile_definitions(ebike_boot.elf PRIVATE
	STM32C552xx
	USE_FULL_LL_DRIVER
)

target_compile_options(ebike_boot.elf PRIVATE
	-mcpu=cortex-m33
	-mthumb
	-mfpu=fpv5-sp-d16
	-mfloat-abi=soft
	-Os
	-std=gnu11
	-Wall
	-Wextra
	-Werror
	-ffunction-sections
	-fdata-sections
	-fno-common
	-fno-exceptions
)

target_link_options(ebike_boot.elf PRIVATE
	-mcpu=cortex-m33
	-mthumb
	-mfloat-abi=soft
	-T "${CMAKE_CURRENT_SOURCE_DIR}/stm32c552_boot.ld"
	-nostdlib
	-Wl,--gc-sections
	-Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/ebike_boot.map
)

target_link_libraries(ebike_boot.elf PRIVATE gcc)

set_target_properties(ebike_boot.elf PROPERTIES
	LINK_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/stm32c552_boot.ld"
)

add_custom_command(TARGET ebike_boot.elf POST_BUILD
	COMMAND "${CMAKE_OBJCOPY}" -O binary
		"$<TARGET_FILE:ebike_boot.elf>"
		"${CMAKE_CURRENT_BINARY_DIR}/ebike_boot.bin"
	COMMAND "${CMAKE_OBJCOPY}" -O ihex
		"$<TARGET_FILE:ebike_boot.elf>"
		"${CMAKE_CURRENT_BINARY_DIR}/ebike_boot.hex"
	COMMAND "${CMAKE_SIZE}" --format=berkeley "$<TARGET_FILE:ebike_boot.elf>"
	COMMENT "Generating ebike_boot.bin / ebike_boot.hex and checking 8 KiB footprint"
)
