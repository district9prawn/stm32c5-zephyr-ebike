/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Bare-metal Cortex-M33 startup and ECC-aware NMI handler for STM32C552CET6 bootloader.
 */

#include <stdint.h>

#include "stm32c5xx.h"
#include "stm32c5xx_ll_flash.h"
#include "stm32c5xx_ll_icache.h"

extern uint32_t _estack;
extern uint32_t _sidata;
extern uint32_t _sdata;
extern uint32_t _edata;
extern uint32_t _sbss;
extern uint32_t _ebss;

/* Set by NMI_Handler whenever a main-flash double-bit ECC error (ECCD) occurs */
volatile uint32_t g_boot_ecc_fault = 0U;

extern void boot_main(void) __attribute__((noreturn));
extern void boot_fatal_recovery(void) __attribute__((noreturn));

void Reset_Handler(void) __attribute__((noreturn));
void NMI_Handler(void);
void HardFault_Handler(void) __attribute__((noreturn));
void Default_Handler(void) __attribute__((noreturn));

void Reset_Handler(void)
{
	uint32_t *src = &_sidata;
	uint32_t *dst = &_sdata;

	while (dst < &_edata) {
		*dst++ = *src++;
	}

	dst = &_sbss;
	while (dst < &_ebss) {
		*dst++ = 0U;
	}

	boot_main();
}

/*
 * Per RM0522 §6.8.5, double-bit ECC errors (FLASH_ECCDETR.ECCD) in main user
 * flash always generate an NMI (SBS_ECCNMIR only masks OTP/EDATA/RO areas).
 * Clear ECCD, invalidate ICACHE if enabled, and latch g_boot_ecc_fault so the
 * flash validator cleanly rejects the corrupted bank without faulting repeatedly.
 */
void NMI_Handler(void)
{
	if (LL_FLASH_IsActiveFlag_ECCD(FLASH) != 0U) {
		LL_FLASH_ClearFlag_ECCD(FLASH);
		if (LL_ICACHE_IsEnabled(ICACHE) != 0U) {
			LL_ICACHE_Invalidate(ICACHE);
		}
		g_boot_ecc_fault = 1U;
		__DSB();
		return;
	}

	/* Unexpected non-ECC NMI: enter safe recovery */
	boot_fatal_recovery();
}

void HardFault_Handler(void)
{
	boot_fatal_recovery();
}

void Default_Handler(void)
{
	boot_fatal_recovery();
}

typedef void (*vector_fn_t)(void);

__attribute__((section(".isr_vector"), used))
const vector_fn_t g_boot_vector_table[16] = {
	(vector_fn_t)&_estack, /* Initial MSP */
	Reset_Handler,         /* Reset */
	NMI_Handler,           /* NMI (Flash ECCD) */
	HardFault_Handler,     /* HardFault */
	Default_Handler,       /* MemManage */
	Default_Handler,       /* BusFault */
	Default_Handler,       /* UsageFault */
	Default_Handler,       /* SecureFault */
	0,                     /* Reserved */
	0,                     /* Reserved */
	0,                     /* Reserved */
	Default_Handler,       /* SVCall */
	Default_Handler,       /* DebugMon */
	0,                     /* Reserved */
	Default_Handler,       /* PendSV */
	Default_Handler,       /* SysTick */
};
