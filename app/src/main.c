/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdio.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/irq.h>

#include <soc.h>
#include <stm32_ll_adc.h>
#include <stm32_ll_bus.h>
#include <stm32_ll_gpio.h>
#include <stm32_ll_rcc.h>
#include <stm32_ll_tim.h>

#include "boot_mgr.h"
#include "cyphal_can.h"

/* 1000 msec = 1 sec */
#define SLEEP_TIME_MS   1000

#define ADC_ENABLE_TIMEOUT_MS              (2UL)
#define ADC_CALIBRATION_TIMEOUT_MS         (228UL)
#define ADC_DELAY_CALIB_ENABLE_CPU_CYCLES  (LL_ADC_DELAY_CALIB_ENABLE_ADC_CYCLES * 32U)

/* The devicetree node identifier for the "led0" alias. */
#define LED0_NODE DT_ALIAS(led0)

static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(LED0_NODE, gpios);

volatile int32_t adc1_value = 0;
volatile uint32_t adc1_irq_count = 0U;
volatile int cyphal_boot_selftest_result = -1;
volatile int cyphal_shell_boot_selftest_result = -1;

static void adc1_isr(const void *arg)
{
	ARG_UNUSED(arg);

	if ((LL_ADC_IsActiveFlag_EOC(ADC1) != 0UL) &&
	    (LL_ADC_IsEnabledIT_EOC(ADC1) != 0UL)) {
		LL_ADC_ClearFlag_EOC(ADC1);
		adc1_value = LL_ADC_REG_ReadConversionData(ADC1);
		adc1_irq_count++;
	}
}

static void adc1_init(void)
{
	/* Configure ADC kernel clock: PSIS (144 MHz) / 4 = 36 MHz */
	LL_RCC_SetADCDACPrescaler(LL_RCC_ADCDAC_PRESCALER_4);
	LL_RCC_SetADCDACClockSource(LL_RCC_ADCDAC_CLKSOURCE_PSIS);
	LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_ADC12);

	/* Configure ADC1 regular group triggered on TIM1_OC1 rising edges */
	LL_ADC_REG_SetTriggerSource(ADC1, LL_ADC_REG_TRIG_TIM1_OC1);
	LL_ADC_REG_SetTriggerEdge(ADC1, LL_ADC_REG_TRIG_RISING);
	LL_ADC_REG_SetOverrun(ADC1, LL_ADC_REG_OVR_DATA_OVERWRITTEN);

	/* Configure regular sequencer: rank 1 -> ADC1_IN1 (PA1), single-ended */
	LL_ADC_REG_SetSequencerRanks(ADC1, LL_ADC_REG_RANK_1, LL_ADC_CHANNEL_1);
	LL_ADC_SetChannelSamplingTime(ADC1, LL_ADC_CHANNEL_1, LL_ADC_SAMPLINGTIME_8CYCLES);
	LL_ADC_SetChannelSingleDiff(ADC1, LL_ADC_CHANNEL_1, LL_ADC_IN_SINGLE_ENDED);
	LL_ADC_SetChannelPreselection(ADC1, LL_ADC_CHANNEL_1);

	/* Configure PA1 as analog input for ADC1_IN1 */
	LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOA);
	LL_GPIO_SetPinPull(GPIOA, LL_GPIO_PIN_1, LL_GPIO_PULL_NO);
	LL_GPIO_SetPinMode(GPIOA, LL_GPIO_PIN_1, LL_GPIO_MODE_ANALOG);

	/* Register and enable ADC1 conversion complete interrupt with Zephyr */
	IRQ_CONNECT(ADC1_IRQn, 0, adc1_isr, NULL, 0);
	irq_enable(ADC1_IRQn);
}

static int adc1_calibrate_and_enable(ADC_TypeDef *adc)
{
	int64_t tickstart;
	volatile uint32_t wait_loop_index;

	if (LL_ADC_IsEnabled(adc) != 0UL) {
		return 0;
	}

	/* Exit deep power-down mode and enable the internal voltage regulator */
	if (LL_ADC_IsInternalRegulatorEnabled(adc) == 0UL) {
		LL_ADC_DisableDeepPowerDown(adc);
		LL_ADC_EnableInternalRegulator(adc);
		k_busy_wait(LL_ADC_DELAY_INTERNAL_REGUL_STAB_US);
	}

	/* Self-calibrate in single-ended mode while ADC is disabled */
	LL_ADC_StartCalibration(adc, LL_ADC_IN_SINGLE_ENDED);
	tickstart = k_uptime_get();
	while (LL_ADC_IsCalibrationOnGoing(adc) != 0UL) {
		if ((k_uptime_get() - tickstart) > ADC_CALIBRATION_TIMEOUT_MS) {
			if (LL_ADC_IsCalibrationOnGoing(adc) != 0UL) {
				return -1;
			}
		}
	}

	/* Wait the required delay between end of calibration and ADC enable */
	wait_loop_index = (ADC_DELAY_CALIB_ENABLE_CPU_CYCLES >> 1U);
	while (wait_loop_index != 0U) {
		wait_loop_index--;
	}

	/* Clear ADRDY and enable ADC (retry ADEN if cleared by calibration logic) */
	LL_ADC_ClearFlag_ADRDY(adc);
	LL_ADC_Enable(adc);

	tickstart = k_uptime_get();
	while (LL_ADC_IsActiveFlag_ADRDY(adc) == 0UL) {
		if (LL_ADC_IsEnabled(adc) == 0UL) {
			LL_ADC_Enable(adc);
		}

		if ((k_uptime_get() - tickstart) > ADC_ENABLE_TIMEOUT_MS) {
			if (LL_ADC_IsActiveFlag_ADRDY(adc) == 0UL) {
				return -1;
			}
		}
	}

	return 0;
}

static void tim1_init(void)
{
	LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_TIM1);

	/* Timer configuration to reach 1 kHz output frequency (144 MHz / 200 / 720) */
	LL_TIM_SetRepetitionCounter(TIM1, 0U);
	LL_TIM_SetCounterMode(TIM1, LL_TIM_COUNTERMODE_UP);
	LL_TIM_SetAutoReload(TIM1, 0x2CFU);
	LL_TIM_SetPrescaler(TIM1, 199U);
	LL_TIM_SetClockSource(TIM1, LL_TIM_CLK_INTERNAL);

	/* Reload prescaler/ARR/RCR immediately without setting UIF */
	LL_TIM_SetUpdateSource(TIM1, LL_TIM_UPDATESOURCE_COUNTER);
	LL_TIM_GenerateEvent_UPDATE(TIM1);
	LL_TIM_SetUpdateSource(TIM1, LL_TIM_UPDATESOURCE_REGULAR);

	/* Sampling clock prescalers */
	LL_TIM_SetClockDivision(TIM1, LL_TIM_CLOCKDIVISION_DIV1);
	LL_TIM_SetClockDivision2(TIM1, LL_TIM_CLOCKDIVISION2_DIV1);

	/* Configure CH1 output compare in PWM1 mode */
	LL_TIM_OC_SetPolarity(TIM1, LL_TIM_CHANNEL_CH1, LL_TIM_OCPOLARITY_HIGH);
	LL_TIM_OC_SetIdleState(TIM1, LL_TIM_CHANNEL_CH1, LL_TIM_OCIDLESTATE_RESET);
	LL_TIM_OC_SetOverrideState(TIM1, LL_TIM_CHANNEL_CH1, LL_TIM_OCOVERRIDE_RESET);
	LL_TIM_OC_SetBreakMode(TIM1, LL_TIM_CHANNEL_CH1, LL_TIM_OCBREAKMODE_IMMEDIATE);

	LL_TIM_OC_SetMode(TIM1, LL_TIM_CHANNEL_CH1, LL_TIM_OCMODE_PWM1);
	LL_TIM_OC_SetCompareCH1(TIM1, 0x12CU);
	LL_TIM_OC_EnablePreload(TIM1, LL_TIM_CHANNEL_CH1);

	/* Update event management */
	LL_TIM_SetUpdateSource(TIM1, LL_TIM_UPDATESOURCE_REGULAR);
	LL_TIM_EnableUpdateEvent(TIM1);
}

int main(void)
{
	int ret;
	int cyphal_init_ret;
	bool led_state = true;
	uint32_t uptime_sec = 0U;

	/* Take over trial/runtime IWDG early and inspect active dual-bank metadata */
	(void)boot_mgr_init();
	boot_mgr_feed_watchdog();

	if (!gpio_is_ready_dt(&led)) {
		return 0;
	}

	ret = gpio_pin_configure_dt(&led, GPIO_OUTPUT_ACTIVE);
	if (ret < 0) {
		return 0;
	}

	adc1_init();
	tim1_init();

	if (adc1_calibrate_and_enable(ADC1) != 0) {
		printf("ADC1 calibration/enable failed\n");
		return -1;
	}

	/* Arm ADC1 regular group in interrupt mode to trigger on TIM1_OC1 rising edges */
	LL_ADC_ClearFlag_EOC(ADC1);
	LL_ADC_ClearFlag_OVR(ADC1);
	LL_ADC_EnableIT_EOC(ADC1);
	LL_ADC_REG_StartConversion(ADC1);

	/* Enable TIM1 CH1 output (CC1E + MOE) and start the TIM1 counter */
	LL_TIM_CC_EnableChannel(TIM1, LL_TIM_CHANNEL_CH1);
	LL_TIM_EnableAllOutputs(TIM1);
	LL_TIM_EnableCounter(TIM1);

	/* Initialize OpenCyphal CAN-FD (1 Mbps / 8 Mbps) and run boot loopback self-tests */
	cyphal_init_ret = cyphal_can_init(CYPHAL_CAN_DEFAULT_LOOPBACK);
	if (cyphal_init_ret == 0) {
		cyphal_boot_selftest_result = cyphal_can_run_loopback_selftest();
		cyphal_shell_boot_selftest_result = cyphal_can_run_shell_loopback_selftest();
		cyphal_can_print_status();
	} else {
		printf("CYPHAL init failed (%d)\n", cyphal_init_ret);
	}

	while (1) {
		struct cyphal_can_stats can_stats;

		boot_mgr_feed_watchdog();

		ret = gpio_pin_toggle_dt(&led);
		if (ret < 0) {
			return 0;
		}

		led_state = !led_state;

		/* Publish 1 Hz OpenCyphal uavcan.node.Heartbeat.1.0 (verified via loopback) */
		(void)cyphal_can_publish_heartbeat(uptime_sec++, 0U, 0U, 0U);
		cyphal_can_get_stats(&can_stats);

		/*
		 * Confirm active TRIAL image once critical subsystems are healthy:
		 *  - main loop progressed (uptime_sec >= 2)
		 *  - ADC1/TIM1 sensor sampling active (adc1_irq_count > 0)
		 *  - FDCAN initialized and bus not BUS_OFF
		 *  - motor-output inhibit placeholder active
		 */
		if (boot_mgr_is_active_trial() && (uptime_sec >= 2U)) {
			struct boot_health_checks health = {
				.tasks_ok = true,
				.motor_inhibited_ok = true,
				.sensors_ok = (adc1_irq_count > 0U),
				.can_init_ok = (cyphal_init_ret == 0),
				.bus_health_ok = (can_stats.bus_state != CAN_STATE_BUS_OFF) &&
						 (can_stats.bus_state != CAN_STATE_STOPPED),
			};
			(void)boot_mgr_try_confirm(&health);
		}

		printf("LED:%s | ADC1:%ld (irq:%lu) | CAN-FD tx:%lu rx:%lu hb:%lu/%lu err:%lu\n",
		       led_state ? "ON" : "OFF",
		       (long)adc1_value,
		       (unsigned long)adc1_irq_count,
		       (unsigned long)can_stats.tx_complete_irqs,
		       (unsigned long)can_stats.rx_frame_irqs,
		       (unsigned long)can_stats.heartbeat_tx_count,
		       (unsigned long)can_stats.heartbeat_rx_count,
		       (unsigned long)(can_stats.tx_error_irqs +
				       can_stats.heartbeat_verify_errors +
				       can_stats.rx_accept_errors));
		k_msleep(SLEEP_TIME_MS);
	}
	return 0;
}
