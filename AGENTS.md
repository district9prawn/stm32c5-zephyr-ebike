# AGENTS.md

Project guide for AI assistants working in `/home/glai/github/stm32c5-zephyr-ebike`.

## Hardware: Board & MCU

- **Board**: WeAct Studio STM32C552CET6 Core Board (custom Zephyr board `weact_stm32c552_core`)
- **MCU**: STM32C552CET6 — ARM Cortex-M33, 512 KB Flash, 128 KB SRAM, STM32 HAL2 (`CONFIG_STM32_HAL2=y`)
- **System Clocks** (configured in `boards/weact/weact_stm32c552_core/weact_stm32c552_core.dts`):
  - External crystal: 8 MHz HSE (`clk_hse`)
  - `PSIS` / `SYSCLK` / `HCLK` / `APB1` / `APB2` / `APB3`: **144 MHz** (all bus prescalers = 1)
  - `PSIDIV3` / `CK48`: **48 MHz** (USB)
  - `LSI`: 32 kHz (RTC)
  - `ADCDAC` kernel clock: configured in `app/src/main.c` to `PSIS / 4` = **36 MHz**

## Zephyr Workspace Layout

- **Workspace root**: `/home/glai/github/stm32c5-zephyr-ebike` (West workspace on Zephyr 4.5.99 with `hal_stm32`, `cmsis_6`, and `segger` modules)
- **Application**: `app/`
  - `app/src/main.c` — main application, LED blink loop, TIM1 & ADC1 LL setup, Zephyr ADC1 ISR
  - `app/prj.conf` — GPIO, Zephyr Shell (with DTR check), USB device stack next (`CDC_ACM`)
  - `app/app.overlay` — routes `zephyr,shell-uart` to USB CDC ACM (`cdc_acm_uart0` on `zephyr_udc0`)
  - `app/CMakeLists.txt` — adds `..` to `BOARD_ROOT` so the custom board is discovered automatically
- **Board files**: `boards/weact/weact_stm32c552_core/`
  - `weact_stm32c552_core.dts`, `weact_stm32c552_core_defconfig`, `board.cmake`, `board.yml`
- **Reference STM32Cube project**: `/home/glai/github/WeAct-stm32c5-ebike/` (bare-metal CubeMX/HAL/LL project used as reference for STM32C5 peripheral setup)

## Pins & Peripherals Currently in Use

| Pin | Signal / Alias | Configuration | Purpose |
| --- | --- | --- | --- |
| `PE2` | `led0` (`user_led`) | GPIO output, active-high (board DTS + Zephyr GPIO API in `app/src/main.c`) | User LED toggled every 1 s in `main()` |
| `PA0` | `sw0` (`user_button`) | GPIO input, pull-up, active-low (board DTS `gpio-keys`) | On-board User Key button (defined in DTS) |
| `PA1` | `ADC1_IN1` | Analog input, no pull (STM32 LL in `app/src/main.c:adc1_init()`) | Single-ended ADC1 rank-1 input, 8-cycle sample time, triggered on `TIM1_OC1` rising edges at 1 kHz |
| `PA9` / `PA10` | `USART1` TX / RX | 115200 baud (board DTS, `zephyr,console = &usart1`) | UART console (`printf` output) |
| `PA11` / `PA12` | `USB` DM / DP (`zephyr_udc0`) | Full-speed USB CDC ACM (`app/app.overlay` + `app/prj.conf`) | Zephyr shell (`"STM32C552 eBike Shell"`, `zephyr,shell-uart`) |

### Internal / Non-GPIO Peripherals

- **TIM1** (`app/src/main.c:tim1_init()` via STM32 LL, no GPIO pin routed):
  - Configured in up-counting PWM1 mode on CH1 with `PSC = 199`, `ARR = 0x2CF` (719), `CCR1 = 0x12C` (300) → **1 kHz** (`144 MHz / 200 / 720`).
  - `CC1E` and `MOE` (`LL_TIM_EnableAllOutputs`) are enabled so internal `TIM1_OC1` rising edges trigger `ADC1`.
- **ADC1** (`app/src/main.c:adc1_init()` & `adc1_calibrate_and_enable()` via STM32 LL):
  - Triggered by `LL_ADC_REG_TRIG_TIM1_OC1` on rising edges, overwrite on overrun, self-calibrated in single-ended mode.
  - `ADC1_IRQn` (IRQ 32) is registered with Zephyr using `IRQ_CONNECT(ADC1_IRQn, 0, adc1_isr, NULL, 0)` and `irq_enable(ADC1_IRQn)`.
  - `adc1_isr()` clears EOC, stores the 12-bit reading in global `volatile int32_t adc1_value`, and increments global `volatile uint32_t adc1_irq_count`.
- **Other DTS-enabled peripherals**: `rtc`, `crc`, `rng`, `iwdg`, `die_temp`, `vref`.
- **Important**: `adc1` and `timers1` are intentionally left `status = "disabled"` in devicetree (`CONFIG_ADC` and `CONFIG_SENSOR` are unset) so Zephyr drivers do not conflict with direct LL register/IRQ ownership.

## STM32C5 LL Development Notes

- STM32C5 uses HAL2 where LL drivers (`stm32c5xx_ll_*.h`) are header-only `static inline` functions and `USE_FULL_LL_DRIVER` is already defined globally by `modules/hal/stm32`.
- Include Zephyr's portable LL wrapper headers (`<stm32_ll_adc.h>`, `<stm32_ll_tim.h>`, `<stm32_ll_rcc.h>`, `<stm32_ll_bus.h>`, `<stm32_ll_gpio.h>`) along with `<soc.h>` and `<zephyr/irq.h>`. No extra Kconfig `USE_STM32_LL_*` flags are needed.
- Always register peripheral interrupts with Zephyr (`IRQ_CONNECT` / `irq_enable`) rather than bare CMSIS `*_IRQHandler` functions and `NVIC_EnableIRQ`.

## Building and Flashing

**Always activate the project's Python virtual environment before running any `west` commands**, and make sure SEGGER J-Link is on `PATH` (VS Code adds it automatically, but standalone shells may not):

```bash
source /home/glai/github/stm32c5-zephyr-ebike/.venv/bin/activate
export PATH="/opt/SEGGER/JLink_Linux_V1014_x86_64:$PATH"

# Incremental rebuild (uses cached board/app in build/)
west build

# Pristine rebuild if board/DTS/Kconfig/CMake layout changes
west build -p always -b weact_stm32c552_core app

# Flash over SWD using the default J-Link runner (--device=STM32C552CE --speed=4000)
west flash
```

## Debugging with JLinkExe

**Do not use `west debug`.** Debug manually with `JLinkExe` located under `/opt`:

```bash
/opt/SEGGER/JLink_Linux_V1014_x86_64/JLinkExe -device STM32C552CE -if SWD -speed 4000 -autoconnect 1
```

Useful workflow for inspecting symbols, setting breakpoints, and verifying memory:

1. Find symbol addresses and instruction addresses in `build/zephyr/zephyr.elf` using the Zephyr SDK toolchain (`/home/glai/zephyr-sdk-1.0.1/gnu/arm-zephyr-eabi/bin/`):
   ```bash
   /home/glai/zephyr-sdk-1.0.1/gnu/arm-zephyr-eabi/bin/arm-zephyr-eabi-nm -n build/zephyr/zephyr.elf | grep -E " (adc1_isr|adc1_value|adc1_irq_count)$"
   /home/glai/zephyr-sdk-1.0.1/gnu/arm-zephyr-eabi/bin/arm-zephyr-eabi-objdump -d --disassemble=adc1_isr build/zephyr/zephyr.elf
   ```
2. Common `JLinkExe` commands (can also be piped via stdin for automated checks):
   - `r` — reset and halt target
   - `SetBP <hex_addr>` — set hardware breakpoint (prints a handle number, e.g., `Handle = 1`)
   - `ClrBP <handle>` — clear breakpoint by handle (`ClrBPAll` is not supported in this version)
   - `g` / `h` — resume / halt CPU
   - `sleep <ms>` — wait in batch scripts
   - `regs` — print CPU registers (`PC`, `CycleCnt`, etc.)
   - `mem32 <hex_addr> <count>` — read 32-bit words from RAM/peripherals
   - `g` then `q` — leave the MCU running before exiting
3. Note that `DBGMCU` is not configured to freeze `TIM1` on CPU halt, so `TIM1` keeps triggering ADC conversions while the core is halted at a breakpoint; to measure the true trigger rate, clear breakpoints, let the target free-run (`g`, `sleep <ms>`, `h`), and compare `adc1_irq_count` and `CycleCnt`.
