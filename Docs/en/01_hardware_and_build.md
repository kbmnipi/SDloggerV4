# 01 — Hardware, pinout and build (PlatformIO)

English mirror of `Docs/01_hardware_and_build.md`. Section numbers (`§1..§5.2`), identifiers, pins, hex
constants and tables are identical to the Russian original; the Russian files remain authoritative.

Compact reference for the **BMI160**-based vibration logger. Instrument task: write raw 3-axis acceleration
data (1600 Hz, ±16 g) to a MicroSD card for 1–2 hours for later FFT on a PC (finding the beam resonance
frequency and amplitude).

Decision history, closed findings and former revisions — **`Docs/07_dev_history.md`** (`Docs/en/07_dev_history.md`).
Only the current normative content is kept here.

---

## 1. Hardware

* **Board:** WeAct Studio STM32F405RGT6 Core Board (LQFP64, HSE crystal 8 MHz, LSE watch crystal 32.768 kHz).
* **Accelerometer:** **GY-BMI160** module (Bosch BMI160), wired with 8–10 cm leads to **SPI1**.
  * On a typical GY-BMI160 module the `SA0 (SDO)` pin is pulled to GND (I2C address `0x68`) and in 4-wire SPI
    it works as the **MISO** output.
  * **Entering SPI mode (normative):** the interface is switched to SPI by a single read of register `0x7F`
    (`SPI_WAKEUP`) with `0xFF` sent (`BMI160_SPI_COMM_TEST_ADDR`). Firmware parks `CS` at HIGH and starts the
    first transaction on a falling edge. Bosch's exact wording about mode selection (`SA0/SDO` at start-up)
    still needs checking against BST-BMI160-DS000 — open question **D1** (`Docs/07 §12`); until that check is
    done the norm is: SPI is enabled by reading `0x7F`, and the direction of the CS edges is not a normative
    requirement.
* **Memory card:** onboard MicroSD slot on the WeAct board (bus wired **4-bit**).
  **FAT32, 32 KB cluster, card capacity ≥ 4 GiB** (justification and the mandatory post-mount check —
  `Docs/03 §2.1`). Firmware runs at **1 bit on 24 MHz**: the actual mode and its justification —
  `Docs/03 §2.2`.
* **Power:** bench operation from a KORAD supply / USB; in the field — a **Fanso ER14505M/S** battery
  (Li-SOCl2, 3.6 V, 2.2 Ah) plus, in parallel, a tantalum polymer capacitor **T521X227M016ATE035**
  (220 µF, 16 V, low-ESR) to smooth the SD-card current pulses. The card's pulse-current budget and the
  220 µF droop calculation are a separate hardware task, outside the firmware scope (`Docs/05 §4`).
  Instrument power monitoring — `§2` (VREFINT/PVD) and `Docs/06 §2.1`.
* **Debugger:** WeAct MiniDebugger (SWD + onboard USART).

---

## 2. Exact STM32F405RGT6 pinout (verified against the WeAct schematic)

**This is the project's normative pin table.** `Docs/WEACT_F405_PINOUT.md` is board reference, not the source
of truth.

| Block | Function | MCU pin | Configuration / Important note |
|---|---|---|---|
| **MicroSD (SDIO)** | D0 | **PC8** | AF12, **internal `GPIO_PULLUP`**; in parallel an external **33 kΩ to 3.3 V** (hand soldered). Never remove the internal pull-up regardless of external resistors (`Docs/03 §2.2`). In the current 1-bit mode firmware does not use this line, but the wiring remains |
| | D1 | **PC9** | AF12, **internal `GPIO_PULLUP`** (no external resistor); unused in 1-bit mode |
| | D2 | **PC10** | AF12, **internal `GPIO_PULLUP`** (no external resistor); unused in 1-bit mode |
| | D3 | **PC11** | AF12, board external pull-up **R11 = 100 kΩ** to VDD33 (the R11/R12 chain and the board revision must be checked on the V11 schematic — open question **D2**, `Docs/07 §12`). Code additionally enables the internal pull-up; the rule "internal pull-up on D0–D3 and CMD" applies independently of confirming R11 (`Docs/03 §2.2`) |
| | CMD | **PD2** | AF12, **internal `GPIO_PULLUP`**; in parallel an external **33 kΩ to 3.3 V** (hand soldered). The 100 kΩ belongs to D3, not to CMD |
| | CK | **PC12** | AF12, `GPIO_NOPULL`, 24 MHz (`SDIOCLK 48 MHz / 2`) |
| | Card Detect | **PA8** | Input, **must be `GPIO_PULLUP`**. Card inserted = **HIGH**. The pin is configured by the idempotent `sdio_card_detect_init()` (guard `g_cd_configured`), so the configuration survives `bsp_sdio_reinit()`: `HAL_SD_MspDeInit()` releases only GPIOC/GPIOD. Polled on every main-loop pass with 20 ms debounce (`bsp_sdio_card_present()` → `card_detect_update()`), including during `RECORDING` (`Docs/05 §1`, `Docs/06 §3`) |
| **BMI160 (SPI1)** | SCK (SCL) | **PA5** | AF5, SPI1_SCK (5.25 MHz or 2.625 MHz, Mode 3), **internal `GPIO_PULLUP`** from firmware |
| | MISO (SA0) | **PA6** | AF5, SPI1_MISO, **internal `GPIO_PULLUP`** from firmware |
| | MOSI (SDA) | **PA7** | AF5, SPI1_MOSI, **internal `GPIO_PULLDOWN`** from firmware |
| | CS | **PA4** | GPIO Push-Pull output, active LOW, `GPIO_NOPULL`, rests at HIGH. In parallel an external **33 kΩ to 3.3 V** (hand soldered): it holds `CS` at HIGH before the pin is configured, so during the whole BOOT the sensor remains unselected and in SPI mode. `GPIO_NOPULL` is not a problem: the push-pull output overrides the pull |
| | INT1 | **PB5** | EXTI9_5 input (FIFO fill threshold `FWM`), **rising edge** with Active HIGH at the sensor output (`INT_OUT_CTRL = 0x0A`) |
| **Control** | Button (KEY) | **PC13** | Input, **Active HIGH** (pressed = `1`, `GPIO_PULLDOWN`, external resistor on the board) |
| | LED | **PB2** | Push-Pull output, **Active HIGH** (`1` = lit) |
| **Debug** | UART1 TX / RX | **PA9 / PA10** | AF7, 115200 8N1; disabled by `#define DEBUG_UART 0` in `include/config.h` (`Docs/06 §4`). Default `DEBUG_UART = 1` — bench tests. With `0`: `src/bsp_uart.c` is not compiled, `include/bsp_uart.h` substitutes `static inline` empty bodies for `bsp_uart_init()`, `bsp_uart_printf()`, `bsp_uart_ready()`, `bsp_uart_error_count()` — USART1 is not clocked, PA9/PA10 are not configured, the UART module is not linked. Print call arguments remain expressions (inline function, not a discarding macro), so callers get no `-Wunused-*` |
| | SWD | **PA13 / PA14** | SWDIO / SWCLK |
| **RTC (out of scope)** | LSE | **PC14 / PC15** | Occupied by the 32.768 kHz watch crystal; `HAL_RTC_MODULE_ENABLED` off and FatFs `_FS_NORTC = 1` (§4.2, §4.3); RTC is not introduced into the project (`Docs/04 §1.1`) |
| **Power monitoring** | VREFINT | **ADC1_IN17** | Internal channel (no pin), works **without DMA**, by polling; method — `Docs/06 §2.1`. Implementation: `src/bsp_power.c` (ADC1 `ADC_CLOCK_SYNC_PCLK_DIV4` → 21 MHz, `ADC_SAMPLETIME_84CYCLES` → 4.0 µs, `ADC_CHANNEL_VREFINT`, polling) + hardware `PVD` 2.9 V (`PWR_PVDLEVEL_6`, EXTI16, separate vector `PVD_IRQn`); needs no pin contacts |

The SPI line pulls are a firmware decision, not a board one: `SCK`/`MISO` = `GPIO_PULLUP`, `MOSI` =
`GPIO_PULLDOWN`.

---

## 3. Clocking (84 MHz permanently)

Dynamic frequency switching is forbidden (it would break SDIO clocking).

* **HSE:** 8 MHz (passing `-DHSE_VALUE=8000000` to the compiler is mandatory).
* **PLL:** `PLLM = 8`, `PLLN = 336`, `PLLP = 4`, `PLLQ = 7`.
* **Buses:** `SYSCLK = 84 MHz`, `AHB = 84 MHz`, `APB1 = 42 MHz`, `APB2 = 84 MHz` (`SPI1`),
  `PLL48CK = 48 MHz` (`SDIO`).
* **APB1 timer clock:** with the APB1 prescaler = 2 the clock input of APB1 timers **doubles**, so `TIM2`
  runs at **84 MHz** although PCLK1 = 42 MHz.
* **Flash:** `FLASH_LATENCY_2` (2 wait states), power regulator `PWR_REGULATOR_VOLTAGE_SCALE1`.
* **TIM2 (normative values):** `PSC = 83` → counter **1 MHz** (1 tick = 1 µs; `84 MHz / (83+1)`),
  `ARR = 9999` → update flag every **10000 counts = 10 ms**. The `HAL_TIM` module is disabled — TIM2 is
  configured by registers directly.

---

## 4. Build environment (`platformio.ini`) and HAL 1.28.3 requirements

### 4.1 What `platformio.ini` must contain for the build to be reproducible

* **Platform:** `platform = ststm32@19.1.0` (pulls `framework-stm32cubef4` version **1.28.3**),
  `board = genericSTM32F405RG`, `framework = stm32cube`.
* **Build hooks (without them the project builds differently from what is intended):**
  * `extra_scripts = pre:scripts/link_layout.py` — substitutes the **project's own linker script**
    `scripts/STM32F405RGT6_CCM.ld` via `-Wl,-T,...` (the only way to stop PlatformIO from injecting its own
    `-T`) and reminds that the `RAM:` line in the PlatformIO report **understates** real D1 usage.
  * `extra_scripts = pre:scripts/hal_config.py` — adds `lib/` to `CPPPATH` so that **our**
    `stm32f4xx_hal_conf.h` is found (such an `-I` cannot go into `build_flags`: HAL sources are compiled in an
    earlier clone of the env).
  * `board_build.stm32cube.custom_config_header = yes` — otherwise the platform generates
    `stm32f4xx_hal_conf.h` inside the package itself and our copy is silently ignored.
* **Mandatory flags:** `build_unflags = -Os` (otherwise PlatformIO silently replaces `-O2` with `-Os`),
  `board_build.f_cpu = 84000000L`, `-DHSE_VALUE=8000000`, `-fstack-usage`,
  `-Wl,-Map=${BUILD_DIR}/firmware.map`; in `[env:release]` and `[env:debug]` explicitly repeat
  `build_flags = ${common.build_flags} -O2` (or `-Og -g3`), because inheritance through `extends` loses
  `-DHSE_VALUE=8000000`.
* **Debug/upload path: ST-Link / SWD through openocd with an explicit `transport select swd`.**
  `upload_protocol = stlink`, `debug_tool = stlink`, `monitor_speed = 115200`. Besides these, `debug_server`
  and `upload_command` **must** be present: `ststm32 19.1.0` substitutes `-c "transport select hla_swd"` on its
  own, while `tool-openocd` in this build is xPack **0.12.0**, where the `hla` driver has been removed; such a
  command prints `Debug adapter doesn't support 'hla_swd' transport` and exits with code 1. Working form:
  `-s <packages>/tool-openocd/openocd/scripts -f interface/stlink.cfg -c "transport select swd" -f
  target/stm32f4x.cfg` (the script directory is exactly `tool-openocd/openocd/scripts`). The `dapdirect_swd`
  variant also works, but 0.12.0 marks it DEPRECATED. Serial upload is not used (BOOT0 is not brought out on
  the board, no UART bootloader is written in firmware).
* **HAL F4 1.28.3 quirks:** the Flash latency macro is `FLASH_LATENCY_2` (not `FLASH_LATENCY_2WS`);
  `RCC_OscInitTypeDef` has no `HSEPredivValue` field; core voltage —
  `__HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1)`; a global
  `void SysTick_Handler(void) { HAL_IncTick(); }` is mandatory, otherwise `HAL_Delay()` hangs.
* **Libraries in the repository:** FatFs R0.12c (`ff.c`, `ffconf.h`, `diskio.c`, `integer.h`) and
  `stm32f4xx_hal_conf.h` live in `lib/` so that timeouts and settings stay under git control.

### 4.2 Mandatory HAL modules (`lib/stm32f4xx_hal_conf.h`)

| Module | State | Why |
|---|---|---|
| `HAL_MODULE_ENABLED`, `HAL_CORTEX_MODULE_ENABLED` | enabled | core, SysTick, interrupts |
| `HAL_DMA_MODULE_ENABLED` | **enabled** | DMA2 (SPI1, SDIO) |
| `HAL_GPIO_MODULE_ENABLED` | **enabled** | all pins |
| `HAL_FLASH_MODULE_ENABLED` | **enabled** | required by `HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2)` (it calls `FLASH_SetLatency` internally) |
| `HAL_IWDG_MODULE_ENABLED` | **enabled** | watchdog timer (`src/bsp_iwdg.c`) |
| `HAL_PWR_MODULE_ENABLED` | **enabled** | `PWR_REGULATOR_VOLTAGE_SCALE1`; PVD 2.9 V (`PWR_PVDLEVEL_6`, `PVD_IRQn`) — `src/bsp_power.c`, `Docs/06 §2.1` |
| `HAL_RCC_MODULE_ENABLED` | **enabled** | HSE/PLL/SDMMCCLK |
| `HAL_SD_MODULE_ENABLED` | **enabled** | SDIO |
| `HAL_SPI_MODULE_ENABLED` | **enabled** | SPI1 |
| `HAL_UART_MODULE_ENABLED` | **enabled** | UART1 debug |
| `HAL_TIM_MODULE_ENABLED` | **deliberately disabled** | TIM2 is configured by registers directly; no HAL wrapper needed |
| `HAL_ADC_MODULE_ENABLED` | **enabled** | ADC1 `VREFINT` (channel 17), polling without DMA (`src/bsp_power.c`, `Docs/06 §2.1`, `Docs/03 §1`) |
| `HAL_RTC_MODULE_ENABLED` | disabled | RTC out of scope (`Docs/04 §1.1`) |

Any other state of these macros changes the firmware size and risks the required HAL function simply not being
linked. The comment in the header of `lib/stm32f4xx_hal_conf.h` itself must list the same set.

`TICK_INT_PRIORITY = 0x0F` in that same copy is locked by an `#error` referencing
`Docs/03_sdio_and_dma.md`; the rule itself (SysTick cannot preempt the producer's ISR → HAL timeouts and
`HAL_Delay()` are forbidden inside the ISR) is described in `Docs/03 §1` and `Docs/02 §4`.

### 4.3 Normative FatFs options (`lib/FatFs/ffconf.h`)

The copy is an ST fork (FatFs **R0.12c**, `_FFCONF = 68300` ↔ `_FATFS = 68300`; the original
`option/ccsbcs.c` is absent in the copy, `_CODE_PAGE = 850`). Mandatory values:

| Option | Value | Why |
|---|---|---|
| `_USE_LFN` | **0** | 8.3 names (`LOG_0001.BIN`). `_USE_LFN = 2` would add ~512 B to the **stack** (against the 4 KiB MSP), `= 3` uses `malloc` (against `§5`) |
| `_USE_FASTSEEK` | **0** | no benefit: the file is written by sequential appending, cluster navigation is not needed. If the option ever becomes necessary, place `cltbl` in `.ccmram` (the cost is static application memory, not stack: `Docs/07 §10`) |
| `_USE_EXPAND` | **0** | `f_expand` is never called; pre-allocating clusters for VLOG is not used (`Docs/03 §2.1`) |
| `_FS_NORTC` | **1** | no RTC (`Docs/04 §1.1`, §4.2) |
| `_FS_EXFAT` | **0** | FAT32 |
| `_MIN_SS` / `_MAX_SS` | **512** / **512** | SD sector; a fixed size simplifies buffer checks in `diskio.c` |
| `_FS_READONLY` | **0** | write |
| `_FS_MINIMIZE` | **0** | `f_opendir`/`f_readdir` (free-name search, `Docs/04 §1.1`), `f_getfree` (remaining space estimate), `f_lseek` (resuming append after L1, `Docs/03 §2.6`) and `f_stat` are needed |
| `_FS_TINY` | **0** | with `_FS_TINY = 1` `FIL` loses its own buffer and write behaviour changes |
| `_FS_REENTRANT` | **0** | no RTOS, single thread |
| `_FS_LOCK` | **2** | `_FS_LOCK` counts **open files** (not volumes, not `f_opendir`): one open log plus one housekeeping file |
| `_USE_STRFUNC`, `_USE_CHMOD`, `_USE_LABEL`, `_USE_FIND`, `_FS_RPATH` | **0** | unused |
| `f_truncate` ban | — | fixed in `Docs/03 §2.5`; FatFs has no option for this ban, so the rule is held by code and review |

### 4.4 `_Inbox/` — reference-only

* `_Inbox/bmi160.c`, `_Inbox/bmi160.h`, `_Inbox/bmi160_defs.h` — **the official Bosch BMI160 SensorAPI, used
  only as a reference for bit fields and constants. Not part of the build** (no `.c` from `_Inbox` is compiled)
  and must not be added to the build without a separate decision.
* Record the origin explicitly: the Bosch BMI160_SensorAPI repository (link and file version —
  `_Inbox/Hardware_source.md`) + the WeAct Studio repository for the board.
* `_Inbox/PDF/` and `*.pdf` are git-ignored.
* Code cites build artifacts as evidence (`nm` on `firmware.elf`, "confirmed by firmware.map"), while `*.map`,
  `*.elf`, `*.lst` are git-ignored, so a **textual memory report** must land in git: `arm-none-eabi-size -A`
  output for both builds plus the `.su` summary. The `.su` summary **is not** the stack peak (it adds mutually
  exclusive branches): the peak is computed from the worst call chain + ISR nesting.
* The report is stored in **`Docs/reference/mem_report.txt`**, **not** in `Docs/build/…`: the `build/` rule in
  `.gitignore` silences any directory named `build`, including a project one. `Docs/reference/` also holds
  datasheet/RM0090 extracts cited by Docs (PDFs are forbidden in git).

---

## 5. Memory rule (critical for DMA!)

STM32F405 has two RAM regions:
1. **D1 SRAM (`0x20000000`, 128 KB):** accessible to both the CPU and **DMA2**.
2. **CCM (`0x10000000`, 64 KB):** visible to **the CPU only**. The DMA2 controller cannot reach it.

**Hard rule:**
* Every buffer passed to DMA (`ring[16][4096]`, the SPI1 FIFO read-out buffers `spi_rx_buf[256]`, the dummy
  transmit buffer `g_tx_dummy[252]`, the `FATFS` and `FIL` structures — each contains its own 512 B sector
  buffer), as well as the **main stack (MSP, 4 KB)**, must lie strictly in **D1 SRAM**
  (`__attribute__((section(".d1ram"), aligned(4)))`) with boundary checks through `ASSERT` in
  `scripts/STM32F405RGT6_CCM.ld`. `lib/FatFs/diskio.c` has and will have no separate DMA buffers: `diskio.c`
  only rejects an unusable address (`RES_PARERR`, `Docs/03 §2.5`).
* `CCM` may hold only the **CRC32 table** and ordinary state variables unrelated to DMA. The table
  `crc_table[256]` (plain CRC32, 256 × `u32`) = **1024 B** in `.ccmram` (`src/crc32.c`), built at run time by
  `crc32_init()`. Slice-by-8 (8 × 256 × 4 = 8 KB) was not chosen (justification — `Docs/07 §10`).
* Dynamic memory (`malloc`, `new`) is **forbidden** in firmware.

### 5.1 Actual D1 SRAM budget

| Object | Size, B | Where |
|---|---|---|
| `g_tx_dummy[252]` | 252 | `src/bsp_capture.c` |
| `g_spi_rx_buf[256]` | 256 | `src/bsp_capture.c` |
| `ring_buf[16][4096]` | 65 536 | `src/log_ring.c` |
| `log_file_header[4096]` (VLOG file header) | 4 096 | `src/main.c` |
| `FATFS fs` | 560 | `src/main.c` |
| `FIL session_file` | 556 | `src/main.c` (no `cltbl` field: `_USE_FASTSEEK = 0`) |
| **total `.d1ram`** | **71 256** | `g_log_name_used` (1250 B) is accounted in `.bss`, not in `.d1ram` |

The D1 remainder is measured on the `release` and `debug` builds (`arm-none-eabi-size -A` + the linker `ASSERT`
firing) and written into `Docs/reference/mem_report.txt`. The `RAM:` line of the PlatformIO report is **unusable**
for this (it does not see `.d1ram`/`.ccmram`).

**Measured baseline (current build, `Docs/reference/mem_report.txt`):** `.data` 1084 + `.bss` 2448 + `.d1ram`
71 256 + `._user_heap_stack` 4100 = **78 888 B = 60.2 % of D1**, free **52 184 B**; `.ccmram` = **1024 B** (CRC32
table), free 64 512 B. Flash `release` — **37 392 B**, `debug` — **38 668 B** (`DEBUG_UART = 1`). With
`DEBUG_UART = 0`: `release` **30 204 B**, `debug` **31 232 B**. Both builds have identical RAM section sizes and
pass the linker `ASSERT`; `nm` confirms that all DMA objects are in `.d1ram`.

**Peak MSP:** the 4096 B reserve in the `.ld` (`_Min_Stack_Size`) is reserved and protected by a collision
`ASSERT`; the worst-chain calculation (`Docs/reference/mem_report.txt`) gives **932 B `release` / 832 B
`debug`** — 22.8 % / 20.3 % of the reserve. Recomputing it is mandatory at every stage that adds calls or ISRs.

### 5.2 Source code vs Docs cross-check

No discrepancies. The log of closed discrepancies and former wordings — `Docs/07 §10`.
