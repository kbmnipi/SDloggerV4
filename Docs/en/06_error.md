# 06 — Self-test and LED blink codes (PB2)

English mirror of `Docs/06_error.md` (identical `§1..§4` and `§1.1..§3.2` numbering). LED **PB2** (blue on the
WeAct board, **Active HIGH**: `1` = lit) is the only state and error indicator in the field. History (former service
patterns, the confusion of 3/4 flashes with error codes) — `Docs/07_dev_history.md`.

---

## 1. Normal indication (no errors)

| State | LED `PB2` behaviour | Meaning |
|---|---|---|
| **BOOT** (self-test) | Short flash **100 ms every 200 ms** | Self-test §2 is running. Different from the slow `IDLE` heartbeat |
| **IDLE** (waiting) | Short flash (50 ms) **once every 2.5 seconds** | Self-test passed, sensor and card ready. Waiting for the `PC13` press |
| **RECORDING** (recording) | At rest — **off**; **5 ms flash on every successful `f_write`** (4096 B block confirmed by the card) | Data is being written to the SD card. The flash is the sign of a live stream to the card: without it a broken recording is indistinguishable from normal operation |
| **STOPPED** (stopped) | **Lit permanently** | Recording stopped by the `PC13` button or by a full card (indicator `bw < btw`, §3.2), the file was closed correctly (`f_sync` + `f_close`), power may be removed |
| **ERROR** | Flash series per §3 | Diagnostics required |

### 1.1 Ban on service patterns

* **In field states (`BOOT`/`IDLE`/`RECORDING`/`STOPPED`) any service patterns not listed in the §1 table are
  forbidden**: "mount succeeded", "test succeeded", etc. **Success is confirmed only by a line in UART1.** The only
  legal `RECORDING` pattern is the 5 ms flash per confirmed block (§1), the only legal `BOOT` pattern is the
  `100 ms ON / 200 ms OFF` flash.
* Reason for the ban: the patterns "card mounted" (3 flashes) and "write test passed" (4 flashes) are
  indistinguishable from codes **3** ("low power") and **4** ("write failure") of §3.

### 1.2 The `PC13` button — starting and stopping recording

The button is the only way to start and to finish a session normally; the instrument does not depend on when power
is removed.

* Pin `PC13`: input, **Active HIGH** (pressed = `1`, `Docs/01 §2`, `Docs/WEACT_F405_PINOUT.md`), configured as
  `GPIO_PULLDOWN` — reads `0` at rest.
* **Short press** with **30 ms** debounce (`Docs/05 §1`), polled in the main loop, one event per physical press
  (`button_pressed()`, `src/bsp_button.c`).
* Transitions:
  * `IDLE` → press → new file `LOG_%04u.BIN` (`Docs/04 §1.1`), VLOG header written and `f_sync`ed → `RECORDING`;
  * `RECORDING` → press → `ring_seal_partial()` (`PARTIAL` bit, §3.2 / `Docs/04 §3.1`), `f_sync` + `f_close` →
    `STOPPED`;
  * `STOPPED` → press → `IDLE` (the next press starts a new session with a new file name).
* No free names (`LOG_9999.BIN` taken) → the session does not start, the instrument stays in `IDLE`, UART shows
  `NO_NAME`, there is no separate LED code (§3.2).
* **Response delay:** polling happens between main-loop iterations, and one block `f_write` costs up to 450 ms
  (`Docs/03 §2.4`). A press that begins and ends entirely inside that pause is missed by the polling — when stopping
  a recording hold the button for ~0.5 s.

---

## 2. Self-test at power-up (`BOOT`)

Immediately after power-on and the 84 MHz clock configuration, firmware checks 3 units sequentially. They are checked
**in order**; the first unit that fails determines the error code.

1. **BMI160 accelerometer:** switch to SPI (`0x7F`) → Soft Reset (`0xB6`) → `0x7F` → read `CHIP_ID (0x00)` → it must
   return **`0xD1`**, and after `CMD = 0x11` the register `PMU_STATUS (0x03)` must show `(val & 0x30) == 0x10`.
2. **SD card:** read the `PA8` pin (it must be `HIGH`, card inserted) → SDIO initialization (1 bit, 24 MHz —
   `Docs/03 §2.2`) → FAT32 mount (`f_mount`) → **mandatory check `fs.csize >= 8`** (cluster ≥ 4096 B,
   `Docs/03 §2.1`).
3. **Power:** measure the internal `VREFINT` through `ADC1` (norm **≥ 3.00 V**, critical **< 2.90 V** / hardware
   `PVD` trip). Module — `src/bsp_power.c`, the check is a `BOOT` step in `src/main.c`: `bsp_power_init()` →
   `bsp_power_read_vdd_mv()` → `bsp_power_pvd_active()`; failure of any of the three (ADC/PVD initialization, a
   failed measurement, `VDD < 3.00 V` or a live `PWR_CSR_PVDO`) → **code 3**. The item order is preserved: sensor
   (item 1) → card (item 2) → power (item 3). Before the check one discardable warm-up conversion is performed;
   the live PVD state is read separately via `PWR_CSR_PVDO`.

If at least one of the checks is not passed — the instrument does not enter `IDLE` but starts cyclically blinking the
error code (blink loops feed IWDG from inside, `Docs/05 §2.3`).

### 2.1 How exactly to measure VDD through VREFINT (method)

* Channel **17** of ADC1 = internal `VREFINT` (not connected to any MCU pin).
* Factory calibration constant `VREFINT_CAL` — a 12-bit value obtained at `VDDA = 3.300 V` and 30 °C. In HAL F4 its
  address is declared explicitly: **`VREFINT_CAL_ADDR = 0x1FFF7A2A`** (RM0090 "Device electronic signature") —
  **not `0x1FFF7A1A`**, which falls inside the 96-bit unique ID register (`UID_BASE = 0x1FFF7A10`), i.e. UID bytes
  would be read. Formula: `VDD_mV = 3300 × VREFINT_CAL / VREFINT_raw`, where `VREFINT_raw` is a 12-bit sample from
  **this very** ADC configuration. Guarding against `raw == 0` and `cal == 0` is mandatory (a failed measurement,
  not "VDD = 0 V").
* **The sampling time must be ≥ 4 µs** (a `VREFINT` requirement). The ADC prescaler on F4 is the field
  `ADC_CCR.ADCPRE[17:16]`, in HAL it is `Init.ClockPrescaler`; STM32F4 has **no** `CKMODE` field. Required:
  `Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4` (`ADCPRE = 01`): `84 MHz / 4 = 21 MHz`. The reset value
  `ADCPRE = 00` is **/2 = 42 MHz**, and then 84 cycles give only 2.0 µs — half the norm, `VREFINT` undersampled.
  At 21 MHz use `ADC_SAMPLETIME_84CYCLES` = **4.0 µs**.
* Single sample (polling, no DMA — `Docs/03 §1`), no more than once per second (`VDD_POLL_PERIOD_MS = 1000` ms);
  when `VDD < 3.00 V` the `VDD_LOW` bit is set in the header of the block being stamped (`Docs/04 §3.1`).
  Configuration: `Resolution = ADC_RESOLUTION_12B`, `Channel = ADC_CHANNEL_VREFINT`,
  `ContinuousConvMode = DISABLE`, `ScanConvMode = DISABLE`, `ExternalTrigConv = ADC_SOFTWARE_START`,
  `DMAContinuousRequests = DISABLE`.
* **Hardware PVD:** `HAL_PWR_MODULE_ENABLED` is enabled. Order: `HAL_PWR_ConfigPVD(&cfg)` with
  `cfg.Level = PWR_PVDLEVEL_6` (PLS[2:0] = 110 → **2.9 V**, RM0090) and `cfg.Mode = PWR_PVD_MODE_IT_RISING_FALLING`;
  then **mandatory** `HAL_NVIC_EnableIRQ(PVD_IRQn)` and a custom `PVD_IRQHandler`; `HAL_PWR_ConfigPVD()` does **not**
  enable the NVIC itself. Note: PVD is routed through EXTI **line 16** (configured by `HAL_PWR_ConfigPVD`), but the
  signal arrives **not in `EXTI15_10_IRQHandler`** — line 16 has a separate vector `PVD_IRQn = 1`. The handler must
  clear the EXTI16 flag, raise `VDD_LOW`, increment the counter and call `HAL_PWR_PVD_IRQHandler()` (HAL F4 1.28.3
  has no `HAL_PWR_IRQHandler()`); the callback is `HAL_PWR_PVDCallback()` (`__weak` in HAL, defined in
  `src/bsp_power.c`: only `g_pvd_count++` and `g_pvd_latched = true`, no UART and no `HAL_Delay()`).
  `HAL_NVIC_ClearPendingIRQ(PVD_IRQn)` is executed **before** `HAL_NVIC_EnableIRQ` — the edge at the moment of
  comparator enablement must not count as a dip. `PVD_IRQn` priority = preempt 6 (the same level as
  `EXTI9_5`/`TIM2`/`SPI1`/`SDIO`) — it does not form a third ISR nesting level, the MSP peak does not grow. The PVD
  threshold (2.9 V) is the emergency one; the VREFINT threshold (3.00 V) is the warning one. The `VDD_LOW` flag
  belongs to the session, while the PVD latch is sticky and is cleared only by `bsp_power_pvd_clear_latch()`.
* ADC polling must not be called from the PVD ISR (`Docs/03 §1`): inside an ISR it hangs dead. Error code **3** is
  allowed to be shown only once both mechanisms exist in the build.

---

## 3. Error codes (a series of short flashes every 3 seconds)

Format: **N flashes** (200 ms on / 200 ms off), then a long pause of 2–3 seconds.

| Flashes | Cause | What to check / what to print to UART1 |
|---|---|---|
| **1 flash** | **No response from the accelerometer** | `CHIP_ID != 0xD1`, `PMU_STATUS` did not reach Normal, or an SPI1 timeout. Check the `PA4..PA7` wiring and the 3.3 V supply of the GY-BMI160 module |
| **2 flashes** | **SD-card problem.** Two distinct transitions: (a) at `BOOT` — `PA8 == LOW` (card not inserted), SDIO did not come up, `f_mount` returned an error or `fs.csize < 8`; (b) **in the middle of `RECORDING`** — the card was removed (`PA8 == LOW`, 20 ms debounce): `card_removed_halt()` writes out the remainder (`PARTIAL`), attempts `f_sync` + `f_close`, prints `[RUN] ERR: card removed (PA8=0) -> code 2` and then blinks this code | `PA8`, SDIO, `f_mount` (or the `FR_...` from `f_write`/`f_sync`), `f_readdir`/`fs.csize` |
| **3 flashes** | **Low supply voltage** (§2, §2.1). `VDD < 3.00 V` at start-up (VREFINT), a failed ADC1 measurement/initialization, or an active `PWR_CSR_PVDO` (hardware `PVD 2.9 V`) — **only at BOOT**, because the blink loop blocks the instrument. **In the middle of `RECORDING` a dip does NOT move the instrument to code 3**: the session continues and the dip is recorded by the `VDD_LOW` bit in block headers and a `[RUN] WARN` line (otherwise a single dip under a card current pulse would stop recording; `Docs/04 §3.1`, `Docs/05 §1`) | `[BOOT] ERR: VDD = ... mV -> code 3`, `[RUN] WARN: VDD = ... mV`, `VDD_LOW` in block headers, `VDD` in the `[STOP]` summary |
| **4 flashes** | **Write failure during operation** | A `f_write`/`f_sync` error after all retries and L1 (`Docs/03 §2.6`), or **no recording progress for longer than 4.0 s** (hang threshold, `Docs/05 §2.3`) |

### 3.1 Relation of the code-4 threshold to the watchdog and the ring

* The order of observations must be: **4.0 s** (the instrument prints the reason and blinks code 4) → **worst-case
  IWDG timeout ≈ 5.12 s** (fast LSI; nominal 8.0 s, `Docs/05 §2.3`) → **6.375 s** (ring capacity = 15 saved blocks,
  `Docs/05 §2.1`, the horizon of real sample loss). The hang threshold is therefore chosen from the IWDG spread,
  not from the ring capacity.
* Code 4 must print the observable reason (`FR_DISK_ERR`, `bw < btw`, absence of a `tail` shift,
  `bsp_capture_error_count()`), so that a watchdog reset does not look like the only symptom.

### 3.2 A fault ≠ a normal stop

* **Card full** — this is **not** a FatFs error code: R0.12c has no `FR_DISK_FULL`, the indicator is different —
  `f_write` returned `FR_OK` but `bw < btw` (`Docs/03 §2.5`). Path to take: `ring_seal_partial()` (`PARTIAL` bit),
  `f_sync` + `f_close`, transition to `STOPPED` (PB2 lit permanently), UART line `[RUN] FULL: card full at block N`.
  Recording does not resume until a new session is started with the `PC13` button.
* **All 9999 names are taken** (`LOG_9999.BIN` exists): the session does not start. The instrument **stays in
  `IDLE`** (slow 2.5 s heartbeat), there is no separate LED code for this case; UART shows the line `NO_NAME`. The
  situation is configuration-related and is solved by deleting old files on a PC (`Docs/04 §1.1`).
* A normal "success" (mounted, wrote, closed) is **not shown by the LED at all** (§1.1).

---

## 4. Debug output on UART1 (`PA9/PA10`, 115200 8N1)

Connected to the RX/TX pins on the WeAct MiniDebugger. Enabled in **`include/config.h`** by the flag
`#define DEBUG_UART 1`; in autonomous field operation `#define DEBUG_UART 0` disables both the initialization and all
printing: `src/bsp_uart.c` is compiled as a whole only with `DEBUG_UART == 1`, and `include/bsp_uart.h` substitutes
`static inline` empty bodies for `bsp_uart_printf()`, `bsp_uart_init()`, `bsp_uart_ready()`,
`bsp_uart_error_count()` — USART1 is not clocked, PA9/PA10 are not configured, the UART module is not linked and the
log spends no current. Print-call arguments remain expressions (inline function, not a discarding macro), so callers
get no `-Wunused-*`. Repository default — `DEBUG_UART = 1` (bench tests). Verified on the `release`/`debug` builds
with both values, including with `-Wall -Wextra`: no warnings in `src/` and `include/` (`release` **37 392 B** with
the log versus **30 204 B** without it, `debug` **38 668 B** versus **31 232 B**; `Docs/reference/mem_report.txt`).

* At `BOOT` it prints the result of each step line by line:
  * `[BOOT] System started`
  * `[BOOT] Reset cause: 0x18 ( PIN POR), CSR = 0x0C000000` — as the very first action after UART is enabled,
    `RCC->CSR` is read; `IWDG` 0x01 / `WWDG` 0x02 / `SFTR` 0x04 / `PIN` 0x08 / `POR` 0x10 / `BOR` 0x20 are decoded,
    the mask is written into the VLOG header field `reset_cause_last` (`Docs/04 §2`, `0x24`), and the flags are
    cleared with `RMVF`. Example `0x18` = `PIN|POR` — an ordinary power-on (the `PIN` flag also rises on POR). A
    separate line for "silent" cases: `[BOOT] WARN: unattended reset (IWDG/BOR) -> reset_cause 0x11 in VLOG header`
    (`0x11` = `IWDG|POR`). What to check: `IWDG` in the mask — a hang of the previous session (code 4 / blink loop /
    feeding lost somewhere, `Docs/05 §2.3`), `BOR` — a supply dip below the brown-out threshold (battery, capacitor,
    `Docs/01 §2`).
  * `[BOOT] Clock 84 MHz OK`
  * `[BOOT] BMI160 CHIP_ID = 0xD1, PMU = 0x10 OK` (or `ERR: 0x00`)
  * `[BOOT] Measured ODR: 1600.000 Hz (nom 1600 Hz, 1600 samples / 1000 us)` — the actual sensor ODR measured at
    BOOT via `TIM2` (1 MHz from HSE) with a window of `>= 1600` samples of the ring grid (`Docs/04 §2`
    `0x20..0x23`, `Docs/05 §1`). Printed after the `SPI1 DMA + EXTI` checkpoint and before the card lines. A failure
    does not stay silent: `[BOOT] WARN: ODR not measured (samples = N, window = X us) -> header 0`, and then the
    header holds `0` = "not measured" and `tools/vlog2csv.py` computes frequencies from the nominal value
    (`[ODR] effective = ... (nominal: measured ODR = not measured)`). What to check if ODR was not measured:
    `bsp_capture_int1_count()` (0 → the sensor does not raise `FWM`, the `FIFO`/`INT` configuration is at fault), the
    `bsp_capture_error_count()` counter with its code (`Docs/02 §4`), a deviation > 2 % → the sensor's internal RC
    oscillator / its supply.
  * `[BOOT] SD PA8=1, f_mount OK, csize=..., Free=... MB` (or `ERR: FR_...`)
  * `[BOOT] VDD = 3280 mV OK` — printed as `[BOOT] VDD = <mV> mV OK (VREFINT raw OK, PVD armed at 2900 mV)`, on
    failure as `[BOOT] ERR: VDD = <mV> mV -> code 3` or
    `[BOOT] ERR: ADC1/PVD init failed (adc errors = N) -> code 3`
* On entering `RECORDING` / `STOPPED` — the created file name (`LOG_0001.BIN`), the number of written blocks, the
  presence of overflows (`OVERFLOW`, `SENSOR_OVR`, `PARTIAL`, `VDD_LOW`) and the stop reason. Printed:
  * `[REC] LOG file: LOG_%04u.BIN` at session start, `NO_NAME` when names are exhausted;
  * in the working loop — `[RUN] Blocks written: N` every 100 blocks, `[RUN] Blocks written: N (synced)` at `f_sync`
    moments, `[RUN] Block service: last = X ms, max = Y ms, avg = Z ms` (budget `Docs/03 §2.4`),
    `[RUN] WARN: block N service = X ms > 425 ms` (first occurrence per session),
    `[RUN] WARN: ring blocks dropped = N`, `[RUN] WARN: capture lost samples = N`,
    `[RUN] ERR: f_write failed (code, bytes, errors)`, `[RUN] FULL: card full at block N` (end of space → `STOPPED`,
    `Docs/03 §2.5`);
  * power monitoring — `[RUN] WARN: VDD = <mV> mV (< 3000 mV), PVD trips = N, PVD active = 0|1` (on entering a dip
    and afterwards no more than once per 5 s), `[RUN] WARN: VDD = n/a (adc errors = N), ...` (if the last
    measurement failed), `[RUN] ERR: VREFINT read failed, adc errors = N` (on a change of the ADC error counter);
  * capture — `[CAP] WARN: SPI/DMA reset (CMD=0xB0), err=%u`;
  * during recovery — `[L1] recovery: ...` and `[L1] OK: resuming at byte N` / `[L1] ERR: ...`;
  * on a hang — `[RUN] ERR: no card progress ... -> code 4` (reason per §3.1);
  * on stopping — **TWO** summary lines plus the transition:
    * `[STOP] LOG file: LOG_0001.BIN, blocks = N, write errors = N, L1 = N, ring dropped = N`
    * `[STOP] svc max = X ms, svc avg = Y ms, flags = 0x07 OVF SOVR PART`
    * `[STOP] -> IDLE`

    Two lines are mandatory: the formatter buffer is 128 bytes (`UART_PRINT_BUF_SIZE`, `src/bsp_uart.c`), and
    `bsp_uart_printf()` counts a buffer overflow as an error and prints the line truncated; a single line with all
    counters and flags hits the ceiling. `flags` is the OR-mask `g_session_flags` (`src/main.c`): it is extended in
    `stamp_block_header()` with exactly the bits actually set in the block header (`Docs/04 §3.1`), and reset in
    `start_recording()`, i.e. it refers to the current session only. Bit names: `OVF` = 0x01 `OVERFLOW`,
    `SOVR` = 0x02 `SENSOR_OVR`, `PART` = 0x04 `PARTIAL`, `VDD` = 0x08 `VDD_LOW`; the stop reason comes from the lines
    above (`[RUN] FULL: ...`, `[STOP] ERR: ...`, `[RUN] ERR: card removed ... -> code 2`).
