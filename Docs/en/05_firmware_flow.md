# 05 — Firmware logic and instrument states

English mirror of `Docs/05_firmware_flow.md` (identical `§1..§4` and `§2.1..§2.4` numbering). Architecture without
an RTOS: one main loop (`main loop`) — **consumer only** (writing to SD), interrupts — the **single producer** of
data from the **BMI160** sensor. Stage history (M0..M3), checklists and the acceptance log —
`Docs/07_dev_history.md`.

---

## 1. Instrument states

```
[Power on]
        │
        ▼
BOOT (Self-test: BMI160 sensor → SD card → power)
        │ (on error → blink the error code from Docs/06_error.md)
        ▼
IDLE (Waiting: LED PB2 blinks shortly once every 2.5 s)
        │ ◄── PC13 button pressed (30 ms debounce)
        ▼
RECORDING (Recording: 5 ms flash per confirmed block)
        │ ◄── PC13 pressed again                        → STOPPED
        │ ◄── card full (f_write returned FR_OK with bw < 4096) → STOPPED
        │ ◄── card removed during recording (PA8 == LOW)        → ERROR (code 2)
        ▼
STOPPED (Closing the file: write out the remainder (seal_partial + PARTIAL flag),
         f_sync, f_close → PB2 LIT PERMANENTLY)
```

A separate entry — **a fault** (not a "normal stop"): any sensor/card/write error → the `ERROR` state with a blink
code per `Docs/06_error.md`. The `ERROR` state is neither `IDLE` nor `STOPPED`.

* **State machine (`src/main.c`):** after a successful BOOT — `STATE_IDLE` (PB2 50 ms once per 2.5 s), the `PC13`
  button is polled in the main loop with 30 ms debounce (`src/bsp_button.c`, `button_pressed()` — one event per
  press), starting a session opens a new `LOG_%04u.BIN` and writes the VLOG header before the first data block,
  stopping does `ring_seal_partial()` → writing out the ring remainder → `f_sync` + `f_close` → `STOPPED` (PB2 lit
  permanently), the next press returns to `IDLE`. Sensor capture continues in `IDLE`/`STOPPED` (the FIFO is read
  out, the data is simply lost in the ring), and the ring is zeroed when a session starts.
* **BOOT self-test** checks three units in order (`Docs/06 §2`): sensor → card → power (`bsp_power_init()`,
  `bsp_power_read_vdd_mv()`, live `PWR_CSR_PVDO`; code 3 on `VDD < 3.00 V`, a failed measurement or an active PVD —
  `Docs/06 §2 item 3`). In `RECORDING` there is a 1 Hz `VREFINT` poll and a `PVD` latch check → the `VDD_LOW` bit in
  block headers + `[RUN] WARN` (`Docs/04 §3.1`).
* **BOOT indication:** during self-test the firmware **must not** show service patterns (success/failure as separate
  flash groups). The only legal BOOT pattern is the continuous "self-test in progress" state: PB2 **short 100 ms
  flash every 200 ms** until BOOT completes (`boot_led_pulse()`). BOOT success is recorded **only by a line in
  UART1** (`Docs/06 §4`).
* **Reset cause (`boot_report_reset_cause()`, the first BOOT actions, right after `bsp_uart_init()`):** the
  `RCC->CSR` flags are decoded — `IWDG` (29), `WWDG` (30), `SFTR` (28), `PIN` (26), `POR` (27), `BOR` (25);
  `[BOOT] Reset cause: 0x%02X (…)` and a separate line `[BOOT] WARN: unattended reset (IWDG/BOR)` are printed, a
  compact mask is stored into the VLOG header byte `reset_cause_last` (`Docs/04 §2`, `0x24`), and the flags are
  cleared with `__HAL_RCC_CLEAR_RESET_FLAGS()` (RMVF) so that the next fault is observed anew. A silent `IWDG`
  reset or a `BOR` dip from the previous session becomes observable after the fact.
* **Actual ODR calibration (`boot_measure_odr_mhz()`):** `TIM2` counts from `84 MHz / (PSC 83 + 1) = 1 MHz`
  (`Docs/01 §3`), i.e. `TIM2->CNT` provides crystal microseconds; the 16-bit counter wrap every `ARR + 1 = 10000`
  counts (10 ms) is handled by comparing neighbouring `CNT` snapshots. Window samples — the ring's ODR grid
  (`ring_producer_grid()`: +1 per accepted sample and +1 per accounted loss, `Docs/04 §3`). Order: wait for the
  first sample → discard 250 ms of settling → window `>= 1600` samples → `measured_odr_mhz = samples × 1e9 /
  window_us` (millihertz), overall measurement limit 2500 ms with `IWDG` feeding inside the loop and waiting via
  `__WFI()`. The result (or `0` = "not measured" on a timeout or implausibility outside `500000..4000000` mHz) goes
  into `Docs/04 §2` `0x20..0x23`, and only afterwards `build_file_header()` computes `hdr_crc32` — the order is
  **mandatory**, the field is inside the CRC coverage. Printing: `[BOOT] Measured ODR: 1600.000 Hz (nom 1600 Hz,
  …)` or `[BOOT] WARN: ODR not measured (…) -> header 0`. After the window the ring is cleared (`ring_init()` under
  `__disable_irq()`) so that BOOT data does not loop overflow into `IDLE`.
* **Card removed during recording:** the `PA8` pin (Card Detect, Active HIGH = inserted) is polled by every main-loop
  pass with 20 ms debounce (`card_detect_update()`, pin input and reading — `src/bsp_sdio.c`). `PA8` is configured
  once and survives `bsp_sdio_reinit()`, because `HAL_SD_MspDeInit()` releases only GPIOC/GPIOD and
  `HAL_SD_MspInit()` does not touch `PA8`. A confirmed `PA8 == LOW` in `RECORDING` → immediate stop:
  `ring_seal_partial()` (`PARTIAL` flag), an attempt at `f_sync` + `f_close`, printing
  `[RUN] ERR: card removed (PA8=0) -> code 2`, then code 2 (`card_removed_halt()`). In `IDLE` a confirmed
  `PA8 == LOW` does not start a session on `PC13`: `[IDLE] ERR: no card (PA8=0)` is printed and the instrument
  stays in `IDLE`. Re-inserting the card gives no automatic continuation — only the `PC13` button (a new session =
  a new file, `Docs/04 §1.1`).
* **Card full:** `f_write` returned `FR_OK` but `bw < btw` (FatFs R0.12c has no `FR_DISK_FULL` code,
  `Docs/03 §2.5`) → a normal stop, not a bus error: `ring_seal_partial()`, `f_sync` + `f_close`, transition to
  `STOPPED`, PB2 lit permanently, UART line `FULL`. Full analysis — `Docs/06 §3.2`.
* **Main-loop sleep:** `main_sleep_wait()` executes `__WFI()` — always in `IDLE` and `STOPPED`, in `RECORDING` only
  when `!ring_block_ready() && !g_capture_reset_req`. Details and the proof that "a flag cannot be overslept" —
  §2.4.

---

## 2. How the data flow is organised (ring buffer)

### 2.1 Producer (interrupts only)

**Owner's decision (fixed): the data producer is entirely interrupts.** `EXTI9_5_IRQHandler` (PB5) + the
`DMA2_Stream0` completion ISR. The main loop does not read `FIFO_LENGTH`, does not do Quiesce and does not start
SPI streams. The single entry point is `bsp_capture_service_from_isr(dest_buf, fresh_event)` (`src/bsp_capture.c`);
it is called from `EXTI9_5_IRQHandler` (fresh FWM), `DMA2_Stream0_IRQHandler` (TC, continuation of the drain chain)
and `TIM2_IRQHandler` (fallback + watchdog) in `src/stm32f4xx_it.c`. The receive buffer `g_spi_rx_buf[256]` belongs
to the capture module (the ISR does not accept a buffer from `main`) and is never exposed outside — only through
`bsp_capture_parse_last_packet()` and `ring_push_sample()`.

Justification: the sensor FIFO = 1024 bytes = **91.4 ms** of data at 1600 Hz, while a legal card pause is up to
**450 ms per block** (`Docs/03 §2.4`). If read-out initiation lived in the main loop, one legitimate card pause
would eat 5 FIFO periods and the sensor would start losing samples.

* As soon as the sensor FIFO accumulates 56 bytes (8 frames × 7 bytes = every 5 ms), `INT1` rises (Active HIGH,
  **level** output).
* ISR: Quiesce → `FIFO_LENGTH` → `N = min(fifo_bytes, 252)` rounded down to a multiple of 7 → start the packet read
  of `FIFO_DATA (0x24)` over SPI1 DMA into `g_spi_rx_buf` (D1 SRAM). The full order and all mandatory steps
  (including the SPI RX reset after `0xA4` and the transaction timeout) — `Docs/02 §4`.
* **Producer ISR restriction (mandatory):** inside the producer interrupts **blocking HAL calls with a timeout and
  `HAL_Delay()` are forbidden**. Reason: `TICK_INT_PRIORITY = 0x0F` — SysTick cannot preempt the preempt level 5…7
  ISR, so `HAL_GetTick()` inside them **hangs** and any `HAL_SPI_TransmitReceive(..., 10)` or `HAL_Delay(20)` becomes
  an infinite loop; only IWDG remains as an exit. Therefore: `FIFO_LENGTH` polling and the command byte in the ISR
  use direct registers (`SPI1->DR`/`SR`) with a fixed attempt count (`DRV_BMI160_SPI_SPIN_LIMIT = 50000`) or a
  DWT-cycle deadline, not a HAL timeout; a failure must end by setting a flag and **deferred** handling:
  `g_capture_reset_req` → `handle_capture_reset()` in `main()` (`Docs/02 §4` "Reset on SPI/DMA failure").
  `HAL_DMA_Start_IT` remains in the ISR — it has no tick timeouts.
* **Drain:** the reception-completion ISR re-reads `FIFO_LENGTH` and **restarts the read-out itself while
  `fifo_bytes ≥ 7`** (drain rule — `Docs/02 §4`), but **no more than 4 restarts per ISR entry** (4 × 252 B covers the
  whole 1024 B FIFO); counter `g_drain_chain_count`, limit `BSP_CAPTURE_DRAIN_MAX_RESTARTS = 4`. The limit is
  mandatory: a stalled MISO line gives `fifo_bytes = 0x7FF` forever and without a limit the drain never completes.
* **TIM2 fallback (10 ms) is handled in `TIM2_IRQHandler`, not in the main loop:** TIM2 has the same preempt level
  as EXTI INT1 and plays two roles — the watchdog of a hung transaction
  (`bsp_capture_dma_timeout_watchdog_tick()` while `g_dma_busy`, `CAPTURE_DMA_TIMEOUT_TICKS = 2` ≈ 20 ms → abort
  streams + `CS = 1` + code 11 + `g_capture_reset_req`) and the fallback start of the read-out when the channel is
  free (`Docs/02 §4` item 7). Sensor temperature is serviced in that same quiet window (`Docs/02 §5`).
* In the DMA completion interrupt frames are parsed by headers (mask `& 0xFC`): for each `0x84` frame we take 6
  bytes `{x, y, z}` into the current slot of the ring buffer `ring[16][4096]` in **D1 SRAM**; every loss case (skip
  frame `0x40`, accounted packet tail, incomplete frame, other header) advances the ODR grid and raises
  `SENSOR_OVR` (`bsp_capture_parse_fifo`, `Docs/02 §4`, `Docs/04 §3.1`).
* **Ring reserve:** 16 slots of 4096 B = 64 KB. The protocol `((head + 1) & 15) == tail` leaves **15** fully saved
  blocks available = **10 200 samples = 6.375 s** at 1600 Hz. The sixteenth, not-fully-filled block `head` is
  **dropped entirely** at the overflow moment — hence the honest guaranteed reserve is **6.375 s**, not 6.8 s.
* When 680 samples (4080 bytes) have accumulated: fill the 16-byte block header, `__DMB()`, and only then
  `head = (head + 1) & 15`.
* If the ring is completely full (`((head + 1) & 15) == tail`): the new block is dropped, `overflow_count++`, and the
  `OVERFLOW` flag is set in the **next** published block (the sensor is not stopped).

### 2.2 Consumer (main loop `while(1)`) and the ring API

The ring publishes a consumer API — without it `PARTIAL` and "write out the remainder" are physically unimplementable:

| Function | Meaning |
|---|---|
| `bool ring_block_ready(void)` | at least one complete published block exists (`head != tail`) |
| `uint8_t *ring_tail_ptr(void)` | pointer to the 4096-byte consumer slot (in `.d1ram`, usable for SDIO-DMA) |
| `void ring_advance_tail(void)` | release the slot; **only after the card confirms the write** |
| `bool ring_seal_partial(void)` | write out the remainder (`1..679` samples) into the current block: fill the tail with zeros, set `PARTIAL`, publish the block; `false` — there is no incomplete block or there is no room to publish (the loss is counted in `overflow_count`) |
| `uint16_t ring_sealed_samples(void)` | `sample_count` of the just-published `PARTIAL` block (0 — if the `tail` slot is not a sealed block); needed by the consumer so as not to overwrite `sample_count` in the header |
| `uint8_t ring_pending_flags(void)` | the flags the producer accumulated in the consumer's slot (`OVERFLOW`, `SENSOR_OVR`, `PARTIAL`) |
| `uint8_t ring_slot_flags(void)` | flags of the CURRENT filling slot (the producer's) — diagnostics of flag accumulation before publication |
| `void ring_report_sample_loss(uint16_t samples, bool sensor_ovr)` | the producer reports an accounted loss of ODR-grid samples to the ring (and raises the `SENSOR_OVR` bit of the current slot) |
| `uint32_t ring_overflow_count(void)` | number of dropped blocks (for the UART report); the `OVERFLOW` bit is set by the ring itself via `ring_note_dropped_block()` |

The return semantics of `ring_push_sample()` are honest: `false` — only a genuine ring-state accident (the sample
counter exceeded 680); a loss due to a full ring — `true` + `overflow_count` growth and the `OVERFLOW` bit set in the
next slot; the caller treats `false` as an accident `capture_fail(CAPTURE_ERR_RING_FULL)`.

Consumer loop:

* **Immediately after `f_open` — write the file header (first 4096 B) and `f_sync` it** (`Docs/04 §1.2, §2`), before
  the first data block. Otherwise a later power break loses `magic`/`lsb_per_g`/`hdr_crc32`, and the PC script
  (`Docs/04 §4` step 1) cannot read even complete, CRC-valid data blocks. The 4096 B are assembled by
  `build_file_header()` **once at BOOT** (the header content is fixed by the sensor profile); the buffer
  `log_file_header` lies in `.d1ram`, `aligned(4)`.
* One loop iteration = **one** block (`write_ring_block()`): `ring_block_ready()` →
  `f_write(&fil, ring_tail_ptr(), 4096, &bw)` (strictly 1 block = 4096 bytes at a time) → waiting for card
  readiness `CMD13` (`Docs/03 §2.4`) → and **only after confirmation** (`FR_OK` **and** `bw == 4096`)
  `ring_advance_tail()`. Sensor capture runs in parallel with writing, so the ring (15 saved blocks = 6.375 s)
  covers card pauses.
* `crc32_payload` and `block_seq` are written into the 16-byte block header: `stamp_block_header()` fills
  `block_seq` (counter of confirmed blocks, the first = 0), `sample_count`, `flags`, `temp_i8`, then computes
  `crc32_payload` over all 4080 payload bytes and puts it into the header (`sample_index` is published by the ring);
  it is called before `f_write`, i.e. `f_write` receives an already-prepared slot and delivers header + payload in
  the same call (splitting header and payload across `f_write` calls is forbidden — two calls would violate the
  "exactly 4096 B" rule and leave the block tail uninitialised). CRC cost — 4080 bytes ≈ 0.15…0.3 ms at 84 MHz,
  included in the block budget (see below). Fields and flags — `Docs/04 §3`, `Docs/04 §3.1`.
* `f_sync(&fil)` every **64 blocks** — `RUN_SYNC_BLOCKS_STEP` (≈ **27.2 s** at full rate; the threshold was chosen
  by the owner from the acceptable loss; `f_sync` on every block is forbidden — it kills the rate). The price of the
  interval must be stated: after a power break the directory entry shows the size and cluster chain **as of the last
  `f_sync`**, i.e. up to **63** already-written blocks remain inaccessible by file name; recovery beyond the end of
  the recording must be handled by the PC script (`Docs/04 §4`). UART report — every 100 blocks
  (`RUN_LOG_BLOCKS_STEP`), confirmed-block counter — `g_blocks_written`.
* On `f_write` failure: `tail` does **not** move, the block stays READY and is rewritten on the next iteration;
  printing happens on the first failure and on a change of the FatFs code. **The `Docs/03 §2.6` ladder is executed at
  the consumer level:** L0 (3 attempts + `bsp_sdio_abort_recover()`) stayed in `disk_write`, while L1 is executed by
  `recover_session()` (`src/main.c`) — `f_sync` + `f_close` → `f_mount(NULL, "", 0)` → `bsp_sdio_reinit()` →
  `f_mount(&fs, "", 1)` → `f_open(FA_OPEN_EXISTING | FA_WRITE)` + `f_lseek(&fil, fil.obj.objsize)`; at most
  `L1_MAX_RECOVERIES = 2` times, then printing the reason and code 4. Price of L1: resuming at the end visible to
  FAT, i.e. from the last `f_sync` — the blocks after it are rewritten (the loss volume is set by
  `RUN_SYNC_BLOCKS_STEP`).
* **End of card space is not a FatFs error code:** `f_write` returns `FR_OK` with `bw < btw` (`Docs/03 §2.5`). The
  consumer distinguishes `WRITE_OK` / `WRITE_FAILED` / `WRITE_FULL`, and `WRITE_FULL` does **not** enter the L1
  ladder (the card is alive, a retry is pointless): `ring_seal_partial()` (`PARTIAL` bit) → `f_sync` + `f_close` →
  `STOPPED` (`PB2` lit permanently), UART — `[RUN] FULL: card full at block N` + the final `[STOP]` line.
* **Block service budget is measured** (`Docs/03 §2.4`): the time from `stamp_block_header()` to the end of
  `f_write`/`f_sync` is measured per block; exceeding 425 ms is printed as
  `[RUN] WARN: block N service = X ms > 425 ms` (once per session), and `last/max/avg` appear in the
  `[RUN] Block service: ...` report every `RUN_LOG_BLOCKS_STEP` blocks and in the final `[STOP]` line.

### 2.3 IWDG watchdog

* **Normative: IWDG is nominally 8.0 s** — `IWDG_PRESCALER_64` + `Reload = 4000` with a typical `LSI ≈ 32 kHz`:
  `32000 / 64 = 500 Hz`, 4000 counts = 8.0 s. The formula is `t = RLR × prescaler / f_LSI`, so the LSI spread
  (30…50 kHz as quoted by RM0090) gives **8.53 s … 5.12 s**: a fast LSI shortens the watchdog almost twofold
  against the nominal. The range must be computed from the formula, not from a proportion of the nominal.
* The `RLR` field is 12 bits (maximum 4095), so 4000 fits.
* **Hang threshold: 4.0 s.** It must be below the worst-case IWDG timeout (5.12 s with a fast LSI) so that the error
  code is observed first and the hardware reset only afterwards. **6.375 s remains the data-loss horizon** (ring
  capacity, §2.1), and the detector must trigger before it. Order of observations: **4.0 s (code 4) < 5.12 s (worst
  IWDG) < 6.375 s (data loss)**.
* **`bsp_iwdg_feed()` is mandatory inside all card-waiting loops** (`wait_card_transfer()` in `lib/FatFs/diskio.c`,
  `bsp_sdio_wait_transfer()` in `src/bsp_sdio.c`) **and inside the error-code blink loops** — otherwise a legal card
  pause (up to 450 ms/block) or a long blink series would by itself reset the firmware. The total duration of such
  waits is bounded by the `Docs/03 §2.4` budget and must stay below 4.0 s.
* **"Only on real progress":** in `RECORDING` the only progress indicator is **`tail` having moved** since the
  previous `feed()` (a block was written to the card; technically — growth of `g_blocks_written`). Additionally it
  is allowed to feed inside the card-waiting loops, but only while the total waiting time has not exceeded 4.0 s.
  The condition "the ring is not full (`((head + 1) & 15) != tail`)" is **excluded** from the definition: that is a
  state, not progress. With a dead producer (MISO break, MODF, stuck `g_dma_busy`) the ring never fills, and
  feeding on that indicator makes the watchdog useless.
* A failure of the capture itself is detected not by the watchdog but by counters: `bsp_capture_error_count()` and an
  explicit transaction-timeout flag (`Docs/02 §4`), with UART output and setting `SENSOR_OVR`/stopping the session;
  `SENSOR_OVR` is carried through to the block header (bit 1 of the ring slot, `Docs/04 §3.1`), and sample losses
  are tracked in the ODR grid (`bsp_capture_lost_sample_count()` + `ring_producer_grid()`).
* If 4.0 s pass without a `tail` shift — that is a card hang: firmware **stops feeding**, stops recording and goes
  to code 4 (`Docs/06 §3`). Threshold `WRITE_HANG_TIMEOUT_MS = 4000` ms: print the observable reason (how much time
  passed, at which block `tail` froze, the last `f_write` code, the number of write errors,
  `bsp_capture_error_count()`) and `fault_blink_code(4)` — the blink loop itself feeds the watchdog from inside, so
  code 4 is observed before the worst-case IWDG. The ladder budget (`Docs/03 §2.4`: 3 × 1000 ms + L1 ≤ 500 ms =
  3500 ms) fits into the threshold; after a successful L1 the threshold counting restarts.
* In `IDLE`, `BOOT`, `STOPPED` and in the error state `feed()` is performed unconditionally (blink loops feed the
  watchdog inside themselves).

### 2.4 Main loop `while(1)` sleep — `__WFI()`

The main loop is consumer only (§2.2), so between interrupts it has nothing to do: `main_sleep_wait()`
(`src/main.c`) executes `__WFI()`, and the Cortex-M4 sleeps until the nearest interrupt instead of idly spinning at
84 MHz.

| State | Sleeps? | Woken by |
|---|---|---|
| `IDLE` | always | `SysTick` (1 ms, `HAL_GetTick`), `TIM2` (10 ms), `EXTI9_5` (5 ms FWM), `DMA2 Stream0/3/6`, `PVD` |
| `STOPPED` | always | the same sources; the `PC13` button — by polling with `HAL_GetTick()` |
| `RECORDING` | only when `!ring_block_ready() && !g_capture_reset_req` | the block publication (`DMA2_Stream0` TC → `head` advance) is itself the wake-up event |

* **Why a flag cannot be overslept:** the decision to sleep is taken at the end of the loop pass, AFTER processing
  all flags of that pass (`button_pressed()`, `card_detect_update()`, `ring_block_ready()`, `g_capture_reset_req`,
  `vdd_monitor_update()`, monitoring the capture error counter). Interrupts are enabled during `__WFI()`, so an
  interrupt raised after the flag check has either already been served or is pending and `__WFI()` returns
  immediately (the delay is entry into handling, not a lost event). The ring is published by the producer shifting
  `head` in the very interrupt that wakes the loop.
* **What does NOT break:** the `IDLE` heartbeat (50 ms / 2.5 s), the `RECORDING` per-block flash (5 ms), the `PC13`
  (30 ms) and `PA8` (20 ms) debounces, the `VDD` monitoring (1 s), the `f_sync` period (64 blocks) and the UART
  report (100 blocks) — all counted by `HAL_GetTick()`, and `SysTick` wakes the loop at least every 1 ms. `IWDG`
  feeding stays as before: in `RECORDING` only on a `tail` shift (§2.3), in `IDLE`/`STOPPED` unconditionally; the
  4.0 s hang threshold is checked on every pass guaranteed by `SysTick`.
* **No prohibitions are affected:** `__WFI()` is a thread instruction, not a blocking HAL call: neither
  `HAL_Delay()` nor `HAL_GetTick()` appears in an ISR, priorities and the block service budget (`Docs/03 §2.4`) do
  not change, `malloc`/RTOS are not introduced. In the BOOT ODR calibration (§1) the same `__WFI()` is used as the
  window wait.

---

## 3. Development plan and remaining acceptance work

Stages M0 → M1 → M2 → M3 are built and confirmed on hardware; the full chronology, checklists and acceptance results
— `Docs/07 §1`, `Docs/07 §6`. Normative requirements that must hold at every **new** stage:

* Recompute the MSP peak from `.su`, thread chains and ISR frames and write it into
  `Docs/reference/mem_report.txt` (`Docs/01 §5.1`) — at every stage that adds stack frames or interrupt handlers.
* Update the memory report (`arm-none-eabi-size -A` for both builds) — at every stage that adds RAM.
* Field acceptance of the PC tool on a live file: record a test file for 10–30 minutes, pull the power mid-run and
  verify that `tools/vlog2csv.py` (`Docs/04 §4`) reads all complete blocks without errors and builds the FFT
  (frequency peak and amplitude).
* Do not change the SDIO bus width and frequency (1 bit / 24 MHz) without a new measurement on the specific card
  (`Docs/03 §2.2`, `Docs/07 §2`).

---

## 4. Outside the firmware scope (fixed so it does not creep in "along the way")

* **RTC / LSE and time fields in VLOG** — not introduced: the file name `LOG_%04u.BIN` is the session identifier
  (`Docs/04 §1.1`).
* **Dynamic frequency change, RTOS, `malloc`** — forbidden (`Docs/01 §3`, `Docs/01 §5`).
* **Changing the 1600 Hz / OSR2 (324 Hz) profile** — not planned; the risk of underestimating a resonance above
  324 Hz is described in `Docs/02 §3` and belongs to the measurement methodology.
* **Card capacity and type (pSLC / industrial), the ability of the Li-SOCl2 ER14505M to deliver the SD-write pulse
  current, the 220 µF droop calculation** — Docs contain neither a current budget nor a calculation: this is a
  separate hardware task, not a firmware stage.
* **Pre-allocating card space (`f_expand`)** — not used (`Docs/03 §2.1`); if needed, it requires a separate decision
  and a memory budget.
* **PC tooling other than `tools/vlog2csv.py`** (gradients, automatic resonance search, calibration) — out of scope.
  The three-panel plot and automatic tonal-interval selection (`--plot` / `--plot-out`, `Docs/04 §4 item 4`) **are**
  in scope: they only help the eye to find the interval of interest and its peak, and do not replace calibration or
  automatic resonance identification.
