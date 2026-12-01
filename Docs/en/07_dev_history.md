# 07 — Development history: problems found, decisions taken, constraints lifted

English mirror of `Docs/07_dev_history.md` (identical `§1..§13` numbering, commit hashes, addresses and constants).

**Purpose of the file.** Everything that is NOT the current state of the instrument lives here: stage chronology,
bug hunting, rejected options, the audit journal (`A..`, `B..`, `W-..`, `BUG-..`, `WARN-..`), closed action items
(`D1.x`, `M1..M3`) and former build baselines. `Docs/01..06` keep only the current normative content.

**Maintenance rules.**
* New historical text goes here only. `01..06` keep only what is true for the current build.
* Source line numbers (`src/main.c:1206`) are not quoted in `01..06`: they shift at every commit. Here they are kept
  where they are part of the evidence (HAL, FatFs, `.ld` lines).
* The numbers below are measurement facts as of that stage; they must not be replaced by "current" ones — they are
  history.

---

## 1. Stage chronology

| Stage | Commits | What was closed |
|---|---|---|
| M0 | `38f64c5`, `97ea6e1`, `cdde961`, `5612f69`, `7e1d912`, `14d2bb3`, `1ac80e4` | Board, 84 MHz clocking, `.d1ram` + `ASSERT` in the `.ld`, MSP 4 KiB, SPI wake-up (`0x7F` → `0xB6` → `0x7F`), `CHIP_ID`, Normal Mode, FIFO configuration, packet read of `0x24` via `DMA2 Stream0/3 CH3`, `0x84` parser, 16×4096 ring in D1 |
| M1 (bring-up) | `677cf37`, `65a5cf8`, `d290fb5`, `747d527`, `206f40a`, `3aa1c78`, `dfb6ff9`, `7d6e8eb`, `126216b`, `2e78240`, `09474fa`, `4cd1022`, `ff00eac`, `62eb7d5` | SDIO+FatFs on the board, the fight with 4-bit (§2), capture anti-deadlock, `PFCTRL`/`FULL`/`INC4`, IWDG, openocd 0.12 (`transport select swd`), continuous recording confirmed on hardware |
| D1.1, D1.3 | `d9fb97d`, `9b39172` | IWDG 8.0 s (replacing the pair 64+1000 = 2.0 s), ring consumer API, the loop `ring_block_ready → f_write 4096 → CMD13 → ring_advance_tail`, `f_sync` every 64 blocks, report every 100 blocks |
| D1.5 / M2 | `c4ebacd`, `4747855` | VLOG container: CRC32 IEEE 802.3 in CCM (1024 B), file header and block header; state machine `BOOT/IDLE/RECORDING/STOPPED` + `PC13` button |
| D1.4 | `2825ea3`, `8077ff2`, `42f8476`, `7a00e2e`, `27ee587` | The `Docs/03 §2.6` ladder at the consumer level (`recover_session()`), IWDG feeding on a `tail` shift (4.0 s threshold), CMD13 unit — the VLOG block (550/450/500 ms), "end of space" → `STOPPED`, hardware acceptance of the ladder (§6) |
| D1.6 | `0b22047` | Live `PA8` polling (20 ms debounce) + code 2 on card removal, removal of `TEST.BIN` and service flashes, MSP peak measurement |
| D1.8 | `e7d135d` | `_USE_FASTSEEK = 0`, `_USE_EXPAND = 0` (were 1 — finding B15) |
| D1.2a | `a160975` | Producer entirely in ISRs, bounded registers instead of HAL timeouts, transaction watchdog, deferred `CMD = 0xB0` |
| D1.2b | `7d20d42` | Mask `0xFC`, `SENSOR_OVR` ↔ `sample_index`, real `temp_i8` |
| M2.1 | `b44a509` | `include/config.h` (`DEBUG_UART` + BMI160 profile), `[STOP]` summary with session flags |
| M2.2 | `6923b6e` | ADC1 `VREFINT` + `PVD 2.9 V`, code 3, `VDD_LOW` bit |
| M2.3 | `03896de`, `43d21c3` | `tools/vlog2csv.py`: parsing + FFT + self-test; three-panel plot with spectrogram and zoomed FFT |
| M2-fix | `4b0de85` | `sample_index` = position of the **first** sample of the block (A37) + fixing `%lu` in UART (A38) |
| M3 ("night package") | `ae4eeb6` (the commit message wrongly labels it `M2`) | `RCC->CSR` (reset cause) → `reset_cause_last` `0x24`, ODR calibration via `TIM2` → `measured_odr_mhz` `0x20`, `__WFI()`, in `vlog2csv.py` — `--hp-hz`, `--spike-lsb`/`--spike-drop`, clipping |
| after `ae4eeb6` | `2f15087`, `be44f9d` | Tonal automatic interval selection instead of a broadband-energy rank, `--max-intervals`, `--zoom-span`, percentile `dBg` scale + `colorbar`; self-test 54 checks. The normative `Docs/04` and `tools/vlog2csv.py` are committed (`be44f9d`), `Docs/en/` and `README.md` in `2f15087` |
| 2026-12-01, bench endurance ≈2 h | — (measurement, code unchanged) | `LOG_0003.BIN`: 17 023 blocks, 11 575 046 samples, 0 lost, 0 `L1`, `svc max = 29 ms` — §14 |

---

## 2. SDIO 4-bit: the HAL 1.28.3 defect (ACMD51 / STBITERR) and the decision to stay on 1 bit @ 24 MHz

**Symptom (board measurements, stage M1).** `HAL_SD_Init()` succeeds: CMD0, CMD8, ACMD41, CMD2, CMD3, CMD9, CMD10,
CMD7 and the final `CMD16(512)` from `HAL_SD_InitCard()` (`stm32f4xx_hal_sd.c:450`) pass, `hsd.ErrorCode == 0`.
Exactly one failure: `HAL_SD_ConfigWideBusOperation(&hsd, SDIO_BUS_WIDE_4B)` → `HAL_ERROR`,
`ErrorCode = 0xC` = `SDMMC_ERROR_DATA_TIMEOUT (0x8) | SDMMC_ERROR_CMD_RSP_TIMEOUT (0x4)`, `SDIO->STA = 0x200` —
bit 9 = **STBITERR** (start bit error, a DPSM-receiver flag). The failure does not depend on frequency: the same pair
at `SDIO_CK` 24 MHz, 8 MHz and 400 kHz, including with an explicit pre-clear of
`__HAL_SD_CLEAR_FLAG(SDIO_STATIC_FLAGS | SDIO_FLAG_STBITERR)` and with the lines confirmed idle
(`GPIOC->IDR`, `GPIOD->IDR`: CMD and D0..D3 = HIGH). Price: `bsp_sdio_init()` → `false` → BOOT code 2.

**What was tried before the cause was found.** `SDIO 8 MHz for card init + 4-bit switch` (`206f40a`),
`400 kHz + 4-bit switch with an explicit STBITERR clear` (`126216b`) — neither helped; the diagnostic dump
`POWER/CLKCR/DCTRL/STA/GPIOC,GPIOD->IDR` was added in `dfb6ff9`.

**Cause (`2e78240`, lines verified against `framework-stm32cubef4 @ 1.28.3`).**
1. `hsd->Init.BusWide = SDIO_BUS_WIDE_4B` was applied to the peripheral at the end of the command ladder:
   `HAL_SD_InitCard()` calls `SDIO_Init(hsd->Instance, hsd->Init)` (`:2752`), i.e. `CLKCR.WIDBUS[12:11] = 01` is set
   **before** ACMD6, the command that switches the card to 4-bit.
2. `HAL_SD_ConfigWideBusOperation()` (`:2240`) → `SD_WideBus_Enable()` (`:3005`) → **first** `SD_FindSCR()` (call
   `:3016`, body `:3101`: `CMD16(8)` `:3111` → `CMD55` `:3118` → `SDIO_ConfigData(DPSM = ON)` `:3130` → `ACMD51`
   `:3133`), and only after its success `CMD55 + ACMD6` (`:3032`). The SCR is requested before the card is switched
   to 4-bit.
3. Result: the 64-bit SCR is read by the DPSM in 4-bit format from a card that is physically still in 1 bit →
   `SDIO_STA.STBITERR`; the `SD_FindSCR` loop exits on `RXOVERR | DCRCFAIL | DTIMEOUT` (`:3139`) and in the branch
   `:3157..3166` declares `HAL_SD_ERROR_DATA_TIMEOUT`.
4. Second defect — a sticky flag: on failure only `SDIO_STATIC_FLAGS` are cleared (`:2285`) and `STBITERR` is not in
   that set (`stm32f4xx_ll_sdmmc.h:623-626`); the `SD_FindSCR` branch on STBITERR clears only `DTIMEOUT` (`:3163`).
   The unclosed DPSM and the uncleared `STBITERR` carry over to the unconditional `SDMMC_CmdBlockLength(512)` at the
   end of the same function (`:2302`) → no response → `SDMMC_ERROR_CMD_RSP_TIMEOUT (0x4)`. Hence the mask `0xC`.
5. Consequence for the card: `SD_FindSCR` changes the card block size to 8 bytes (`:3111`) and on failure it is not
   restored — the first CMD17/CMD24 would work with 8-byte blocks.
6. Reference ST BSPs keep the order correctly: `hsd->Init` contains only `SDIO_BUS_WIDE_1B`
   (`stm324xg_eval_sd.c:104`, `stm32469i_discovery_sd.c:134`, `stm32412g_discovery_sd.c:103`), and 4-bit is enabled
   by `HAL_SD_ConfigWideBusOperation()` itself after a successful ACMD6 (`:2291..2298`). `BusWide = 4B` in `hsd->Init`
   is an API misuse, **but** even with the correct `1B` the HAL sequence (SCR before ACMD6) does not pass on this
   card.

**Owner's decision (2026-11-29): the current build runs in 1 bit at 24 MHz.** Workaround: `Init.BusWide = 1B`;
`#define BSP_SDIO_WIDE_BUS 0u` (the `HAL_SD_ConfigWideBusOperation(..., 4B)` branch is not compiled); an explicit
`SDMMC_CmdBlockLength(SDIO, 512)` right after `HAL_SD_Init()`; initialization at 400 kHz
(`SDIO_INIT_CLK_DIV = 118`) with a switch to 24 MHz by an explicit `SDIO_Init()` after success.

**Why 1 bit is enough.** The profile needs `4096 B / 0.425 s = 9638 B/s` = 77 kbit/s. 1 bit @ 24 MHz: a sector =
8 start-bit clocks + 4096 data bits + 16 CRC bits = 4120 clocks ≈ 172 µs, a VLOG block ≈ 1.37 ms ≈ 3 MB/s — a
margin of ~310×. 24 MHz in 1 bit is a legal Default Speed per the SD-specification physical layer. The bottleneck is
the card's internal pause (up to 450 ms per block), not the bus width: 4-bit would give ≈ 96 Mbit/s and add nothing
to the profile. `TXUNDERR` was never observed on writes (prevented by `PFCTRL = 1`, `FIFOThreshold = FULL`, `INC4`).
Line pulls are irrelevant to the failure: the card's 4 mA output would drive any 33 kΩ, and STBITERR is a
DPSM-receiver flag.

**Still open.** Why ACMD51 on this card does not return the SCR in the format HAL expects has not been established
(check options: a manual `SDMMC_CmdSendSCR()` run with oscilloscope probing of `STA`/FIFO over DAT0, or a different
card — pSLC/industrial). The flag `BSP_SDIO_WIDE_BUS` remains the switch of that branch; returning it to `1` without
a new measurement on the specific card is forbidden. The board wiring stays 4-bit — `Docs/01 §1..2` need no change,
only the firmware operating mode changed.

---

## 3. SPI1/DMA producer: from main-loop flags to ISRs (D1.2a) and FIFO parsing (D1.2b)

**Previous state (before D1.2a).** The read-out was initiated by the main loop from the flags
`g_int1_triggered` / `g_tim2_poll_flag` / `g_dma_done`; `FIFO_LENGTH` was polled by a HAL function with a tick
timeout. Justification for moving into ISRs (decision 0.1, finding B1): the sensor FIFO = 1024 B = **91.4 ms** at
1600 Hz, while a legal card pause is up to **450 ms per block**: one legitimate card pause eats 5 FIFO periods.

**Findings that shaped it.**
* **B2** — Quiesce must run strictly BEFORE any access to `FIFO_LENGTH`: otherwise, during an active DMA read-out,
  `0xA2/0xFF/0xFF` are pushed into the open `0x24` window, the length counter would be read as FIFO data, and the
  FIFO itself would shift out from under the DMA (loss of frame synchronisation).
* **A11** — the command byte `0xA4` itself clocks one response byte from the sensor; if it is not drained
  (`SR → DR`) before RX DMA starts, it lands in `spi_rx_buf[0]` and shifts the whole packet by one byte.
* **A10** — `N = min(fifo_bytes, 252)` rounded DOWN to a multiple of 7; the 1..6 byte remainder stays in the FIFO.
  Rounding protects against frame splitting only while the FIFO holds pure accel frames: with
  `0x40`/`0x44`/`0x48` divisibility stops being an alignment guarantee.
* **B3** — the timeout must belong to the transaction itself: on MODF/MISO break neither TC nor TE arrives, the
  transaction hangs forever, `CS` stays LOW, and every start is rejected by the reentrancy gate. The previous scheme
  cleared `g_dma_busy` only from the stream interrupt.
* **A33** — the rule "if `fifo_bytes < 7` — exit (interrupt cleared)" is wrong in essence: `INT1` is a **level**
  Active HIGH output (`INT_OUT_CTRL = 0x0A`) and EXTI is set for the rising edge, so while the FIFO is ≥ watermark
  (56 B) there will be no new PB5 edges at all. Hence drain: repeat the read-out while `fifo_bytes ≥ 7`, but no more
  than 4 restarts per ISR entry. The limit is mandatory: a stalled MISO gives `fifo_bytes = 0x7FF` forever.
* **A13** — the reset `CMD (0x7E) = 0xB0` + 20 ms after an SPI/DMA failure was entirely missing in code (`0xB0` was
  written once during configuration). Besides that, this step must run outside the ISR context: `HAL_Delay(20)` does
  not work in an ISR.
* **HAL context rule** — `TICK_INT_PRIORITY = 0x0F` is locked by an `#error`, because SysTick cannot preempt the
  preempt level 5…7 ISR and `HAL_GetTick()` inside them hangs dead.

**What D1.2a did (`a160975`).** `bsp_capture_service_from_isr()` / `bsp_capture_start_dma_isr()` from
`EXTI9_5_IRQHandler`, `DMA2_Stream0_IRQHandler` (TC chain, drain with a limit of 4) and `TIM2_IRQHandler`; flags
`g_int1_triggered` / `g_tim2_poll_flag` / `g_dma_done` removed from `src/stm32f4xx_it.c`; `FIFO_LENGTH` — bounded
poll with direct registers (`DRV_BMI160_SPI_SPIN_LIMIT = 50000` ≈ 2.4…6 ms; of the two Docs norms the attempt counter
was chosen, **DWT was not introduced**); the command byte — direct `SPI1->DR`; transaction watchdog
`CAPTURE_DMA_TIMEOUT_TICKS = 2` (~20 ms) → abort + code 11 + `g_capture_reset_req`; stream 0 hardware error
(TEIF0/FEIF0/DMEIF0) → the same deferred reset (code 3); `handle_capture_reset()` in main — `0xB0` via bounded
registers, `HAL_Delay(20)` with IWDG feeding, `[CAP] WARN: SPI/DMA reset (CMD=0xB0)`. The receive buffer was moved
from `main.c` to `bsp_capture.c` (`g_spi_rx_buf[256]`) because the ISR producer does not accept a buffer from main.

**What D1.2b did (`7d20d42`).** **A12**: the header is compared after the mask `& 0xFC`
(`BMI160_FIFO_TAG_INTR_MASK`, `_Inbox/bmi160_defs.h:250`, applied in `_Inbox/bmi160.c:6177`); the previous parser
compared the "raw" byte and rejected legitimate `0x85`, `0x41` as "SPI failure", silently losing the packet that had
already been read out. The full frame list was implemented: `0x84` (7 B), `0x80 0x00` (empty-FIFO marker — both bytes
must be counted, otherwise `0x00` is eaten as the next header; the packet tail has already been read out of `0x24`
and must enter the loss counter), `0x40` (skip_cnt → the ODR grid), `0x44` (4 B), `0x48` (2 B), any other header →
code 12 + accounted tail. **B6**: two counters (`g_capture_skip_frames` and `g_capture_sensor_ovr`) were described as
one thing and read by nobody — one accumulator remained, `bsp_capture_skip_frame_count()` was removed. `temp_i8`
became real (`drv_bmi160_read_temp_i8_isr()` in the quiet TIM2 window), the stub `VLOG_TEMP_I8_DUMMY` was removed.
**A32**: the previous formula `(int8_t)(23 + ((int8_t)temp_msb / 2))` quantizes asymmetrically (division truncates
toward zero): `22.5 °C` → 23 °C, `23.5 °C` → 23 °C; the form `(raw16 + 256) / 512` gives `−0` for `−512` → 23 °C,
i.e. a systematic bias of up to **+1.0 °C** at all temperatures below 23 °C. The norm is round half away from 0 with
explicit sign handling. **Preventive `SENSOR_OVR`** is also raised at `fifo_bytes = 0xFFFF` (dead SPI1 line): the flag
must be visible on the PC, not only in UART.

**Earlier (M1, anti-deadlock).** `65a5cf8` — TIM2 10 ms as a fallback, dynamic FIFO read after Quiesce, parsing in
the DMA ISR; `4cd1022` — the cause of the "code 2 flood": `HAL_DMA_Start_IT` never releases `hdma->Lock` on success
(`hal_dma.c:462/492`), `capture_quiesce_stream()` now forces `HAL_UNLOCKED`; `09474fa` — print `[RUN] WARN` only on a
change of the error counter + specific capture error codes 1..10.

---

## 4. `sample_index`: off-by-one (A37) and `%lu` in UART (A38) — commit `4b0de85`

The M2 bench test on a live `LOG_0001.BIN` (361 blocks, stopped by `PC13`) produced two fixes.

* **A37.** The ring published the ODR-grid snapshot at the seal moment, i.e. the position of the **last** sample of
  the block: `sample_index[k] = (k + 1) × 680`. The live file ended with block `#360` at `sample_index = 245247`
  while `prev = 244800 + 680` → a violation of `Docs/04 §3.2 item 4` (`lost < 0`) and a false "suspicious block" in
  `tools/vlog2csv.py`. Fixed: `block_start_grid` is captured in `ring_push_sample()` at the first accepted sample,
  `ring_publish_slot()` writes it into `slot_grid[head]` and into the header before `__DMB()`. The invariant is
  restored: block 0 → `0`, a full block without losses → `k × 680`, a `PARTIAL` of `N` → `N × 680`. Verified with a
  mirror model of ring branches on the host (361 blocks, `lost = 0`, 0 suspicious; the block-drop branch —
  `OVERFLOW`/`SENSOR_OVR` set, `lost > 0`).
* **A38.** `uart_fmt()` (`src/bsp_uart.c`) supports only `%s/%c/%d/%u/%x/%X` and prints an unknown specification
  verbatim without consuming the argument → BOOT showed `csize=64 sectors (%lu B/cluster)`. Three places in
  `src/main.c` were fixed: `[BOOT] ... (%u B/cluster)`, `[L1] OK: resuming at byte %u`, `[CAP] WARN: ... err=%u`;
  `%lu/%ld/%lx/%lX` no longer exist in `src/` (verified by search).
* **WARN left as a known limitation.** In the block-drop branch `ring_note_dropped_block()` marks the slot
  `(head + 1) & 15`, but on a drop `head` is not shifted, so `(head + 1) & 15 == tail` — the bit lands in the oldest
  not-yet-written block rather than in the next published one (`Docs/04 §3.1` bit 0). Parsing is unaffected: `lost > 0`
  from `sample_index` still breaks the FFT segment, but the segment boundary shifts one block earlier than the actual
  gap.

The grid idea itself (finding **A19**) — "a nominal ODR counter, gaps visible as a jump `lost >= 0`" — was adopted
earlier; a separate lost-frame counter was abandoned in favour of it.

---

## 5. `TEST.BIN`, the 3/4 "success" flashes and the per-DMA-packet flash (D1.6)

* The bench `TEST.BIN` (a single 4096 B block write, opened with `FA_CREATE_ALWAYS` — `6dd6f85`) and
  `test_block[4096]` were removed: `FA_CREATE_ALWAYS` truncates an existing log (`lib/FatFs/ff.c:3363`) and
  contradicts the session naming rule.
* The service flashes `MOUNT_OK_FLASHES` (3 flashes = "card mounted") and `TEST_OK_FLASHES` (4 flashes = "write test
  passed") were removed: they are indistinguishable from codes **3** ("low power") and **4** ("write failure")
  (findings **A21**, **B11**). BOOT success is recorded only by a UART line.
* The service pattern "`PB2` toggles on every received DMA packet" was removed: it broke the `IDLE` heartbeat, the
  permanent `STOPPED` light and the meaning of the `RECORDING` flash.
* The only legal BOOT pattern is `100 ms ON / 200 ms OFF` (`boot_led_pulse()`).
* Owner's decision 2026-11-30: in `RECORDING` the LED is not "fully off (saving charge)" but gives a 5 ms flash per
  block-confirmed `f_write` — without it a broken recording is indistinguishable from normal operation.

---

## 6. Card detect `PA8` and acceptance of the write ladder

**PA8 (D1.6, `0b22047`).** Previously the card was detected only at BOOT. Now `PA8` (Active HIGH = inserted) is
polled by every main-loop pass with 20 ms debounce; the pin is configured once and survives `bsp_sdio_reinit()`,
because `HAL_SD_MspDeInit()` releases only GPIOC/GPIOD while `HAL_SD_MspInit()` does not touch `PA8`. `PA8 == LOW` in
`RECORDING` → seal (`PARTIAL`) → attempt `f_sync`/`f_close` → code 2. In `IDLE` a confirmed missing card does not open
a session. Re-insertion gives no automatic continuation — only `PC13` (a new session = a new file).

**Hardware acceptance of the `Docs/03 §2.6` ladder and related mechanisms (2026-11-30, `2825ea3`).**
* Step 1 (normal run, empty card, ~23 min): **PASS**. `svc avg = 3 ms`, `max = 15 ms`; 3321 blocks; write errors 0,
  L1 0, ring dropped 0.
* Step 2 (end of space, card filled down to a 5–10 MB remainder): passed as a **card hang**, not a normal
  `WRITE_FULL`. At block ~407 the card went into a 4482 ms pause (garbage collection on an almost full card); the
  4.0 s progress watchdog triggered → code 4. The clean path `FR_OK with bw < btw → STOPPED + FULL` was not reproduced
  on this card: the card hangs before it honestly reports the end of space.
* Step 3 (physical bus fault / the L1 ladder): **SKIPPED** — prying the card in this slot without risking damage is
  unrealistic; the ladder was verified only by code review.
* Step 4 (dead card / CMD13 hang): **SKIPPED** as a separate test; partially covered by step 2.

**What those 4482 ms mean (analysis found during acceptance).** The 450 ms budget applies to the polling loop
`wait_card_transfer()` **between** CMD13 requests, while service time is measured over the whole
`write_ring_block()`. The wait for a CMD13 reply sits inside `SDMMC_GetCmdResp1()`
(`stm32f4xx_ll_sdmmc.c:1051-1064`, `SDIO_CMDTIMEOUT` — `stm32f4xx_ll_sdmmc.h:325`) and cannot be interrupted from
`diskio.c`. Therefore `[RUN] WARN: block 407 service = 4482 ms > 425 ms` is **one** card stall that fitted entirely
into a single `f_write`: it is not a tenfold budget violation and does not start the ladder. In the progress-watchdog
line (`[RUN] ERR: no card progress 4488 ms`) the time is the tick at the start of the main-loop iteration, and the
printed `f_write code 0` is the **last recorded** result (it changes only on a failure and is initialised to `FR_OK`),
i.e. the result of the previous successful write, not of the hung one.

---

## 7. Power: `VREFINT` + `PVD` (M2.2, `6923b6e`)

* Finding **A22**: previously the plan was to use the UID instead of calibration; the `VREFINT_CAL` address is
  `0x1FFF7A2A`, **not `0x1FFF7A1A`**, which falls inside the 96-bit unique ID register (`UID_BASE = 0x1FFF7A10`,
  `stm32f405xx.h:945`) — UID bytes would be read.
* The ADC prescaler field on F4 is `ADC_CCR.ADCPRE[17:16]` (`stm32f405xx.h:1638-1642`); STM32F4 has **no** `CKMODE`
  field. The reset value `ADCPRE = 00` is `/2 = 42 MHz`, and then 84 cycles give only 2.0 µs — half the 4 µs required
  for `VREFINT`. Hence `ADC_CLOCK_SYNC_PCLK_DIV4` (21 MHz) + `ADC_SAMPLETIME_84CYCLES` (4.0 µs).
* Finding **A2** (about DMA): per the DMA2 matrix ADC1 is available not only on `Stream 0/CH0` but also on
  `Stream 2/CH0` and `Stream 4/CH0` — freeing stream 0 for the ADC was not required. Polling was an architectural
  decision: a few measurements per second, and the two occupied streams (`VERY_HIGH`) serve the sensor.
* HAL F4 1.28.3 has **no function `HAL_PWR_IRQHandler()`** — the dispatcher is `HAL_PWR_PVD_IRQHandler()`
  (`stm32f4xx_hal_pwr.h:312`, `stm32f4xx_hal_pwr.c:509`), the callback is `HAL_PWR_PVDCallback()` (`__weak`). PVD is
  routed through EXTI line 16, but the signal arrives not in `EXTI15_10_IRQHandler` but on the separate vector
  `PVD_IRQn = 1` (`stm32f405xx.h:78`), and HAL does not enable the NVIC itself.
* Code 3 is not raised during `RECORDING`: a single dip under a card current pulse would stop recording — instead the
  `VDD_LOW` bit in block headers + a `[RUN] WARN` line.
* The decision that the monitor lives in the consumer (bit 3 "into the block being stamped", not into the
  ISR-filled slot) follows from the ban on blocking HAL calls in ISRs (`HAL_ADC_PollForConversion()` works through
  `HAL_GetTick()`); the flag delay is bounded by the ring capacity (15 blocks = 6.375 s).

---

## 8. `TIM2` ODR calibration, reset cause and loop sleep (M3, `ae4eeb6`)

* **Justification:** the internal RC oscillator of the BMI160 drifts by 1..2 % (bench `LOG_0001.BIN`, the former
  `SDloggerV3_1`); without a measurement the FFT is systematically wrong in frequency by the same 1..2 %. `TIM2`
  counts from `84 MHz / (PSC 83 + 1) = 1 MHz` (finding **B12**: the APB1 timer clock input doubles when the APB1
  prescaler is 2), i.e. `TIM2->CNT` provides crystal microseconds; the 16-bit counter wrap every `ARR + 1 = 10000`
  counts is handled by comparing neighbouring snapshots.
* Measurement order: wait for the first sample → discard 250 ms of settling (the first read-outs drain a FIFO that
  was overflowing before the SPI1 path was brought up) → window `>= 1600` samples → `measured_odr_mhz = samples × 1e9
  / window_us`, limit 2500 ms with IWDG feeding and `__WFI()`. After the window the ring is cleared so that BOOT data
  does not loop overflow into `IDLE`.
* **BOOT ordering requirement:** fields `0x20..0x24` lie inside the `hdr_crc32` coverage (`0x00..0x3B`), so the
  calibration runs **before** `build_file_header()`; `reset_cause` is read from `RCC->CSR` as one of the first actions
  (right after `bsp_uart_init()`) and cleared with RMVF so the next fault is observed anew. `version` stays `1`:
  zeros in the new fields are a legal "no data", old files parse as before (verified by the self-test on a legacy
  file).
* **Loop sleep:** the main loop sleeps in `__WFI()`. The sleep decision is taken at the end of the pass, after all
  flags are handled; an interrupt raised after the flag check has either already been served or is pending and
  `__WFI()` returns immediately. `__WFI()` creates no stack frame and adds no handlers.

---

## 9. `tools/vlog2csv.py`: evolution of the tool

* **A30** — the requirement: the normative tool path must live in the repository. Implemented in M2.3 (`03896de`):
  self-test of 17 checks (a file of 42 blocks = 28560 samples with a 120 Hz sine, one corrupt block and one
  `OVERFLOW` gap of 1600 samples), peak `120.00 Hz / 0.999881 g`.
* The draft header format from the M2.3 spec — `"<4sHHIIHHBBBBII B 3x 28x I"` — yields 68 bytes and merges
  `fs_g`/`lsb_per_g` into a `u32`; §2 does not match it. The current one is `"<4sHHIHH4BII B 3x I B 23x I"` (64 B),
  cross-checked against the table programmatically via `verify_formats()`.
* **A17** — the previous formula `a_g = raw * ug_per_lsb / 1e6` was removed: with `ug_per_lsb = 488` it gives a scale
  of 1/2049.18 LSB/g and diverges from the truth by **0.0576 %** (`raw = 2048` → 0.999424 g). The only formula in
  effect is `a_g = raw / lsb_per_g` (finding **A16** is the same one: the truth is 488.28125 µg/LSB).
* Reading "not by `st_size`": the size and cluster chain in the directory entry correspond to the moment of the last
  `f_sync` (every 64 blocks ≈ 27.2 s), so up to 63 already-written blocks may be outside the "file size"; blocks
  beyond `st_size` are counted and printed separately, and raw clusters past EOF are reachable only through a raw
  dump.
* **`43d21c3`** — the three-panel plot (AC time series, `|S|` spectrogram in `dBg`, zoomed FFT); `matplotlib` is lazy
  and optional; self-test grew to 25 checks.
* **M3 (`ae4eeb6`)** — `measured_odr_mhz`/`reset_cause_last` in `[HDR]`, effective rate by default + `--nominal-odr`,
  high-pass `--hp-hz` (default 1.0 Hz), SPI slew gate `--spike-lsb` (default 8192 LSB = 4.000 g) / `--spike-drop`,
  clipping duty per axis and per segment; self-test 44 checks. Correction verification: a file actually timed at
  1616 Hz with a nominal 1600 Hz gives a peak of `120.00 Hz` on the measured rate and `118.81 Hz` on the nominal one
  (the error is exactly `−1.0 %`).
* **Tonal automatic selection (working state after `ae4eeb6`)** — the previous energy rank is blinded: on
  `LOG_0001.BIN` it selected `48.116..48.431 s` — a broadband burst `Z 1.3682 g / Y 0.1966 g / X 0.5504 g` at
  359/313 Hz (a knock during re-handling), i.e. **a shock instead of a resonance**. Now an interval is ranked by
  `median(tonal_ratio) × sqrt(duration)`, where `tonal_ratio` is the frame peak above the running median of the
  spectrum over frequency (17-bin window ≈ 26 Hz); a frame is active at `tonal_ratio ≥ 4.0` (12 dB) and a peak not
  below `max(3 × median(noise_floor), 1 mg)`. On `LOG_0001.BIN` three stable intervals were found:
  `48.747..72.252 s` (`227.45 Hz / 0.0169 g`), `98.755..123.996 s` (`292.62 Hz / 0.0236 g`), `139.456..163.120 s`
  (`164.33 Hz / 0.0162 g`). In the "shock versus tone" self-test (1 g background + three 0.02 g resonances at
  164/227/292 Hz + a 10 g / 0.2 s shock) exactly 3 tonal intervals were found (164.06 / 226.56 / 292.19 Hz), the
  shock `9.00..9.20 s` was not selected although its band energy (`32.4 g²`) exceeds the tone energy (`0.0006 g²`) by
  a factor of 53743. Added `--max-intervals` (default 3, 1..6) and `--zoom-span` (default 30 Hz), the percentile `dBg`
  scale (`vmin = p10`, `vmax = p99.5`) and `colorbar`; the layout was verified by measuring the bounding box of all
  figure texts at 1, 3 and 6 intervals (0 intersections). A peak at the band edge (1/f leakage tail) is rejected with
  a printed message. The current self-test — **54 checks, `OK`, 0 failed**.
* **WARN-9 of the former `SDloggerV3_1`** — SPI slew/spicule and int16 saturation: the control returned as
  `--spike-lsb` / clipping. Rule: only neighbouring samples inside one block are compared (cross-block jumps with
  `lost > 0` and the `OVERFLOW`/`SENSOR_OVR` flags are a real sample skip, not a spike); a transition ending at a rail
  belongs to clipping, not to spicule, otherwise one event would be counted twice.
* The former FFT requirement "remove DC or apply a 0.5 Hz high-pass" is implemented as mean subtraction **and** a
  high-pass by zeroing bins: on the file "drift 0.5 g @ 0.2 Hz + line 0.2 g @ 120 Hz" with `--hp-hz 1.0` the X peak
  is `120.00 Hz / 0.2000 g`, with `--hp-hz 0` the dominant is `0.21 Hz / 0.5062 g` — without the filter the useful
  peak drowns.

---

## 10. Journal of closed action items D1.x

| Item | Substance | How it was closed |
|---|---|---|
| D1.1 | IWDG: the former pair "prescaler 64 + reload 1000 = 2.0 s" and the conclusion "8 s is impossible because reload 8000 > 4095" | `PSC 64 + RLR 4000 = 8.0 s` at a typical LSI 32 kHz; formula `t = RLR × prescaler / f_LSI`, so the LSI spread 30…50 kHz gives **8.53 … 5.12 s**. The former Docs figure "4.3…11.7 s" came from inverted division and was removed. The remark "8000 > 4095" is arithmetically correct; the wrong part was the conclusion that 8 s is impossible at all |
| D1.2 | The comment in `src/drv_bmi160.c` referenced the wrong section (`t_IDLE`) | The reference moved to `Docs/02 §1`; the SPI wake-up norm was corrected per **A28** (see §11) |
| D1.3 | The ring consumer API was missing → `PARTIAL` and "write out the remainder" were physically unimplementable (finding **B5**); "reserve 6.8 s" | `ring_block_ready` / `ring_tail_ptr` / `ring_advance_tail` / `ring_seal_partial` / `ring_sealed_samples`; the honest reserve is **6.375 s** (15 saved blocks: the not-fully-filled slot `head` is dropped entirely on overflow) (finding **A8**); free-name search in one directory pass |
| D1.4 | The L1 ladder was invoked directly from `disk_write` (violating step 6: unmounting zeroes `fs->fs_type`, `lib/FatFs/ff.c:3284,3288`); the CMD13 budget was computed per sector (`450 × 8 = 3600 ms` per `disk_write`); IWDG feeding was unconditional at the end of the iteration | `recover_session()` at the consumer level (L1 at most 2 times), `wait_card_transfer(hsd, bytes)` rounding up over 4096-byte blocks, `DISK_XFER_TIMEOUT_MS` 1000 → 550 ms, `SDIO_XFER_TIMEOUT_MS` removed, feeding on a `tail` shift with a 4.0 s threshold, `write_result_t {WRITE_OK, WRITE_FAILED, WRITE_FULL}` |
| D1.5 | Implementation of CRC32 and the VLOG container; "CRC32 table = 8 KB" | **A23**: a plain CRC32 (256 × u32) = **1024 B**; "8 KB" corresponded to slice-by-8 (8 × 256 × 4) and was justified nowhere. Slice-by-8 was not chosen: the table variant's CRC cost already fits the block budget, and 7 extra KiB of CCM is not worth it. The `.ld` comment was brought in line |
| D1.6 | `TEST.BIN`, "success" flashes, no live `PA8`, unmeasured MSP | See §5 and §6; the peak MSP is recorded in `Docs/reference/mem_report.txt` |
| D1.8 | `_USE_FASTSEEK = 1`, `_USE_EXPAND = 1` (finding **B15**); the `ffconf.h` comment about cluster pre-allocation did not match reality | Both options = 0. The nature of the cost was corrected: the cluster-link map is **static application memory** (`FIL` holds only `DWORD *cltbl`, `lib/FatFs/ff.h:167`) and never enters the stack; the worst case for 2 hours at a 32 KB cluster — 2118 clusters × 8 B ≈ 17 KB D1/CCM, not "against the 4 KiB MSP". If the option is ever needed, place `cltbl` in `.ccmram` |

---

## 11. Index of findings and decisions (brief)

| Tag | Content |
|---|---|
| A2, A3 | ADC1 is also available on DMA2 `Stream 2/4`; priority `PL[1:0]` decides only the order of servicing requests and does not raise throughput |
| A4 | SDIO transfer length is set by the `SDIO_DLEN` register (25 bits, bytes, limit `0x01FFFFFF`); "a 13-bit DTLEN in DCTRL, max 8191" refers to an older SDIO IP revision and does not apply to STM32F4 |
| A6 | The write-failure handling ladder (L0 3 attempts → L1 → code 4) |
| A7 | Card FAT32, 32 KB cluster, ≥ 4 GiB; post-mount check `fs.csize >= 8` |
| A8, A9, B9 | Ring reserve 6.375 s; the definition "feed only on real progress" (`tail` shift), the indicator "ring not full" excluded as non-progress |
| A10, A11, B1, B2, B3 | See §3 |
| A12, A13, B6, A32, A33 | See §3 |
| A14 | Bit 7 of `STATUS (0x1B)` as `drdy_acc` is not confirmed by the vendor API; Bosch data-ready is `INT_STATUS (0x1D[4])`; in our pipeline data-ready is the FIFO frame `0x84` |
| A15 | Profile and debug configuration must live in one file → `include/config.h` (M2.1) |
| A16, A17 | `lsb_per_g` is the only form of the scale; µg/LSB is informational |
| A18 | `sensor_chip_id` in the file header is the single source of the sensor identifier (the mention of `sensor_id = 0xD1` in the `version` line was removed) |
| A19 | `sample_index` is a nominal ODR grid counter, advancing per accepted sample and per accounted loss |
| A20 | The producer of each `flags` bit is distributed across modules |
| A21, B11 | See §5 |
| A22 | See §7 |
| A23 | See §10 (D1.5) |
| A24 | openocd xPack 0.12.0: `ststm32 19.1.0` substitutes `transport select hla_swd` while the `hla` driver is removed → an explicit `transport select swd` is required. The former verdict "the requirement contradicts the configuration and is removed" was **reversed**: the requirement is confirmed and normative (`dapdirect_swd` also works but is marked DEPRECATED) |
| A25 | `Docs/WEACT_F405_PINOUT.md` is board reference, not the source of truth; the normative pin table is `Docs/01 §2` |
| A28 | SPI is enabled by a single read of `0x7F` with `0xFF` (`BMI160_SPI_COMM_TEST_ADDR`), not "by the first rising CS edge", as the previous revision claimed; `CS` is parked HIGH and the first transaction starts on a falling edge. Pulls `SCK`/`MISO` = PULLUP, `MOSI` = PULLDOWN — a firmware decision, not a board one |
| A29 | Stream units (KiB/kB) stated explicitly |
| A30, A31 | The normative PC-tool path in the repository; the M1 acceptance norm (1000 blocks with a flag log) |
| A34 | `t_IDLE = 450 µs` in SUSPEND; pause norm: after `0xB6` — 10 ms (vendor minimum 1 ms, `BMI160_SOFT_RESET_DELAY_MS`), between other transactions in SUSPEND — ≥ 1 ms. The former requirement "`HAL_Delay(5)` after every command byte" is redundant: 5 ms × 10 transactions = an extra ~50 ms of start-up |
| A36 | Build artifacts (`nm`, `firmware.map`, `.su`) are git-ignored, so the repository must contain the textual memory report `Docs/reference/mem_report.txt`; the sum of `.su` **is not** the stack peak (it adds mutually exclusive branches) |
| A37, A38 | See §4 |
| B12 | The APB1 timer clock input doubles when the APB1 prescaler is 2: `TIM2` runs at 84 MHz although PCLK1 = 42 MHz |
| B15 | See §10 (D1.8) |
| B20 | After the accelerometer enters Normal Mode the minimum `CS = 1` pause between transactions is 2 µs; the build has no dedicated µs pause, and the return from HAL + `HAL_GPIO_WritePin` gives ~0.2…0.5 µs, i.e. **below** the norm. The requirement remains normative; the implementation (µs gap via DWT or a timer) was not done |
| D1.2a, D1.2b | See §3 |
| M1, M2, M2.1, M2.2, M2.3, M3 | See §1 and the relevant sections above |
| W-2, W-10, W-12, W-15 | M1 audit: the SPI RX flush order (`SR → DR`) and after `0xA4`; `TICK_INT_PRIORITY = 0x0F` under an `#error`; `HSE_VALUE == 8000000` as a compile-time guard; removal of the double abort in `disk_write` |
| BUG-4 (M1 audit) | Closing the SPI/DMA transaction on a failure of the startup path |
| WARN-9 (`SDloggerV3_1`) | int16 saturation and SPI slew — see §9 |

---

## 12. Open questions (not closed as of the current build)

* **D1** — Bosch's exact wording on interface selection (`SA0/SDO` at start-up) and the temperature registers
  `0x20`/`0x21` (absent from the vendor API copy `_Inbox`) require checking against BST-BMI160-DS000. Until that
  check: SPI is enabled by reading `0x7F`, and the direction of the CS edges is not a normative requirement.
* **D2** — the `R11`/`R12` chain (external 100 kΩ pull-up on `PC11`/D3) and the board revision require checking on the
  V11 schematic. Firmware operation is unaffected: the internal pull-up is set on all D0..D3 and CMD regardless.
* **D3** — the D1 SRAM budget must be confirmed by measurement, not by calculation: `mem_report.txt` is updated at
  every stage that adds RAM.
* **B20** — the µs gap with `CS = 1` (2 µs) after entering Normal Mode is not implemented.

---

## 13. Former build baselines (superseded by the current one)

The current baseline is in `Docs/01 §5.1` and `Docs/reference/mem_report.txt`. History (flash `release` / `debug`):

| Code state | Flash release | Flash debug | MSP peak release / debug |
|---|---|---|---|
| M2.2 (with log / without log) | 36 428 / 29 836 | 37 688 / 30 792 | 924 / 824 |
| M2 + D1.2b | 33 348 | 34 516 | 924 / 824 |
| M2.1 | 33 552 | 34 700 | 924 / 824 |
| after D1.2a | 33 348 (before D1.2b) | 34 516 | 832 / 696 |
| after D1.6, recomputed at D1.8 | — | — | 640 / 640 |

`.d1ram` has not changed since stage D1.5 — **71 256 B** (VREFINT is read by polling, no new DMA buffers);
`.ccmram` — **1024 B** (CRC32 table). M3 growth: `.text` 31 472 → 32 104, `.rodata` 3872 → 4204, `.bss` 2436 → 2448
(`g_measured_odr_mhz` + `g_reset_cause_mask` + alignment gaps), MSP peak +8 B (`main` frame 160 → 168 release,
40 → 48 debug). The `RAM:` line of the PlatformIO report (3312…3520 B) is unusable for acceptance: the
`SIZEDATAREGEXP` pattern does not see `.d1ram`/`.ccmram`.

---

## 14. Bench endurance ≈2 h: `LOG_0003.BIN` (2026-12-01)

**Measurement conditions.** Bench stand: powered from USB + WeAct MiniDebugger (not the battery), `env:debug`
(`-Og -g3`), `DEBUG_UART = 1`, profile 1600 Hz / OSR2 / ±16 g (`include/config.h`), Kingston Industrial
8 GB card in 1-bit @ 24 MHz mode (`Docs/03 §2.2`). The session was stopped by the `PC13` button — hence
`PARTIAL` in the last block. Parsing: `tools/vlog2csv.py`. `LOG_0003.BIN` itself does not enter git
(`LOG_*.BIN` is ignored), so the evidence is the parse output recorded here.

| Metric | Value |
|---|---|
| Duration | `7130.793 s` = 1 h 58 min 51 s |
| Blocks and volume | `17 023` data blocks = `69 730 304 B` of payload (+ 4096 B file header) |
| Samples | `11 575 046` |
| Integrity | blocks with a mismatched `crc32_payload`: **0**, suspicious headers (§3.2): **0**, lost samples: **0** |
| Firmware report | `write errors = 0`, `L1 = 0`, `ring dropped = 0` |
| Session flags | `OVERFLOW = 0`, `SENSOR_OVR = 0`, `PARTIAL = 1`, `VDD_LOW = 0` |
| BOOT telemetry | `VDD = 3204 mV`, `measured_odr = 1623.248 Hz` (`TIM2`), `reset_cause = 0x0C` = `SFTR + PIN`, `temp_i8 = 25..28 °C` |
| Block service budget | `svc avg = 3 ms`, `svc max = 29 ms` against the `425 ms` norm (`Docs/03 §2.4`) |
| Automatic tonal interval selection (`--plot`) | `175.42 Hz / 0.0169 g` at `1359.9..1383.1 s`; `133.28 Hz / 0.0098 g` at `1398.1..1410.4 s` |

**Arithmetic consistency (a check that does not trust the firmware).** `17 022 × 680 + 86 = 11 575 046` —
the last `PARTIAL` block holds 86 samples, all the rest are full. `11 575 046 / 7130.793 s = 1623.25 Hz` —
this matches `measured_odr_mhz` from the file header (`0x20`). So the `sample_index` grid has no holes over
2 h and the ring (15 preserved blocks = `6375 ms`) never overflowed: `svc max = 29 ms` is **0.46 %** of the
ring reserve and **6.8 %** of the `425 ms` budget.

**What this run confirms.**
* 1 bit @ 24 MHz on this card sustains a continuous recording **35 ×** longer than the previous largest
  bench file (`LOG_0002.BIN` — 1 974 272 B = 481 blocks ≈ 3.4 min; `LOG_0001.BIN` — 1 761 280 B = 429 blocks
  ≈ 3.0 min) with not a single `OVERFLOW`, `SENSOR_OVR` or `L1`. Effective throughput
  `69 730 304 / 7130.793` = **9779 B/s**, `8594` blocks/h, **35.2 MB/h** — i.e. exactly 1.45 % above the
  nominal `9638 B/s` / `34.7 MB/h`, by as much as the actual ODR is higher.
* The card capacity estimate is corrected downwards by measurement: 8 GB at `35.2 MB/h` ≈ **227 h**
  instead of the nominal 230 h (`Docs/04 §1.3`).
* `measured_odr` again lands inside the earlier estimate "the BMI160 RC oscillator drifts by 1…2 %" (§8):
  **+1.45 %** against nominal — within the `Docs/06 §4` threshold ("deviation > 2 % → suspect the
  generator/supply"). Without the `0x20` field the frequencies of this file would have been understated by
  the same 1.45 % (`175.42 Hz` would have appeared as `172.91 Hz`).
* `reset_cause = 0x0C` = `SFTR + PIN`: the previous reset was a software one (flashing over SWD), not
  `IWDG`/`BOR`; the `[BOOT] WARN: unattended reset` line did not appear — there was no silent reset in this
  session (§8).
* `temp_i8` rose from 25 to 28 °C over 2 h — visible self-heating (sensor + MCU under continuous read-out
  and writing). The 3 °C span does not require revising the profile, but it records that `temp_i8` must be
  read per session and must not be treated as a constant (§9, `Docs/02 §5`).

**What this run does NOT close (acceptance in `Docs/05 §3` remains open).**
* Power was not from the battery: `VDD = 3204 mV` was taken from USB/the debugger, so `VDD_LOW = 0` says
  nothing about the behaviour under SD-write current pulses from the ER14505M/S and the 220 µF capacitor
  (`Docs/05 §4`).
* Operation at −20 °C was not tested.
* Pulling the power during recording (an item of the acceptance list `Docs/05 §3`) was not performed: the
  session ended by button, so the path "some written blocks lie beyond `st_size`" was not observed on a live
  2-hour file; it is covered only by the self-test and the parsing rules of `Docs/04 §4`.
* "Card full" and removing the card mid-`RECORDING` were not repeated in this run; the near-full-card hang
  (stage 2 §6, `4482 ms` → progress watchdog 4.0 s → code 4) is **not** cleared by this run: more than
  7 GB remained free on the 8 GB card.
* The L1 ladder is still not verified on hardware (stage 3 §6 — SKIPPED).
