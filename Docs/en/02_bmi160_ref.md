# 02 — BMI160 accelerometer (GY-BMI160 module)

English mirror of `Docs/02_bmi160_ref.md` (identical `§1..§5` numbering, registers and constants). Digest of the
Bosch **BMI160** datasheet (`BST-BMI160-DS000`) for writing the driver. The gyroscope is fully disabled
(`SUSPEND`) to save battery and FIFO space. Finding history — `Docs/07_dev_history.md`.

---

## 1. SPI1 interface and mandatory timings

* **Mode:** SPI Mode 3 (**`CPOL = 1`, `CPHA = 1`**) or Mode 0 (`0, 0`), most significant bit first (MSB
  first), 8 bits. We use **Mode 3**.
* **Frequency:** up to 10 MHz. For 8–10 cm leads — **5.25 MHz** (`APB2 84 / 16`); on errors — reduce to
  **2.625 MHz** (`84 / 32`).
* **Command format (1st byte):**
  * Read: `0x80 | (addr & 0x7F)`
  * Write: `addr & 0x7F`
  * **Address auto-increment is always enabled** while `CS = 0` is held (except the data register
    `FIFO_DATA (0x24)` — when reading from `0x24` the address does not advance, the FIFO buffer is streamed
    out sequentially).
* **The SPI line pulls are applied by firmware** (a firmware decision, not the board): `SCK (PA5)` and
  `MISO (PA6)` — `GPIO_PULLUP`, `MOSI (PA7)` — `GPIO_PULLDOWN`. Normative description — `Docs/01 §2`.
* **CRITICAL TIMING `t_IDLE`:** when the sensor is in `SUSPEND` (right after power-up or after Soft Reset
  `0xB6`), the minimum pause with `CS = 1` high between two SPI transactions is **450 µs**.
  * **Pause norm:** after `CMD (0x7E) = 0xB6` — **10 ms** (the vendor API requires at least 1 ms:
    `BMI160_SOFT_RESET_DELAY_MS`; 10 ms is taken with margin). Between all other transactions while the
    sensor is in `SUSPEND` — **at least 1 ms** (450 µs is already covered by 1 ms).
  * After the accelerometer enters `Normal Mode` (`CMD = 0x11`) the minimum `CS = 1` pause between
    transactions is **2 µs**. The requirement is normative; the build has no dedicated µs pause — the minimum
    interval is produced by returning from the HAL function and `HAL_GPIO_WritePin` (~0.2…0.5 µs). Known
    limitation — `Docs/07 §12`.

---

## 2. BMI160 working registers

| Address | Name | Type | Purpose |
|---|---|---|---|
| `0x00` | `CHIP_ID` | R | Sensor identifier, always **`0xD1`** |
| `0x02` | `ERR_REG` | R | Configuration error codes (`err_code[4:1]`, `fatal_err` bit 0) |
| `0x03` | `PMU_STATUS` | R | Current power mode: bits `[5:4]` `acc_pmu_status` (`01` = Normal), bits `[3:2]` `gyr_pmu_status` (`00` = Suspend) |
| `0x12..0x17` | `DATA_14..DATA_19` | R | Direct acceleration registers (X_L, X_H, Y_L, Y_H, Z_L, Z_H) |
| `0x1B` | `STATUS` | R | **Not used by firmware.** Bosch data-ready lives in `INT_STATUS (0x1D[4])`; in our pipeline data-ready is expressed by the FIFO frame `0x84`, not by register `0x1B` |
| `0x20` | `TEMPERATURE_0` | R | Low byte of temperature (16-bit, resolution `1/512 °C`, `0x0000` = **23 °C**). Addresses `0x20`/`0x21` are absent from the vendor API copy (`_Inbox`) — verify against BST-BMI160-DS000 (open question **D1**, `Docs/07 §12`) |
| `0x21` | `TEMPERATURE_1` | R | High byte of temperature (`int16_t` paired with `0x20`). See §5 and the caveat above |
| `0x22` | `FIFO_LENGTH_0` | R | Low byte of the FIFO byte count (`fifo_byte_counter[7:0]`) |
| `0x23` | `FIFO_LENGTH_1` | R | Upper 3 bits of the FIFO byte counter (`fifo_byte_counter[10:8]`, mask `0x07`, max 1024 bytes) |
| `0x24` | `FIFO_DATA` | R | FIFO read window (read `N` bytes in one `CS = 0` cycle) |
| `0x40` | `ACC_CONF` | R/W | Filter bandwidth `acc_bwp[6:4]` and sampling rate `acc_odr[3:0]` |
| `0x41` | `ACC_RANGE` | R/W | Measurement range (`0x03` = ±2g, `0x05` = ±4g, `0x08` = ±8g, `0x0C` = ±16g) |
| `0x46` | `FIFO_CONFIG_0` | R/W | Watermark threshold `fifo_water_mark` (in steps of **4 bytes**) |
| `0x47` | `FIFO_CONFIG_1` | R/W | Enabling sources in the FIFO: `fifo_acc_en` (bit 6), `fifo_header_en` (bit 4) |
| `0x50` | `INT_EN_0` | R/W | Interrupt enable (leave `0x00`) |
| `0x51` | `INT_EN_1` | R/W | `int_fwm_en` (bit 6 — interrupt on the FIFO threshold `FWM`) |
| `0x53` | `INT_OUT_CTRL` | R/W | `INT1` pin configuration: `int1_output_en` (bit 3), `int1_lvl` (bit 1: `1` = Active HIGH) |
| `0x56` | `INT_MAP_1` | R/W | Routing to `INT1`: `int1_fwm` (bit 6) |
| `0x7E` | `CMD` | W | Commands: `0xB6` = Soft Reset, `0x11` = Accel Normal Mode, `0xB0` = Clear FIFO |
| `0x7F` | `SPI_WAKEUP` | R | Dummy address: a single read with `0xFF` switches the interface from I2C to SPI |

---

## 3. Ready-made settings (`include/config.h`)

Profile values live in **`include/config.h`** — the file is normative and is the single place to edit the
profile and the debug switch: `BMI160_ACC_CONF_VALUE`, `BMI160_ACC_RANGE_VALUE`,
`BMI160_FIFO_CONFIG_0_VALUE`, `BMI160_FIFO_CONFIG_1_VALUE`, `BMI160_INT_EN_1_VALUE`,
`BMI160_INT_MAP_1_VALUE`, `BMI160_INT_OUT_CTRL_VALUE` (composed as
`BMI160_INT1_OUTPUT_EN_MASK | BMI160_INT1_LVL_HIGH_MASK`, OUTPUT_MODE = 0 → Push-Pull),
`BMI160_ACC_NORMAL_SETTLE_MS`, `BMI160_FIFO_FLUSH_SETTLE_MS`. `src/drv_bmi160.c` keeps only register
addresses and bus-access constants (CS PA4, `BMI160_SPI_TIMEOUT_MS`, `BMI160_SPI_SPIN_LIMIT` in
`include/drv_bmi160.h`); `src/main.c` takes the VLOG header values from those same macros
(`VLOG_ACC_CONF = BMI160_ACC_CONF_VALUE`, `VLOG_FIFO_CONFIG_0 = BMI160_FIFO_CONFIG_0_VALUE`, etc.), so the
1600 Hz / ±16 g profile and the debug switch (`DEBUG_UART`, `Docs/06 §4`) are edited in one file.

**Default working profile: 1600 Hz, ±16 g, OSR2 filter (~324 Hz):**
* `ACC_CONF (0x40)` = **`0x1C`** (`acc_us = 0`, `acc_bwp = 001` → OSR2 with the -3 dB corner at **324 Hz**,
  `acc_odr = 1100` → **1600 Hz**).
  *(Filter options for 1600 Hz: `0x0C` = OSR4 / 162 Hz; `0x1C` = OSR2 / 324 Hz; `0x2C` = Normal / 684 Hz.)*
  **Measurement-methodology risk (outside the code scope):** if the beam resonance lies above ~324 Hz, the
  OSR2 profile **underestimates** it (the filter cuts off before digitisation). A wide band needs `0x2C`
  (Normal, 684 Hz). Changing the profile is not planned in this project, but verifying the band is the
  measurement engineer's duty, not the firmware's.
* `ACC_RANGE (0x41)` = **`0x0C`** (±16 g). **Scale:** `2048 LSB/g` — an exact integer; PC-side conversion uses
  `lsb_per_g` (`Docs/04 §4`), µg/LSB values are informational (the truth is 488.28125).
* `FIFO_CONFIG_0 (0x46)` = **`0x0E`** (`14 × 4 = 56 bytes` = **8 frames** of 7 bytes → interrupt every
  5.0 ms).
* `FIFO_CONFIG_1 (0x47)` = **`0x50`** (`fifo_acc_en = 1`, `fifo_header_en = 1`, gyroscope/magnetometer/time
  disabled).
* `INT_EN_1 (0x51)` = **`0x40`** (`int_fwm_en = 1` — interrupt on the FIFO threshold).
* `INT_MAP_1 (0x56)` = **`0x40`** (`int1_fwm = 1` — route FWM to the `INT1` pin).
* `INT_OUT_CTRL (0x53)` = **`0x0A`** (`int1_output_en = 1`, `int1_lvl = 1` Active HIGH, Push-Pull).
  **Important: `INT1` is a level output** (holds HIGH while FIFO ≥ watermark), not a pulse. Consequences are
  analysed in §4.

**Fast frequency / range change in `config.h`:**
* For **800 Hz (OSR2 filter ~162 Hz, ±16 g):** `ACC_CONF = 0x1B` (`acc_odr = 1011` → 800 Hz).
* Other ranges (`ACC_RANGE`) — `lsb_per_g` exact, µg/LSB informational (truncated):
  * **`0x03`** → ±2 g (`16384 LSB/g`, `61.035` µg/LSB)
  * **`0x05`** → ±4 g (`8192 LSB/g`, `122.070` µg/LSB)
  * **`0x08`** → ±8 g (`4096 LSB/g`, `244.141` µg/LSB)
  * **`0x0C`** → ±16 g (`2048 LSB/g`, `488.281` µg/LSB)

---

## 4. Start-up and FIFO read-out order

**Strict initialization order (observe `t_IDLE`):**
1. **Switching to SPI:** a single read of `0x7F` (`CS=0`, send `0xFF`, read 1 byte, `CS=1`), wait **≥ 1 ms**
   (in code — `HAL_Delay(5)`, margin).
2. **Software reset:** write `CMD (0x7E) = 0xB6`, wait **10 ms**. After the reset the interface is back in I2C!
3. **Switching to SPI again:** a single read of `0x7F`, wait **≥ 1 ms**.
4. **ID check:** read `CHIP_ID (0x00)` — it must be **`0xD1`** (otherwise error #1).
5. **Enabling the accelerometer:** write `CMD (0x7E) = 0x11` (Accel Normal Mode), wait **5 ms**
   (`BMI160_ACC_NORMAL_SETTLE_MS`). Read `PMU_STATUS (0x03)` — bits `[5:4]` must be `01`
   (`(status & 0x30) == 0x10`).
6. **Configuration:** write `ACC_CONF (0x40)`, `ACC_RANGE (0x41)`, `FIFO_CONFIG_0 (0x46)`,
   `FIFO_CONFIG_1 (0x47)`, `INT_EN_1 (0x51)`, `INT_MAP_1 (0x56)`, `INT_OUT_CTRL (0x53)`.
7. **Flush and warm-up:** write `CMD (0x7E) = 0xB0` (Flush FIFO), wait **50 ms**
   (`BMI160_FIFO_FLUSH_SETTLE_MS`) before recording starts.

**Safe FIFO reading over DMA (packet-wise):**
* The whole accumulated sensor buffer is read by **one continuous DMA transaction** from register `0x24`
  (`CS = 0` → send `0xA4` (`0x80 | 0x24`) → receive `N` bytes over DMA → `CS = 1`); there is no byte-by-byte
  chunked read.
* **"Who initiates the read-out":** interrupts only — `EXTI9_5_IRQHandler` (PB5) and the `DMA2_Stream0`
  completion ISR. After a packet completes the ISR **itself** re-reads `FIFO_LENGTH` and restarts the read-out
  while `fifo_bytes ≥ 7`. The main loop is only a consumer and has no right to perform Quiesce, poll
  `FIFO_LENGTH`, or start the streams (`bsp_capture_service_from_isr()` in `src/bsp_capture.c`). Justification:
  the sensor FIFO = 1024 B = **91.4 ms** at 1600 Hz, while a legal card pause is up to 450 ms per block
  (`Docs/03 §2.4`).
* **ISR context restriction (mandatory):** the whole pipeline lives in preempt level 5…7 interrupts, and
  `TICK_INT_PRIORITY = 0x0F`, so SysTick cannot preempt them and `HAL_GetTick()` inside the ISR **hangs**.
  Consequently the ISR **forbids** `HAL_SPI_Transmit*`/`HAL_SPI_TransmitReceive` with a non-zero timeout,
  `HAL_Delay()` and any `HAL_GetTick()`-based wait loops — with a stalled line such a loop becomes infinite and
  only IWDG remains as an exit. `FIFO_LENGTH` polling and the command byte in the ISR are done with **direct
  registers** (`SPI1->CR1/DR/SR`) and a fixed iteration count (`DRV_BMI160_SPI_SPIN_LIMIT`). HAL versions of the
  functions (`drv_bmi160_get_fifo_length()`, `bsp_capture_start_dma()`) remain for the `main()` context only.
* **Order of one read-out (items 1..7; `п.1..п.7` in the Russian original):**
  1. **Reentrancy gate:** if the previous packet is still in flight (`g_dma_busy`) — a new start is forbidden.
  2. **Quiesce — strictly BEFORE any access to `FIFO_LENGTH`:** streams stopped, `RXDMAEN`/`TXDMAEN` cleared,
     `SPI1->DR` drained. Otherwise, during an active DMA read-out, `0xA2/0xFF/0xFF` are pushed into the open
     `0x24` window — the length counter would be read as FIFO data and the FIFO itself would shift out from
     under the DMA (loss of frame synchronisation).
  3. Read 2 bytes `FIFO_LENGTH_0..1` (`0x22`, `0x23`): `fifo_bytes = len0 | ((len1 & 0x07) << 8)`. An SPI error
     here must return an explicit error marker, not "0 bytes" (sentinel `BMI160_FIFO_LENGTH_SPI_ERROR`).
     `fifo_bytes < 7` — nothing to read (the interrupt has already been cleared by polling; waiting for another
     edge is forbidden — see "Drain rule").
  4. If `fifo_bytes >= 1015` (buffer nearly full, 1024 bytes) — set the `SENSOR_OVR` flag (`Docs/04 §3`).
     `fifo_bytes = 0xFFFF` (dead SPI1 line) — the same flag: data loss is guaranteed and the flag must be visible
     on the PC, not only in UART.
  5. Limit one DMA read-out to the receive buffer size: `N = min(fifo_bytes, 252)`, then **round DOWN** to a
     multiple of 7 bytes; **the 1..6 byte remainder stays in the FIFO** and is read on the next pass. Rounding
     protects against frame splitting only while the FIFO contains **pure accel frames**: with a skip frame
     `0x40` (2 bytes), sensor-time `0x44` (4 bytes) or `0x48` (2 bytes) the FIFO length is not a multiple of 7
     and divisibility stops being an alignment guarantee. The reliable protection is uninterrupted read-out
     ("Drain rule") plus header-based parsing.
  6. `CS = 0` → command byte `0xA4` → **reset the SPI receiver (`SR → DR`)** → enable `RXDMAEN`/`TXDMAEN` and
     start the streams (**the RX stream first, then the TX transfer**). The command byte itself clocks **one
     response byte from the sensor**; if it is not drained before RX DMA starts, it lands in `spi_rx_buf[0]` and
     shifts the whole packet by one byte, so the parser sees garbage in the header.
  7. **The timeout must belong to the transaction itself:** `g_dma_busy` cannot be cleared only by the stream
     interrupt. On MODF/MISO break neither TC nor TE arrives → the transaction "hangs" forever, `CS` stays LOW
     (the sensor believes the `0x24` window is open), and every later start is rejected by the gate. The failure
     must end with an explicit abort, moving to the "Reset on failure" item and **incrementing the error
     counter**. Implementation: a watchdog in `TIM2_IRQHandler` → `bsp_capture_dma_timeout_watchdog_tick()`
     counts ticks while `g_dma_busy` (`CAPTURE_DMA_TIMEOUT_TICKS = 2` ≈ 20 ms versus < 1 ms for the normal
     252 B) → `bsp_capture_dma_timeout_abort()`: `RXDMAEN/TXDMAEN = 0`, quiesce both streams, `CS = 1`, clear
     pending/flags of both chains, code 11, `g_capture_reset_req = true`. Stream 0 hardware error
     (TEIF0/FEIF0/DMEIF0 in `DMA2_Stream0_IRQHandler`) leads to the same deferred reset
     (`bsp_capture_hw_error_reset()`).
* **Drain rule:** repeat the read-out while `fifo_bytes >= 7`, but **no more than 4 restarts per ISR entry**
  (4 × 252 B covers the whole 1024 B FIFO). Basis: `INT1` is a **level** Active HIGH output
  (`INT_OUT_CTRL = 0x0A`) while EXTI is configured for the **rising** edge, so as long as the FIFO stays at
  ≥ watermark (56 bytes) there will be no new PB5 edges at all and "waiting for an interrupt" is impossible.
  Draining continues inside the ISR ("Who initiates the read-out"), not in the main loop. The iteration limit is
  mandatory: a stalled MISO line yields `fifo_bytes = 0x7FF` forever and without a limit the drain never
  completes. Implementation: `bsp_capture_service_from_isr(dest_buf, fresh_event)` with the
  `g_drain_chain_count` counter and the `BSP_CAPTURE_DRAIN_MAX_RESTARTS = 4` limit; a fresh entry (EXTI9_5,
  TIM2) zeroes the counter, the TC chain `DMA2_Stream0_IRQHandler` continues the drain with the remaining
  budget; after a deferred reset `bsp_capture_reset_resume()` restores the full budget.
* **Timer fallback (10 ms, TIM2) is handled in `TIM2_IRQHandler`:** TIM2 has the same preempt level as EXTI
  INT1, and the fallback start of the read-out is performed in that handler using the same producer
  procedures. The fallback condition is only `fifo_bytes >= 7`; it covers a lost EXTI edge, not the drain
  policy. The main loop does not poll `FIFO_LENGTH`.
* **Reset on SPI/DMA failure:** write `CMD (0x7E) = 0xB0` (Flush FIFO), wait **20 ms**, then resume the read-out
  starting from Quiesce (item 2). This step must run **outside the ISR context** (`HAL_Delay(20)` does not work
  in an ISR): the ISR only sets the failure flag and stops the pipeline, while the main loop performs `0xB0` plus
  the 20 ms pause on that flag (`handle_capture_reset()`, `bsp_capture_error_count()` grows). If `0xB0` itself
  fails (SPI is dead) the flag is not cleared — the pipeline stays locked and the loop repeats the attempt
  (silent failures are forbidden).
* **Frame parsing in the SPI1 DMA completion interrupt (`spi_rx_buf`):**
  * The header is compared **after the mask `& 0xFC`** (`BMI160_FIFO_TAG_INTR_MASK`): Bosch masks the frame tag
    exactly this way. The low 2 header bits are **not significant**, so comparing the "raw" byte rejects
    legitimate `0x85`, `0x41`, etc. as "SPI failure".
  * Walk the received buffer with `idx`, `hdr = buf[idx] & 0xFC`:
    * **`0x84` (Regular Accel Frame, 7 bytes):** followed by 6 bytes `{XL, XH, YL, YH, ZL, ZH}` — copy 6 bytes
      into the current SD ring-buffer slot, `idx += 7`.
    * **`0x80` (Empty / Over-read Frame, 2 bytes):** this is a **pair** `0x80 0x00` — the vendor marker of an
      empty FIFO, not a single 1-byte frame. Parsing stops; **the `0x00` byte must be counted as part of the
      marker** (otherwise it is "eaten" as the next header and the packet tail is parsed incorrectly). The packet
      tail after the marker is not data: it has already been read out of the FIFO and must land in the lost-byte
      counter instead of silently disappearing.
    * **`0x40` (Skip Frame, 2 bytes):** header + 1 byte of the skipped-sample counter (`buf[idx+1]`),
      `idx += 2`, **the same accumulator and the same `SENSOR_OVR` flag** (there is no separate skip-frame
      counter).
    * **`0x44` (Sensor-time Frame, 4 bytes):** `idx += 4` (ignored).
    * **`0x48` (FIFO Config Change, 2 bytes):** `idx += 2` (ignored).
    * Any other masked header — probable SPI failure or loss of synchronisation: parsing stops, **the
      unprocessed remainder of the packet must be accounted for** (error counter / lost samples); dropping a
      packet silently is forbidden (`.kilocode/rules/03-discipline.md`).
  * An incomplete frame at the end of the packet does not "wait for the next read-out": those bytes have already
    been read out of the `0x24` window and are accounted as loss.

---

## 5. Temperature (`temp_i8` in the block header)

> Registers `0x20`/`0x21` are absent from the vendor API copy (`_Inbox`), so their address, width and offset
> cannot be verified locally — open question **D1** (`Docs/07 §12`). Below is the conversion norm; it does not
> depend on how the temperature is read.

* BMI160 temperature is 16-bit (`0x20..0x21`), where `0x0000` = **23 °C** and the step is `1/512 °C`. The high
  byte `TEMPERATURE_1 (0x21)` has a step of `256/512 = 0.5 °C`.
* **Norm:** round to the nearest integer from the **full** 16-bit value, with explicit sign handling (C division
  truncates toward zero, so "+256" for negative values does not round but shifts upward):
  ```c
  /* raw16 = (int16_t)((TEMPERATURE_1 << 8) | TEMPERATURE_0), step 1/512 °C */
  int16_t r = (raw16 >= 0) ? (raw16 + 256) : (raw16 - 256);  /* round half away from 0 */
  int8_t  temp_c = (int8_t)((int16_t)(r / 512) + 23);
  ```
  Check points: `raw16 = 0` → 23 °C; `+512` → 24 °C; `−512` (22 °C) → 22 °C; `−1024` (21 °C) → 21 °C. The
  declared accuracy of the `temp_i8` field is **±1 °C**.
* **Who reads it and how often (bus ownership rule):** SPI1 belongs to the **producer** (§4 "Who initiates the
  read-out"), so a temperature-read transaction is allowed only in a guaranteed quiet window:
  `g_dma_busy == false`, both streams stopped, `RXDMAEN`/`TXDMAEN` cleared, `CS = 1`, no pending deferred-reset
  request. The current implementation uses the preferred variant: the producer itself reads the temperature in the
  quiet TIM2 window (`bsp_capture_service_temperature_isr()` → `drv_bmi160_read_temp_i8_isr()`, direct bounded
  SPI1 registers, no `HAL_SPI_*`, `HAL_GetTick()`, `HAL_Delay()`, no `float`), and the consumer takes the ready
  value `g_last_temp_i8` into the block header's `temp_i8` (`Docs/04 §3`). Separate EXTI/TIM2 masking is not
  needed: the read is shorter than a TIM2 tick and runs in the very handler that is the producer. Rate — no more
  than one read per `DRV_BMI160_TEMP_PERIOD_MS = 500` ms (≥ 425 ms per block) and only in `RECORDING`. A bounded
  read failure keeps the previous value, returns `false`, and never fails silently.
