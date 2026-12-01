# 03 — DMA2, SDIO and working with the SD card (FatFs)

English mirror of `Docs/03_sdio_and_dma.md` (identical `§1..§2.6` numbering, constants and tables). Rules for
DMA2 configuration (per RM0090) and for reliable MicroSD writing without hangs. History (the 4-bit switch defect
in HAL 1.28.3, the hardware acceptance of the failure ladder, former budget wordings) —
`Docs/07_dev_history.md`.

---

## 1. DMA2 stream assignment (STM32F405)

On STM32F4 the peripheral selection (`CHSEL`) is hard-wired to a specific Stream. **A wrong Stream + Channel pair
causes a silent hang (0 bytes transferred) with no error flag.** The full matrix and the proof that each pair is
legal — `Docs/STM32F4_DMA2_Stream_and_Channel_Mapping_Reference_RM0090.md`.

| Peripheral | Stream | Channel | DMA priority (`Priority`) | Purpose |
|---|---|---|---|---|
| **SPI1_RX** | `DMA2_Stream0` | `DMA_CHANNEL_3` | **`DMA_PRIORITY_VERY_HIGH`** | Packet reception of BMI160 FIFO frames |
| **SPI1_TX** | `DMA2_Stream3` | `DMA_CHANNEL_3` | **`DMA_PRIORITY_VERY_HIGH`** | Transfer of SPI1 clocking dummy bytes |
| **SDIO** | `DMA2_Stream6` | `DMA_CHANNEL_4` | **`DMA_PRIORITY_MEDIUM`** | MicroSD read and write (`PFCTRL = 1`); one stream for both directions, HAL switches `DIR` |
| **ADC1** (`VREFINT`) | **No DMA!** | — | — | The internal `VREFINT` is read **by polling** — `src/bsp_power.c` |

> **ADC1 and DMA.** Per the DMA2 matrix, ADC1 is available not only on `Stream 0/CH0` but also on `Stream 2/CH0`
> and `Stream 4/CH0` — there is no need to free stream 0 for the ADC. Polling was chosen as an architectural
> decision: `VREFINT` is read a few times per second (BOOT and `RECORDING` checkpoints), a dedicated DMA stream is
> not needed; `VREFINT` is read from the `ADC1->DR` register through `HAL_ADC_PollForConversion()` with a finite
> timeout and only from the `main()` context. The three working streams (0, 3, 6) remain with the sensor and the
> card.

> **What DMA priority actually gives.** In DMA2 the decision is made first by the software priority `PL[1:0]`
> (`VERY_HIGH > HIGH > MEDIUM > LOW`); the stream number matters only for equal priorities. Exactly one
> consequence follows: an already started `SPI1_RX` transfer (the `FIFO_DATA` read-out) does not fall behind the
> parallel card write — the DMA2 arbiter favours the sensor bursts. Nothing about `TXUNDERR`: `PL[1:0]` decides
> only the **order of servicing simultaneously pending requests** and does not raise a stream's throughput; a
> higher SPI1 priority can only **delay** SDIO. The absence of `TXUNDERR` on writes is provided by
> `DMA_PFCTRL = 1`, `FIFOThreshold = FULL` and `INC4`, plus the low SPI1 load on the AHB.
>
> Priority does **not** guarantee that the card's own pause (garbage collection, up to 450 ms per block — §2.4)
> will not delay the **initiation** of the next read-out. That guarantee comes solely from the "producer is
> entirely interrupts" architecture (`Docs/05 §2.1`) plus the 64 KB ring = **6.375 s** of reserve
> (`Docs/05 §2.1`).
>
> **SysTick priority (why the HAL config carries an `#error`).** `TICK_INT_PRIORITY = 0x0F` (lowest) is locked by
> an `#error`: the sensor and DMA interrupts run at preempt 5…7, so SysTick cannot preempt them and
> `HAL_GetTick()` inside those ISR **hangs**. Hence the mandatory rule: **blocking HAL calls with a timeout and
> `HAL_Delay()` are forbidden in the producer's ISR** (`Docs/02 §4`).

---

## 2. SDIO and FatFs (R0.12c) rules

### 2.1 Card and file system

* **Memory card:** MicroSD (pSLC / industrial preferred), **FAT32**, cluster size **32 KB**.
* **Minimum card capacity.** By the Microsoft rule FAT32 requires > 65524 clusters in the partition. With a 32 KB
  cluster that is **≥ 2.0 GiB** of formatted capacity; Windows will not create a 32 KB cluster on a card smaller
  than 2 GiB (it will create 16 KB or less). Required card capacity: **≥ 4 GiB**, otherwise the required 32 KB
  cluster is not guaranteed.
* **Mandatory post-mount check:** after `f_mount` verify `fs.csize >= 8` (`FATFS.csize` — cluster size in
  **sectors**; 8 × 512 = 4096 B). If the cluster is smaller than 4096 B, one `f_write(buf, 4096)` call is
  **silently** split into several `disk_write` calls (FatFs cuts writes at cluster boundaries) — and each part
  gets its own CMD13 waiting loop (§2.4), i.e. the legal card pause is multiplied by the number of parts. Check
  failed — `BOOT` error #2 (`Docs/06 §3`).
* **Alignment.** Since cluster size ≥ 4096 B, every VLOG block lies wholly inside one cluster and never crosses a
  cluster boundary, and the file starts at a cluster boundary. Pre-allocation (`f_expand`) is not used; if it
  ever becomes necessary it is a separate task with a memory budget (`Docs/01 §4.3`, `Docs/05 §4`).

### 2.2 Bus

* **Operating mode: `SDIO_CK = 24 MHz` in 1 bit** (`CLKDIV = 0` with `SDIOCLK = 48 MHz`). The 4-bit switch through
  HAL 1.28.3 is non-functional on this card; the cause, the workaround and the speed budget — `Docs/07 §2`. The
  24 MHz frequency stays normative; the initialization phase must run at 400 kHz
  (`SDIO_CLOCK_DIV_INIT = SDIO_INIT_CLK_DIV = 118`), and the working 24 MHz is set by an explicit `SDIO_Init()`
  after a successful initialization. 24 MHz in 1 bit is a legal **Default Speed** per the SD-specification
  physical layer (≤ 25 MHz for 1-bit mode): there is no separate frequency-change command, the card moves to it
  on its own.
* **Data-line pulls** (normative description — `Docs/01 §2`): **internal `GPIO_PULLUP` is mandatory on
  `PC8..PC11` (D0–D3) and `PD2` (CMD)** and is never removed regardless of external resistors. External ones: on
  `PC8` (D0) and `PD2` (CMD) 33 kΩ to 3.3 V are hand soldered (in parallel with the internal ~30…50 kΩ this is
  ≈ 19 kΩ); on `PC11` (D3) the board external pull-up R11 100 kΩ; `PC9`/`PC10` have no external resistors. Code
  sets the internal pull-up on all of D0–D3 and CMD regardless of whether R11 is confirmed (open question **D2**,
  `Docs/07 §12`). The 4-bit switch failure is unrelated to the pulls: the card's 4 mA output would drive any
  33 kΩ, and STBITERR is a DPSM-receiver flag.
* `PC12` (CK) — `GPIO_NOPULL`.

### 2.3 Size of one transfer

* **Write exactly 4096 bytes (8 sectors) per `f_write` call:** one ring-buffer slot = one block = one
  `disk_write`.
* **How transfer length works in STM32F4:** the length is set by a **separate register `SDIO_DLEN`**, field
  `DATALENGTH[24:0]` — **25 bits, unit = bytes**, limit `0x01FFFFFF` = 33 554 431 bytes. HAL writes exactly
  `BLOCKSIZE * NumberOfBlocks` there. Field `SDIO_DCTRL.DBLOCKSIZE[3:0]` sets the **transfer block size** and is
  fixed at 512 bytes in HAL F4 (`SDIO_DATABLOCK_SIZE_512B`); STM32F4 `SDIO_DCTRL` has no `DTLEN` field at all.
* Practical conclusion: **4096 bytes per call are safe** both for `SDIO_DLEN` and for the DMA `NDTR` counter (16
  bits, HAL counts in words: `4096 / 4 = 1024`).

### 2.4 Waiting for the end of the write (CMD13) and normative timeouts

* `HAL_SD_WriteBlocks_DMA()` finishes when the data has reached the card's buffer, but the card may still hold
  `DAT0` low (programming flash, internal garbage collection). After DMA it is **mandatory** to poll
  `HAL_SD_GetCardState()` until `HAL_SD_CARD_TRANSFER`.
* **The budget unit is fixed:** **450 ms per one 4096-byte VLOG block** (not per sector and not per FatFs
  transaction). For `f_write(4096)` = one `disk_write` of 8 sectors = **one** 450 ms budget.
  `wait_card_transfer(hsd, bytes)` receives the size in bytes and computes the budget by rounding up over
  4096-byte VLOG blocks (`DISK_CARD_STATE_MS_PER_BLOCK`).
* **What 450 ms means: the ceiling of a single fault, not the normal pace.** The profile produces one block every
  **425.0 ms** (`Docs/04 §1.3`), so a sustained 450 ms per block cannot physically be compensated: the ≈ 25 ms
  deficit per block eats the ring of 15 saved blocks (6.375 s) in roughly **250 blocks ≈ 105 s**. Norm: the
  average cost of servicing one block (CMD13 wait + CRC32 + amortised `f_sync`) must be **≤ 400 ms**; exceeding
  425 ms is treated as a delay error and printed to UART, and if it persists longer than the hang threshold of
  `Docs/05 §2.3` it is a write failure (code 4). The guarantee "writing does not delay the sensor" comes from the
  ring and the ISR producer, but only for **individual** card pauses, not for a consistently slow card.
* Normative waiting constants (all must be named in `diskio.c` and must feed the watchdog):

| Constant | Value (normative) | What it waits for |
|---|---|---|
| `DISK_XFER_TIMEOUT_MS` | **550 ms** | completion of the DMA transfer (`DMA2_Stream6` TC/TE); used in `disk_read`/`sd_write_once` |
| `DISK_CARD_STATE_MS_PER_BLOCK` | **450 ms** | `HAL_SD_GetCardState()` after one 4096-byte write |
| `DISK_SYNC_TIMEOUT_MS` | **500 ms** | `disk_ioctl(CTRL_SYNC)` (flushing the FatFs window: one to several 512-byte writes) |

  There is no separate transfer-timeout constant on the BSP side: the caller passes the normative budget as an
  argument — `bsp_sdio_wait_transfer(DISK_XFER_TIMEOUT_MS)`.
* **Why exactly these numbers — the whole ladder must fit inside the hang threshold.** Transferring 4096 B at
  24 MHz takes ≈ 1.37 ms (1 bit), so 550 ms for the DMA wait is a huge margin, and 450 ms is the budget of the
  legal card pause. One `disk_write` attempt = 550 + 450 = **1000 ms**; L0 (3 attempts) = **3000 ms**; L1
  (demount/reinit/mount/reopen) is limited to **500 ms**; total **≤ 3500 ms**, which is below the 4.0 s threshold
  of `Docs/05 §2.3` and below the worst-case IWDG of 5.12 s.
* **`bsp_iwdg_feed()` must be called inside each of these waiting loops:** `wait_card_transfer()` in
  `lib/FatFs/diskio.c` and `bsp_sdio_wait_transfer()` in `src/bsp_sdio.c`. IWDG is nominally 8.0 s but with a fast
  LSI is no longer than ≈ 5.12 s (`Docs/05 §2.3`), and a waiting loop that does not feed the watchdog turns a legal
  card pause into a firmware reset. Feeding inside a wait is not a sign of progress: the 4.0 s threshold is counted
  by the `tail` advance (`Docs/05 §2.3`).
* A wait ending in a timeout is an **error, not a silent exit**: return `RES_ERROR` → `FR_DISK_ERR` → ladder §2.6 →
  code 4.
* **What "block service time" means in measurements:** the 450 ms budget applies to the polling loop
  `wait_card_transfer()` **between** CMD13 requests, while service time is measured over the whole
  `write_ring_block()`; the wait for a CMD13 reply inside HAL (`SDMMC_GetCmdResp1()`, `SDIO_CMDTIMEOUT`) cannot be
  interrupted from `diskio.c`. Therefore a single `WARN` about a service time above 450 ms is **one card stall that
  fitted inside a single `f_write`**, not a tenfold budget violation and not a reason to start the ladder. The
  observable of such a fault is the 4.0 s progress watchdog (`Docs/05 §2.3`) → code 4. Analysis of the measurement —
  `Docs/07 §6`.

### 2.5 Other FatFs rules

* **No `f_truncate` ever:** file size is never trimmed on errors; on a normal stop the file is closed via
  `f_sync()` + `f_close()`.
* **File naming:** each session is a new file; the single normative formulation (including **how** to find a free
  name and what to do when names run out) — `Docs/04 §1.1`. **`FA_CREATE_ALWAYS` is forbidden** — it truncates an
  existing log (`lib/FatFs/ff.c:3363`).
* **Address check in `diskio.c`:** before passing a pointer to `HAL_SD_WriteBlocks_DMA()` verify that the address
  lies in D1 SRAM (`0x20000000 .. 0x20020000`) and is 4-byte aligned. The check must be a **rejection, not a
  copy**: `buf_is_dmable()` returns `false` → `RES_PARERR`. There is no 4096-byte intermediate copying buffer in
  the code and none is planned — the **caller must** pass a DMA-usable buffer (the ring and the file header live in
  `.d1ram`, `Docs/01 §5.1`).
* **Full card:** FatFs R0.12c has **no `FR_DISK_FULL` code** (the enumeration ends at `FR_INVALID_PARAMETER`). The
  end-of-space indicator is different: `create_chain()` could not allocate a cluster, `f_write` breaks the loop and
  returns **`FR_OK` with `*bw < btw`**. Normative consumer check: `fr == FR_OK && bw != 4096` → this is not a bus
  fault but the normal end of session: `ring_seal_partial()`, `f_sync` + `f_close`, transition to `STOPPED` and a
  UART report (`Docs/06 §3.2`). A preliminary free-space check via `f_getfree()` before the session is also allowed.

### 2.6 Write-failure handling ladder

The order is fixed, the numbers are normative:

1. **L0:** one block write (4096 B) — **up to 3 attempts** (`DISK_WRITE_RETRY_COUNT`). Before a retry,
   `bsp_sdio_abort_recover()` is mandatory (`HAL_SD_Abort()` + re-attaching the DMA stream), otherwise `hsd` stays
   `BUSY` and every subsequent write returns `RES_ERROR` until a power restart.
2. **L1 step 1 — close FatFs properly while it is still alive:** `f_sync(&fil)` + `f_close(&fil)`. Only this path
   flushes the dirty volume window (`sync_window()`: the FAT sector and the directory entry with file size and
   cluster chain) and releases the `_FS_LOCK` slot.
3. **L1 step 2 — unmount, re-initialize the bus, mount again:** `f_mount(NULL, "", 0)` → `bsp_sdio_reinit()` →
   `f_mount(&fs, "", 1)`. It must specifically be **`bsp_sdio_reinit()`**: plain `bsp_sdio_init()` has an
   idempotent guard `g_sdio_ready` and after `HAL_SD_MspDeInit()` is not a re-initialization.
4. **L1 step 3 — reopen the same file for appending:** `f_open(..., FA_OPEN_EXISTING | FA_WRITE, 0)` and
   `f_lseek(&fil, fil.obj.objsize)` (continue at the end). `FA_CREATE_NEW` on an existing file would return
   `FR_EXIST`, `FA_CREATE_ALWAYS` would destroy the session — both are forbidden in L1. Repeating L1 is allowed
   **no more than 2 times**.
5. If the card did not come back — **stop recording**, enter the `ERROR` state and blink code **4 flashes**
   (`Docs/06 §3`); recording was already closed at step 2, so terminal `f_sync`/`f_close` in the second pass are
   not needed and are not executed.
6. **Important restriction:** steps 2–3 **must not** run inside a live FatFs operation (from
   `disk_write`/`disk_ioctl` while FatFs holds the `win[]` window and the `FATFS` state): unmounting zeroes
   `fs->fs_type`, and everything left in FatFs stops being valid. L1 runs one level higher — after `f_write`/`f_sync`
   have already returned `FR_DISK_ERR` and FatFs no longer touches the disk. Current implementation:
   `bsp_sdio_reinit()` is not called from `disk_write`; L1 is executed by the consumer — `recover_session()` in
   `src/main.c` (steps 2→3→4 in the normative order), at most `L1_MAX_RECOVERIES = 2` times, after which — stop
   recording and code 4. L0 (`DISK_WRITE_RETRY_COUNT = 3` + `bsp_sdio_abort_recover()`) stayed in `disk_write`: it
   does not touch FatFs state, and the invariant "the plumbing is restored before a retry" holds because every
   failed `sd_write_once()` has already aborted the transaction and re-attached the stream. `_FS_LOCK` slots do not
   leak after a remount: `load_vol()` calls `clear_lock(fs)`.
7. **Separating "end of space" from a bus fault:** `f_write` returned `FR_OK` but `*bw < btw` — this is **not** a
   ladder branch (the card is alive, a retry changes nothing): the consumer must close the session normally —
   `ring_seal_partial()` + `f_sync` + `f_close` → `STOPPED` (§2.5, `Docs/06 §3.2`). Implemented as
   `write_result_t {WRITE_OK, WRITE_FAILED, WRITE_FULL}` in `src/main.c`, printing
   `[RUN] FULL: card full at block N`.

Hardware acceptance of the ladder and related mechanisms (what passed, what was skipped) — `Docs/07 §6`.
