# STM32F4 DMA2 Stream and Channel Mapping Reference (RM0090)

> **Project:** SDloggerV4 (STM32F405RGT6). **Scope: DMA2 only** (SPI1, SDIO; DMA1 — USART2/3, SPI2/3, I2C — out of scope).
> **Source:** RM0090, DMA2 request-mapping table (numbering varies between revisions — Table 27/63 etc.; verify against the PDF revision you use).
> **Two ground rules:** a stream serves only **one** channel at a time; the meaning of CHSEL depends **on the stream**, not only on the channel number — see the matrix in §3.
> **Status:** re-issued for V4 (audit finding **A1**). The V3.2 record that used to live here (`SPI1_TX = S5/CH3`, `SDIO = S3/CH4`, "LIS3DSH data receive") is obsolete and must not be copied back.

---

## 1. Final project assignment (SDloggerV4) — fixed record

| Peripheral | Function | Stream | CHSEL | Priority | Implemented in |
|---|---|---|---|---|---|
| **SPI1_RX** | BMI160 `FIFO_DATA` burst receive | DMA2 **Stream 0** | **3** | `VERY_HIGH` | `src/bsp_capture.c:30-36` |
| **SPI1_TX** | dummy-byte clocking | DMA2 **Stream 3** | **3** | `VERY_HIGH` | `src/bsp_capture.c:31-32` |
| **SDIO** | MicroSD 4-bit read/write | DMA2 **Stream 6** | **4** | `MEDIUM` | `src/bsp_sdio.c:32-34` |
| **ADC1** (`VREFINT`, M2) | VDD monitoring | **no DMA** — polling | — | — | `Docs/03 §1`, `Docs/06 §2` |

**Conflict check:** streams 0 / 3 / 6 are distinct → no two requests share a stream. The V4 assignment is conflict-free.

**One stream serves both SDIO directions.** HAL links the same stream to `hdmarx` **and** `hdmatx` and switches the `DIR` bit of `DMA_SxCR` per transfer (`src/bsp_sdio.c:122-123`). Stream 6 therefore covers reads and writes; no second SDIO stream is reserved.

**Legality evidence for `SDIO = S6/CH4`** (vendor BSP of the same CubeF4 1.28.3 framework this project builds against):

```
Drivers/BSP/STM324xG_EVAL/stm324xg_eval_sd.h:83-86      SD_DMAx_Tx_STREAM  = DMA2_Stream6,  SD_DMAx_Tx_CHANNEL = DMA_CHANNEL_4
                                                          SD_DMAx_Rx_STREAM  = DMA2_Stream3,  SD_DMAx_Rx_CHANNEL = DMA_CHANNEL_4
Drivers/BSP/STM32F413H-Discovery/stm32f413h_discovery_sd.h:78-81   (identical)
```
Identical `S6/CH4` (TX) + `S3/CH4` (RX) pairs are used in `stm32412g_discovery_sd.h`, `stm32446e_eval_sd.h`, `stm32469i_discovery_sd.h`, `stm32469i_eval_sd.h`, `stm324x9i_eval_sd.h`. So `S6/CH4` is a legal SDIO mapping; `S3/CH4` is legal too but is **taken by SPI1_TX** in this project.

---

## 2. Quick lookup: logger peripherals → legal (stream, CHSEL) pairs

| Peripheral | Legal options | Chosen for the project |
|---|---|---|
| **SPI1_RX** | (Stream 0, CH3), (Stream 2, CH3) | **(Stream 0, CH3)** |
| **SPI1_TX** | (Stream 3, CH3), (Stream 5, CH3) | **(Stream 3, CH3)** |
| **SDIO** | (Stream 3, CH4), (Stream 6, CH4) | **(Stream 6, CH4)** |

Note: the CH3 combinations differ per peripheral — SPI1_RX has no (3,3)/(5,3) option, SPI1_TX has no (0,3)/(2,3) option. A wrong choice shows up as "the DMA never fired", not as an error (see §5 item 2).

**SPI1 does not exist on DMA1 at all.** The pairs `DMA1_Stream2/CH3` and `DMA1_Stream3/CH3` are `SPI3_RX` / `SPI3_TX`, not an "alternative SPI1 pair" (audit finding **B17**).

---

## 3. Full DMA2 request-mapping matrix (RM0090)

Rows — streams (Stream 0…7); columns — the `CHSEL[2:0]` encoding of the `DMA_SxCR` register. SPI1/SDIO cells are bolded — the logger-critical ones.

| Stream | CH0 (000) | CH1 (001) | CH2 (010) | CH3 (011) | CH4 (100) | CH5 (101) | CH6 (110) | CH7 (111) |
|---|---|---|---|---|---|---|---|---|
| **0** | ADC1 | — | TIM8_CH1 | **SPI1_RX** | — | — | TIM1_TRIG | TIM8_UP |
| **1** | — | DCMI | TIM8_CH2 | — | — | USART6_RX | TIM1_CH1 | — |
| **2** | ADC1 | — | TIM8_CH3 | **SPI1_RX** | USART1_RX | USART6_RX | TIM1_CH2 | — |
| **3** | — | DCMI | — | **SPI1_TX** | **SDIO** | SPI4_RX | TIM1_CH1 | — |
| **4** | ADC1 | CRYPT_IN | — | — | USART1_RX | SPI4_TX | TIM1_UP | — |
| **5** | — | CRYPT_OUT | TIM8_UP | **SPI1_TX** | USART1_TX | — | TIM1_CH3 | — |
| **6** | — | HASH_IN | TIM8_CH4 / TRIG / COM | — | **SDIO** | USART6_TX | TIM1_CH4 | — |
| **7** | — | — | — | — | USART1_TX | USART6_TX | TIM1_COM | — |

Rows 5/6 were corrected in this re-issue (audit finding **A1**): `SDIO` is legal on **S3/CH4 and S6/CH4** only, and `S5/CH4` belongs to `USART1_TX`. Cells that this project does not use were carried over from the source table unchanged; the SDIO cells above are additionally proven by the vendor BSP list in §1. **Open item D1:** confirm rows 5/6 and the non-logger cells against the RM0090 PDF (the PDF is git-ignored — extract the DMA2 table into `Docs/reference/` so the claim is checkable without re-downloading it).

---

## 4. Channel selection in registers (`CHSEL[2:0]` in `DMA_SxCR`)

| CHSEL | Channel | CHSEL | Channel |
|---|---|---|---|
| `000` | 0 | `100` | 4 (SDIO) |
| `001` | 1 | `101` | 5 |
| `010` | 2 | `110` | 6 |
| `011` | 3 (SPI1) | `111` | 7 |

Project configuration (as built):

```c
hdma_spi1_rx.Instance = DMA2_Stream0;  hdma_spi1_rx.Init.Channel = DMA_CHANNEL_3; /* VERY_HIGH */
hdma_spi1_tx.Instance = DMA2_Stream3;  hdma_spi1_tx.Init.Channel = DMA_CHANNEL_3; /* VERY_HIGH */
hdma_sdio.Instance    = DMA2_Stream6;  hdma_sdio.Init.Channel    = DMA_CHANNEL_4; /* MEDIUM, PFCTRL = 1 */
```

`SPI1` links its streams by `__HAL_LINKDMA()` — direct assignment of `hspi->hdmarx/hdmatx` leaves `hdma->Parent == NULL` and makes `HAL_SPI_IRQHandler` → `SPI_DMAAbortOnError()` dereference a NULL pointer (audit finding **B4**).

---

## 5. Rules and traps

1. **One stream — one request at a time.** Stream 3 cannot serve two peripherals simultaneously (SPI1_TX = S3/CH3 **or** SDIO = S3/CH4 — only one of them); running both requires distinct streams. V4 gives S3 to SPI1_TX and S6 to SDIO.
2. **CHSEL only takes effect within its own stream** and is stream-specific. A pair outside the §3 matrix → the request **is not routed**: the transfer never starts, which looks like a silent "0 bytes" / hang rather than an error. Watch: `DMA_LISR` flags (TEIF/FEIF/TIF) plus actual data transferred.
3. Priority is decided by `PL[1:0]` first, stream number only as a tie-breaker. What `VERY_HIGH` on SPI1 really guarantees is described in `Docs/03 §1` (audit finding **A3**) — it does **not** by itself guarantee that a stalled card cannot delay sensor reads.
4. The table applies **to STM32F4 only** (F405/F407 etc.). STM32F7/H7 use DMAMUX instead of CHSEL — do not copy this mapping to other families.
5. DMA2 has no USART2/3/4/5, SPI2/3, I2C — those live on DMA1 (out of scope of this document).

---

## 6. Bench verification (M0/M1 checklist)

- **M0 (SPI1):** loopback MOSI→MISO; full-duplex burst via `S0/CH3` (RX) + `S3/CH3` (TX); verify transferred volume and a known pattern; `DMA_LISR`: TEIF/FEIF = 0. This proves the CH3 requests are actually routed to streams 0 and 3.
- **M1 (SDIO):** 4-bit write/read-back of 4 KiB via `S6/CH4` with CRC (SDlogger M1 profile) — proves CH4 routing to stream 6. Log `DMA2_LISR` / `HIFCR` for stream 6 during the 1000-block test (`Docs/05 §3`).
