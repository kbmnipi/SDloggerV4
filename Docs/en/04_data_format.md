# 04 — Binary file format and PC-side parsing

English mirror of `Docs/04_data_format.md` (identical `§1..§4` numbering, offsets, constants and tables). Simple
self-contained binary format of the `LOG_XXXX.BIN` file (8.3 name, e.g. `LOG_0001.BIN`). Principle: **every
4096-byte block is protected by its own CRC32 checksum**. On a sudden power loss the PC script simply reads the
file from the start to the last complete block and converts the data to CSV / spectrum (FFT). Format history and
findings — `Docs/07_dev_history.md`.

---

## 1. File name and overall structure

### 1.1 Session naming rule (owner's decision)

Every recording session = **a new file**. The first free name must be found in **one directory pass**:
`f_opendir` + `f_readdir` over the root directory, the smallest free `LOG_%04u.BIN` is chosen among taken names,
and it is opened with `FA_CREATE_NEW | FA_WRITE`.

* Implementation: `open_next_log_file()` (`src/main.c`); occupancy is held in the bit map `g_log_name_used`
  (10000 bits = 1250 B of `.bss`), not in a housekeeping file; the name is assembled manually because
  `_USE_LFN = 0` (`Docs/01 §4.3`). The name is chosen not at BOOT but at session start on the `PC13` press, and
  is printed to UART as `[REC] LOG file: LOG_%04u.BIN` plus repeated in the final line `[STOP] LOG file: ...`.
* **Iterating 9999 `f_stat` calls is forbidden:** every `f_stat` rescans the root directory (~10 000 8.3 entries
  ≈ 320 KB ≈ 625 sector `disk_read` per lookup), i.e. a full sweep gives millions of disk accesses and minutes in
  the `BOOT` state. One pass is mandatory (additionally allowed: storing the last issued number in a
  housekeeping file, but the current code uses the bit map above).
* **`FA_CREATE_ALWAYS` is forbidden:** it truncates an existing log and destroys the previous session
  (`lib/FatFs/ff.c:3363`). The session file must never be opened that way. In the reopen after L1
  (`Docs/03 §2.6`) the code uses `FA_OPEN_EXISTING | FA_WRITE` + `f_lseek` to the end of file, not
  `FA_CREATE_NEW`.
* No free names left (`LOG_9999.BIN` taken): the session **does not start**, the instrument **stays in `IDLE`**,
  UART prints the line `NO_NAME`; there is no separate LED code (`Docs/06 §3.2`).
* Time/RTC fields are **not introduced** into the format (out of scope, `Docs/05 §4`): the file name is the only
  session identifier.

### 1.2 File structure

All multi-byte numbers are **little-endian** (least significant byte first).

* `0x0000` — **File header (4096 bytes):** 64 bytes of useful structure + zeros to the end of the 4 KB (for clean
  alignment of data blocks to SD-card clusters).
* `0x1000` — **Data block 0 (4096 bytes):** 16-byte block header + 4080 bytes of samples (680 samples × 6 bytes).
* `0x2000` — **Data block 1 (4096 bytes)** and so on.

**When the file header must be written (normative):** the header (first 4096 B) must be written and **flushed with
`f_sync` immediately after `f_open`, before the first data block**. Reason: if power is lost later, the format
metadata (`magic`, `sample_rate_hz`, `lsb_per_g`, `hdr_crc32`) must not depend on whether the file survived to
being closed; otherwise hours of CRC-valid data blocks become unreadable (§4 step 1 requires `magic`). The header
is not rewritten during the session. Implementation: `start_recording()` writes the 4096-byte header checking
`bw == 4096` and immediately `f_sync`; if either fails the file is closed, `[REC] ERR: file header write failed` /
`file header sync failed` is printed and the instrument goes to code 4 (`Docs/06 §3`). The buffer is assembled once
at BOOT by `build_file_header()` and lives in `.d1ram`, `aligned(4)` — the `f_write` → `disk_write` → SDIO-DMA path
requires this address (`Docs/01 §5`).

A block starts strictly at a multiple of 4096 bytes; with a cluster ≥ 4096 B (`Docs/03 §2.1`) no block crosses a
cluster boundary.

### 1.3 Rate and volume (units stated explicitly)

At 1600 Hz one block holds **425.0 ms** of data (680 samples).

| Quantity | Value |
|---|---|
| Sample-only stream | `1600 × 6 = 9600 B/s` = **9.375 KiB/s** = 9.6 kB/s |
| Stream including block headers | `4096 B / 0.425 s = 9638 B/s` = **9.41 KiB/s** = 9.64 kB/s |
| Blocks per hour | `3600 / 0.425 = 8471` |
| Volume per 1 hour | **34.7 MB** (decimal) = 33.1 MiB |
| Volume per 2 hours | **69.4 MB** (decimal) = 66.2 MiB |

The FAT32 file size limit (`4 GiB − 1`) is ≈ 124 hours of such recording; for the 1–2 hour profile it is not a
limitation.

---

## 2. File header (offset `0x0000`, first 64 bytes)

| Offset | Size | Type | Field | Value / meaning |
|---|---|---|---|---|
| `0x00` | 4 | `char[4]` | `magic` | `"VLOG"` |
| `0x04` | 2 | `u16` | `version` | `1` |
| `0x06` | 2 | `u16` | `header_size` | `4096` |
| `0x08` | 4 | `u32` | `sample_rate_hz` | `1600` (or `800`) |
| `0x0C` | 2 | `u16` | `fs_g` | `16` (selected range in g: `2`, `4`, `8` or `16`) |
| `0x0E` | 2 | `u16` | `lsb_per_g` | **`2048`** for ±16 g (`4096` / `8192` / `16384` for ±8 / ±4 / ±2 g) — the **exact** scale value. The only conversion formula: `a_g = raw / lsb_per_g` (§4 item 2) |
| `0x10` | 1 | `u8` | `acc_conf` | The written value `0x1C` (1600 Hz, OSR2) or `0x1B` (800 Hz) |
| `0x11` | 1 | `u8` | `acc_range` | The written value `0x0C` (±16 g) |
| `0x12` | 1 | `u8` | `fifo_config_0` | `0x0E` (threshold 56 bytes = 8 frames) |
| `0x13` | 1 | `u8` | `fifo_config_1` | `0x50` (Accel + Header mode) |
| `0x14` | 4 | `u32` | `block_size` | `4096` |
| `0x18` | 4 | `u32` | `samples_per_block` | `680` |
| `0x1C` | 1 | `u8` | `sensor_chip_id` | `0xD1` (BMI160) — the **single** source of the sensor identifier |
| `0x1D` | 3 | `u8[3]` | `reserved` | Filled with zeros |
| `0x20` | 4 | `u32` | `measured_odr_mhz` | **Actual sensor ODR in MILLIhertz** (`1600000` = `1600.000 Hz`), measured at BOOT via `TIM2` (1 MHz from HSE 8 MHz, `Docs/01 §3`, window >= 1600 samples of the ODR grid). `0` = **not measured**: this covers the window timeout (`> 2.5 s`), an implausible result, and files written before the field was introduced (backward compatibility: `version` stays `1`). Parser plausibility range — `500000..4000000` mHz |
| `0x24` | 1 | `u8` | `reset_cause_last` | **Mask of the last reset cause** (taken from `RCC->CSR` as one of the first BOOT actions and printed to UART, `Docs/06 §4`): `0x01` `IWDG`, `0x02` `WWDG`, `0x04` `SFTR`, `0x08` `PIN`, `0x10` `POR`, `0x20` `BOR`, bits `7..6` — reserved (must be 0). `0` = no data. Purpose: a silent `IWDG` reset or a `BOR` dip in the previous session become observable after the fact |
| `0x25` | 23 | `u8[23]` | `reserved2` | Filled with zeros |
| `0x3C` | 4 | `u32` | `hdr_crc32` | CRC32 (IEEE 802.3, as `zlib.crc32`) over bytes `0x00..0x3B` |

*(Bytes `0x40..0xFFF` are filled with zeros.)*

> `version` carries no meaning other than the format number. Any change of the field table requires a `version`
> bump.

> **Filling order (mandatory):** `measured_odr_mhz` and `reset_cause_last` lie inside the `hdr_crc32` coverage
> (`0x00..0x3B`), so `build_file_header()` must write them **before** `hdr_crc32` is computed. BOOT order reflects
> this: ODR calibration runs after the producer is started and after `bsp_iwdg_init()`, while
> `build_file_header()` runs at the end of BOOT, i.e. after the measurement; `reset_cause` is read from `RCC->CSR`
> as one of the first actions. Zeros in these bytes are a legal "no data" value, so `tools/vlog2csv.py` must not
> treat them as a header error.

---

## 3. Data block (4096 bytes, starting at `0x1000`)

### Block header (16 bytes)

| Offset | Size | Type | Field | Meaning |
|---|---|---|---|---|
| `0x00` | 4 | `u32` | `block_seq` | Block sequence number (`0, 1, 2, ...`) — counter of card-confirmed blocks |
| `0x04` | 4 | `u32` | `sample_index` | **Nominal** ODR counter: position of the **first** sample of the block in the ideal 1600 Hz grid since recording start. Advances by 1 for every accepted sample and for every **accounted lost** sample. Therefore gaps are visible as a jump: `lost = sample_index[k+1] − (sample_index[k] + sample_count[k]) ≥ 0`. For a block without losses `sample_index[k] = k × 680` |
| `0x08` | 2 | `u16` | `sample_count` | Number of valid samples in the block (`680`, in the last one `1..680`) |
| `0x0A` | 1 | `u8` | `flags` | Bits only `3..0`; bits `7..4` — reserved, must be 0. Which module sets each bit — §3.1 |
| `0x0B` | 1 | `i8` | `temp_i8` | Sensor temperature in °C, accuracy **±1 °C** (conversion — `Docs/02 §5`) |
| `0x0C` | 4 | `u32` | `crc32_payload` | CRC32 over the 4080 payload bytes (`0x10..0xFFF`), including the zero padding of an incomplete block |

**Filling (current implementation):** the 16-byte header is built by `stamp_block_header()` (`src/main.c`) before
each `f_write`, so the ring slot goes to the card already holding the fields and the CRC (splitting a block into
"header + payload" across two `f_write` calls is forbidden — the "exactly 4096 B per call" rule, `Docs/03 §2.3`).
Fields:

* `sample_index` — **the ODR grid snapshot published by the ring**: `block_start_grid` is captured in
  `ring_push_sample()` at the first accepted sample, `ring_publish_slot()` (`src/log_ring.c`) writes it into
  `slot_grid[head]` and into the header before `__DMB()`/the `head` advance. The grid advances by 1 per accepted
  sample and per **accounted loss** — skip frame `0x40` (`skip_cnt`), accounted packet tail
  (`ring_report_sample_loss`), 680 for a slot dropped as a block (`ring_note_dropped_block`).
* `sample_count` — 680, and for `PARTIAL` the actual number (`ring_sealed_samples()`).
* `flags` — the slot bits accumulated by the ring: the consumer reads `ring_pending_flags()` and clears them with
  `ring_clear_pending_flags()` only after the card confirms the write.
* `temp_i8` — `g_last_temp_i8`: the real sensor temperature per the `Docs/02 §5` norm (read by the producer in the
  quiet TIM2 window).
* `crc32_payload` — `crc32_update(0xFFFFFFFF, block+0x10, 4080) ^ 0xFFFFFFFF`, a value compatible with
  `zlib.crc32()` (`include/crc32.h`); the table is built by `crc32_init()` in CCM (`src/crc32.c`).

### 3.1 Who sets each `flags` bit

| Bit | Name | Producer | When exactly it is set | Where it lands |
|---|---|---|---|---|
| 0 | `OVERFLOW` | Ring (`src/log_ring.c`, ISR producer) | The moment of a block publication attempt when `((head+1)&15)==tail` (`overflow_count` grows) | Into the **next** published block |
| 1 | `SENSOR_OVR` | Capture (`src/bsp_capture.c`, ISR producer) | One accumulator for all cases: `fifo_bytes ≥ 1015`, skip frame `0x40`, marker `0x80 0x00`, `FIFO_LENGTH` failure (`Docs/02 §4`) | Into the currently filled block |
| 2 | `PARTIAL` | Consumer (`main` + `ring_seal_partial()`) | Normal stop by button, end of card space (indicator `f_write` → `FR_OK` with `bw < btw`, `Docs/03 §2.5`), card removal, `f_close` — completing a block with `1..679` samples | Into the block being closed |
| 3 | `VDD_LOW` | Power monitor (`VREFINT`/`PVD` — `Docs/06 §2`, `src/bsp_power.c` + `vdd_monitor_update()` in `src/main.c`) | Any block formed while `VDD < 3.00 V` or with a tripped `PVD 2.9 V` | Into the block being stamped (see the note below) |

> **Note on bit 3 — why "into the block being stamped" rather than "into the slot being filled".** `VDD_LOW` is the
> only one of the four bits whose producer lives in the consumer: `VREFINT` polling is allowed only from the
> `main()` context, because `HAL_ADC_PollForConversion()` works through `HAL_GetTick()` and
> `TICK_INT_PRIORITY = 0x0F` does not let SysTick preempt the producer's preempt level 5…7 ISR. Therefore the main
> loop holds the flag `g_vdd_low_active`, and `write_ring_block()` appends bit 3 to the `flags` of the block being
> stamped now. The semantics "any block formed while `VDD < 3.00 V`" are preserved with a known delay: from the dip
> to the block that goes to the card passes no more than the ring capacity (15 saved blocks = **6.375 s**,
> `Docs/05 §2.1`).

**Rule:** the flags are published by the **ring** (`ring_pending_flags()`); the consumer must transfer the
accumulated bits into the block header. Not one of the four bits may remain zero when the event actually happened:
"silent losses" violate `.kilocode/rules/03-discipline.md`. Implementation: the ring stores accumulated bits per
slot (`slot_flags[16]`); UART reports — `[RUN] WARN: ring blocks dropped = N`, `[RUN] WARN: capture lost samples =
N`, `sensor ovr` and `grid` in the `[STOP]` summary.

> **Known limitation (bit 0).** On a block drop, `ring_note_dropped_block()` marks the slot `(head + 1) & 15` while
> `head` is not advanced, so the bit lands in the oldest not-yet-written block instead of the next published one.
> It does not affect parsing: `lost > 0` from `sample_index` still breaks the FFT segment (§4 item 3), but the
> segment boundary shifts one block earlier than the actual gap (`Docs/07 §4`).

### Payload (4080 bytes, offset `0x10..0xFFF`)
* 680 consecutive samples: `{ int16_t x; int16_t y; int16_t z; }` (6 bytes per sample, little-endian; the 1-byte
  `0x84` BMI160 headers are stripped by firmware during DMA-buffer parsing).
* If the block is the last and incomplete (`PARTIAL`), the unused tail up to 4096 bytes is filled with zeros
  (`crc32_payload` is still computed over all 4080 bytes).

### 3.2 Block header validation

`crc32_payload` covers **only** `0x10..0xFFF`; the 16-byte block header is not CRC-protected (decision: **do not
extend** the CRC over the header, "version 1" compatibility is preserved). Therefore a corrupt/unfinished header is
caught by rules that both firmware (when writing) and the PC script (when reading) must apply:

1. `block_seq` increases by exactly 1 from block to block (the first data block is 0).
2. `sample_count <= 680`; for every block except the last, `sample_count == 680`.
3. `flags & 0xF0 == 0`; `sample_count == 680` when `flags & 0x04 == 0`.
4. `sample_index` never decreases; `sample_index[k+1] >= sample_index[k] + sample_count[k]` (i.e. `lost >= 0`).
5. Any rule violated while the payload CRC matches — the block is marked **suspicious** (header corrupted), its
   data is not taken into the FFT, and the script must print it rather than silently skip it.

Device-side CRC32 implementation: the table `crc_table[256]` = 1024 B lives in CCM (`.ccmram`, `src/crc32.c`), is
built at run time by `crc32_init()`, computed by `crc32_update()`, and the value is compatible with
`zlib.crc32()`.

---

## 4. PC-side parsing rules (Python)

The normative tool path is **`tools/vlog2csv.py`**. In code comments the Russian numbering `п.N` below is written as
"item N" (`§4 п.4` = the subsection §4 item 4 "Graphical analysis").

1. Read the first 4096 bytes, check `magic == b"VLOG"`, `version`, `header_size`, `block_size`,
   `samples_per_block`, `lsb_per_g != 0`, `sample_rate_hz != 0` and `hdr_crc32 == zlib.crc32(hdr[:0x3C])`. If the
   header is unreadable (lost during a power break before the first `f_sync`), the script must **not refuse**, but
   continue from offset `0x1000` using the default scale `lsb_per_g = 2048` and `sample_rate_hz = 1600`, and **print
   a warning** that the format was restored from defaults.
2. Then read the file in chunks of exactly 4096 bytes:
   * If a chunk is < 4096 bytes (end of file after a power break) — stop.
   * Check `crc32_payload == zlib.crc32(block[16:])`. On a mismatch — **stop at this block but try to resync from
     the next one**: the next valid block is recognised by `block_seq == previous + 1` and `sample_index` (§3.2). One
     damaged or unfinished sector must not turn into the loss of all following complete blocks. If resync fails for
     2 blocks in a row (`MAX_RESYNC_FAILURES`) — parsing stops.
   * Validate the block header against all rules of §3.2; the case §3.2 rule 5 marks the block **suspicious**,
     prints it and excludes it from the FFT.
   * Unpack `sample_count` triples `<hhh` (`x, y, z`).
   * The **only** formula converting to acceleration (g): `a_g = raw / lsb_per_g`, where `lsb_per_g` comes from the
     file header (`0x0E`).
   * **What is visible after a power break:** the size and cluster chain in the directory entry correspond to the
     moment of the last `f_sync` (`Docs/05 §2.2`: every 64 blocks ≈ 27.2 s at 1600 Hz, `RUN_SYNC_BLOCKS_STEP`), so
     part of the already-written blocks may be outside the FAT "file size". The script must read not only by
     `st_size` but up to the end of the allocated clusters/data area (`read_log_bytes()`), and report how many blocks
     were found beyond the metadata; raw clusters past EOF are reachable only through a raw dump of the
     card/partition — the script states this explicitly.
3. **Building the spectrum (FFT):**
   * Remove the DC component: the script subtracts the mean **per segment** and by default applies a high-pass by
     zeroing bins below `--hp-hz` (default `1.0` Hz, `0` — disabled) so that slow drift/hand tilt does not mask the
     real vibration peaks.
   * Build the frequency and time axes from the **effective** sampling rate: `measured_odr_mhz` from the header
     (`0x20`, if plausible), otherwise the nominal `sample_rate_hz` (`--nominal-odr` forces the nominal value).
     `sample_index` is a nominal-grid counter and is NOT rescaled: `time = index / effective rate`.
   * Determine continuous-segment boundaries from `sample_index`: a new segment starts where `lost > 0` (§3) or
     where the flags `OVERFLOW` / `SENSOR_OVR` are set, and after any dropped or suspicious block. Stitching across
     a gap is forbidden.
   * For finding the resonance frequency and amplitude use a Hann window of, e.g., 8192 or 16384 samples (~5–10 s at
     1600 Hz), scale `2 / sum(hann)`; the peak is refined by direct DFT between bins (`refine_tone_hz`), because the
     Hann window's scalloping loss (up to ~1.4 dB) would otherwise underestimate the amplitude.
   * A separate FFT segment must not start on a `PARTIAL` block.
   * Saturation and bus-fault diagnostics: **clipping** — `raw == +32767` OR `raw == −32768` (both int16 rails),
     counted per axis, `duty %` of all parsed CRC-valid samples and per FFT segment; **SPI slew/spicule**
     (`--spike-lsb`, default `8192` LSB = `4.000 g` at 2048 LSB/g, `0` — disabled) — a single jump
     `|raw[j] − raw[j−1]| > threshold`, comparing **only neighbouring samples inside one block** (cross-block jumps
     with `lost > 0` and the `OVERFLOW`/`SENSOR_OVR` flags are real sample skips, not electrical spikes; a transition
     ending at a rail belongs to clipping, not to spicule). Printed: per-axis counters, the worst transition and the
     first 10 individually. **Nothing is dropped silently:** exclusion from the FFT happens only with an explicit
     `--spike-drop` (CSV always contains all parsed samples).
   * `numpy` is required only for the FFT: without it parsing and CSV work as usual, and on an explicit FFT request
     (`--fft` / `--fft-csv`) the script prints a clear error and returns code 1.

Header field offsets are checked against the §2 table **programmatically**: `verify_formats()` aborts at startup if
the `FILE_HEADER_FMT` / `BLOCK_HEADER_FMT` layout does not match §2/§3.

### 4. Graphical analysis of transient vibrations (optional, `--plot` / `--plot-out`)

A whole-segment file FFT (§4 item 3) averages short transients: a vibration lasting 4..8 s in a two-minute session
drowns in the overall spectrum. Therefore `tools/vlog2csv.py` can build a three-row plot — time, spectrogram, and a
bottom row with a separate zoomed FFT for each detected tonal interval:

```
python tools/vlog2csv.py LOG_0001.BIN --plot
python tools/vlog2csv.py LOG_0001.BIN --plot-out vib.png --fmin 10 --fmax 400
python tools/vlog2csv.py LOG_0001.BIN --plot-out vib.png --max-intervals 3 --zoom-span 30
python tools/vlog2csv.py LOG_0001.BIN --plot-out vib.png --t-start 12 --t-end 16.5
```

| Option | Meaning |
|---|---|
| `--plot` | interactive matplotlib window (`plt.show()`) |
| `--plot-out PATH` | save a PNG (`14.0 x 10.5 inches`, `140 dpi`, `constrained_layout=True`); without `--plot` the windowless `Agg` backend is used |
| `--t-start SEC`, `--t-end SEC` | high-resolution FFT window in seconds from recording start (from `sample_index`, converted to seconds by the **effective** rate); given **as a pair**, `--t-end > --t-start`; sets one interval manually and cancels automatic selection |
| `--fmin HZ` (default `10.0`), `--fmax HZ` (default `400.0`) | display band of the spectrogram and the zoomed FFT |
| `--max-intervals N` (default `3`, allowed `1..6`) | how many **tonal** intervals to find and draw in the bottom row |
| `--zoom-span HZ` (default `30.0`) | half width of the bottom panels' zoom: the `f` axis in `[peak-HZ, peak+HZ]` inside `[fmin, fmax]` |

**Layout** — three rows `GridSpec(3, max(1, n_intervals))` with `height_ratios = [1.0, 1.2, 1.1]` and
`constrained_layout=True` (figure `14.0 x 10.5` inches, `140 dpi`): titles, ticks and labels of every row fit inside
the figure bounds. The top and middle rows span the full width (`gs[0, :]`, `gs[1, :]`), the bottom row takes one
cell per interval (`gs[2, i]`).

1. **Top panel** — AC time series `X`, `Y`, `Z` in `g` (the mean is subtracted **on the segment**, not on the file),
   segment boundaries dashed from the `OVERFLOW` / `SENSOR_OVR` flags and from `sample_index` (`lost > 0`), each
   selected interval shaded by `axvspan` **in its own colour**, the legend listing the intervals with their time and
   peak frequency.
2. **Middle panel** — spectrogram of the vector magnitude `|S| = sqrt(Sx² + Sy² + Sz²)` in `dBg` (dB relative to
   1 g), Hann window `win = 1024`, hop `hop = 256`, `inferno` colormap, frequency axis in `[fmin, fmax]`. The colour
   scale is clipped to data percentiles: `vmin = p10`, `vmax = p99.5` (if `vmax <= vmin + 6` the scale is widened
   around the mean), the scale is placed in a separate `colorbar` labelled `dBg`. Selected interval boundaries are
   drawn as vertical dashes **in the interval colour**, the peak label sits in the upper strip of the row. The
   spectrogram is computed **per segment**: stitching across a gap is forbidden, so a segment boundary is visible as
   a break in the image.
3. **Bottom row** — one high-resolution FFT per selected interval, side by side horizontally: sample selection by
   time, DC removal, Hann window of the actual interval length, zero-padding to `nfft >= 65536`, scale
   `2 / sum(hann)`. The `f` axis is bounded by `[max(fmin, peak − zoom_span), min(fmax, peak + zoom_span)]`. Axes
   `X`, `Y`, `Z` are drawn together, with the DFT-refined peak frequency marked by a dashed line. Panel title —
   interval time, refined frequency (Hz) and the dominant axis amplitude (g), coloured in the interval colour; the
   legend lists each axis' peak frequency and amplitude. With `--t-start`/`--t-end` there is a single window.
4. **Automatic selection of tonal (resonant) intervals** (without `--t-start`/`--t-end`) — by the **tonality of
   spectrogram frames**, not by broadband energy: an energy rank is blinded, because a short 5..12 g shock produces
   band energy orders of magnitude above a steady 0.02 g vibration. For every frame `t`:
   * `peak_amp(t) = max_f |S(f,t)|` and `noise_floor(t) = median_f |S(f,t)|` within `[fmin, fmax]`;
   * `cont(f,t)` — running median of `|S(f,t)|` over frequency (17-bin window ≈ 26 Hz), i.e. the local continuum
     **under the peak**;
   * `tonal_ratio(t) = peak_amp(t) / max(cont(f_peak(t),t), 1e-9)`;
   * a frame is active if `tonal_ratio ≥ 4.0` (12 dB) **and** `peak_amp ≥ max(3 × median(noise_floor over the
     segment), 1e-3 g)`. A flat impulse spectrum gives `tonal_ratio ≈ 1`, a sloping 1/f leakage tail also ≈ 1 (the
     continuum subtracts it), rounding residue of a quiet frame is cut by the absolute peak threshold
     (1 mg ≈ 2 LSB at 2048 LSB/g);
   * adjacent active frames with a gap ≤ 0.3 s are merged (a brief amplitude dip does not tear one test apart);
   * mandatory: duration ≥ 1.5 s (stable test) and peak frequency > 5 Hz; frames shorter than 1.5 s are allowed only
     as a fallback when no stable intervals exist at all (fallback threshold 0.35 s);
   * a peak at the band edge (first/last bin) is a monotonic tail toward low frequencies, not a resonance line: such
     a candidate is rejected **with a printed message**;
   * rank `tonal_score = median(tonal_ratio over the interval) × sqrt(duration)`, taking at most `--max-intervals`
     best ones;
   * if there are no tonal candidates at all — the frame with the highest peak ±1 s is taken, and the script must
     print this (silent substitutions are forbidden).
   The intervals, their duration, frequency, −3 dB width, peak, tonality and rank are printed to the console, not
   only drawn on the figure.
5. `matplotlib` is a **lazy and optional** dependency: the import happens only for `--plot` / `--plot-out`. Without
   it parsing, CSV, diagnostics and the FFT (items 1..3) work as usual; on an explicit request for plots the script
   prints `pip install matplotlib` and returns code 1.

**Tool verification:** `python tools/vlog2csv.py --self-test` — **54 checks, `OK`, 0 failed** (without `matplotlib`
the graphical checks are reported as skipped, not failed). Self-test synthetic files: a base file of 42 blocks =
28560 samples with a 120 Hz sine, one corrupt block and one `OVERFLOW` gap of 1600 samples (check
`120.00 Hz / 0.999881 g`); a "drift `0.5 g @ 0.2 Hz` + line `0.2 g @ 120 Hz`" file for the high-pass; a file with
clipping and SPI spicules; a "shock versus tone" file (1 g background + three 0.02 g resonances at 164 / 227 / 292 Hz
for 3 s each + a 10 g shock lasting 0.2 s) — exactly 3 tonal intervals found, the shock not selected; a legacy file
with zeros in `0x20..0x24` parses with no header-error warnings.
