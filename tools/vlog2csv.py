#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
vlog2csv.py — разбор бинарного лога VLOG v1 (LOG_XXXX.BIN) и БПФ на ПК.

Этап M2.3. Норматив: Docs/04_data_format.md
  §2   — заголовок файла (смещения 0x00..0x3C);
  §3   — заголовок блока (16 Б) и нагрузка (4080 Б = 680 x {i16 x,y,z});
  §3.1 — производители битов flags;
  §3.2 — пять правил валидации заголовка блока;
  §4   — правила чтения на ПК: откат по битому заголовку файла, resync после
         битого блока (стоп только после 2 подряд неуспешных resync), единственная
         формула a_g = raw / lsb_per_g, БПФ непрерывных участков окном Ханна.

CSV-экспорт и диагностика работают на стандартной библиотеке. БПФ требует numpy;
без numpy разбор и CSV всё равно выполняются (Docs/04 §4 п.3 опционален).
Графический разбор (3 панели: временной ряд, спектрограмма, зум-БПФ интервала)
необязателен и требует matplotlib (Docs/04 §4 п.4); без matplotlib разбор, CSV и
БПФ тоже работают.

Использование:
  python tools/vlog2csv.py LOG_0001.BIN -o log.csv
  python tools/vlog2csv.py LOG_0001.BIN --fft --fft-len 16384 --fft-csv fft.csv
  python tools/vlog2csv.py LOG_0001.BIN --no-fft -o log.csv
  python tools/vlog2csv.py LOG_0001.BIN --plot
  python tools/vlog2csv.py LOG_0001.BIN --plot-out vib.png --fmin 10 --fmax 400
  python tools/vlog2csv.py LOG_0001.BIN --plot-out vib.png --t-start 12 --t-end 16.5
  python tools/vlog2csv.py --self-test
"""

import argparse
import csv
import math
import os
import re
import struct
import sys
import tempfile
import zlib

try:
    import numpy as np
except ImportError:
    np = None

# --- формат файла (Docs/04 §1.2) ---
MAGIC = b"VLOG"                 # 0x00
VLOG_VERSION = 1               # Docs/04 §2: любое изменение полей — bump version
FILE_HEADER_SIZE = 4096        # Docs/04 §1.2: первые 4096 Б (64 Б структуры + нули)
DATA_START = 0x1000            # Docs/04 §1.2: блок данных 0
BLOCK_SIZE = 4096              # Docs/04 §3, §1.2 (block_size в заголовке)
BLOCK_HEADER_SIZE = 16         # Docs/04 §3
PAYLOAD_SIZE = 4080            # Docs/04 §3 "Полезная нагрузка"
SAMPLE_BYTES = 6               # Docs/04 §3: int16 x, int16 y, int16 z
MAX_SAMPLES_PER_BLOCK = 680    # Docs/04 §3 (samples_per_block)
HDR_CRC_OFF = 0x3C             # Docs/04 §2: CRC от байт 0x00..0x3B

# --- умолчания при нечитаемом заголовке файла (Docs/04 §4 п.1) ---
DEFAULT_LSB_PER_G = 2048       # ±16 g (Docs/04 §2, профиль Docs/02 §3)
DEFAULT_SAMPLE_RATE_HZ = 1600  # Docs/04 §4 п.1

# --- биты flags (Docs/04 §3.1) ---
FLAG_OVERFLOW = 0x01    # бит 0: кольцо сбросило блок
FLAG_SENSOR_OVR = 0x02  # бит 1: переполнение FIFO датчика / skip-кадр 0x40
FLAG_PARTIAL = 0x04     # бит 2: неполный закрывающий блок
FLAG_VDD_LOW = 0x08     # бит 3: просадка питания (этап M2.2)
FLAG_RESERVE_MASK = 0xF0  # биты 7..4 обязаны быть 0 (Docs/04 §3, §3.2 п.3)
FLAG_NAMES = ((FLAG_OVERFLOW, "OVERFLOW"), (FLAG_SENSOR_OVR, "SENSOR_OVR"),
              (FLAG_PARTIAL, "PARTIAL"), (FLAG_VDD_LOW, "VDD_LOW"))

# --- resync (Docs/04 §4 п.2) ---
MAX_RESYNC_FAILURES = 2

# --- БПФ (Docs/04 §4 п.3) ---
DEFAULT_FFT_LEN = 8192  # ~5 с при 1600 Гц

# --- графический разбор (Docs/04 §4 п.4): необязательный, требует matplotlib ---
DEFAULT_FMIN_HZ = 10.0    # нижняя граница полосы отображения
DEFAULT_FMAX_HZ = 400.0   # верхняя граница (профиль 1600 Гц / OSR2 -> < 324 Гц, Docs/02 §3)
STFT_WIN = 1024           # окно Ханна спектрограммы (0.64 с при 1600 Гц)
STFT_HOP = 256            # сдвиг окна (4x перекрытие)
ZOOM_NFFT = 65536         # zero-padding высокоразрешающего БПФ интервала
ZOOM_MAX_INTERVALS = 2    # авто-выбор 1..2 самых сильных интервалов
ZOOM_MIN_FREQ_HZ = 5.0    # вибрационный транзиент: пик обязан быть выше 5 Гц (Docs/04 §4 п.4)
ZOOM_MIN_DURATION_S = 0.25
ZOOM_MERGE_GAP_S = 0.10
ZOOM_MIN_SAMPLES = 256
PLOT_DPI = 140

# Структура заголовка файла, Docs/04 §2 (смещения проверяются verify_formats()):
#   0x00 char[4] magic | 0x04 u16 version   | 0x06 u16 header_size | 0x08 u32 sample_rate_hz
#   0x0C u16 fs_g      | 0x0E u16 lsb_per_g | 0x10 u8 acc_conf     | 0x11 u8 acc_range
#   0x12 u8 fifo_cfg0  | 0x13 u8 fifo_cfg1  | 0x14 u32 block_size  | 0x18 u32 samples_per_block
#   0x1C u8 sensor_id  | 0x1D u8[3] reserved| 0x20 u8[28] reserved2| 0x3C u32 hdr_crc32
FILE_HEADER_FMT = "<4sHHIHH4BII B 3x 28x I"
FILE_HEADER_NAMES = ("magic", "version", "header_size", "sample_rate_hz", "fs_g",
                     "lsb_per_g", "acc_conf", "acc_range", "fifo_config_0",
                     "fifo_config_1", "block_size", "samples_per_block",
                     "sensor_chip_id", "hdr_crc32")
FILE_HEADER_OFFS = (0x00, 0x04, 0x06, 0x08, 0x0C, 0x0E, 0x10, 0x11, 0x12,
                    0x13, 0x14, 0x18, 0x1C, 0x3C)

# Заголовок блока, Docs/04 §3:
#   0x00 u32 block_seq | 0x04 u32 sample_index | 0x08 u16 sample_count
#   0x0A u8 flags      | 0x0B i8 temp_i8       | 0x0C u32 crc32_payload
BLOCK_HEADER_FMT = "<IIHBbI"
BLOCK_HEADER_NAMES = ("block_seq", "sample_index", "sample_count", "flags",
                      "temp_i8", "crc32_payload")
BLOCK_HEADER_OFFS = (0x00, 0x04, 0x08, 0x0A, 0x0B, 0x0C)

_TYPE_SIZE = {"c": 1, "b": 1, "B": 1, "?": 1, "h": 2, "H": 2, "i": 4, "I": 4,
              "l": 4, "L": 4, "q": 8, "Q": 8, "f": 4, "d": 8, "s": 1}


def struct_field_offsets(fmt, names):
    """Смещения полей struct-формата (без выравнивания, префикс '<') — для
    сверки с таблицей Docs/04 §2/§3, а не с комментарием в коде."""
    offsets = []
    pos = 0
    for repeat, code in re.findall(r"(\d*)([cCbB?hHiIlLqQfdxsS])", fmt.replace(" ", "")):
        count = int(repeat) if repeat else 1
        if code == "x":
            pos += count
            continue
        if code in "sS":
            offsets.append(pos)
            pos += count
            continue
        for _ in range(count):
            offsets.append(pos)
            pos += _TYPE_SIZE[code]
    if len(offsets) != len(names):
        raise ValueError("fmt/names mismatch: %s" % fmt)
    return offsets, pos


def verify_formats():
    """Проверка смещений 0x00..0x3C (Docs/04 §2) и 0x00..0x0C (Docs/04 §3)."""
    offs, size = struct_field_offsets(FILE_HEADER_FMT, FILE_HEADER_NAMES)
    if offs != list(FILE_HEADER_OFFS) or size != 64:
        raise AssertionError("FILE_HEADER_FMT offsets %s != Docs/04 §2 %s (size %d)"
                             % (offs, FILE_HEADER_OFFS, size))
    offs, size = struct_field_offsets(BLOCK_HEADER_FMT, BLOCK_HEADER_NAMES)
    if offs != list(BLOCK_HEADER_OFFS) or size != BLOCK_HEADER_SIZE:
        raise AssertionError("BLOCK_HEADER_FMT offsets %s != Docs/04 §3 %s"
                             % (offs, BLOCK_HEADER_OFFS))


class Block:
    """Один блок данных после разбора (Docs/04 §3)."""

    __slots__ = ("file_off", "seq", "index", "count", "flags", "temp",
                 "crc_ok", "suspicious", "lost", "skipped", "samples")

    def __init__(self, file_off, seq, index, count, flags, temp, crc_ok):
        self.file_off = file_off
        self.seq = seq
        self.index = index
        self.count = count
        self.flags = flags
        self.temp = temp
        self.crc_ok = crc_ok
        self.suspicious = False   # §3.2 п.5: CRC ok, заголовок испорчен
        self.lost = 0             # §3: дырка в сетке ODR перед этим блоком
        self.skipped = 0          # пропущенные блоки (resync, §4 п.2)
        self.samples = []         # [(x, y, z)] raw int16


def parse_file_header(data, warnings):
    """Docs/04 §4 п.1. Битый/отсутствующий заголовок — НЕ отказ: предупреждение
    и работа с умолчаниями lsb_per_g = 2048, sample_rate_hz = 1600 от 0x1000."""
    info = {"lsb_per_g": DEFAULT_LSB_PER_G,
            "sample_rate_hz": DEFAULT_SAMPLE_RATE_HZ,
            "fs_g": None, "header_ok": False}
    hdr = data[:FILE_HEADER_SIZE]
    if len(hdr) < 64:
        warnings.append("[HDR] WARN: заголовок файла короче 64 Б (%d) — формат "
                        "восстановлен по умолчанию lsb_per_g=%d, sample_rate_hz=%d"
                        % (len(hdr), DEFAULT_LSB_PER_G, DEFAULT_SAMPLE_RATE_HZ))
        return info
    fields = struct.unpack(FILE_HEADER_FMT, hdr[:64])
    (magic, version, header_size, sample_rate_hz, fs_g, lsb_per_g, acc_conf,
     acc_range, fifo_cfg0, fifo_cfg1, block_size, samples_per_block,
     sensor_chip_id, hdr_crc) = fields
    crc_calc = zlib.crc32(hdr[:HDR_CRC_OFF]) & 0xFFFFFFFF
    problems = []
    if magic != MAGIC:
        problems.append("magic=%r != b'VLOG'" % (magic,))
    if version != VLOG_VERSION:
        problems.append("version=%u != %u" % (version, VLOG_VERSION))
    if header_size != FILE_HEADER_SIZE:
        problems.append("header_size=%u != %u" % (header_size, FILE_HEADER_SIZE))
    if block_size != BLOCK_SIZE:
        problems.append("block_size=%u != %u" % (block_size, BLOCK_SIZE))
    if samples_per_block != MAX_SAMPLES_PER_BLOCK:
        problems.append("samples_per_block=%u != %u"
                        % (samples_per_block, MAX_SAMPLES_PER_BLOCK))
    if hdr_crc != crc_calc:
        problems.append("hdr_crc32=0x%08X != calc 0x%08X" % (hdr_crc, crc_calc))
    if lsb_per_g == 0:
        problems.append("lsb_per_g == 0 (масштаб неотъемлем)")
    if sample_rate_hz == 0:
        problems.append("sample_rate_hz == 0")
    if problems:
        warnings.append("[HDR] WARN: заголовок файла нечитаем: %s — формат "
                        "восстановлен по умолчанию lsb_per_g=%d, sample_rate_hz=%d "
                        "(Docs/04 §4 п.1)"
                        % ("; ".join(problems), DEFAULT_LSB_PER_G,
                           DEFAULT_SAMPLE_RATE_HZ))
        return info
    info["lsb_per_g"] = lsb_per_g
    info["sample_rate_hz"] = sample_rate_hz
    info["fs_g"] = fs_g
    info["header_ok"] = True
    info["acc_conf"] = acc_conf
    info["acc_range"] = acc_range
    info["sensor_chip_id"] = sensor_chip_id
    info["hdr_crc32"] = hdr_crc
    warnings.append("[HDR] OK: VLOG v%u, rate=%u Hz, lsb_per_g=%u (%s g), "
                    "fs_g=%u, chip_id=0x%02X, hdr_crc32=0x%08X"
                    % (version, sample_rate_hz, lsb_per_g,
                       {2: "±2", 4: "±4", 8: "±8", 16: "±16"}.get(fs_g, "?"),
                       fs_g, sensor_chip_id, hdr_crc))
    return info


def validate_block_header(prev, seq, index, count, flags):
    """Docs/04 §3.2 п.1..п.4. Возвращает (problems, skipped, lost).

    prev — последний ПРИНЯТЫЙ блок (его заголовок достоверен); заголовок
    подозрительного блока (§3.2 п.5) для цепочки не используется.
    """
    problems = []
    skipped = 0
    lost = 0
    if flags & FLAG_RESERVE_MASK:
        problems.append("flags&0xF0=0x%02X != 0 (§3.2 п.3)" % (flags & FLAG_RESERVE_MASK))
    if count == 0 or count > MAX_SAMPLES_PER_BLOCK:
        problems.append("sample_count=%u вне 1..680 (§3.2 п.2)" % count)
    elif not (flags & FLAG_PARTIAL) and count != MAX_SAMPLES_PER_BLOCK:
        problems.append("sample_count=%u != 680 при PARTIAL=0 (§3.2 п.3)" % count)
    if prev is None:
        if seq != 0:
            skipped = seq  # голова файла потеряна: блоки 0..seq-1 отсутствуют
    else:
        if seq < prev.seq + 1:
            problems.append("block_seq=%u не возрастает (prev=%u) (§3.2 п.1)"
                            % (seq, prev.seq))
        else:
            skipped = seq - (prev.seq + 1)
        lost = index - (prev.index + prev.count)
        if lost < 0:
            problems.append("sample_index=%u уменьшается (prev=%u + count=%u) "
                            "(§3.2 п.4)" % (index, prev.index, prev.count))
    return problems, skipped, lost


def parse_blocks(data, warnings):
    """Docs/04 §4 п.2: чтение кусками ровно по 4096 Б до первого короткого
    куска (хвост после обрыва питания), CRC по нагрузке, resync со следующего
    блока, стоп только после MAX_RESYNC_FAILURES (=2) подряд неуспешных блоков.
    """
    blocks = []
    stats = {"tail_bytes": 0, "corrupt": 0, "suspicious": 0, "skipped_blocks": 0,
             "lost_samples": 0, "samples": 0, "stopped": "конец файла"}
    prev = None
    fail_streak = 0
    k = 0
    while True:
        off = DATA_START + k * BLOCK_SIZE
        chunk = data[off:off + BLOCK_SIZE]
        if len(chunk) < BLOCK_SIZE:
            stats["tail_bytes"] = len(chunk)
            if chunk:
                warnings.append("[TAIL] WARN: хвост %d Б (< %d) — недописанный блок "
                                "после обрыва питания, отброшен (Docs/04 §4 п.2)"
                                % (len(chunk), BLOCK_SIZE))
            break
        k += 1
        seq, index, count, flags, temp, crc_stored = struct.unpack(
            BLOCK_HEADER_FMT, chunk[:BLOCK_HEADER_SIZE])
        crc_calc = zlib.crc32(chunk[BLOCK_HEADER_SIZE:]) & 0xFFFFFFFF
        if crc_stored != crc_calc:
            stats["corrupt"] += 1
            fail_streak += 1
            warnings.append("[BLK @0x%08X] WARN: crc32_payload=0x%08X != calc "
                            "0x%08X (block_seq как заявлено = %u) — блок отброшен, "
                            "resync со следующего (Docs/04 §4 п.2, попытка %d/%d)"
                            % (off, crc_stored, crc_calc, seq, fail_streak,
                               MAX_RESYNC_FAILURES))
            if fail_streak >= MAX_RESYNC_FAILURES:
                stats["stopped"] = ("resync не удался на %d блоках подряд — разбор "
                                    "прекращён (Docs/04 §4 п.2)" % fail_streak)
                warnings.append("[RESYNC] ERR: %s" % stats["stopped"])
                break
            continue
        fail_streak = 0
        problems, skipped, lost = validate_block_header(prev, seq, index, count, flags)
        block = Block(off, seq, index, count, flags, temp, True)
        block.skipped = skipped
        block.lost = max(lost, 0)
        if problems:
            # §3.2 п.5: CRC нагрузки совпал, но заголовок испорчен -> подозрительный
            block.suspicious = True
            block.samples = unpack_samples(chunk, count)
            stats["suspicious"] += 1
            stats["samples"] += len(block.samples)
            blocks.append(block)
            warnings.append("[BLK #%u @0x%08X] WARN: ПОДОЗРИТЕЛЬНЫЙ заголовок: %s "
                            "— сэмплы в БПФ не берутся (Docs/04 §3.2 п.5)"
                            % (seq, off, "; ".join(problems)))
            continue
        if skipped:
            stats["skipped_blocks"] += skipped
            warnings.append("[BLK #%u @0x%08X] WARN: resync — пропущено блоков: %d"
                            % (seq, off, skipped))
        if block.lost:
            stats["lost_samples"] += block.lost
        block.samples = unpack_samples(chunk, count)
        stats["samples"] += len(block.samples)
        blocks.append(block)
        prev = block
    check_partial_blocks(blocks, warnings)
    return blocks, stats


def unpack_samples(chunk, count):
    """Docs/04 §3: sample_count троек '<hhh' (x, y, z), little-endian."""
    raw = struct.unpack("<%dh" % (count * 3), chunk[BLOCK_HEADER_SIZE:BLOCK_HEADER_SIZE + count * SAMPLE_BYTES])
    return list(zip(raw[0::3], raw[1::3], raw[2::3]))


def check_partial_blocks(blocks, warnings):
    """Docs/04 §3.1: PARTIAL бывает только на закрывающем блоке. PARTIAL-блок с
    продолжением — аномалия заголовка: помечается подозрительным и в БПФ не идёт."""
    for i, b in enumerate(blocks):
        if (b.flags & FLAG_PARTIAL) and i != len(blocks) - 1:
            if not b.suspicious:
                b.suspicious = True
                stats_note = "PARTIAL не на последнем блоке (§3.1, §3.2 п.3)"
                warnings.append("[BLK #%u @0x%08X] WARN: ПОДОЗРИТЕЛЬНЫЙ заголовок: %s"
                                % (b.seq, b.file_off, stats_note))


def write_csv(path, blocks, lsb_per_g, sample_rate_hz, warnings):
    """Экспорт CSV. Единственная формула пересчёта (Docs/04 §4 п.2): a_g = raw / lsb_per_g."""
    rows = 0
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["sample_index", "time_s", "ax_g", "ay_g", "az_g", "temp_c", "flags"])
        for b in blocks:
            for j, (x, y, z) in enumerate(b.samples):
                index = b.index + j
                w.writerow([index,
                           "%.6f" % (index / float(sample_rate_hz)),
                           "%.6f" % (x / float(lsb_per_g)),
                           "%.6f" % (y / float(lsb_per_g)),
                           "%.6f" % (z / float(lsb_per_g)),
                           b.temp,
                           b.flags])
                rows += 1
    warnings.append("[CSV] OK: %s — %d строк" % (path, rows))
    return rows


def print_summary(path, size, header, blocks, stats, warnings):
    valid = [b for b in blocks if not b.suspicious]
    flag_counts = {name: 0 for _, name in FLAG_NAMES}
    for b in blocks:
        for bit, name in FLAG_NAMES:
            if b.flags & bit:
                flag_counts[name] += 1
    temps = [b.temp for b in valid]
    print("=== VLOG v1 diagnostics: %s ===" % path)
    print("file size           : %d B (данных прочитано: %d блоков по %d Б)"
          % (size, len(blocks), BLOCK_SIZE))
    print("header              : %s" % ("OK" if header["header_ok"] else
                                        "нечитаем -> умолчание Docs/04 §4 п.1"))
    print("lsb_per_g / rate    : %d / %d Hz"
          % (header["lsb_per_g"], header["sample_rate_hz"]))
    print("blocks accepted     : %d (CRC ok + заголовок валиден)" % len(valid))
    print("blocks suspicious   : %d (Docs/04 §3.2 п.5, в БПФ не входят)" % stats["suspicious"])
    print("blocks CRC corrupt  : %d" % stats["corrupt"])
    print("blocks skipped      : %d (resync/потеря головы)" % stats["skipped_blocks"])
    print("samples parsed      : %d (в БПФ: %d)"
          % (stats["samples"], sum(len(b.samples) for b in valid)))
    print("lost samples (grid) : %d (Docs/04 §3, находка A19)" % stats["lost_samples"])
    print("tail bytes          : %d" % stats["tail_bytes"])
    print("flags               : OVERFLOW=%d SENSOR_OVR=%d PARTIAL=%d VDD_LOW=%d"
          % (flag_counts["OVERFLOW"], flag_counts["SENSOR_OVR"],
             flag_counts["PARTIAL"], flag_counts["VDD_LOW"]))
    if temps:
        print("temp_i8             : min=%d max=%d C" % (min(temps), max(temps)))
    print("stop reason         : %s" % stats["stopped"])
    for msg in warnings:
        print(msg)


class Segment:
    """Непрерывный участок записи для БПФ (Docs/04 §4 п.3)."""

    __slots__ = ("x", "y", "z", "idx", "gap_marks", "first_seq", "last_seq", "blocks")

    def __init__(self):
        self.x = []
        self.y = []
        self.z = []
        self.idx = []          # номинальные sample_index сэмплов участка (ось времени)
        self.gap_marks = []    # (index, flags) блоков-границ: lost > 0 / OVERFLOW / SENSOR_OVR
        self.first_seq = None
        self.last_seq = None
        self.blocks = 0

    def add(self, block, lsb_per_g):
        # Docs/04 §4 п.2: единственная формула a_g = raw / lsb_per_g
        inv = 1.0 / float(lsb_per_g)
        for j, (sx, sy, sz) in enumerate(block.samples):
            self.x.append(sx * inv)
            self.y.append(sy * inv)
            self.z.append(sz * inv)
            self.idx.append(block.index + j)
        if block.lost > 0 or (block.flags & (FLAG_OVERFLOW | FLAG_SENSOR_OVR)):
            self.gap_marks.append((block.index, block.flags))
        if self.first_seq is None:
            self.first_seq = block.seq
        self.last_seq = block.seq
        self.blocks += 1


def build_segments(blocks, lsb_per_g, warnings):
    """Docs/04 §4 п.3: новый участок там, где lost > 0, где стоят OVERFLOW /
    SENSOR_OVR, и после любого отброшенного/подозрительного блока. Через дырку
    сшивать запрещено; участок не начинается на PARTIAL-блоке."""
    segments = []
    cur = None
    for b in blocks:
        if b.suspicious or not b.crc_ok or not b.samples:
            cur = None
            continue
        new_segment = (cur is None) or (b.lost > 0) or (b.skipped > 0) or \
                      bool(b.flags & (FLAG_OVERFLOW | FLAG_SENSOR_OVR))
        if new_segment:
            if b.flags & FLAG_PARTIAL:
                warnings.append("[FFT] NOTE: PARTIAL-блок #%u не может начинать "
                                "участок БПФ (Docs/04 §4 п.3) — пропущен" % b.seq)
                cur = None
                continue
            cur = Segment()
            segments.append(cur)
        cur.add(b, lsb_per_g)
    return segments


def find_peak_bin(mag):
    """Номер бина вершины одностороннего спектра и смещение вершины внутри бина
    (квадратичная интерполяция лог-амплитуды). Бин 0 не рассматривается:
    постоянная уже убрана (Docs/04 §4 п.3)."""
    if len(mag) < 3:
        return 0, 0.0
    k = int(np.argmax(mag[1:])) + 1
    base = float(mag[k])
    if base <= 0.0 or k >= len(mag) - 1:
        return k, 0.0
    a = math.log(max(float(mag[k - 1]), 1e-30))
    b = math.log(base)
    c = math.log(max(float(mag[k + 1]), 1e-30))
    denom = a - 2.0 * b + c
    if denom >= -1e-12:
        return k, 0.0
    return k, max(-0.5, min(0.5, 0.5 * (a - c) / denom))


MAX_TONE_WINDOWS = 16  # стоимость уточнения тона: не больше окон на участок


def estimate_tone(window_data, hann, norm, fft_len, freq_bins):
    """Амплитуда тона прямым ДПХ (off-bin) на окне Ханна с тем же масштабом
    2/sum(hann). Пик спектра между бинами занижается (scalloping loss окна
    Ханна), поэтому частота уточняется локальным поиском вокруг найденного
    бина, а амплитуда снимается на уточнённой частоте. window_data — окна после
    вычитания постоянной (Docs/04 §4 п.3). Возвращает (bins, amplitude)."""
    used = window_data[:MAX_TONE_WINDOWS]
    weighted = [v * hann for v in used]
    n = np.arange(fft_len, dtype=np.float64)

    def amp_at(fb):
        ph = np.exp(-2j * np.pi * fb * n / fft_len)
        total = 0.0
        for w in weighted:
            total += abs(np.dot(w, ph))
        return norm * total / float(len(weighted))

    best_f = float(freq_bins)
    best_a = amp_at(best_f)
    for step in np.linspace(best_f - 0.5, best_f + 0.5, 41):
        a = amp_at(float(step))
        if a > best_a:
            best_a, best_f = a, float(step)
    for step in np.linspace(best_f - 0.025, best_f + 0.025, 51):
        a = amp_at(float(step))
        if a > best_a:
            best_a, best_f = a, float(step)
    return best_f, best_a


def analyse_segments(segments, sample_rate_hz, fft_len, warnings, fft_csv_path):
    """Docs/04 §4 п.3: DC removal (вычитание среднего), окно Ханна, односторонний
    амплитудный спектр с масштабом 2 / sum(hann)."""
    hann = np.hanning(fft_len)
    norm = 2.0 / hann.sum()          # Docs/04 §4 п.3: single-sided amplitude
    freqs = np.fft.rfftfreq(fft_len, d=1.0 / sample_rate_hz)
    results = []
    for num, seg in enumerate(segments, start=1):
        n = len(seg.x)
        if n < fft_len:
            warnings.append("[FFT] NOTE: участок %d (блоки %u..%u, %d сэмплов) "
                            "короче fft_len=%d — БПФ пропущено"
                            % (num, seg.first_seq, seg.last_seq, n, fft_len))
            continue
        windows = n // fft_len
        acc = {"x": np.zeros(len(freqs)), "y": np.zeros(len(freqs)),
               "z": np.zeros(len(freqs))}
        win = {"x": [], "y": [], "z": []}
        for w in range(windows):
            sl = slice(w * fft_len, (w + 1) * fft_len)
            for name in ("x", "y", "z"):
                v = np.asarray(getattr(seg, name)[sl], dtype=np.float64)
                v = v - v.mean()    # Docs/04 §4 п.3: убрать постоянную
                win[name].append(v)
                acc[name] += np.abs(np.fft.rfft(v * hann)) * norm
        for name in ("x", "y", "z"):
            acc[name] /= float(windows)
        peaks = {}
        for name in ("x", "y", "z"):
            k, delta = find_peak_bin(acc[name])
            fbins, amp = estimate_tone(win[name], hann, norm, fft_len, k + delta)
            peaks[name] = (fbins * sample_rate_hz / float(fft_len), amp)
        results.append({"num": num, "seg": seg, "samples": n, "windows": windows,
                        "peaks": peaks, "spec": acc})
        print("[FFT] segment %d: blocks %u..%u (%d), samples %d (%.3f s), "
              "windows %d x %d"
              % (num, seg.first_seq, seg.last_seq, seg.blocks, n,
                 n / float(sample_rate_hz), windows, fft_len))
        for name in ("x", "y", "z"):
            f, a = peaks[name]
            print("      %s peak: %8.2f Hz  %9.6f g" % (name.upper(), f, a))
    if fft_csv_path and results:
        with open(fft_csv_path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["segment", "bin", "freq_hz", "ax_g", "ay_g", "az_g"])
            for r in results:
                for i, fq in enumerate(freqs):
                    w.writerow([r["num"], i, "%.6f" % fq,
                                "%.9f" % r["spec"]["x"][i],
                                "%.9f" % r["spec"]["y"][i],
                                "%.9f" % r["spec"]["z"][i]])
        warnings.append("[FFT] OK: %s — %d участков, fft_len=%d (%.3f Гц/бин)"
                        % (fft_csv_path, len(results), fft_len,
                           sample_rate_hz / float(fft_len)))
    elif fft_csv_path:
        warnings.append("[FFT] WARN: БПФ-участков нет — %s не записан" % fft_csv_path)
    return results


# --- графический разбор (Docs/04 §4 п.4): только для --plot / --plot-out ---


def segment_arrays(seg, sample_rate_hz):
    """Массивы участка: время по номинальной сетке (с) и AC-составляющие (g) после
    вычитания среднего ПО УЧАСТКУ. Участки не сшиваются через дырки (Docs/04 §4 п.3),
    поэтому и среднее считается на участке, а не на файле."""
    t = np.asarray(seg.idx, dtype=np.float64) / float(sample_rate_hz)
    x = np.asarray(seg.x, dtype=np.float64)
    y = np.asarray(seg.y, dtype=np.float64)
    z = np.asarray(seg.z, dtype=np.float64)
    return t, x - x.mean(), y - y.mean(), z - z.mean()


def segment_stft(t, x, y, z, sample_rate_hz, win, hop):
    """STFT векторной величины трёх осей: |S| = sqrt(Sx^2 + Sy^2 + Sz^2), окно
    Ханна, односторонний амплитудный масштаб 2/sum(hann) (Docs/04 §4 п.3) ->
    дБ относительно 1 g (dBg). Возвращает (freqs, mag_lin, db, frame_time)."""
    n = len(x)
    hann = np.hanning(win)
    norm = 2.0 / hann.sum()
    freqs = np.fft.rfftfreq(win, d=1.0 / sample_rate_hz)
    frames = 0 if n < win else ((n - win) // hop + 1)
    mag = np.zeros((len(freqs), max(frames, 1)), dtype=np.float64)
    ft = np.zeros(max(frames, 1), dtype=np.float64)
    for i in range(frames):
        s = slice(i * hop, i * hop + win)
        acc = np.zeros(len(freqs), dtype=np.float64)
        for v in (x, y, z):
            sp = np.abs(np.fft.rfft(v[s] * hann)) * norm
            acc += sp * sp
        mag[:, i] = np.sqrt(acc)
        ft[i] = t[i * hop + win // 2]
    db = 20.0 * np.log10(np.maximum(mag, 1e-9))
    return freqs, mag, db, ft


def detect_vibration_intervals(stfts, sample_rate_hz, fmin, fmax):
    """Авто-выбор 1..2 самых сильных транзиентных интервалов по спектрограмме
    (Docs/04 §4 п.4). Кандидат — непрерывная группа фреймов с энергией в полосе
    выше уровня шума (слияние групп ближе ZOOM_MERGE_GAP_S), обязательны
    длительность >= ZOOM_MIN_DURATION_S и частота пика > ZOOM_MIN_FREQ_HZ
    (т.е. вибрация, а не медленный дрейф; узкий резонансный пик — законный
    транзиент, поэтому шириной полосы он НЕ отбраковывается, она только
    сообщается). stfts — по одному entry на участок (через дырку не сшиваем).
    Возвращает список dict(t0, t1, f_peak, bandwidth, strength, seg) по t0."""
    hop = STFT_HOP
    step = hop / float(sample_rate_hz)
    cand = []
    for num, (freqs, mag, db, ft) in enumerate(stfts, start=1):
        band = (freqs >= fmin) & (freqs <= fmax)
        if not np.any(band) or mag.shape[1] == 0:
            continue
        energy = (mag[band, :] ** 2).sum(axis=0)
        peak = float(energy.max())
        base = float(np.median(energy))
        if peak <= base:
            continue
        active = energy > (base + 0.3 * (peak - base))
        groups = []
        i = 0
        nfr = len(active)
        while i < nfr:
            if not active[i]:
                i += 1
                continue
            j = i
            while j + 1 < nfr and active[j + 1]:
                j += 1
            groups.append([i, j])
            i = j + 1
        merged = []
        for g in groups:
            if merged and (ft[g[0]] - ft[merged[-1][1]]) <= ZOOM_MERGE_GAP_S:
                merged[-1][1] = g[1]
            else:
                merged.append(g)
        band_freqs = freqs[band]
        for i0, i1 in merged:
            t0 = ft[i0]
            t1 = ft[i1] + step
            if (t1 - t0) < ZOOM_MIN_DURATION_S:
                continue
            ssum = mag[band][:, i0:i1 + 1].sum(axis=1)
            k = int(np.argmax(ssum))
            pmax = float(ssum[k])
            f_peak = float(band_freqs[k])
            if pmax <= 0.0 or f_peak < ZOOM_MIN_FREQ_HZ:
                continue
            half = 0.5 * pmax
            lo = k
            while lo > 0 and ssum[lo - 1] >= half:
                lo -= 1
            hi = k
            while hi < len(ssum) - 1 and ssum[hi + 1] >= half:
                hi += 1
            bw = float(band_freqs[hi] - band_freqs[lo])
            cand.append({"t0": float(t0), "t1": float(t1),
                         "f_peak": f_peak, "bandwidth": bw,
                         "strength": float(energy[i0:i1 + 1].max()),
                         "seg": num})
    cand.sort(key=lambda d: -d["strength"])
    picked = cand[:ZOOM_MAX_INTERVALS]
    picked.sort(key=lambda d: d["t0"])
    return picked


def refine_tone_hz(v, hann, sample_rate_hz, freq_hz):
    """Уточнение частоты и амплитуды тона прямым ДПХ (off-bin) на окне Ханна с
    масштабом 2/sum(hann): вершина между бинами занижается (scalloping loss),
    поэтому амплитуда снимается на уточнённой частоте (Docs/04 §4 п.3)."""
    length = len(v)
    n = np.arange(length, dtype=np.float64)
    weighted = v * hann
    norm = 2.0 / hann.sum()
    df = float(sample_rate_hz) / float(length)

    def amp(f):
        if f <= 0.0:
            return 0.0
        return norm * abs(np.dot(weighted, np.exp(-2j * np.pi * f * n / float(sample_rate_hz))))

    best_f = float(freq_hz)
    best_a = amp(best_f)
    for k in range(-3, 4):
        f = best_f + k * df
        a = amp(f)
        if a > best_a:
            best_a, best_f = a, f
    for k in range(-10, 11):
        f = best_f + k * (df / 20.0)
        a = amp(f)
        if a > best_a:
            best_a, best_f = a, f
    return best_f, best_a


def zoom_spectrum(ac, sample_rate_hz, t0, t1, fmin, fmax, nfft):
    """Высокоразрешающий БПФ одного интервала внутри ОДНОГО участка: отбор по
    номинальному времени, DC removal (среднее интервала), окно Ханна по фактической
    длине, zero-padding до >= nfft, масштаб 2/sum(hann) (Docs/04 §4 п.3).
    Возвращает (freqs, {"x","y","z": mag}, {axis: (Hz, g)}) либо None."""
    t, x, y, z = ac
    sel = (t >= t0) & (t <= t1)
    length = int(np.count_nonzero(sel))
    if length < ZOOM_MIN_SAMPLES:
        return None
    data = {}
    for name, v in (("x", x), ("y", y), ("z", z)):
        vv = v[sel]
        data[name] = vv - vv.mean()
    hann = np.hanning(length)
    norm = 2.0 / hann.sum()
    n = 1
    while n < max(nfft, length):
        n *= 2
    freqs = np.fft.rfftfreq(n, d=1.0 / sample_rate_hz)
    mags = {name: np.abs(np.fft.rfft(data[name] * hann, n=n)) * norm
            for name in ("x", "y", "z")}
    peaks = {}
    for name in ("x", "y", "z"):
        mag = mags[name]
        band = (freqs >= fmin) & (freqs <= fmax)
        if not np.any(band) or float(mag[band].max()) <= 0.0:
            peaks[name] = (0.0, 0.0)
            continue
        idx = int(np.argmax(np.where(band, mag, -1.0)))
        f0 = float(freqs[idx])
        peaks[name] = refine_tone_hz(data[name], hann, sample_rate_hz, f0)
    return freqs, mags, peaks, length


def matplotlib_available():
    """Только проверка наличия matplotlib без импорта pyplot (для --self-test:
    без matplotlib графические проверки пропускаются, а не падают)."""
    try:
        import matplotlib  # noqa: F401
        return True
    except ImportError:
        return False


def plot_log(segments, sample_rate_hz, args, file_label):
    """Графический разбор (Docs/04 §4 п.4), три ряда:
      1) AC временной ряд X/Y/Z (g, среднее вычтено на участке) с отметками границ
         участков (OVERFLOW / SENSOR_OVR / дырка по sample_index) и подсветкой
         выбранных интервалов;
      2) спектрограмма |S| = sqrt(Sx^2+Sy^2+Sz^2) в dBg (окно Ханна 1024, hop 256,
         inferno) в полосе [fmin, fmax] с метками пиков интервалов;
      3) высокоразрешающий БПФ (Hann, zero-padding >= 65536) выбранного или
         авто-найденного интервала, пик и амплитуда — в заголовке панели.
    matplotlib импортируется только здесь: без --plot/--plot-out он не нужен.
    Без --plot (только PNG) берётся безоконный бэкенд Agg.
    Возвращает (код возврата, summary интервалов)."""
    try:
        if not args.plot:
            import matplotlib
            matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("[PLOT] ERR: matplotlib обязателен для --plot / --plot-out: "
              "pip install matplotlib (разбор, CSV и БПФ работают без него)",
              file=sys.stderr)
        return 1, []
    if not segments:
        print("[PLOT] ERR: непрерывных участков нет — рисовать нечего", file=sys.stderr)
        return 1, []

    ac = [segment_arrays(s, sample_rate_hz) for s in segments]
    stfts = [segment_stft(t, x, y, z, sample_rate_hz, STFT_WIN, STFT_HOP)
             for (t, x, y, z) in ac]

    if args.t_start is not None or args.t_end is not None:
        if args.t_start is None or args.t_end is None or args.t_end <= args.t_start:
            print("[PLOT] ERR: --t-start и --t-end обязаны быть парой, --t-end > --t-start",
                  file=sys.stderr)
            return 1, []
        windows = [(float(args.t_start), float(args.t_end))]
        mode = "ручной"
    else:
        det = detect_vibration_intervals(stfts, sample_rate_hz, args.fmin, args.fmax)
        windows = [(d["t0"], d["t1"]) for d in det]
        mode = "авто"
        if not windows:
            best = None
            for i, (freqs, mag, db, ft) in enumerate(stfts):
                if mag.shape[1] == 0:
                    continue
                band = (freqs >= args.fmin) & (freqs <= args.fmax)
                if not np.any(band):
                    continue
                energy = (mag[band, :] ** 2).sum(axis=0)
                k = int(np.argmax(energy))
                if best is None or energy[k] > best[0]:
                    best = (float(energy[k]), float(ft[k]))
            if best is None:
                print("[PLOT] ERR: спектрограмма пуста — интервал не выбран", file=sys.stderr)
                return 1, []
            t_lo = min(a[0][0] for a in ac)
            t_hi = max(a[0][-1] for a in ac)
            w0 = max(t_lo, best[1] - 1.0)
            w1 = min(t_hi, best[1] + 1.0)
            if w1 <= w0:
                w1 = w0 + ZOOM_MIN_DURATION_S
            windows = [(w0, w1)]
            mode = "авто (транзиентов с пиком выше %.1f Гц выше уровня шума нет, " \
                   "взят самый энергичный кадр %.3f..%.3f с)" % (ZOOM_MIN_FREQ_HZ, w0, w1)

    print("[PLOT] интервалы (%s): %s"
          % (mode, ", ".join("%.3f..%.3f с" % (w[0], w[1]) for w in windows)))

    spectra = []
    summary = []
    for wi, (t0, t1) in enumerate(windows, start=1):
        got = []
        for i, a in enumerate(ac):
            res = zoom_spectrum(a, sample_rate_hz, t0, t1, args.fmin, args.fmax, ZOOM_NFFT)
            if res is not None:
                got.append((i + 1, res))
        if not got:
            print("[PLOT] WARN: в окне %.3f..%.3f с нет участка с >= %d сэмплами — "
                  "нижняя панель пустая" % (t0, t1, ZOOM_MIN_SAMPLES))
        spectra.append(got)
        for (seg_i, (freqs, mags, peaks, length)) in got:
            print("[PLOT] окно %d (участок %d, %.3f..%.3f с, %d сэмплов): "
                  "X %.2f Hz %8.4f g | Y %.2f Hz %8.4f g | Z %.2f Hz %8.4f g"
                  % (wi, seg_i, t0, t1, length,
                     peaks["x"][0], peaks["x"][1], peaks["y"][0], peaks["y"][1],
                     peaks["z"][0], peaks["z"][1]))
            summary.append({"window": (t0, t1), "segment": seg_i,
                            "samples": length, "peaks": peaks})

    ncols = max(1, min(ZOOM_MAX_INTERVALS, len(windows)))
    fig = plt.figure(figsize=(12.0, 9.0))
    grid = fig.add_gridspec(3, ncols, height_ratios=[1.1, 1.5, 1.4])
    ax_t = fig.add_subplot(grid[0, :])
    ax_s = fig.add_subplot(grid[1, :])
    axes_f = [fig.add_subplot(grid[2, w]) if ncols > 1 else fig.add_subplot(grid[2, :])
              for w in range(ncols)]

    axis_colors = (("x", "X", "#d62728"), ("y", "Y", "#2ca02c"), ("z", "Z", "#1f77b4"))
    for i, (t, x, y, z) in enumerate(ac):
        arr = {"x": x, "y": y, "z": z}
        for key, label, col in axis_colors:
            ax_t.plot(t, arr[key], color=col, lw=0.7,
                      label=(label if i == 0 else None))
    mark_labeled = False
    for i, seg in enumerate(segments):
        for (idx, flags) in seg.gap_marks:
            kind = []
            if flags & FLAG_OVERFLOW:
                kind.append("OVERFLOW")
            if flags & FLAG_SENSOR_OVR:
                kind.append("SENSOR_OVR")
            if not kind:
                kind.append("дырка")
            ax_t.axvline(idx / float(sample_rate_hz), color="0.35", ls="--", lw=0.9,
                         label=(None if mark_labeled else "граница участка"))
            mark_labeled = True
    for (t0, t1) in windows:
        ax_t.axvspan(t0, t1, color="orange", alpha=0.18)
    ax_t.set_xlim(min(a[0][0] for a in ac), max(a[0][-1] for a in ac))
    ax_t.set_xlabel("t, с (номинальная сетка sample_index)")
    ax_t.set_ylabel("a, g (AC)")
    ax_t.set_title("Временной ряд: среднее вычтено на участке; пунктир — границы "
                   "участков, оранжевое — выбранные интервалы")
    ax_t.legend(loc="upper right", fontsize=8)

    db_band = []
    for (freqs, mag, db, ft) in stfts:
        if mag.shape[1] == 0:
            continue
        db_band.append(db[(freqs >= args.fmin) & (freqs <= args.fmax), :].ravel())
    if db_band:
        all_db = np.concatenate(db_band)
        vmin = float(np.percentile(all_db, 1))
        vmax = float(all_db.max())
    else:
        vmin, vmax = -80.0, 0.0
    for (freqs, mag, db, ft) in stfts:
        if mag.shape[1] == 0:
            continue
        ax_s.imshow(db, extent=(float(ft[0]), float(ft[-1]),
                                float(freqs[0]), float(freqs[-1])),
                    aspect="auto", origin="lower", cmap="inferno",
                    vmin=vmin, vmax=vmax, interpolation="nearest")
    ax_s.set_ylim(args.fmin, args.fmax)
    ax_s.set_xlabel("t, с")
    ax_s.set_ylabel("f, Гц")
    ax_s.set_title("Спектрограмма |S| = sqrt(Sx2+Sy2+Sz2), dBg "
                   "(Hann %d, hop %d)" % (STFT_WIN, STFT_HOP))
    for si, summ in enumerate(summary):
        top = max(summ["peaks"].items(), key=lambda kv: kv[1][1])
        ax_s.axvline(summ["window"][0], color="white", ls=":", lw=0.8)
        ax_s.axvline(summ["window"][1], color="white", ls=":", lw=0.8)
        ax_s.annotate("%s %.1f Hz" % (top[0].upper(), top[1][0]),
                      xy=(0.5 * (summ["window"][0] + summ["window"][1]), top[1][0]),
                      color="white", fontsize=8, ha="center")

    for w in range(ncols):
        ax_f = axes_f[w]
        best_peak = None
        for (seg_i, (freqs, mags, peaks, length)) in spectra[w] if w < len(spectra) else []:
            top = max(peaks.items(), key=lambda kv: kv[1][1])
            for key, label, col in axis_colors:
                ax_f.plot(freqs, mags[key], color=col, lw=1.0,
                          label="%s %.1f Hz / %.4f g" % (label, peaks[key][0], peaks[key][1]))
            ax_f.axvline(top[1][0], color="0.2", ls="--", lw=0.8)
            if best_peak is None or top[1][1] > best_peak[1][1]:
                best_peak = (seg_i, top)
        t0, t1 = windows[w] if w < len(windows) else (0.0, 1.0)
        if best_peak is not None:
            ax_f.set_title("БПФ %.3f..%.3f с (участок %d, Hann, nfft >= %d): "
                           "%s peak %.2f Hz / %.4f g"
                           % (t0, t1, best_peak[0], ZOOM_NFFT,
                              best_peak[1][0].upper(), best_peak[1][1][0],
                              best_peak[1][1][1]))
        else:
            ax_f.set_title("БПФ %.3f..%.3f с: данных нет" % (t0, t1))
        ax_f.set_xlim(args.fmin, args.fmax)
        ax_f.set_xlabel("f, Гц")
        ax_f.set_ylabel("|S|, g")
        ax_f.legend(loc="upper right", fontsize=8)

    fig.suptitle("%s: %d Гц, полоса %.1f..%.1f Гц, участков %d"
                 % (file_label, sample_rate_hz, args.fmin, args.fmax, len(segments)))
    rc = 0
    if args.plot_out:
        try:
            fig.savefig(args.plot_out, dpi=PLOT_DPI, bbox_inches="tight")
            print("[PLOT] OK: %s (%d dpi)" % (args.plot_out, PLOT_DPI))
        except OSError as exc:
            print("[PLOT] ERR: не удалось записать %s: %s" % (args.plot_out, exc),
                  file=sys.stderr)
            rc = 1
    if args.plot:
        plt.show()
    plt.close(fig)
    return rc, summary


def read_log_bytes(path, warnings):
    """Docs/04 §4 п.2: читаем не по st_size, а кусками по 4096 Б до первого
    короткого куска — блок найден за пределами метаданных FAT тоже разбирается
    (для whole-cluster чтения нужен raw-дамp карты/раздела)."""
    size = os.path.getsize(path)
    chunks = []
    with open(path, "rb") as f:
        while True:
            chunk = f.read(BLOCK_SIZE)
            if not chunk:
                break
            chunks.append(chunk)
    data = b"".join(chunks)
    extra = len(data) - size
    if extra > 0:
        warnings.append("[SCAN] OK: %d Б (≈%d блоков) прочитано сверх st_size=%d — "
                        "блоки за пределами метаданных FAT (Docs/04 §4 п.2)"
                        % (extra, extra // BLOCK_SIZE, size))
    else:
        warnings.append("[SCAN] st_size=%d Б, блоков за пределами метаданных не "
                        "найдено (сырые кластеры видны только через raw-дамp)" % size)
    return data, size


# --- синтетический самотест (Action 2) ---
ST_BLOCKS = 42                 # >= 24 блоков и >= 16384 сэмплов (28560 сэмплов)
ST_CORRUPT_SEQ = 13            # битый блок: проверяется resync (Docs/04 §4 п.2)
ST_OVERFLOW_SEQ = 27           # блок с OVERFLOW и дыркой 1600 сэмплов (§4 п.3)
ST_OVERFLOW_LOST = 1600
ST_SINE_HZ = 120.0
ST_AMP_X_G = 1.0
ST_AMP_Y_G = 0.5
ST_DC_G = 0.3                  # постоянная составляющая -> проверяется DC removal
ST_Z_DC_G = 0.5                # Z без переменной части -> пик ~0 g
BMI160_ACC_CONF = 0x1C         # Docs/02 §3: 1600 Гц, OSR2
BMI160_ACC_RANGE = 0x0C        # Docs/02 §3: ±16 g
BMI160_FIFO_CFG0 = 0x0E        # Docs/02 §4: порог 56 Б = 8 фреймов
BMI160_FIFO_CFG1 = 0x50        # Docs/02 §4: Accel + Header mode
BMI160_CHIP_ID = 0xD1          # Docs/02 §1 / Docs/04 §2 (находка A18)


def i16(value):
    v = int(round(value))
    if v > 32767:
        v = 32767
    elif v < -32768:
        v = -32768
    return v


def build_file_header_bytes(lsb_per_g, sample_rate_hz, fs_g=16):
    hdr = bytearray(FILE_HEADER_SIZE)
    struct.pack_into(FILE_HEADER_FMT, hdr, 0, MAGIC, VLOG_VERSION, FILE_HEADER_SIZE,
                     sample_rate_hz, fs_g, lsb_per_g, BMI160_ACC_CONF,
                     BMI160_ACC_RANGE, BMI160_FIFO_CFG0, BMI160_FIFO_CFG1,
                     BLOCK_SIZE, MAX_SAMPLES_PER_BLOCK, BMI160_CHIP_ID, 0)
    struct.pack_into("<I", hdr, HDR_CRC_OFF,
                     zlib.crc32(bytes(hdr[:HDR_CRC_OFF])) & 0xFFFFFFFF)
    return hdr


def build_block_bytes(seq, index, count, flags, temp, samples):
    blk = bytearray(BLOCK_SIZE)
    struct.pack_into(BLOCK_HEADER_FMT, blk, 0, seq, index, count, flags, temp, 0)
    off = BLOCK_HEADER_SIZE
    for (x, y, z) in samples:
        struct.pack_into("<hhh", blk, off, x, y, z)
        off += SAMPLE_BYTES
    struct.pack_into("<I", blk, BLOCK_HEADER_SIZE - 4,
                     zlib.crc32(bytes(blk[BLOCK_HEADER_SIZE:])) & 0xFFFFFFFF)
    return blk


def build_self_test_bytes(lsb_per_g=DEFAULT_LSB_PER_G,
                          sample_rate_hz=DEFAULT_SAMPLE_RATE_HZ):
    out = bytearray(build_file_header_bytes(lsb_per_g, sample_rate_hz))
    for seq in range(ST_BLOCKS):
        index = seq * MAX_SAMPLES_PER_BLOCK
        if seq >= ST_OVERFLOW_SEQ:
            index += ST_OVERFLOW_LOST
        flags = FLAG_OVERFLOW if seq == ST_OVERFLOW_SEQ else 0
        temp = 24 + (seq % 4)
        samples = []
        for i in range(MAX_SAMPLES_PER_BLOCK):
            t = (index + i) / float(sample_rate_hz)
            s = math.sin(2.0 * math.pi * ST_SINE_HZ * t)
            samples.append((i16((ST_DC_G + ST_AMP_X_G * s) * lsb_per_g),
                            i16((ST_DC_G + ST_AMP_Y_G * s) * lsb_per_g),
                            i16(ST_Z_DC_G * lsb_per_g)))
        blk = build_block_bytes(seq, index, MAX_SAMPLES_PER_BLOCK, flags, temp, samples)
        if seq == ST_CORRUPT_SEQ:
            for p in range(0, PAYLOAD_SIZE, 37):   # заголовок не трогаем: CRC обязана разойтись
                blk[BLOCK_HEADER_SIZE + p] ^= 0xA5
        out += blk
    return bytes(out)


def run_edge_tests():
    """Отдельные случаи Docs/04 §3.2/§4: хвост после обрыва питания, 2 битых
    блока подряд (стоп разбора), CRC валиден + испорченный заголовок блока."""
    data = build_self_test_bytes()
    checks = []

    cut = DATA_START + ST_CORRUPT_SEQ * BLOCK_SIZE + 1000
    warnings = []
    parse_file_header(data[:cut], warnings)
    blocks, stats = parse_blocks(data[:cut], warnings)
    checks.append(("хвост 1000 Б (< %d) остановил разбор чисто, блоки 0..%u приняты "
                   "(Docs/04 §4 п.2)" % (BLOCK_SIZE, ST_CORRUPT_SEQ - 1),
                   stats["tail_bytes"] == 1000 and len(blocks) == ST_CORRUPT_SEQ
                   and stats["corrupt"] == 0))

    two = bytearray(data)
    off = DATA_START + (ST_CORRUPT_SEQ + 1) * BLOCK_SIZE
    for p in range(0, PAYLOAD_SIZE, 37):
        two[off + BLOCK_HEADER_SIZE + p] ^= 0xA5
    warnings = []
    parse_file_header(bytes(two), warnings)
    blocks, stats = parse_blocks(bytes(two), warnings)
    checks.append(("resync не удался на 2 блоках подряд -> разбор прекращён "
                   "(Docs/04 §4 п.2)", stats["corrupt"] == 2 and len(blocks) == ST_CORRUPT_SEQ
                   and "resync" in stats["stopped"]))

    sus = bytearray(data)
    off = DATA_START + 10 * BLOCK_SIZE
    sus[off + 0x0A] |= FLAG_RESERVE_MASK          # только заголовок: CRC нагрузки цела
    warnings = []
    parse_file_header(bytes(sus), warnings)
    blocks, stats = parse_blocks(bytes(sus), warnings)
    segs = build_segments(blocks, DEFAULT_LSB_PER_G, [])
    bad = [b for b in blocks if b.suspicious]
    checks.append(("Docs/04 §3.2 п.5: CRC payload ok, flags&0xF0 != 0 -> блок #10 "
                   "помечен подозрительным и напечатан", len(bad) == 1 and bad[0].seq == 10
                   and stats["corrupt"] == 1 and len(bad[0].samples) == MAX_SAMPLES_PER_BLOCK))
    checks.append(("подозрительный блок исключён из участков БПФ: %s"
                   % [(s.first_seq, s.last_seq) for s in segs],
                   [(s.first_seq, s.last_seq) for s in segs]
                   == [(0, 9), (11, 12), (14, 26), (27, 41)]))
    return checks


TR_BLOCKS = 40                   # 27200 сэмплов = 17 с при 1600 Гц
TR_BASE_G = 1.0                  # тихий фон: постоянная 1 g (AC = 0)
# (первый блок, последний блок, Гц, амплитуда g, ось)
TR_BURSTS = ((4, 8, 60.0, 0.8, "x"), (22, 27, 220.0, 0.6, "y"))


def build_transient_bytes(lsb_per_g=DEFAULT_LSB_PER_G,
                          sample_rate_hz=DEFAULT_SAMPLE_RATE_HZ):
    """Синтетический файл с ДВУМЯ разнесёнными транзиентами (60 Гц на X и
    220 Гц на Y) на тихом фоне — проверяет авто-выбор интервалов (§4 п.4)."""
    out = bytearray(build_file_header_bytes(lsb_per_g, sample_rate_hz))
    for seq in range(TR_BLOCKS):
        samples = []
        for i in range(MAX_SAMPLES_PER_BLOCK):
            t = (seq * MAX_SAMPLES_PER_BLOCK + i) / float(sample_rate_hz)
            axis = {"x": TR_BASE_G, "y": TR_BASE_G, "z": TR_BASE_G}
            for (b0, b1, freq, amp, name) in TR_BURSTS:
                if b0 <= seq <= b1:
                    axis[name] += amp * math.sin(2.0 * math.pi * freq * t)
            samples.append((i16(axis["x"] * lsb_per_g), i16(axis["y"] * lsb_per_g),
                            i16(axis["z"] * lsb_per_g)))
        out += build_block_bytes(seq, seq * MAX_SAMPLES_PER_BLOCK,
                                 MAX_SAMPLES_PER_BLOCK, 0, 25, samples)
    return bytes(out)


def run_transient_tests():
    """Проверка авто-выбора транзиентных интервалов (Docs/04 §4 п.4) без matplotlib."""
    data = build_transient_bytes()
    warnings = []
    header = parse_file_header(data, warnings)
    blocks, stats = parse_blocks(data, warnings)
    checks = []
    segs = build_segments(blocks, header["lsb_per_g"], [])
    ac = [segment_arrays(s, header["sample_rate_hz"]) for s in segs]
    stfts = [segment_stft(t, x, y, z, header["sample_rate_hz"], STFT_WIN, STFT_HOP)
             for (t, x, y, z) in ac]
    det = detect_vibration_intervals(stfts, header["sample_rate_hz"],
                                     DEFAULT_FMIN_HZ, DEFAULT_FMAX_HZ)
    checks.append(("транзиентов найдено %d (ожид. %d), участков %d, подозрительных %d"
                   % (len(det), len(TR_BURSTS), len(segs), stats["suspicious"]),
                   len(det) == len(TR_BURSTS) and len(segs) == 1 and stats["suspicious"] == 0))
    if len(det) == len(TR_BURSTS):
        peaks = [d["f_peak"] for d in det]
        want = [b[2] for b in TR_BURSTS]
        step_hz = header["sample_rate_hz"] / float(STFT_WIN)
        checks.append(("частоты авто-интервалов %s Гц (ожид. %s, допуск %.1f Гц = бин "
                       "спектрограммы)" % ([round(p, 2) for p in peaks], want, step_hz),
                       all(abs(p - w) <= step_hz for p, w in zip(peaks, want))))
        times = [(d["t0"], d["t1"]) for d in det]
        checks.append(("интервалы %s с не пересекаются, каждый >= %.2f с, сильные "
                       "упорядочены по времени"
                       % ([("%.2f..%.2f" % tt) for tt in times], ZOOM_MIN_DURATION_S),
                       times[0][1] <= times[1][0]
                       and all((b - a) >= ZOOM_MIN_DURATION_S for (a, b) in times)
                       and times[0][0] > 0.0
                       and times[0][0] < 4.0 and times[1][0] > 8.0))
        amps = [d["strength"] for d in det]
        checks.append(("силы интервалов упорядочены: %.4f > %.4f (0.8 g > 0.6 g)"
                       % (max(amps), min(amps)), max(amps) > min(amps)))
    return checks


def run_self_test(args):
    """Docs/04 §4 + Action 2: синтетический VLOG v1 -> проверка отката заголовка,
    resync после битого блока, дырки sample_index, разбиения участков и БПФ."""
    if np is None:
        print("[SELF-TEST] ERR: numpy обязателен для проверки БПФ: pip install numpy",
              file=sys.stderr)
        return 1
    fft_len = args.fft_len
    data = build_self_test_bytes()
    warnings = []
    header = parse_file_header(data, warnings)
    blocks, stats = parse_blocks(data, warnings)
    print_summary("SELF-TEST (synthetic VLOG v1, %d блоков, %d сэмплов, %.2f Гц синус на X)"
                  % (ST_BLOCKS, ST_BLOCKS * MAX_SAMPLES_PER_BLOCK, ST_SINE_HZ),
                  len(data), header, blocks, stats, warnings)

    segments = build_segments(blocks, header["lsb_per_g"], [])
    print("[SEG] участков БПФ: %d -> %s" % (len(segments),
                                            ", ".join("%d..%d (%d сэмплов)"
                                                     % (s.first_seq, s.last_seq, len(s.x))
                                                     for s in segments)))
    results = analyse_segments(segments, header["sample_rate_hz"], fft_len, [], args.fft_csv)

    accepted = [b for b in blocks if not b.suspicious]
    after_corrupt = [b for b in accepted if b.seq == ST_CORRUPT_SEQ + 1]
    gap_block = [b for b in accepted if b.seq == ST_OVERFLOW_SEQ]
    expected_seg = [(13, 8840), (13, 8840), (15, 10200)]

    checks = []
    checks.append(("заголовок файла: magic/version/hdr_crc32 валидны (Docs/04 §2)",
                   header["header_ok"] and header["lsb_per_g"] == DEFAULT_LSB_PER_G
                   and header["sample_rate_hz"] == DEFAULT_SAMPLE_RATE_HZ))
    checks.append(("битый блок обнаружен по crc32_payload и отброшен (ровно 1)",
                   stats["corrupt"] == 1))
    checks.append(("resync: разбор продолжился, блок #%u принят, 1 блок потерян "
                   "(Docs/04 §4 п.2)" % (ST_CORRUPT_SEQ + 1),
                   len(after_corrupt) == 1 and len(accepted) == ST_BLOCKS - 1
                   and stats["suspicious"] == 0 and stats["skipped_blocks"] == 1))
    checks.append(("дырка учтена: lost(sample_index) == %d + %d == %d"
                   % (MAX_SAMPLES_PER_BLOCK, ST_OVERFLOW_LOST,
                      MAX_SAMPLES_PER_BLOCK + ST_OVERFLOW_LOST),
                   stats["lost_samples"] == MAX_SAMPLES_PER_BLOCK + ST_OVERFLOW_LOST))
    checks.append(("OVERFLOW-блок #%u найден с флагом и дыркой %d"
                   % (ST_OVERFLOW_SEQ, ST_OVERFLOW_LOST),
                   len(gap_block) == 1 and gap_block[0].flags & FLAG_OVERFLOW
                   and gap_block[0].lost == ST_OVERFLOW_LOST))
    checks.append(("сэмплов разобрано: %d (%d блоков x %d)"
                   % ((ST_BLOCKS - 1) * MAX_SAMPLES_PER_BLOCK, ST_BLOCKS - 1,
                      MAX_SAMPLES_PER_BLOCK),
                   stats["samples"] == (ST_BLOCKS - 1) * MAX_SAMPLES_PER_BLOCK))
    checks.append(("участков БПФ: %d, размеры %s (через дырку не сшито, §4 п.3)"
                   % (len(expected_seg), expected_seg),
                   len(segments) == len(expected_seg)
                   and [(s.blocks, len(s.x)) for s in segments] == expected_seg))
    checks.append(("БПФ построено для всех %d участков" % len(expected_seg),
                   len(results) == len(expected_seg)))
    for r in results:
        fx, ax = r["peaks"]["x"]
        fy, ay = r["peaks"]["y"]
        _, az = r["peaks"]["z"]
        checks.append(("участок %d: X пик %.2f Hz / %.4f g (ожид. %.1f Hz / %.1f g), "
                       "Y %.2f Hz / %.4f g (ожид. %.1f g), Z %.4f g (ожид. ~0)"
                       % (r["num"], fx, ax, ST_SINE_HZ, ST_AMP_X_G, fy, ay,
                          ST_AMP_Y_G, az),
                       abs(fx - ST_SINE_HZ) <= 1.0 and abs(fy - ST_SINE_HZ) <= 1.0
                       and abs(ax - ST_AMP_X_G) <= 0.03 and abs(ay - ST_AMP_Y_G) <= 0.03
                       and az <= 0.02))
    broken = bytearray(data)
    broken[0:4] = b"XXXX"
    fallback_warnings = []
    fb_header = parse_file_header(bytes(broken), fallback_warnings)
    fb_blocks, fb_stats = parse_blocks(bytes(broken), fallback_warnings)
    checks.append(("откат по нечитаемому заголовку: молчание запрещено, формат "
                   "восстановлен по умолчаниям и блоки разобраны (Docs/04 §4 п.1)",
                   (not fb_header["header_ok"])
                   and fb_header["lsb_per_g"] == DEFAULT_LSB_PER_G
                   and fb_header["sample_rate_hz"] == DEFAULT_SAMPLE_RATE_HZ
                   and len(fb_blocks) == len(blocks)))
    for msg in fallback_warnings:
        print(msg)

    with tempfile.TemporaryDirectory() as tmp:
        csv_path = os.path.join(tmp, "self_test.csv")
        write_csv(csv_path, blocks, header["lsb_per_g"], header["sample_rate_hz"], [])
        with open(csv_path, newline="") as f:
            rows = list(csv.reader(f))
        checks.append(("CSV экспорт на stdlib: %d строк данных, заголовок columns, "
                       "единственная формула a_g = raw / lsb_per_g" % (len(rows) - 1),
                       rows[0] == ["sample_index", "time_s", "ax_g", "ay_g", "az_g",
                                   "temp_c", "flags"]
                       and len(rows) - 1 == (ST_BLOCKS - 1) * MAX_SAMPLES_PER_BLOCK
                       and abs(float(rows[1][2]) - ST_DC_G) < 1e-3
                       and abs(float(rows[1][4]) - ST_Z_DC_G) < 1e-3))
    checks.extend(run_edge_tests())
    checks.extend(run_transient_tests())

    if np is not None and matplotlib_available():
        from types import SimpleNamespace
        with tempfile.TemporaryDirectory() as tmp:
            png = os.path.join(tmp, "self_test.png")
            manual = SimpleNamespace(plot=False, plot_out=png, t_start=1.0, t_end=4.0,
                                     fmin=DEFAULT_FMIN_HZ, fmax=DEFAULT_FMAX_HZ)
            rc, summ = plot_log(segments, header["sample_rate_hz"], manual,
                                "SELF-TEST (ручное окно)")
            size = os.path.getsize(png) if os.path.exists(png) else 0
            checks.append(("3-панельный PNG через --plot-out (бэкенд Agg, %d dpi): "
                           "%d Б, окно 1.000..4.000 с, интервалов %d"
                           % (PLOT_DPI, size, len(summ)),
                           rc == 0 and size > 1000 and len(summ) == 1))
            if summ:
                pk = summ[0]["peaks"]["x"]
                checks.append(("Зум-БПФ окна 1..4 с (Hann, nfft >= %d) с графиков: "
                               "X %.2f Hz / %.4f g (ожид. %.1f Hz / %.1f g)"
                               % (ZOOM_NFFT, pk[0], pk[1], ST_SINE_HZ, ST_AMP_X_G),
                               summ[0]["samples"] >= ZOOM_MIN_SAMPLES
                               and abs(pk[0] - ST_SINE_HZ) <= 1.0
                               and abs(pk[1] - ST_AMP_X_G) <= 0.05))
            png2 = os.path.join(tmp, "self_test_auto.png")
            auto = SimpleNamespace(plot=False, plot_out=png2, t_start=None, t_end=None,
                                   fmin=DEFAULT_FMIN_HZ, fmax=DEFAULT_FMAX_HZ)
            rc2, summ2 = plot_log(segments, header["sample_rate_hz"], auto,
                                  "SELF-TEST (авто-интервалы)")
            size2 = os.path.getsize(png2) if os.path.exists(png2) else 0
            checks.append(("авто-выбор интервалов (без --t-start/--t-end): выбрано %d, "
                           "PNG %d Б" % (len(summ2), size2),
                           rc2 == 0 and size2 > 1000 and 1 <= len(summ2) <= ZOOM_MAX_INTERVALS))
            bad = SimpleNamespace(plot=False, plot_out=os.path.join(tmp, "x.png"),
                                  t_start=5.0, t_end=2.0, fmin=DEFAULT_FMIN_HZ,
                                  fmax=DEFAULT_FMAX_HZ)
            rc3, _ = plot_log(segments, header["sample_rate_hz"], bad, "SELF-TEST (ошибка окна)")
            checks.append(("некорректная пара --t-start/--t-end (5.0 > 2.0) отклонена "
                           "с понятной ошибкой, код возврата 1", rc3 == 1))
    else:
        checks.append(("matplotlib не установлен — графические проверки пропущены "
                       "(--plot/--plot-out требуют pip install matplotlib; разбор, CSV "
                       "и БПФ работают без него)", True))

    print("=== SELF-TEST checks ===")
    failed = 0
    for name, ok in checks:
        print("  %s %s" % ("PASS" if ok else "FAIL", name))
        if not ok:
            failed += 1
    print("=== SELF-TEST %s (%d checks, %d failed) ==="
          % ("OK" if failed == 0 else "FAILED", len(checks), failed))
    return 0 if failed == 0 else 2


def main(argv=None):
    verify_formats()
    ap = argparse.ArgumentParser(prog="tools/vlog2csv.py",
                                 description="Разбор VLOG v1 (Docs/04) в CSV + БПФ "
                                             "+ графический разбор переходных вибраций")
    ap.add_argument("file", nargs="?", help="LOG_XXXX.BIN с карты")
    ap.add_argument("-o", "--csv", metavar="PATH", help="записать CSV")
    ap.add_argument("--fft", action="store_true",
                    help="требовать БПФ (ошибка, если numpy отсутствует)")
    ap.add_argument("--no-fft", action="store_true", help="не строить спектр")
    ap.add_argument("--fft-len", type=int, default=DEFAULT_FFT_LEN,
                    help="длина окна Ханна (Docs/04 §4 п.3: 8192 или 16384)")
    ap.add_argument("--fft-csv", metavar="PATH", help="записать спектр участков")
    ap.add_argument("--plot", action="store_true",
                    help="окно matplotlib (plt.show()); требует matplotlib")
    ap.add_argument("--plot-out", metavar="PATH",
                    help="сохранить 3-панельный PNG (Docs/04 §4 п.4, %d dpi, "
                         "bbox_inches=tight)" % PLOT_DPI)
    ap.add_argument("--t-start", type=float, metavar="SEC",
                    help="начало окна высокоразрешающего БПФ, с от старта записи")
    ap.add_argument("--t-end", type=float, metavar="SEC",
                    help="конец окна высокоразрешающего БПФ, с")
    ap.add_argument("--fmin", type=float, default=DEFAULT_FMIN_HZ,
                    help="нижняя граница полосы отображения (по умолч. %.1f Гц)"
                         % DEFAULT_FMIN_HZ)
    ap.add_argument("--fmax", type=float, default=DEFAULT_FMAX_HZ,
                    help="верхняя граница полосы отображения (по умолч. %.1f Гц)"
                         % DEFAULT_FMAX_HZ)
    ap.add_argument("--self-test", action="store_true",
                    help="синтетический VLOG v1 и проверка разбора/БПФ/графиков")
    args = ap.parse_args(argv)

    if args.fft_len < 64:
        ap.error("--fft-len должен быть >= 64")
    if args.fmax <= args.fmin:
        ap.error("--fmax обязан быть больше --fmin")
    if args.self_test:
        return run_self_test(args)
    if not args.file:
        ap.error("укажите LOG_XXXX.BIN (или --self-test)")

    warnings = []
    try:
        data, size = read_log_bytes(args.file, warnings)
    except OSError as exc:
        print("[IO] ERR: %s" % exc, file=sys.stderr)
        return 1
    header = parse_file_header(data, warnings)
    blocks, stats = parse_blocks(data, warnings)
    if args.csv:
        try:
            write_csv(args.csv, blocks, header["lsb_per_g"],
                      header["sample_rate_hz"], warnings)
        except OSError as exc:
            print("[CSV] ERR: %s" % exc, file=sys.stderr)
            return 1
    print_summary(args.file, size, header, blocks, stats, warnings)

    plot_requested = bool(args.plot) or args.plot_out is not None
    fft_requested = bool(args.fft) or args.fft_csv is not None
    if np is None:
        if fft_requested or plot_requested:
            print("[FFT] ERR: numpy обязателен для БПФ и графиков (Docs/04 §4 п.3/п.4): "
                  "pip install numpy. CSV-экспорт работает без numpy.",
                  file=sys.stderr)
            return 1
        print("[FFT] NOTE: numpy не найден — БПФ и графики пропущены "
              "(разбор и CSV выполнены).")
        return 0

    segments = build_segments(blocks, header["lsb_per_g"], [])
    if not args.no_fft:
        analyse_segments(segments, header["sample_rate_hz"], args.fft_len, [],
                         args.fft_csv)
    if plot_requested:
        rc, _ = plot_log(segments, header["sample_rate_hz"], args, args.file)
        return rc
    return 0


if __name__ == "__main__":
    sys.exit(main())
