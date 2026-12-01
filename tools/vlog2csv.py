#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
vlog2csv.py — разбор бинарного лога VLOG v1 (LOG_XXXX.BIN) и БПФ на ПК.

Этап M2.3 + этап ODR/HPF/SPK. Норматив: Docs/04_data_format.md
  §2   — заголовок файла (смещения 0x00..0x3C). Бывший reserved2 (0x20..0x23, 0x24)
         занят новыми полями, version остаётся 1, header_size остаётся 4096:
         0x20 u32 measured_odr_mhz — измеренный на приборе ODR в МИЛИгерцах
         (1616000 = 1616.000 Гц; замер TIM2 на BOOT, кристалл 1 МГц). 0 = «не
         измерен» — именно так выглядят все файлы до этого этапа, поэтому нули
         полностью обратно совместимы (предупреждений нет).
         0x24 u8 reset_cause_last — bitmask флагов сброса RCC->CSR: 0x01 IWDG,
         0x02 WWDG, 0x04 SFTR, 0x08 PIN, 0x10 POR, 0x20 BOR; 0 = нет данных.
         Оба поля внутри покрытия hdr_crc32 (0x00..0x3B).
  §3   — заголовок блока (16 Б) и нагрузка (4080 Б = 680 x {i16 x,y,z});
  §3.1 — производители битов flags;
  §3.2 — пять правил валидации заголовка блока;
  §4   — правила чтения на ПК: откат по битому заголовку файла, resync после
         битого блока (стоп только после 2 подряд неуспешных resync), единственная
         формула a_g = raw / lsb_per_g, БПФ непрерывных участков окном Ханна.
  §4 п.3 — «убрать постоянную или применить ФВЧ 0.5 Гц»: реализован ФВЧ --hp-hz
         (по умолчанию 1.0 Гц) обнулением бинов БПФ (нулевая фаза); плюс контроль
         насыщения int16 (clipping) и SPI slew/спику (WARN-9 прежнего SDloggerV3_1).

Частотная и временная оси строятся по ЭФФЕКТИВНОЙ частоте дискретизации: если
measured_odr_mhz правдоподобен, берётся он, иначе номинальный sample_rate_hz
(--nominal-odr принудительно возвращает номинал). sample_index — счётчик
НОМИНАЛЬНОЙ сетки ODR (Docs/04 §3, находка A19) и НЕ масштабируется:
time = index / эффективная частота — это и есть исправленное время.

CSV-экспорт и диагностика работают на стандартной библиотеке. БПФ требует numpy;
без numpy разбор и CSV всё равно выполняются (Docs/04 §4 п.3 опционален).
Графический разбор (3 ряда: временной ряд, спектрограмма, и по одному зум-БПФ на
каждый тональный интервал) необязателен и требует matplotlib (Docs/04 §4 п.4); без
matplotlib разбор, CSV и БПФ тоже работают. Интервалы ищутся по ТОНАЛЬНОСТИ кадров
спектрограммы (вершина над медианой спектра кадра), а не по broadband-энергии:
короткий шок 5..12 г больше не перебивает устойчивую вибрацию 0.02 г.

Использование:
  python tools/vlog2csv.py LOG_0001.BIN -o log.csv
  python tools/vlog2csv.py LOG_0001.BIN --fft --fft-len 16384 --fft-csv fft.csv
  python tools/vlog2csv.py LOG_0001.BIN --no-fft -o log.csv
  python tools/vlog2csv.py LOG_0001.BIN --plot
  python tools/vlog2csv.py LOG_0001.BIN --plot-out vib.png --fmin 10 --fmax 400
  python tools/vlog2csv.py LOG_0001.BIN --plot-out vib.png --max-intervals 3 --zoom-span 30
  python tools/vlog2csv.py LOG_0001.BIN --plot-out vib.png --t-start 12 --t-end 16.5
  python tools/vlog2csv.py LOG_0001.BIN --nominal-odr        # игнорировать measured_odr_mhz
  python tools/vlog2csv.py LOG_0001.BIN --hp-hz 0.5          # ФВЧ 0.5 Гц (умолч. 1.0, 0 = выкл)
  python tools/vlog2csv.py LOG_0001.BIN --hp-hz 0            # без ФВЧ: виден медленный дрейф
  python tools/vlog2csv.py LOG_0001.BIN --spike-lsb 4096     # порог SPI slew (умолч. 8192 LSB, 0 = выкл)
  python tools/vlog2csv.py LOG_0001.BIN --spike-drop         # вынести спику из БПФ (CSV полный)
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

# --- новые поля заголовка файла (Docs/04 §2, бывший reserved2) ---
MEASURED_ODR_OFF = 0x20        # u32 мГц: измеренный ODR (1600000 = 1600.000 Гц)
RESET_CAUSE_OFF = 0x24         # u8: bitmask флагов сброса RCC->CSR
# Правдоподобность измеренного ODR: профиль прибора 800..1600 Гц (Docs/04 §2),
# внутренний RC-генератор BMI160 уходит на 1..2 % (Docs/02 §3). Значение вне
# 500..4000 Гц трактуем как неотзывчивое измерение -> номинальный sample_rate_hz.
ODR_PLAUSIBLE_MIN_MHZ = 500000
ODR_PLAUSIBLE_MAX_MHZ = 4000000
# Биты reset_cause_last = RCC->CSR (R140/R141..R145 в REFERENCE RM0090)
RESET_CAUSE_NAMES = ((0x01, "IWDG"), (0x02, "WWDG"), (0x04, "SFTR"),
                     (0x08, "PIN"), (0x10, "POR"), (0x20, "BOR"))

# --- ФВЧ в БПФ (Docs/04 §4 п.3: «убрать постоянную или применить ФВЧ 0.5 Гц») ---
DEFAULT_HP_HZ = 1.0   # медленный дрейф/наклон руки < 1 Гц не должен маскировать пики

# --- насыщение int16 и SPI slew (Docs/04 §4, WARN-9 прежнего SDloggerV3_1) ---
CLIP_POS_RAW = 32767      # верхний рельс int16 (raw == 32767)
CLIP_NEG_RAW = -32768     # нижний рельс int16 (raw == -32768), тоже клиппинг
DEFAULT_SPIKE_LSB = 8192  # 4 g при 2048 LSB/g: скачок больше — правдоподобная SPI-спикула
SPIKE_PRINT_MAX = 10      # сколько помеченных переходов печатать поимённо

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
ZOOM_MIN_FREQ_HZ = 5.0    # вибрационный транзиент: пик обязан быть выше 5 Гц (Docs/04 §4 п.4)
ZOOM_MIN_SAMPLES = 256
PLOT_DPI = 140

# --- тональное (резонансное) детектирование интервалов, Docs/04 §4 п.4 ---
# broadband-энергия НЕ годится как критерий: короткий шок 5..12 г даёт в полосе
# энергию на порядки выше steady-вибрации 0.02 г, но спектр шока плоский.
# Критерий — ТОНАЛЬНОСТЬ кадра: вершина над медианой спектра кадра в полосе.
TONAL_RATIO_MIN = 4.0        # вершина >= 4x медианы спектра кадра (12 дБ, Docs/04 §4 п.4)
TONAL_FLOOR_EPS = 1e-9       # защита от 0/0 в тихих кадрах (тот же пол, что и в dBg)
TONAL_PEAK_FLOOR_MULT = 3.0  # вершина кадра обязана быть выше 3x глобальной медианы шума
# Абсолютный порог вершины, g: 1 мг == 2 LSB при 2048 LSB/g (Docs/04 §2 профиль ±16 g).
# Без него тихие кадры проходят тест «вершина/медиана»: у широкополосной утечки
# (хвост постоянной и краёв транзиента, ~1e-8 g) отношение пика к медиане сотни,
# хотя вибрации в кадре нет (Docs/04 §4 п.4).
TONAL_MIN_ABS_G = 1e-3
# Локальный спектральный континуум (шумовое основание под вершиной) — бегущая
# медиана |S| по частоте. Ordinary median по всей полосе путает 1/f-хвост утечки
# с тональностью (пик/медиана сотни), бегущая медиана его вычитает: узкая
# резонансная линия остаётся, наклонный фон и плоский импульс — нет (Docs/04 §4 п.4).
CONT_MED_BINS = 17              # ~26 Гц при бине спектрограммы 1.5625 Гц
CONT_CHUNK = 96                 # кадров за проход: память скользящего окна


def _spectral_continuum(band, win=CONT_MED_BINS):
    """Бегущая медиана спектра по частоте: оценка noise floor НЕ по всей полосе, а
    локально под каждой вершиной. band — |S(f,t)| (nbins x nframes); край полосы
    продолжает себя (mode=edge), чтобы не занижать континуум у границы."""
    nbins, nframes = band.shape
    w = int(win)
    if w % 2 == 0:
        w += 1
    if nbins < 3:
        return band.copy()
    w = max(3, min(w, nbins if nbins % 2 else nbins - 1))
    pad = w // 2
    padded = np.empty((nbins + 2 * pad, nframes), dtype=band.dtype)
    padded[pad:pad + nbins, :] = band
    padded[:pad, :] = band[0, :]
    padded[pad + nbins:, :] = band[-1, :]
    out = np.empty_like(band)
    for j0 in range(0, nframes, CONT_CHUNK):
        j1 = min(nframes, j0 + CONT_CHUNK)
        views = np.lib.stride_tricks.sliding_window_view(padded[:, j0:j1], w, axis=0)
        out[:, j0:j1] = np.median(views, axis=2)
    return out
TONAL_MERGE_GAP_S = 0.30     # провал амплитуды короче 0.3 с не рывает один тест
TONAL_MIN_DURATION_S = 1.5   # предпочтительны устойчивые интервалы (Docs/04 §4 п.4)
TONAL_FALLBACK_DURATION_S = 0.35  # допускается, только если устойчивых нет вообще
DEFAULT_MAX_INTERVALS = 3    # --max-intervals: сколько интервалов выбирать (Docs/04 §4 п.4)
MAX_INTERVALS_MIN = 1
MAX_INTERVALS_MAX = 6
DEFAULT_ZOOM_SPAN_HZ = 30.0  # --zoom-span: полуширина зума нижней панели вокруг пика
# Цвета подсветки интервалов (панели 1/2/3 связаны одним цветом на интервал):
INTERVAL_COLORS = ("#2ca02c", "#ff7f0e", "#9467bd", "#17becf", "#e377c2", "#8c564b")
SPECTRUM_DB_VMIN_PCT = 10.0   # нижний перцентиль шкалы dBg (Docs/04 §4 п.4)
SPECTRUM_DB_VMAX_PCT = 99.5   # верхний перцентиль шкалы dBg
SPECTRUM_DB_MIN_SPAN = 6.0    # минимальный разбор шкалы, если перцентили слились
FIG_SIZE_IN = (14.0, 10.5)    # размер фигуры 3-рядной компоновки (Docs/04 §4 п.4)
GRID_HEIGHT_RATIOS = (1.0, 1.2, 1.1)  # ряды: время / спектрограмма / зум-БПФ
# Текстовая нагрузка компоновки constrained_layout должна оставаться умеренной,
# иначе высота осей схлопывается (замерялось: умолчания полей + эти кеги/деление
# дают 0 пересечений текстов при 1..6 интервалах).
CL_TICK_NBINS_X = 6           # делений оси f в нижней панели (метки не сливаются)
CL_TICK_NBINS_Y = 4
CL_TICK_LABELSIZE = 7
ANNOT_Y_FRAC = 0.97           # метка интервала на спектрограмме: верхняя полоса ряда

# Структура заголовка файла, Docs/04 §2 (смещения проверяются verify_formats()):
#   0x00 char[4] magic | 0x04 u16 version   | 0x06 u16 header_size | 0x08 u32 sample_rate_hz
#   0x0C u16 fs_g      | 0x0E u16 lsb_per_g | 0x10 u8 acc_conf     | 0x11 u8 acc_range
#   0x12 u8 fifo_cfg0  | 0x13 u8 fifo_cfg1  | 0x14 u32 block_size  | 0x18 u32 samples_per_block
#   0x1C u8 sensor_id  | 0x1D u8[3] reserved| 0x20 u32 measured_odr_mhz | 0x24 u8 reset_cause_last
#   0x25 u8[23] reserved2 (остаток)         | 0x3C u32 hdr_crc32
FILE_HEADER_FMT = "<4sHHIHH4BII B 3x I B 23x I"
FILE_HEADER_NAMES = ("magic", "version", "header_size", "sample_rate_hz", "fs_g",
                     "lsb_per_g", "acc_conf", "acc_range", "fifo_config_0",
                     "fifo_config_1", "block_size", "samples_per_block",
                     "sensor_chip_id", "measured_odr_mhz", "reset_cause_last",
                     "hdr_crc32")
FILE_HEADER_OFFS = (0x00, 0x04, 0x06, 0x08, 0x0C, 0x0E, 0x10, 0x11, 0x12,
                    0x13, 0x14, 0x18, 0x1C, 0x20, 0x24, 0x3C)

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


def measured_odr_plausible(mhz):
    """Docs/04 §2 @0x20: правдоподобен ли измеренный ODR (единицы — мГц)."""
    return ODR_PLAUSIBLE_MIN_MHZ <= mhz <= ODR_PLAUSIBLE_MAX_MHZ


def measured_odr_text(mhz):
    """Человекочитаемое текстовое описание measured_odr_mhz для диагностики."""
    if mhz == 0:
        return "not measured"
    if not measured_odr_plausible(mhz):
        return "out of range %d mHz" % mhz
    return "%.3f Hz" % (mhz / 1000.0)


def reset_cause_text(mask):
    """Docs/04 §2 @0x24: bitmask флагов сброса RCC->CSR в человекочитаемый вид.
    0 = «нет данных» (и это же значение во всех файлах до этого этапа)."""
    if mask == 0:
        return "0x00 (нет данных)"
    names = [name for bit, name in RESET_CAUSE_NAMES if mask & bit]
    unknown = mask & ~0x3F
    if unknown:
        names.append("0x%02X?" % unknown)      # молчать о неизвестных битах нельзя
    if not names:
        names.append("неизвестные биты")
    return "0x%02X (%s)" % (mask, " ".join(names))


def effective_rate_hz(header, force_nominal, warnings):
    """Эффективная частота дискретизации для ВСЕХ частотных/временных осей.

    Docs/04 §2 @0x20 (measured_odr_mhz): внутренний RC-генератор BMI160 уходит на
    1..2 % (bench LOG_0001.BIN), поэтому БПФ/оси времени строятся по измеренной
    частоте, а не по номиналу. sample_rate_hz (0x08) остаётся частотой сетки
    sample_index (Docs/04 §3, находка A19): сам index не масштабируется,
    time = index / эффективная частота = исправленное время.
    Ноль в @0x20 (legacy-файл) -> номинал без предупреждений (обратная совместимость).
    """
    nominal = header["sample_rate_hz"]
    mhz = header.get("measured_odr_mhz", 0)
    plausible = measured_odr_plausible(mhz)
    if plausible and not force_nominal:
        eff = mhz / 1000.0
        drift = (eff - float(nominal)) / float(nominal) * 100.0
        warnings.append("[ODR] effective = %.3f Hz (measured; nominal %d Hz; %+.3f %%)"
                        % (eff, nominal, drift))
        return eff
    if force_nominal and plausible:
        warnings.append("[ODR] effective = %d Hz (nominal: --nominal-odr)" % nominal)
    else:
        warnings.append("[ODR] effective = %d Hz (nominal: measured ODR = %s)"
                        % (nominal, measured_odr_text(mhz)))
    return float(nominal)


def parse_file_header(data, warnings):
    """Docs/04 §4 п.1. Битый/отсутствующий заголовок — НЕ отказ: предупреждение
    и работа с умолчаниями lsb_per_g = 2048, sample_rate_hz = 1600 от 0x1000."""
    info = {"lsb_per_g": DEFAULT_LSB_PER_G,
            "sample_rate_hz": DEFAULT_SAMPLE_RATE_HZ,
            "fs_g": None, "header_ok": False,
            "measured_odr_mhz": 0, "reset_cause": 0}
    hdr = data[:FILE_HEADER_SIZE]
    if len(hdr) < 64:
        warnings.append("[HDR] WARN: заголовок файла короче 64 Б (%d) — формат "
                        "восстановлен по умолчанию lsb_per_g=%d, sample_rate_hz=%d"
                        % (len(hdr), DEFAULT_LSB_PER_G, DEFAULT_SAMPLE_RATE_HZ))
        return info
    fields = struct.unpack(FILE_HEADER_FMT, hdr[:64])
    (magic, version, header_size, sample_rate_hz, fs_g, lsb_per_g, acc_conf,
     acc_range, fifo_cfg0, fifo_cfg1, block_size, samples_per_block,
     sensor_chip_id, measured_odr_mhz, reset_cause_last, hdr_crc) = fields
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
    info["measured_odr_mhz"] = measured_odr_mhz
    info["reset_cause"] = reset_cause_last
    info["hdr_crc32"] = hdr_crc
    # нули в 0x20/0x24 — норма для legacy-файлов: НЕ проблема, предупреждения нет
    if measured_odr_mhz != 0 and not measured_odr_plausible(measured_odr_mhz):
        warnings.append("[HDR] WARN: measured_odr_mhz=%u вне правдоподобного диапазона "
                        "%d..%d мГц (Docs/04 §2 @0x20) — в расчёте частот используется "
                        "номинальный sample_rate_hz=%u"
                        % (measured_odr_mhz, ODR_PLAUSIBLE_MIN_MHZ,
                           ODR_PLAUSIBLE_MAX_MHZ, sample_rate_hz))
    warnings.append("[HDR] OK: VLOG v%u, rate=%u Hz, lsb_per_g=%u (%s g), "
                    "fs_g=%u, chip_id=0x%02X, hdr_crc32=0x%08X, measured_odr=%s, "
                    "reset_cause=%s"
                    % (version, sample_rate_hz, lsb_per_g,
                       {2: "±2", 4: "±4", 8: "±8", 16: "±16"}.get(fs_g, "?"),
                       fs_g, sensor_chip_id, hdr_crc,
                       measured_odr_text(measured_odr_mhz),
                       reset_cause_text(reset_cause_last)))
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
    """Экспорт CSV. Единственная формула пересчёта (Docs/04 §4 п.2): a_g = raw / lsb_per_g.

    sample_rate_hz здесь — ЭФФЕКТИВНАЯ частота (Docs/04 §2 @0x20, measured ODR):
    sample_index остаётся счётчиком номинальной сетки ODR (Docs/04 §3) и НЕ
    масштабируется, а time_s = index / эффективная частота = исправленное время.
    CSV обязан содержать ВСЕ разобранные сэмплы, включая помеченные спикулой
    (--spike-drop влияет только на БПФ)."""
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


def fft_sample_blocks(blocks):
    """Блоки, данные которых годятся для статистики и БПФ: CRC сошлась и заголовок
    не помечен подозрительным (Docs/04 §3.2 п.5)."""
    return [b for b in blocks if b.crc_ok and not b.suspicious and b.samples]


def analyse_clipping(blocks):
    """Насыщение int16 (Docs/04 §4, WARN-9 прежнего SDloggerV3_1).

    Считаем по всем разобранным, CRC-валидным, не подозрительным блокам. Сэмплом
    клиппинга считается сырое значение == +32767 ИЛИ == -32768: ОБА рельса
    считаются (нижний рельс — законное минимальное значение int16, при знаке
    «−» датчик тоже упёрся в диапазон). Возвращает dict по осям:
    {"x": {"pos","neg","total","duty_pct"}, ... , "samples": N}.
    Только стандартная библиотека (без numpy)."""
    clip = {"samples": 0}
    for name in ("x", "y", "z"):
        clip[name] = {"pos": 0, "neg": 0}
    for b in fft_sample_blocks(blocks):
        for (x, y, z) in b.samples:
            clip["samples"] += 1
            for name, v in (("x", x), ("y", y), ("z", z)):
                if v == CLIP_POS_RAW:
                    clip[name]["pos"] += 1
                elif v == CLIP_NEG_RAW:
                    clip[name]["neg"] += 1
    total = float(clip["samples"])
    for name in ("x", "y", "z"):
        c = clip[name]
        c["total"] = c["pos"] + c["neg"]
        c["duty_pct"] = (c["total"] / total * 100.0) if total > 0.0 else 0.0
    return clip


def detect_spikes(blocks, spike_lsb):
    """SPI slew / спикула (Docs/04 §4, WARN-9 прежнего SDloggerV3_1).

    Правила (выбраны осознанно, молчаливых потерь нет — только отчёт):
      * сравниваются ТОЛЬКО соседние сэмплы ВНУТРИ одного блока: межблочные
        переходы не проверяются никогда, потому что дырка по sample_index
        (lost > 0) и флаги OVERFLOW / SENSOR_OVR означают РЕАЛЬНЫЙ пропуск сэмплов
        (Docs/04 §3, §3.1), а не электрическую пикулу;
      * переход (j-1, j) помечается, если |raw[j] - raw[j-1]| > spike_lsb;
      * переходы, в которых хотя бы один конец насыщен (== +32767 или == -32768),
        НЕ помечаются: это уже клиппинг, он отдельно посчитан в analyse_clipping()
        (иначе одно событие считалось бы дважды);
      * помечается ВТОРОЙ сэмпл пары (j). Одинарный импульс внутри блока даёт ДВА
        превышения (подъём и возврат) — это ожидаемое поведение детектора.
    Обнаружение НИЧЕГО не удаляет: исключение из БПФ — только по --spike-drop.
    Возвращает dict: counts по осям, total, worst, flagged (поимённо),
    by_block {seq: {j}} для --spike-drop, compared."""
    res = {"threshold_lsb": spike_lsb, "enabled": spike_lsb > 0,
           "counts": {"x": 0, "y": 0, "z": 0}, "total": 0, "worst": None,
           "flagged": [], "by_block": {}, "compared": 0}
    if not res["enabled"]:
        return res
    for b in fft_sample_blocks(blocks):
        if len(b.samples) < 2:
            continue
        prev = b.samples[0]
        for j in range(1, len(b.samples)):
            cur = b.samples[j]
            res["compared"] += 1
            for axis, i in (("x", 0), ("y", 1), ("z", 2)):
                a, c = prev[i], cur[i]
                if a == CLIP_POS_RAW or a == CLIP_NEG_RAW:
                    continue      # насыщенный конец: это клиппинг, не спикула
                if c == CLIP_POS_RAW or c == CLIP_NEG_RAW:
                    continue
                d = abs(c - a)
                if d <= spike_lsb:
                    continue
                item = {"axis": axis, "seq": b.seq, "j": j, "index": b.index + j,
                        "prev": a, "cur": c, "delta": d, "signed": c - a}
                res["flagged"].append(item)
                res["counts"][axis] += 1
                res["total"] += 1
                res["by_block"].setdefault(b.seq, set()).add(j)
                if res["worst"] is None or d > res["worst"]["delta"]:
                    res["worst"] = item
            prev = cur
    return res


def print_spike_report(spikes, lsb_per_g):
    """Печать поимённых помеченных переходов (Docs/04 §4, запрет молчаливых потерь):
    не более SPIKE_PRINT_MAX, остальные — одной строкой-сводкой."""
    if spikes is None or not spikes["enabled"]:
        print("spike gate            : отключён (--spike-lsb 0)")
        return
    thr_g = spikes["threshold_lsb"] / float(lsb_per_g)
    print("spike gate            : |delta raw| > %d LSB (=%.3f g) — сравнение только "
          "внутри блока, межблочные дырки не считаются (Docs/04 §3/§3.1)"
          % (spikes["threshold_lsb"], thr_g))
    print("spikes flagged        : X %d, Y %d, Z %d (всего %d из %d пар, %d сэмплов "
          "помечено)"
          % (spikes["counts"]["x"], spikes["counts"]["y"], spikes["counts"]["z"],
             spikes["total"], spikes["compared"], spikes["total"]))
    if spikes["worst"] is not None:
        w = spikes["worst"]
        print("worst spike           : %s %+d LSB (=%+.3f g) @ sample_index %u "
              "(block #%u j=%u: %d -> %d)"
              % (w["axis"].upper(), w["signed"], w["signed"] / float(lsb_per_g),
                 w["index"], w["seq"], w["j"], w["prev"], w["cur"]))
    for item in spikes["flagged"][:SPIKE_PRINT_MAX]:
        print("  spike %s: block #%u j=%u sample_index %u: %d -> %d (delta %d LSB "
              "= %.3f g)" % (item["axis"].upper(), item["seq"], item["j"],
                             item["index"], item["prev"], item["cur"], item["delta"],
                             item["delta"] / float(lsb_per_g)))
    if spikes["total"] > SPIKE_PRINT_MAX:
        print("  ... ещё %d помеченных переходов (полный список = %d)"
              % (spikes["total"] - SPIKE_PRINT_MAX, spikes["total"]))


def print_summary(path, size, header, blocks, stats, warnings,
                  eff_rate=None, clip=None, spikes=None):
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
    print("measured_odr_mhz    : %d -> %s (Docs/04 §2 @0x%02X)"
          % (header.get("measured_odr_mhz", 0),
             measured_odr_text(header.get("measured_odr_mhz", 0)), MEASURED_ODR_OFF))
    print("reset_cause_last    : %s (Docs/04 §2 @0x%02X)"
          % (reset_cause_text(header.get("reset_cause", 0)), RESET_CAUSE_OFF))
    if eff_rate is not None:
        print("effective rate      : %.3f Hz (оси частоты/времени БПФ и CSV)"
              % float(eff_rate))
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
    if clip is not None:
        print("clipping            : (+32767/-32768 от %d разобранных сэмплов) "
              "X %d/%d (%.4f %%), Y %d/%d (%.4f %%), Z %d/%d (%.4f %%)"
              % (clip["samples"],
                 clip["x"]["pos"], clip["x"]["neg"], clip["x"]["duty_pct"],
                 clip["y"]["pos"], clip["y"]["neg"], clip["y"]["duty_pct"],
                 clip["z"]["pos"], clip["z"]["neg"], clip["z"]["duty_pct"]))
    if spikes is not None:
        print_spike_report(spikes, header["lsb_per_g"])
    if temps:
        print("temp_i8             : min=%d max=%d C" % (min(temps), max(temps)))
    print("stop reason         : %s" % stats["stopped"])
    for msg in warnings:
        print(msg)


class Segment:
    """Непрерывный участок записи для БПФ (Docs/04 §4 п.3)."""

    __slots__ = ("x", "y", "z", "idx", "gap_marks", "first_seq", "last_seq",
                 "blocks", "clip", "dropped")

    def __init__(self):
        self.x = []
        self.y = []
        self.z = []
        self.idx = []          # номинальные sample_index сэмплов участка (ось времени)
        self.gap_marks = []    # (index, flags) блоков-границ: lost > 0 / OVERFLOW / SENSOR_OVR
        self.first_seq = None
        self.last_seq = None
        self.blocks = 0
        self.clip = {"x": 0, "y": 0, "z": 0}   # насыщенные raw-сэмплы участка (Docs/04 §4)
        self.dropped = 0       # сэмплы, исключённые из участка по --spike-drop

    def add(self, block, lsb_per_g, drop=()):
        # Docs/04 §4 п.2: единственная формула a_g = raw / lsb_per_g
        inv = 1.0 / float(lsb_per_g)
        for j, (sx, sy, sz) in enumerate(block.samples):
            if j in drop:
                # --spike-drop: SPI-пикулу вычитаем ТОЛЬКО из БПФ; CSV (write_csv)
                # содержит все разобранные сэмплы. Выпадает весь сэмпл (все три
                # оси), чтобы ряды x/y/z оставались выровненными по сетке.
                self.dropped += 1
                continue
            if sx == CLIP_POS_RAW or sx == CLIP_NEG_RAW:
                self.clip["x"] += 1
            if sy == CLIP_POS_RAW or sy == CLIP_NEG_RAW:
                self.clip["y"] += 1
            if sz == CLIP_POS_RAW or sz == CLIP_NEG_RAW:
                self.clip["z"] += 1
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


def build_segments(blocks, lsb_per_g, warnings, spike_by_block=None):
    """Docs/04 §4 п.3: новый участок там, где lost > 0, где стоят OVERFLOW /
    SENSOR_OVR, и после любого отброшенного/подозрительного блока. Через дырку
    сшивать запрещено; участок не начинается на PARTIAL-блоке.

    spike_by_block ({seq: {j}} из detect_spikes()) используется только при
    --spike-drop: помеченные SPI-пикулой сэмплы не попадают в БПФ."""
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
        cur.add(b, lsb_per_g,
                spike_by_block.get(b.seq, ()) if spike_by_block else ())
    return segments


def hp_first_bin(hp_hz, fft_len, sample_rate_hz):
    """Номер ПЕРВОГО бина, который НЕ маскируется ФВЧ (f >= hp_hz), и частота
    последнего замаскированного бина (Docs/04 §4 п.3: «убрать постоянную или
    применить ФВЧ 0.5 Гц» — здесь ФВЧ реализован обнулением бинов БПФ, т.е.
    нулевой фазы; IIR-фильтров нет).

    Бин k имеет частоту k * sample_rate_hz / fft_len, поэтому маскируются все
    k < hp_hz * fft_len / sample_rate_hz."""
    max_bin = fft_len // 2
    if hp_hz <= 0.0:
        return 1, 0.0                       # ФВЧ выключен: маскируется только бин 0 (DC)
    first = int(math.ceil(hp_hz * float(fft_len) / float(sample_rate_hz)))
    first = max(1, min(first, max_bin))
    return first, (first - 1) * float(sample_rate_hz) / float(fft_len)


def find_peak_bin(mag, first_bin=1):
    """Номер бина вершины одностороннего спектра и смещение вершины внутри бина
    (квадратичная интерполяция лог-амплитуды). Бины ниже first_bin не
    рассматриваются: постоянная уже убрана, а ниже ФВЧ --hp-hz вершина быть не
    может (Docs/04 §4 п.3)."""
    if first_bin < 1:
        first_bin = 1
    if len(mag) <= first_bin:
        return 0, 0.0
    k = int(np.argmax(mag[first_bin:])) + first_bin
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


def estimate_tone(window_data, hann, norm, fft_len, freq_bins, min_bin=0.0):
    """Амплитуда тона прямым ДПХ (off-bin) на окне Ханна с тем же масштабом
    2/sum(hann). Пик спектра между бинами занижается (scalloping loss окна
    Ханна), поэтому частота уточняется локальным поиском вокруг найденного
    бина, а амплитуда снимается на уточнённой частоте. window_data — окна после
    вычитания постоянной (Docs/04 §4 п.3). min_bin — нижняя граница поиска в
   бинах (ФВЧ --hp-hz): возвращённая частота не может быть ниже hp_hz.
    Возвращает (bins, amplitude)."""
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

    def refine(lo, hi, count):
        nonlocal best_f, best_a
        lo = max(lo, min_bin)
        hi = max(hi, lo)
        for step in np.linspace(lo, hi, count):
            a = amp_at(float(step))
            if a > best_a:
                best_a, best_f = a, float(step)

    refine(best_f - 0.5, best_f + 0.5, 41)
    refine(best_f - 0.025, best_f + 0.025, 51)
    return best_f, best_a


def analyse_segments(segments, sample_rate_hz, fft_len, warnings, fft_csv_path,
                     hp_hz=0.0):
    """Docs/04 §4 п.3: DC removal (вычитание среднего), окно Ханна, односторонний
    амплитудный спектр с масштабом 2 / sum(hann). sample_rate_hz здесь —
    ЭФФЕКТИВНАЯ частота (measured_odr_mhz, Docs/04 §2 @0x20), поэтому частоты
    пиков и длительности участков получаются исправленными. ФВЧ --hp-hz —
    обнуление бинов спектра ниже hp_hz (нулевая фаза), вершина никогда не будет
    ниже hp_hz."""
    hann = np.hanning(fft_len)
    norm = 2.0 / hann.sum()          # Docs/04 §4 п.3: single-sided amplitude
    freqs = np.fft.rfftfreq(fft_len, d=1.0 / sample_rate_hz)
    first_bin, masked_top = hp_first_bin(hp_hz, fft_len, sample_rate_hz)
    if hp_hz <= 0.0:
        print("[FFT] high-pass: отключён (--hp-hz 0)")
    else:
        print("[FFT] high-pass: %.2f Hz (bins 0..%d masked, f < %.2f Гц, fft_len %d "
              "@ %.3f Hz)" % (hp_hz, first_bin - 1, masked_top, fft_len,
                              sample_rate_hz))
        if 2.0 * hp_hz >= sample_rate_hz:
            print("[FFT] WARN: --hp-hz %.2f Гц >= Найквиста (%.3f Гц при %.3f Гц) — "
                  "почти весь спектр замаскирован, вершины ниже Найквиста не будут "
                  "найдены" % (hp_hz, sample_rate_hz / 2.0, sample_rate_hz))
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
            # Docs/04 §4 п.3 (ФВЧ): обнуляем бины ниже hp_hz ПОСЛЕ суммирования окон
            # (линейность) — постоянная (бин 0) замаскирована как и раньше.
            acc[name][:first_bin] = 0.0
        peaks = {}
        for name in ("x", "y", "z"):
            k, delta = find_peak_bin(acc[name], first_bin)
            fbins, amp = estimate_tone(win[name], hann, norm, fft_len, k + delta,
                                       min_bin=float(first_bin))
            peaks[name] = (fbins * sample_rate_hz / float(fft_len), amp)
        results.append({"num": num, "seg": seg, "samples": n, "windows": windows,
                        "peaks": peaks, "spec": acc, "clip": dict(seg.clip),
                        "dropped": seg.dropped})
        print("[FFT] segment %d: blocks %u..%u (%d), samples %d (%.3f s), "
              "windows %d x %d, clipping X%d Y%d Z%d"
              % (num, seg.first_seq, seg.last_seq, seg.blocks, n,
                 n / float(sample_rate_hz), windows, fft_len,
                 seg.clip["x"], seg.clip["y"], seg.clip["z"]))
        if seg.dropped:
            print("      --spike-drop: из участка исключено сэмплов: %d" % seg.dropped)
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
        warnings.append("[FFT] OK: %s — %d участков, fft_len=%d (%.6f Гц/бин, "
                        "частоты по эффективной частоте %.3f Гц, бины < %s Гц "
                        "замаскированы)"
                        % (fft_csv_path, len(results), fft_len,
                           sample_rate_hz / float(fft_len), sample_rate_hz,
                           "0" if hp_hz <= 0.0 else "%.2f" % hp_hz))
    elif fft_csv_path:
        warnings.append("[FFT] WARN: БПФ-участков нет — %s не записан" % fft_csv_path)
    return results


# --- графический разбор (Docs/04 §4 п.4): только для --plot / --plot-out ---


def segment_arrays(seg, sample_rate_hz):
    """Массивы участка: время по сетке sample_index (с) и AC-составляющие (g) после
    вычитания среднего ПО УЧАСТКУ. Участки не сшиваются через дырки (Docs/04 §4 п.3),
    поэтому и среднее считается на участке, а не на файле.
    sample_index — счётчик номинальной сетки ODR (Docs/04 §3, находка A19) и НЕ
    масштабируется: sample_rate_hz здесь эффективная частота (Docs/04 §2 @0x20),
    поэтому t = index / эффективная частота — это исправленное время."""
    t = np.asarray(seg.idx, dtype=np.float64) / float(sample_rate_hz)
    x = np.asarray(seg.x, dtype=np.float64)
    y = np.asarray(seg.y, dtype=np.float64)
    z = np.asarray(seg.z, dtype=np.float64)
    return t, x - x.mean(), y - y.mean(), z - z.mean()


def segment_stft(t, x, y, z, sample_rate_hz, win, hop, hp_hz=0.0):
    """STFT векторной величины трёх осей: |S| = sqrt(Sx^2 + Sy^2 + Sz^2), окно
    Ханна, односторонний амплитудный масштаб 2/sum(hann) (Docs/04 §4 п.3) ->
    дБ относительно 1 g (dBg). Возвращает (freqs, mag_lin, db, frame_time).
    sample_rate_hz — ЭФФЕКТИВНАЯ частота; hp_hz — тот же ФВЧ обнулением бинов
    (нулевая фаза), что и в файловом БПФ."""
    n = len(x)
    hann = np.hanning(win)
    norm = 2.0 / hann.sum()
    freqs = np.fft.rfftfreq(win, d=1.0 / sample_rate_hz)
    first_bin, _ = hp_first_bin(hp_hz, win, sample_rate_hz)
    frames = 0 if n < win else ((n - win) // hop + 1)
    mag = np.zeros((len(freqs), max(frames, 1)), dtype=np.float64)
    ft = np.zeros(max(frames, 1), dtype=np.float64)
    for i in range(frames):
        s = slice(i * hop, i * hop + win)
        acc = np.zeros(len(freqs), dtype=np.float64)
        for v in (x, y, z):
            sp = np.abs(np.fft.rfft(v[s] * hann)) * norm
            acc += sp * sp
        acc[:first_bin] = 0.0       # ФВЧ --hp-hz в спектрограмме (Docs/04 §4 п.3)
        mag[:, i] = np.sqrt(acc)
        ft[i] = t[i * hop + win // 2]
    db = 20.0 * np.log10(np.maximum(mag, 1e-9))
    return freqs, mag, db, ft


def detect_vibration_intervals(stfts, sample_rate_hz, fmin, fmax, hp_hz=0.0,
                               max_intervals=DEFAULT_MAX_INTERVALS):
    """Авто-выбор ТОНАЛЬНЫХ (резонансных) интервалов по спектрограмме
    (Docs/04 §4 п.4). Прежний ранг по broadband-энергии в полосе ослеплен:
    короткий шок 5..12 г даёт энергию на порядки выше steady-вибрации 0.02 г,
    поэтому ранг заменён на тональность кадра:

      peak_amp(t)  = max_f |S(f,t)|  в полосе [fmin, fmax];
      noise_floor(t) = median_f |S(f,t)| в той же полосе (глобальный уровень шума);
      cont(f,t)    = бегущая медиана |S(f,t)| по частоте (_spectral_continuum), т.е.
                     локальный континуум ПОД вершиной;
      tonal_ratio(t) = peak_amp(t) / max(cont(f_peak(t),t), TONAL_FLOOR_EPS)
                     (12 дБ == TONAL_RATIO_MIN = 4.0);
      кадр тонально-активен, если tonal_ratio >= TONAL_RATIO_MIN И
      peak_amp >= max(TONAL_PEAK_FLOOR_MULT * median(noise_floor) по всему участку,
                      TONAL_MIN_ABS_G)
      (широкополосный импульс имеет плоский спектр -> континуум под вершиной равен
      самой вершине -> tonal_ratio ~ 1 -> отбраковывается, хотя его энергия
      максимальна; наклонный 1/f-хвост утечки к низким частотам тоже отбраковывается,
      остаток округления тихого кадра — абсолютным порогом вершины).

    Смежные активные кадры с разрывом <= TONAL_MERGE_GAP_S сливаются (короткий
    провал амплитуды не рывает один тест). Обязательны длительность
    >= TONAL_MIN_DURATION_S (устойчивый тест) и частота пика > ZOOM_MIN_FREQ_HZ
    (вибрация, а не медленный дрейф; узкий резонансный пик не отбраковывается —
    ширина полосы только сообщается). Кандидаты короче TONAL_MIN_DURATION_S
    допускаются лишь как откат, если устойчивых интервалов нет вообще.
    Ранг — tonal_score = median(tonal_ratio в интервале) * sqrt(длительность),
    а НЕ энергия. stfts — по одному entry на участок (через дырку не сшиваем).
    hp_hz — нижняя граница поиска (тот же ФВЧ, что и в БПФ).
    Возвращает список dict(t0, t1, duration, f_peak, bandwidth, strength,
    tonal_ratio, tonal_ratio_max, tonal_score, seg), отсортированный по t0."""
    step = STFT_HOP / float(sample_rate_hz)
    max_intervals = max(MAX_INTERVALS_MIN, min(MAX_INTERVALS_MAX, int(max_intervals)))
    cand = []
    for num, (freqs, mag, db, ft) in enumerate(stfts, start=1):
        lo_lim = max(float(fmin), float(hp_hz))
        band = (freqs >= lo_lim) & (freqs <= fmax)
        if not np.any(band) or mag.shape[1] == 0:
            continue
        band_mag = mag[band, :]                     # |S(f,t)| в полосе
        peak = band_mag.max(axis=0)                 # peak_amp(t)
        floor = np.median(band_mag, axis=0)         # noise_floor(t) по всей полосе
        cont = _spectral_continuum(band_mag)        # континуум под вершиной
        kpk = np.argmax(band_mag, axis=0)
        under = cont[kpk, np.arange(len(peak))]
        ratio = peak / np.maximum(under, TONAL_FLOOR_EPS)   # тональность кадра
        global_floor = float(np.median(floor))
        peak_gate = max(TONAL_PEAK_FLOOR_MULT * global_floor, TONAL_MIN_ABS_G)
        active = (ratio >= TONAL_RATIO_MIN) & (peak >= peak_gate)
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
            if merged and (ft[g[0]] - ft[merged[-1][1]]) <= TONAL_MERGE_GAP_S:
                merged[-1][1] = g[1]
            else:
                merged.append(g)
        band_freqs = freqs[band]
        for i0, i1 in merged:
            t0 = ft[i0]
            t1 = ft[i1] + step
            dur = float(t1 - t0)
            if dur < TONAL_FALLBACK_DURATION_S:
                continue
            mspec = band_mag[:, i0:i1 + 1].mean(axis=1)   # спектр интервала
            k = int(np.argmax(mspec))
            pmax = float(mspec[k])
            f_peak = float(band_freqs[k])
            if pmax <= 0.0:
                continue
            if k == 0 or k == len(mspec) - 1:
                # Пик на границе полосы — монотонный хвост утечки к постоянным/низким
                # частотам, а не резонансная линия: отбраковка с сообщением (запрет
                # молчаливых замен, Docs/04 §4 п.4).
                print("[PLOT] NOTE: кандидат %.3f..%.3f с отбракован: вершина %.2f Гц "
                      "на границе полосы %.1f..%.1f Гц (хвост низкой частоты, не "
                      "резонансная линия)" % (t0, t1, f_peak, lo_lim, fmax))
                continue
            if f_peak < ZOOM_MIN_FREQ_HZ:
                continue
            half = 0.5 * pmax
            lo = k
            while lo > 0 and mspec[lo - 1] >= half:
                lo -= 1
            hi = k
            while hi < len(mspec) - 1 and mspec[hi + 1] >= half:
                hi += 1
            bw = float(band_freqs[hi] - band_freqs[lo])
            cand.append({"t0": float(t0), "t1": float(t1), "duration": dur,
                         "f_peak": f_peak, "bandwidth": bw,
                         "strength": float(peak[i0:i1 + 1].max()),
                         "tonal_score": float(np.median(ratio[i0:i1 + 1]))
                                          * math.sqrt(dur),
                         "tonal_ratio": float(np.median(ratio[i0:i1 + 1])),
                         "tonal_ratio_max": float(ratio[i0:i1 + 1].max()),
                         "seg": num})
    sustained = [d for d in cand if d["duration"] >= TONAL_MIN_DURATION_S]
    pool = sustained if sustained else cand
    pool.sort(key=lambda d: -d["tonal_score"])
    picked = pool[:max_intervals]
    picked.sort(key=lambda d: d["t0"])
    return picked


def refine_tone_hz(v, hann, sample_rate_hz, freq_hz, min_hz=0.0):
    """Уточнение частоты и амплитуды тона прямым ДПХ (off-bin) на окне Ханна с
    масштабом 2/sum(hann): вершина между бинами занижается (scalloping loss),
    поэтому амплитуда снимается на уточнённой частоте (Docs/04 §4 п.3).
    min_hz — нижняя граница уточнения (ФВЧ --hp-hz): возвращённая частота не
    может быть ниже min_hz."""
    length = len(v)
    n = np.arange(length, dtype=np.float64)
    weighted = v * hann
    norm = 2.0 / hann.sum()
    df = float(sample_rate_hz) / float(length)

    def amp(f):
        if f <= 0.0:
            return 0.0
        return norm * abs(np.dot(weighted, np.exp(-2j * np.pi * f * n / float(sample_rate_hz))))

    best_f = max(float(freq_hz), float(min_hz))
    best_a = amp(best_f)
    for k in range(-3, 4):
        f = max(best_f + k * df, float(min_hz))
        a = amp(f)
        if a > best_a:
            best_a, best_f = a, f
    for k in range(-10, 11):
        f = max(best_f + k * (df / 20.0), float(min_hz))
        a = amp(f)
        if a > best_a:
            best_a, best_f = a, f
    return best_f, best_a


def zoom_spectrum(ac, sample_rate_hz, t0, t1, fmin, fmax, nfft, hp_hz=0.0):
    """Высокоразрешающий БПФ одного интервала внутри ОДНОГО участка: отбор по
    номинальному времени (индекс / эффективная частота), DC removal (среднее
    интервала), окно Ханна по фактической длине, zero-padding до >= nfft,
    масштаб 2/sum(hann) (Docs/04 §4 п.3). hp_hz — ФВЧ обнулением бинов ПЕРЕД
    выбором вершины (Docs/04 §4 п.3), поэтому медленный дрейф не маскирует
    вибрационный пик. Возвращает (freqs, {"x","y","z": mag}, {axis: (Hz, g)},
    length) либо None."""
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
    if hp_hz > 0.0:
        first_bin, _ = hp_first_bin(hp_hz, n, sample_rate_hz)
        for name in ("x", "y", "z"):
            mags[name][:first_bin] = 0.0
    peaks = {}
    for name in ("x", "y", "z"):
        mag = mags[name]
        band = (freqs >= fmin) & (freqs <= fmax)
        if hp_hz > 0.0:
            band = band & (freqs >= hp_hz)
        if not np.any(band) or float(mag[band].max()) <= 0.0:
            peaks[name] = (0.0, 0.0)
            continue
        idx = int(np.argmax(np.where(band, mag, -1.0)))
        f0 = float(freqs[idx])
        peaks[name] = refine_tone_hz(data[name], hann, sample_rate_hz, f0,
                                     min_hz=max(float(fmin), float(hp_hz)))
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
    """Графический разбор (Docs/04 §4 п.4), три ряда компоновки constrained_layout
    (фигура FIG_SIZE_IN дюймов, PLOT_DPI dpi, ряды gs[3, max(1, n_intervals)] с
    height_ratios GRID_HEIGHT_RATIOS), поэтому заголовки и подписи осей не
    наезжают друг на друга:
      1) gs[0, :]   AC временной ряд X/Y/Z (g, среднее вычтено на участке), пунктир —
                    границы участков (OVERFLOW / SENSOR_OVR / дырка по sample_index),
                    каждый выбранный интервал подсвечен axvspan своим цветом;
      2) gs[1, :]   спектрограмма |S| = sqrt(Sx^2+Sy^2+Sz^2) в dBg (окно Ханна 1024,
                    hop 256, inferno) в полосе [fmin, fmax] с перцентильной обрезкой
                    шкалы (p10..p99.5) и отдельной шкалой colorbar; границы
                    интервалов — вертикальный пунктир тем же цветом;
      3) gs[2, i]   по одному ЗУМ-БПФ (Hann, zero-padding >= %d) на каждый
                    выбранный интервал, рядом по горизонтали: ось X ограниченна
                    [f_peak - zoom_span, f_peak + zoom_span] в пределах [fmin, fmax],
                    заголовок — время интервала, уточнённая частота пика и амплитуда
                    dominant-оси (g), окрашенный в цвет интервала; легенда — пик и
                    амплитуда каждой оси.
    sample_rate_hz — ЭФФЕКТИВНАЯ частота (measured_odr_mhz / --nominal-odr,
    Docs/04 §2 @0x20): и время, и частоты панелей строятся по ней. ФВЧ args.hp_hz
    применяется к спектрограмме и к зум-БПФ так же, как к файловому БПФ.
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
    hp = float(getattr(args, "hp_hz", DEFAULT_HP_HZ))
    stfts = [segment_stft(t, x, y, z, sample_rate_hz, STFT_WIN, STFT_HOP, hp_hz=hp)
             for (t, x, y, z) in ac]

    max_iv = max(MAX_INTERVALS_MIN, min(MAX_INTERVALS_MAX,
                                        int(getattr(args, "max_intervals",
                                            DEFAULT_MAX_INTERVALS))))
    zoom_span = float(getattr(args, "zoom_span", DEFAULT_ZOOM_SPAN_HZ))

    det = []
    if args.t_start is not None or args.t_end is not None:
        if args.t_start is None or args.t_end is None or args.t_end <= args.t_start:
            print("[PLOT] ERR: --t-start и --t-end обязаны быть парой, --t-end > --t-start",
                  file=sys.stderr)
            return 1, []
        windows = [(float(args.t_start), float(args.t_end))]
        mode = "ручной (одно окно пользователя)"
    else:
        det = detect_vibration_intervals(stfts, sample_rate_hz, args.fmin, args.fmax,
                                         hp_hz=hp, max_intervals=max_iv)
        windows = [(d["t0"], d["t1"]) for d in det]
        mode = ("авто (тональность: peak_amp >= %.1f = %.1f дБ над медианой спектра "
                "кадра и >= %.1f x глобальной медианы шума; слияние кадров <= %.2f с; "
                "ранг median(tonal_ratio)*sqrt(t); устойчивые >= %.2f с, откат "
                ">= %.2f с; не более %d)"
                % (TONAL_RATIO_MIN, 20.0 * math.log10(TONAL_RATIO_MIN),
                   TONAL_PEAK_FLOOR_MULT, TONAL_MERGE_GAP_S, TONAL_MIN_DURATION_S,
                   TONAL_FALLBACK_DURATION_S, max_iv))
        for d in det:
            print("[PLOT] тон-интервал %.3f..%.3f с (%.2f с, участок %d): пик %.2f Гц "
                  "(-3 дБ %.1f Гц), вершина %.4f g, тональность медиана %8.1f "
                  "(макс %8.1f), ранг %.1f"
                  % (d["t0"], d["t1"], d["duration"], d["seg"], d["f_peak"],
                     d["bandwidth"], d["strength"], d["tonal_ratio"],
                     d["tonal_ratio_max"], d["tonal_score"]))
        if not windows:
            best = None
            for i, (freqs, mag, db, ft) in enumerate(stfts):
                if mag.shape[1] == 0:
                    continue
                band = (freqs >= args.fmin) & (freqs <= args.fmax)
                if not np.any(band):
                    continue
                peak = mag[band, :].max(axis=0)   # peak_amp(t), не энергия
                k = int(np.argmax(peak))
                if best is None or peak[k] > best[0]:
                    best = (float(peak[k]), float(ft[k]))
            if best is None:
                print("[PLOT] ERR: спектрограмма пуста — интервал не выбран", file=sys.stderr)
                return 1, []
            t_lo = min(a[0][0] for a in ac)
            t_hi = max(a[0][-1] for a in ac)
            w0 = max(t_lo, best[1] - 1.0)
            w1 = min(t_hi, best[1] + 1.0)
            if w1 <= w0:
                w1 = w0 + TONAL_FALLBACK_DURATION_S
            windows = [(w0, w1)]
            mode = "авто (тональных транзиентов с пиком выше %.1f Гц и вершиной >= %.1f x " \
                   "медианы шума нет, взят кадр с наибольшей вершиной %.3f..%.3f с)" % (
                       ZOOM_MIN_FREQ_HZ, TONAL_PEAK_FLOOR_MULT, w0, w1)

    print("[PLOT] частота осей: %.3f Гц (эффективная: measured ODR по умолчанию, "
          "Docs/04 §2 @0x20), ФВЧ: %s"
          % (sample_rate_hz,
             "отключён (--hp-hz 0)" if hp <= 0.0 else "%.2f Гц" % hp))
    print("[PLOT] интервалы (%s): %s"
          % (mode, ", ".join("%.3f..%.3f с" % (w[0], w[1]) for w in windows)))
    iv_colors = [INTERVAL_COLORS[i % len(INTERVAL_COLORS)] for i in range(len(windows))]
    iv_hint = []
    for (t0, t1) in windows:
        hint = None
        for d in det:
            if abs(d["t0"] - t0) <= 1e-9 and abs(d["t1"] - t1) <= 1e-9:
                hint = d
                break
        iv_hint.append(hint)

    spectra = []
    summary = []
    iv_best = []          # по окну: (участок, ось, Гц, g) strongest-пика либо None
    for wi, (t0, t1) in enumerate(windows, start=1):
        got = []
        for i, a in enumerate(ac):
            res = zoom_spectrum(a, sample_rate_hz, t0, t1, args.fmin, args.fmax,
                                ZOOM_NFFT, hp_hz=hp)
            if res is not None:
                got.append((i + 1, res))
        if not got:
            print("[PLOT] WARN: в окне %.3f..%.3f с нет участка с >= %d сэмплами — "
                  "нижняя панель пустая" % (t0, t1, ZOOM_MIN_SAMPLES))
        spectra.append(got)
        best = None
        for (seg_i, (freqs, mags, peaks, length)) in got:
            top = max(peaks.items(), key=lambda kv: kv[1][1])
            if best is None or top[1][1] > best[3]:
                best = (seg_i, top[0], top[1][0], top[1][1])
            print("[PLOT] окно %d (участок %d, %.3f..%.3f с, %d сэмплов): "
                  "X %.2f Hz %8.4f g | Y %.2f Hz %8.4f g | Z %.2f Hz %8.4f g"
                  % (wi, seg_i, t0, t1, length,
                     peaks["x"][0], peaks["x"][1], peaks["y"][0], peaks["y"][1],
                     peaks["z"][0], peaks["z"][1]))
            summary.append({"window": (t0, t1), "segment": seg_i,
                            "samples": length, "peaks": peaks})
        iv_best.append(best)

    ncols = max(1, len(windows))
    from matplotlib.ticker import MaxNLocator
    # constrained_layout по умолчанию: заголовки, деления и подписи каждого ряда входят
    # в границы фигуры. Принудительные поля (set_constrained_layout_pads) при трёх рядах
    # схлопывают высоту осей до нуля (UserWarning) — проверено, умолчания лучше.
    fig = plt.figure(figsize=FIG_SIZE_IN, dpi=PLOT_DPI, constrained_layout=True)
    grid = fig.add_gridspec(3, ncols, height_ratios=list(GRID_HEIGHT_RATIOS))
    ax_t = fig.add_subplot(grid[0, :])
    ax_s = fig.add_subplot(grid[1, :])
    axes_f = [fig.add_subplot(grid[2, i]) for i in range(ncols)]

    axis_colors = (("x", "X", "#d62728"), ("y", "Y", "#2ca02c"), ("z", "Z", "#1f77b4"))
    for i, (t, x, y, z) in enumerate(ac):
        arr = {"x": x, "y": y, "z": z}
        for key, label, col in axis_colors:
            ax_t.plot(t, arr[key], color=col, lw=0.7,
                      label=(label if i == 0 else None))
    mark_labeled = False
    for seg in segments:
        for (idx, flags) in seg.gap_marks:
            kind = []
            if flags & FLAG_OVERFLOW:
                kind.append("OVERFLOW")
            if flags & FLAG_SENSOR_OVR:
                kind.append("SENSOR_OVR")
            if not kind:
                kind.append("дырка")
            ax_t.axvline(idx / float(sample_rate_hz), color="0.35", ls="--", lw=0.9,
                         label=(None if mark_labeled else "граница участка (%s)"
                                % ", ".join(kind)))
            mark_labeled = True
    for w, (t0, t1) in enumerate(windows):
        hint = iv_hint[w]
        tag = " (%.1f Гц)" % hint["f_peak"] if hint is not None else ""
        ax_t.axvspan(t0, t1, color=iv_colors[w], alpha=0.18,
                     label="интервал %d: %.3f..%.3f с%s" % (w + 1, t0, t1, tag))
    ax_t.set_xlim(min(a[0][0] for a in ac), max(a[0][-1] for a in ac))
    ax_t.set_ylabel("a, g (AC)")
    ax_t.set_title("1. Временной ряд AC (ось X: t, с; среднее вычтено на участке): "
                   "пунктир — границы участков, полосы — интервалы", fontsize=9)
    ax_t.xaxis.set_major_locator(MaxNLocator(nbins=10))
    ax_t.tick_params(labelsize=CL_TICK_LABELSIZE)
    ax_t.legend(loc="upper right", fontsize=7, ncol=2)

    db_band = []
    for (freqs, mag, db, ft) in stfts:
        if mag.shape[1] == 0:
            continue
        db_band.append(db[(freqs >= args.fmin) & (freqs <= args.fmax), :].ravel())
    if db_band:
        all_db = np.concatenate(db_band)
        vmin = float(np.percentile(all_db, SPECTRUM_DB_VMIN_PCT))
        vmax = float(np.percentile(all_db, SPECTRUM_DB_VMAX_PCT))
        if vmax <= vmin + SPECTRUM_DB_MIN_SPAN:
            mid = 0.5 * (vmin + vmax)          # перцентили слились: не нулевой разбор
            vmin = mid - 0.5 * SPECTRUM_DB_MIN_SPAN
            vmax = mid + 0.5 * SPECTRUM_DB_MIN_SPAN
    else:
        vmin, vmax = -80.0, 0.0
    im = None
    for (freqs, mag, db, ft) in stfts:
        if mag.shape[1] == 0:
            continue
        got = ax_s.imshow(db, extent=(float(ft[0]), float(ft[-1]),
                                      float(freqs[0]), float(freqs[-1])),
                          aspect="auto", origin="lower", cmap="inferno",
                          vmin=vmin, vmax=vmax, interpolation="nearest")
        if im is None:
            im = got
    ax_s.set_ylim(args.fmin, args.fmax)
    ax_s.set_ylabel("f, Гц")
    ax_s.set_title("2. Спектрограмма |S| = sqrt(Sx2+Sy2+Sz2), dBg (ось X: t, с; Hann %d, "
                   "hop %d, шкала p%.1f..p%.1f)"
                   % (STFT_WIN, STFT_HOP, SPECTRUM_DB_VMIN_PCT, SPECTRUM_DB_VMAX_PCT),
                   fontsize=9)
    ax_s.xaxis.set_major_locator(MaxNLocator(nbins=10))
    ax_s.yaxis.set_major_locator(MaxNLocator(nbins=8))
    ax_s.tick_params(labelsize=CL_TICK_LABELSIZE)
    if im is not None:
        cbar = fig.colorbar(im, ax=ax_s, pad=0.01)
        cbar.set_label("dBg", fontsize=8)
        cbar.ax.tick_params(labelsize=CL_TICK_LABELSIZE)
    for w, (t0, t1) in enumerate(windows):
        ax_s.axvline(t0, color=iv_colors[w], ls="--", lw=1.0)
        ax_s.axvline(t1, color=iv_colors[w], ls="--", lw=1.0)
        best = iv_best[w] if w < len(iv_best) else None
        if best is None and iv_hint[w] is not None:
            best = (iv_hint[w]["seg"], "band", iv_hint[w]["f_peak"],
                    iv_hint[w]["strength"])
        if best is not None:
            # Метка интервала — в верхней полосе спектрограммы (внутри осей): на кривой
            # пика или под осью она столкнулась бы с делениями (Docs/04 §4 п.4).
            ax_s.annotate("%s %.1f Гц" % (best[1].upper(), best[2]),
                          xy=(0.5 * (t0 + t1), ANNOT_Y_FRAC),
                          xycoords=("data", "axes fraction"), annotation_clip=True,
                          ha="center", va="top", color=iv_colors[w], fontsize=8)

    tight = ncols >= 4                      # узкие панели нижнего ряда: компактный текст
    fs_title = 6 if tight else 8
    fs_legend = 6 if tight else 7
    for w in range(ncols):
        ax_f = axes_f[w]
        col_iv = iv_colors[w]
        t0, t1 = windows[w]
        best = iv_best[w] if w < len(iv_best) else None
        f_center = best[2] if best is not None else (
            iv_hint[w]["f_peak"] if iv_hint[w] is not None else None)
        if f_center is None:
            lo, hi = args.fmin, args.fmax
        else:
            lo = max(args.fmin, f_center - zoom_span)
            hi = min(args.fmax, f_center + zoom_span)
            if hi <= lo:
                lo, hi = args.fmin, args.fmax
        for (seg_i, (freqs, mags, peaks, length)) in spectra[w]:
            main = best is not None and seg_i == best[0]
            for key, label, col in axis_colors:
                ax_f.plot(freqs, mags[key], color=col, lw=1.0 if main else 0.6,
                          alpha=1.0 if main else 0.35,
                          label=((("%s %.1fHz %.4fg" if tight else
                                   "%s: %.1f Гц / %.4f g")
                                  % (label, peaks[key][0], peaks[key][1]))
                                 if main else None))
        if best is not None:
            ax_f.axvline(best[2], color="0.2", ls="--", lw=0.9)
            ax_f.set_title((("3.%d %.1f-%.1fс %.0fГц %.4fg" if tight else
                             "3.%d %.2f..%.2f с | %s %.2f Гц / %.4f g")
                            % ((w + 1, t0, t1, best[2], best[3]) if tight else
                               (w + 1, t0, t1, best[1].upper(), best[2], best[3]))),
                           color=col_iv, fontsize=fs_title)
        else:
            ax_f.set_title("3.%d %.2f..%.2f с: нет данных" % (w + 1, t0, t1),
                           color=col_iv, fontsize=fs_title)
        ax_f.set_xlim(lo, hi)
        ax_f.set_xlabel("f, Гц", fontsize=fs_title)
        if w == 0:
            ax_f.set_ylabel("|S|, g")
        ax_f.xaxis.set_major_locator(MaxNLocator(nbins=4 if tight else CL_TICK_NBINS_X))
        ax_f.yaxis.set_major_locator(MaxNLocator(nbins=3 if tight else CL_TICK_NBINS_Y))
        ax_f.tick_params(labelsize=fs_legend)
        ax_f.legend(loc="upper right", fontsize=fs_legend)

    fig.suptitle("%s: %.3f Гц (эфф.), полоса %.1f..%.1f Гц, ФВЧ %s, участков %d, "
                 "интервалов %d, зум ±%.0f Гц (Hann, nfft >= %d)"
                 % (file_label, sample_rate_hz, args.fmin, args.fmax,
                    "выкл" if hp <= 0.0 else "%.2f Гц" % hp, len(segments),
                    len(windows), zoom_span, ZOOM_NFFT), fontsize=10)
    rc = 0
    if args.plot_out:
        try:
            # constrained_layout уже включает заголовки и подписи в границы фигуры;
            # bbox_inches="tight" пересчитывает компоновку и схлопывает размеры рядов
            # (UserWarning: constrained_layout not applied).
            fig.savefig(args.plot_out, dpi=PLOT_DPI)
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


def build_file_header_bytes(lsb_per_g, sample_rate_hz, fs_g=16,
                            measured_odr_mhz=0, reset_cause=0):
    """Заголовок файла по Docs/04 §2, включая новые поля @0x20/@0x24."""
    hdr = bytearray(FILE_HEADER_SIZE)
    struct.pack_into(FILE_HEADER_FMT, hdr, 0, MAGIC, VLOG_VERSION, FILE_HEADER_SIZE,
                     sample_rate_hz, fs_g, lsb_per_g, BMI160_ACC_CONF,
                     BMI160_ACC_RANGE, BMI160_FIFO_CFG0, BMI160_FIFO_CFG1,
                     BLOCK_SIZE, MAX_SAMPLES_PER_BLOCK, BMI160_CHIP_ID,
                     measured_odr_mhz, reset_cause, 0)
    # measured_odr_mhz (@0x20) и reset_cause (@0x24) обязаны быть упакованы ДО
    # расчёта hdr_crc32: они входят в покрытие CRC 0x00..0x3B (Docs/04 §2).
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
        checks.append(("интервалы %s с не пересекаются, каждый >= %.2f с (устойчивый "
                       "тест), упорядочены по времени"
                       % ([("%.2f..%.2f" % tt) for tt in times], TONAL_MIN_DURATION_S),
                       times[0][1] <= times[1][0]
                       and all((b - a) >= TONAL_MIN_DURATION_S for (a, b) in times)
                       and times[0][0] > 0.0
                       and times[0][0] < 4.0 and times[1][0] > 8.0))
        amps = [d["strength"] for d in det]
        scores = [d["tonal_score"] for d in det]
        checks.append(("вершины интервалов %.4f g > %.4f g (0.8 g > 0.6 g), тональные "
                       "ранги %s (median(tonal_ratio)*sqrt(t)) все >= %.1f"
                       % (max(amps), min(amps), [round(s, 1) for s in scores],
                          TONAL_RATIO_MIN),
                       max(amps) > min(amps)
                       and all(s >= TONAL_RATIO_MIN * TONAL_MIN_DURATION_S ** 0.5
                               for s in scores)))
    return checks


# --- синтетические файлы этапа ODR / HPF / SPIKE ---
ST_MO_BLOCKS = 20                  # 13600 сэмплов: хватает на одно окно 8192
ST_MO_TRUE_RATE_HZ = 1616.0        # физическая частота, с которой сыпанул датчик
ST_MO_MEASURED_MHZ = 1616000       # Docs/04 §2 @0x20 (мГц)
ST_MO_RESET_CAUSE = 0x11           # Docs/04 §2 @0x24: 0x01|0x10 = IWDG|POR
                                   # (маска из постановки; PIN|POR по той же таблице = 0x18)


def build_measured_odr_bytes(lsb_per_g=DEFAULT_LSB_PER_G):
    """Номинал в заголовке 1600 Гц, но сэмплы реально сгенерированы на 1616.000 Гц
    (t = n / 1616.0): ODR датчика измерен TIM2 и записан в @0x20. Проверяет, что
    коррекция эффективной частотой реальна, а не декоративна (Docs/04 §2 @0x20)."""
    out = bytearray(build_file_header_bytes(lsb_per_g, DEFAULT_SAMPLE_RATE_HZ,
                                            measured_odr_mhz=ST_MO_MEASURED_MHZ,
                                            reset_cause=ST_MO_RESET_CAUSE))
    for seq in range(ST_MO_BLOCKS):
        index = seq * MAX_SAMPLES_PER_BLOCK
        samples = []
        for i in range(MAX_SAMPLES_PER_BLOCK):
            # сетка sample_index — номинальная (Docs/04 §3), физическое время —
            # деление на ИЗМЕРЕННУЮ частоту:
            t = (index + i) / ST_MO_TRUE_RATE_HZ
            s = math.sin(2.0 * math.pi * ST_SINE_HZ * t)
            samples.append((i16((ST_DC_G + ST_AMP_X_G * s) * lsb_per_g),
                            i16((ST_DC_G + ST_AMP_Y_G * s) * lsb_per_g),
                            i16(ST_Z_DC_G * lsb_per_g)))
        out += build_block_bytes(seq, index, MAX_SAMPLES_PER_BLOCK, 0, 25, samples)
    return bytes(out)


def run_measured_odr_tests():
    """Docs/04 §2 @0x20/@0x24: разбор новых полей заголовка и коррекция частоты."""
    data = build_measured_odr_bytes()
    warnings = []
    header = parse_file_header(data, warnings)
    blocks, stats = parse_blocks(data, warnings)
    segs = build_segments(blocks, header["lsb_per_g"], [])
    odr_warnings = []
    eff = effective_rate_hz(header, False, odr_warnings)
    nom_warnings = []
    forced = effective_rate_hz(header, True, nom_warnings)
    checks = []
    checks.append(("новый заголовок принят: hdr_crc32 валиден (@0x20/@0x24 внутри "
                   "0x00..0x3B), measured_odr_mhz=%d, reset_cause=0x%02X, header_ok=%s"
                   % (header.get("measured_odr_mhz", -1), header.get("reset_cause", -1),
                      header["header_ok"]),
                   header["header_ok"]
                   and header["measured_odr_mhz"] == ST_MO_MEASURED_MHZ
                   and header["reset_cause"] == ST_MO_RESET_CAUSE))
    checks.append(("effective rate = измеренная %.3f Гц (номинал %d Гц); "
                   "--nominal-odr -> %.1f Гц" % (eff, DEFAULT_SAMPLE_RATE_HZ, forced),
                   abs(eff - ST_MO_TRUE_RATE_HZ) <= 1e-9
                   and abs(forced - float(DEFAULT_SAMPLE_RATE_HZ)) <= 1e-9))
    res_m = analyse_segments(segs, eff, DEFAULT_FFT_LEN, [], None, hp_hz=DEFAULT_HP_HZ)
    res_n = analyse_segments(segs, forced, DEFAULT_FFT_LEN, [], None,
                             hp_hz=DEFAULT_HP_HZ)
    if res_m and res_n:
        fx_m, ax_m = res_m[0]["peaks"]["x"]
        fx_n, ax_n = res_n[0]["peaks"]["x"]
        # При разборе с номиналом 1600 Гц тон, реально отсчитанный на 1616 Гц,
        # уходит ВНИЗ на 1600/1616: 120 * 1600 / 1616 = %.2f Гц.
        want_n = ST_SINE_HZ * DEFAULT_SAMPLE_RATE_HZ / ST_MO_TRUE_RATE_HZ
        checks.append(("измеренный ODR: X пик %.2f Hz / %.4f g (ожид. %.2f Hz / %.1f g, "
                       "допуск 1.0 Гц и 0.03 g)" % (fx_m, ax_m, ST_SINE_HZ, ST_AMP_X_G),
                       abs(fx_m - ST_SINE_HZ) <= 1.0 and abs(ax_m - ST_AMP_X_G) <= 0.03))
        checks.append(("--nominal-odr: X пик %.2f Hz / %.4f g -> ошибка %+0.2f Гц "
                       "(ожидаем %.2f Hz = 120*1600/1616, расхождение с истиной "
                       "%.2f Гц >= 1.0 Гц): коррекция реальна"
                       % (fx_n, ax_n, fx_n - ST_SINE_HZ, want_n,
                          abs(fx_n - ST_SINE_HZ)),
                       abs(fx_n - want_n) <= 1.0 and abs(fx_n - ST_SINE_HZ) >= 1.0))
    rc_11 = reset_cause_text(0x11)
    rc_18 = reset_cause_text(0x18)
    rc_all = reset_cause_text(0x3F)
    checks.append(("reset_cause_text(0x11) = %s: по таблице Docs/04 §2 (0x01 IWDG, "
                   "0x02 WWDG, 0x04 SFTR, 0x08 PIN, 0x10 POR, 0x20 BOR) это IWDG+POR; "
                   "названы именно они" % rc_11,
                   "IWDG" in rc_11 and "POR" in rc_11
                   and all(n not in rc_11 for n in ("WWDG", "SFTR", "PIN", "BOR"))))
    checks.append(("reset_cause_text(0x18) = %s: PIN и POR названы, IWDG нет; полная "
                   "маска 0x3F = %s; пустая = %s"
                   % (rc_18, rc_all, reset_cause_text(0)),
                   "PIN" in rc_18 and "POR" in rc_18 and "IWDG" not in rc_18
                   and all(name in rc_all for _, name in RESET_CAUSE_NAMES)
                   and reset_cause_text(0) == "0x00 (нет данных)"
                   and reset_cause_text(0x80).endswith("0x80?)")))
    return checks


ST_DRIFT_BLOCKS = 18               # 12240 сэмплов: окно 8192 помещается
ST_DRIFT_BASE_G = 1.0              # постоянная составляющая
ST_DRIFT_TILT_HZ = 0.2             # медленный наклон руки (Docs/04 §4 п.3)
ST_DRIFT_TILT_G = 0.5              # большая амплитуда: маскирует полезный тон
ST_DRIFT_TONE_G = 0.2              # реальная вибрация 120 Гц только на X
DRIFT_MASKED_MAX_G = 0.001         # верхняя амплитуда замаскированного дрейфа (Y/Z)


def build_drift_bytes(lsb_per_g=DEFAULT_LSB_PER_G,
                      sample_rate_hz=DEFAULT_SAMPLE_RATE_HZ):
    """DC 1.0 g + большой медленный дрейф 0.5 g @ 0.2 Гц на всех осях + настоящая
    вибрация 0.2 g @ 120 Гц только на X. Проверяет ФВЧ --hp-hz (Docs/04 §4 п.3)."""
    out = bytearray(build_file_header_bytes(lsb_per_g, sample_rate_hz))
    for seq in range(ST_DRIFT_BLOCKS):
        samples = []
        for i in range(MAX_SAMPLES_PER_BLOCK):
            t = (seq * MAX_SAMPLES_PER_BLOCK + i) / float(sample_rate_hz)
            tilt = ST_DRIFT_TILT_G * math.sin(2.0 * math.pi * ST_DRIFT_TILT_HZ * t)
            tone = ST_DRIFT_TONE_G * math.sin(2.0 * math.pi * ST_SINE_HZ * t)
            samples.append((i16((ST_DRIFT_BASE_G + tilt + tone) * lsb_per_g),
                            i16((ST_DRIFT_BASE_G + tilt) * lsb_per_g),
                            i16((ST_DRIFT_BASE_G + tilt) * lsb_per_g)))
        out += build_block_bytes(seq, seq * MAX_SAMPLES_PER_BLOCK,
                                 MAX_SAMPLES_PER_BLOCK, 0, 26, samples)
    return bytes(out)


def run_drift_tests():
    """ФВЧ --hp-hz (Docs/04 §4 п.3): медленный дрейф не должен маскировать пик."""
    data = build_drift_bytes()
    warnings = []
    header = parse_file_header(data, warnings)
    blocks, stats = parse_blocks(data, warnings)
    segs = build_segments(blocks, header["lsb_per_g"], [])
    rate = effective_rate_hz(header, False, [])
    res_hp = analyse_segments(segs, rate, DEFAULT_FFT_LEN, [], None,
                              hp_hz=DEFAULT_HP_HZ)
    res_off = analyse_segments(segs, rate, DEFAULT_FFT_LEN, [], None, hp_hz=0.0)
    checks = []
    if not (res_hp and res_off):
        return [("участков БПФ для теста дрейфа не получилось (fft_len %d, сэмплов %d)"
                 % (DEFAULT_FFT_LEN, len(segs[0].x) if segs else 0), False)]
    f_hp = {name: res_hp[0]["peaks"][name] for name in ("x", "y", "z")}
    f_off = {name: res_off[0]["peaks"][name] for name in ("x", "y", "z")}
    checks.append(("ФВЧ %.1f Гц: X пик %.2f Hz / %.4f g (ожид. %.2f Hz / %.2f g, допуск "
                   "1.5 Гц и 0.05 g) — дрейф %.1f Гц masking не помешал"
                   % (DEFAULT_HP_HZ, f_hp["x"][0], f_hp["x"][1], ST_SINE_HZ,
                      ST_DRIFT_TONE_G, ST_DRIFT_TILT_HZ),
                   abs(f_hp["x"][0] - ST_SINE_HZ) <= 1.5
                   and abs(f_hp["x"][1] - ST_DRIFT_TONE_G) <= 0.05))
    small = max(f_hp["y"][1], f_hp["z"][1])
    checks.append(("ФВЧ %.1f Гц: Y/Z (только дрейф %.1f g @ %.1f Гц) дают пик не более "
                   "%.4f g (измерено %.4f / %.4f g) и частоту >= %.1f Гц: пики ниже ФВЧ "
                   "не сообщаются" % (DEFAULT_HP_HZ, ST_DRIFT_TILT_G, ST_DRIFT_TILT_HZ,
                                      DRIFT_MASKED_MAX_G, f_hp["y"][1], f_hp["z"][1],
                                      DEFAULT_HP_HZ),
                   small <= DRIFT_MASKED_MAX_G
                   and all(f_hp[n][0] >= DEFAULT_HP_HZ for n in ("x", "y", "z"))))
    checks.append(("--hp-hz 0: дрейф доминирует — X пик %.2f Hz / %.4f g (< %.1f Гц и "
                   "намного больше линии %.2f g: %.4f g), т.е. без ФВЧ полезный пик "
                   "тонет" % (f_off["x"][0], f_off["x"][1], 1.0, ST_DRIFT_TONE_G,
                              f_hp["x"][1]),
                   f_off["x"][0] < 1.0 and f_off["x"][1] >= 0.4
                   and f_off["x"][1] > 2.0 * f_hp["x"][1]))
    return checks


ST_SC_BLOCKS = 18                  # 12240 сэмплов
ST_SC_BASE_G = 1.0                 # спокойный фон
ST_SC_TONE_HZ = 10.0
ST_SC_TONE_G = 0.01
ST_SC_SPIKE_LSB = 12000            # Docs/04 §4: SPI-slew скачок (>> DEFAULT_SPIKE_LSB)
# Спикулы — ПОСЛЕДНИЙ сэмпл блока (j=679): возврат к фону приходится на межблочную
# границу, а межблочные переходы не проверяются (дырки lost > 0 / OVERFLOW реальны),
# поэтому ровно 3 превышения на 3 импульса.
ST_SC_SPIKE_AT = ((4, 679), (9, 679), (14, 679))
ST_SC_CLIP_POS_AT = ((2, 100), (6, 300), (11, 500))    # Y = +32767
ST_SC_CLIP_NEG_AT = ((3, 200), (7, 400), (12, 600))    # Y = -32768


def build_spike_clip_bytes(lsb_per_g=DEFAULT_LSB_PER_G,
                           sample_rate_hz=DEFAULT_SAMPLE_RATE_HZ):
    """Спокойный фон + ровно 3 одиночные SPI-спикулы на X (+12000 LSB) и ровно 6
    насыщенных сэмплов на Y (3 по +32767 и 3 по -32768) (Docs/04 §4, WARN-9)."""
    spike_at = {(s, j) for (s, j) in ST_SC_SPIKE_AT}
    clip_pos = {(s, j) for (s, j) in ST_SC_CLIP_POS_AT}
    clip_neg = {(s, j) for (s, j) in ST_SC_CLIP_NEG_AT}
    out = bytearray(build_file_header_bytes(lsb_per_g, sample_rate_hz))
    for seq in range(ST_SC_BLOCKS):
        samples = []
        for i in range(MAX_SAMPLES_PER_BLOCK):
            t = (seq * MAX_SAMPLES_PER_BLOCK + i) / float(sample_rate_hz)
            s = ST_SC_TONE_G * math.sin(2.0 * math.pi * ST_SC_TONE_HZ * t)
            x = i16((ST_SC_BASE_G + s) * lsb_per_g)
            y = i16((ST_SC_BASE_G + s) * lsb_per_g)
            z = i16((ST_SC_BASE_G + s) * lsb_per_g)
            if (seq, i) in spike_at:
                x += ST_SC_SPIKE_LSB          # одиночный выброс, следующий сэмпл — фон
            if (seq, i) in clip_pos:
                y = CLIP_POS_RAW
            elif (seq, i) in clip_neg:
                y = CLIP_NEG_RAW
            samples.append((x, y, z))
        out += build_block_bytes(seq, seq * MAX_SAMPLES_PER_BLOCK,
                                 MAX_SAMPLES_PER_BLOCK, 0, 27, samples)
    return bytes(out)


def run_spike_clip_tests():
    """Насыщение int16 и SPI slew gate (Docs/04 §4, WARN-9 прежнего SDloggerV3_1)."""
    data = build_spike_clip_bytes()
    warnings = []
    header = parse_file_header(data, warnings)
    blocks, stats = parse_blocks(data, warnings)
    clip = analyse_clipping(blocks)
    spikes = detect_spikes(blocks, DEFAULT_SPIKE_LSB)
    rate = effective_rate_hz(header, False, [])
    checks = []
    want_total = ST_SC_BLOCKS * MAX_SAMPLES_PER_BLOCK
    duty = {name: clip[name]["total"] / float(want_total) * 100.0
            for name in ("x", "y", "z")}
    rel_ok = all(abs(clip[n]["duty_pct"] - duty[n]) <= 1e-3 * duty[n]
                 for n in ("x", "y", "z") if duty[n] > 0.0)
    checks.append(("clipping: оба рельса считаются (raw == +32767 ИЛИ == -32768): "
                   "X pos/neg %d/%d, Y pos/neg %d/%d = всего %d (3 по +32767 и 3 по "
                   "-32768), Z %d/%d; ожидали Y pos=3 neg=3 total=6, X=Z=0"
                   % (clip["x"]["pos"], clip["x"]["neg"], clip["y"]["pos"],
                      clip["y"]["neg"], clip["y"]["total"], clip["z"]["pos"],
                      clip["z"]["neg"]),
                   clip["samples"] == want_total and stats["corrupt"] == 0
                   and clip["x"]["total"] == 0 and clip["z"]["total"] == 0
                   and clip["y"]["pos"] == 3 and clip["y"]["neg"] == 3
                   and clip["y"]["total"] == 6))
    checks.append(("clipping duty %%: Y %.6f %% == 6/%d*100 = %.6f %% (допуск 1e-3 "
                   "относительно)" % (clip["y"]["duty_pct"], want_total, duty["y"]),
                   rel_ok and clip["y"]["duty_pct"] > 0.0))
    checks.append(("SPI slew gate (порог %d LSB = %.3f g): X помечено %d (ожид. %d), "
                   "Y %d, Z %d — переходы с насыщенным концом в спикулу не считаются"
                   % (DEFAULT_SPIKE_LSB, DEFAULT_SPIKE_LSB / float(header["lsb_per_g"]),
                      spikes["counts"]["x"], len(ST_SC_SPIKE_AT), spikes["counts"]["y"],
                      spikes["counts"]["z"]),
                   spikes["counts"]["x"] == len(ST_SC_SPIKE_AT)
                   and spikes["counts"]["y"] == 0 and spikes["counts"]["z"] == 0
                   and spikes["total"] == len(ST_SC_SPIKE_AT)))
    w = spikes["worst"]
    checks.append(("worst spike: %s delta %d LSB @ sample_index %u (block #%u j=%u), "
                   "ожидаем |delta - %d| <= 4 LSB и j=679 (возврат за границей блока "
                   "не сравнивается)"
                   % (w["axis"].upper(), w["delta"], w["index"], w["seq"], w["j"],
                      ST_SC_SPIKE_LSB) if w else "worst spike не найден",
                   w is not None and abs(w["delta"] - ST_SC_SPIKE_LSB) <= 4
                   and all(item["j"] == 679 for item in spikes["flagged"])))
    segs_plain = build_segments(blocks, header["lsb_per_g"], [])
    segs_drop = build_segments(blocks, header["lsb_per_g"], [], spikes["by_block"])
    n_plain = sum(len(s.x) for s in segs_plain)
    n_drop = sum(len(s.x) for s in segs_drop)
    checks.append(("по умолчанию спикула НЕ выбрасывается: сэмплов в участках БПФ %d "
                   "(== %d разобранных), dropped %d"
                   % (n_plain, want_total, sum(s.dropped for s in segs_plain)),
                   n_plain == want_total and sum(s.dropped for s in segs_plain) == 0))
    checks.append(("--spike-drop: из БПФ исключено ровно %d сэмплов -> %d (%d - %d), "
                   "CSV как прежде содержит все %d"
                   % (spikes["total"], n_drop, want_total, spikes["total"], want_total),
                   n_drop == want_total - spikes["total"]
                   and sum(s.dropped for s in segs_drop) == spikes["total"]))
    res = analyse_segments(segs_plain, rate, DEFAULT_FFT_LEN, [], None,
                           hp_hz=DEFAULT_HP_HZ)
    seg_clip = res[0]["clip"] if res else {}
    checks.append(("clipping по участкам БПФ ([FFT] segment): X %d Y %d Z %d (ожид. "
                   "X0 Y%d Z0 для участка 0..%d)"
                   % (seg_clip.get("x", -1), seg_clip.get("y", -1),
                      seg_clip.get("z", -1), clip["y"]["total"], ST_SC_BLOCKS - 1),
                   seg_clip == {"x": 0, "y": clip["y"]["total"], "z": 0}))
    return checks


# --- синтетический файл «шок против тона» (Docs/04 §4 п.4) ---
SW_BLOCKS = 34                    # 23120 сэмплов = 14.45 с при 1600 Гц
SW_BASE_G = 1.0                   # фон: постоянная 1 g, переменной части нет
SW_SHOCK_AT_S = 9.0               # сильный короткий широкополосный шок (удар/рука)
SW_SHOCK_DUR_S = 0.2
SW_SHOCK_G = 10.0                 # 10 g: на порядки сильнее полезной вибрации
SW_TONE_G = 0.02                  # устойчивая резонансная вибрация, g ( Docs/04 §4 п.4)
# (начало с, длительность с, Гц, амплитуда g, ось) — три устойчивых резонанса
SW_TONES = ((1.0, 3.0, 164.0, SW_TONE_G, "x"), (5.0, 3.0, 227.0, SW_TONE_G, "y"),
            (11.0, 3.0, 292.0, SW_TONE_G, "z"))
SW_LCG_A = 1103515245             # детерминированный LCG: шок плоский (белый) по спектру
SW_LCG_C = 12345
SW_LCG_M = 0x7FFFFFFF
SW_TONE_AMP_TOL_G = 0.008         # допуск измерения амплитуды тона 0.02 g


def _lcg_uniform(state):
    """Детерминированный ГПСЧ (Кнут, минимальный цикл): (-1, +1) без numpy, чтобы
    синтетический шок был одинаковым при каждом запуске самотеста."""
    state = (SW_LCG_A * state + SW_LCG_C) & SW_LCG_M
    return state, (state >> 8) / float(1 << 23) - 1.0


def build_shock_tone_bytes(lsb_per_g=DEFAULT_LSB_PER_G,
                           sample_rate_hz=DEFAULT_SAMPLE_RATE_HZ):
    """Фон 1 g (AC = 0) + три устойчивых тона 0.02 g (164/227/292 Гц по 3 с) + один
    короткий широкополосный шок 10 g длительностью 0.2 с. Проверяет, что детектор
    (Docs/04 §4 п.4) берёт тон по ТОНАЛЬНОСТИ, а не по broadband-энергии."""
    out = bytearray(build_file_header_bytes(lsb_per_g, sample_rate_hz))
    shock_n0 = int(round(SW_SHOCK_AT_S * sample_rate_hz))
    shock_n1 = int(round((SW_SHOCK_AT_S + SW_SHOCK_DUR_S) * sample_rate_hz))
    state = 987654321
    for seq in range(SW_BLOCKS):
        samples = []
        for i in range(MAX_SAMPLES_PER_BLOCK):
            n = seq * MAX_SAMPLES_PER_BLOCK + i
            t = n / float(sample_rate_hz)
            axis = {"x": SW_BASE_G, "y": SW_BASE_G, "z": SW_BASE_G}
            for (t0, dur, freq, amp, name) in SW_TONES:
                if t0 <= t < t0 + dur:
                    axis[name] += amp * math.sin(2.0 * math.pi * freq * t)
            if shock_n0 <= n < shock_n1:
                for name in ("x", "y", "z"):
                    state, r = _lcg_uniform(state)
                    axis[name] += SW_SHOCK_G * r
            samples.append((i16(axis["x"] * lsb_per_g), i16(axis["y"] * lsb_per_g),
                            i16(axis["z"] * lsb_per_g)))
        out += build_block_bytes(seq, seq * MAX_SAMPLES_PER_BLOCK,
                                 MAX_SAMPLES_PER_BLOCK, 0, 25, samples)
    return bytes(out)


def run_shock_tone_tests(max_intervals=DEFAULT_MAX_INTERVALS):
    """Тональное детектирование интервалов (Docs/04 §4 п.4): три резонанса 0.02 g
    обязаны найтись, а шок 10 g / 0.2 s — НЕТ (его broadband-энергия максимальна).
    Возвращает (checks, участки, эффективная частота) для графической проверки."""
    data = build_shock_tone_bytes()
    warnings = []
    header = parse_file_header(data, warnings)
    blocks, stats = parse_blocks(data, warnings)
    segs = build_segments(blocks, header["lsb_per_g"], [])
    rate = effective_rate_hz(header, False, [])
    ac = [segment_arrays(s, rate) for s in segs]
    stfts = [segment_stft(t, x, y, z, rate, STFT_WIN, STFT_HOP, hp_hz=DEFAULT_HP_HZ)
             for (t, x, y, z) in ac]
    det = detect_vibration_intervals(stfts, rate, DEFAULT_FMIN_HZ, DEFAULT_FMAX_HZ,
                                     hp_hz=DEFAULT_HP_HZ, max_intervals=max_intervals)
    checks = []
    half_win = STFT_WIN / rate / 2.0
    shock_lo = SW_SHOCK_AT_S - half_win
    shock_hi = SW_SHOCK_AT_S + SW_SHOCK_DUR_S + half_win
    checks.append(("шок %d g / %.1f с + %d тона по %.2f g: участков %d, подозрительных "
                   "%d, сэмплов %d"
                   % (int(SW_SHOCK_G), SW_SHOCK_DUR_S, len(SW_TONES), SW_TONE_G,
                      len(segs), stats["suspicious"], stats["samples"]),
                   len(segs) == 1 and stats["suspicious"] == 0 and stats["corrupt"] == 0
                   and stats["samples"] == SW_BLOCKS * MAX_SAMPLES_PER_BLOCK))
    checks.append(("тональных интервалов найдено %d (ожид. %d при --max-intervals %d)"
                   % (len(det), len(SW_TONES), max_intervals),
                   len(det) == len(SW_TONES)))
    hits = [d for d in det if d["t0"] < shock_hi and d["t1"] > shock_lo]
    checks.append(("шок %.2f..%.2f с НЕ выбран интервалом (пересечений %d из %d)"
                   % (SW_SHOCK_AT_S, SW_SHOCK_AT_S + SW_SHOCK_DUR_S, len(hits), len(det)),
                   not hits))
    step_hz = rate / float(STFT_WIN)
    got = sorted(d["f_peak"] for d in det)
    want = sorted(t[2] for t in SW_TONES)
    checks.append(("частоты интервалов %s Гц (ожид. %s, допуск %.2f Гц = бин "
                   "спектрограммы)" % ([round(g, 2) for g in got], want, step_hz),
                   len(got) == len(want)
                   and all(abs(a - b) <= step_hz for a, b in zip(got, want))))
    durs = [round(d["duration"], 2) for d in det]
    checks.append(("все интервалы устойчивые: длительности %s с (каждая >= %.1f с) и "
                   "не пересекаются" % (durs, TONAL_MIN_DURATION_S),
                   all(d["duration"] >= TONAL_MIN_DURATION_S for d in det)
                   and all(det[i]["t1"] <= det[i + 1]["t0"] for i in range(len(det) - 1))))
    amps = [round(d["strength"], 4) for d in det]
    scores = [round(d["tonal_score"], 1) for d in det]
    ratios = [round(d["tonal_ratio"], 1) for d in det]
    checks.append(("вершины тональных интервалов %s g (~%.2f g, допуск %.3f g), "
                   "тональность (медиана кадра) %s (>= %.1f), ранги %s"
                   % (amps, SW_TONE_G, SW_TONE_AMP_TOL_G, ratios, TONAL_RATIO_MIN, scores),
                   len(det) == len(SW_TONES)
                   and all(abs(a - SW_TONE_G) <= SW_TONE_AMP_TOL_G for a in amps)
                   and all(r >= TONAL_RATIO_MIN for r in ratios)))
    # Доказательство смысла замены: прежний ранг по broadband-энергии выбрал бы ШОК.
    max_energy = 0.0
    max_energy_t = 0.0
    tone_energy_max = 0.0
    for (freqs, mag, db, ft) in stfts:
        band = (freqs >= DEFAULT_FMIN_HZ) & (freqs <= DEFAULT_FMAX_HZ)
        energy = (mag[band, :] ** 2).sum(axis=0)
        k = int(np.argmax(energy))
        if energy[k] > max_energy:
            max_energy = float(energy[k])
            max_energy_t = float(ft[k])
        for (t0, dur, freq, amp, name) in SW_TONES:
            sel = (ft >= t0) & (ft < t0 + dur)
            if np.any(sel):
                tone_energy_max = max(tone_energy_max, float(energy[sel].max()))
    in_shock = shock_lo <= max_energy_t <= shock_hi
    checks.append(("прежний ранг по энергии ослеплен: максимальная энергия кадра "
                   "%.1f g^2 при t=%.3f с (окно шока %.2f..%.2f с: %s), у тонов максимум "
                   "%.4f g^2, т.е. шок сильнее тонов в %.0f раз"
                   % (max_energy, max_energy_t, shock_lo, shock_hi, in_shock,
                      tone_energy_max,
                      (max_energy / tone_energy_max) if tone_energy_max > 0.0 else 0.0),
                   in_shock and max_energy > 100.0 * tone_energy_max))
    return checks, segs, rate


BE_DUR_S = 6.0                   # длительность синтетического spectra-теста, с
BE_TAIL_G = 0.05                 # амплитуда монотонного хвоста 1/f на границе полосы
BE_TONE_HZ = 120.0               # резонансная линия внутри полосы (эталон)
BE_TONE_G = 0.02


def _fake_stft_entry(sample_rate_hz, tail_only):
    """Спектрограмма без файла: монотонный хвост 1/f (вершина на границе полосы) плюс,
    если tail_only=False, узкая резонансная линия BE_TONE_HZ внутри полосы."""
    nfreq = int(sample_rate_hz / 2) + 1
    freqs = np.linspace(0.0, sample_rate_hz / 2.0, nfreq)
    nframes = int(BE_DUR_S * sample_rate_hz / STFT_HOP)
    ft = ((np.arange(nframes) * STFT_HOP + STFT_WIN // 2) / float(sample_rate_hz))
    mag = np.zeros((nfreq, nframes))
    nz = freqs > 0.0
    mag[nz, :] = BE_TAIL_G / freqs[nz][:, None]      # 1/f: максимум на нижней границе
    if not tail_only:
        k = int(np.argmin(np.abs(freqs - BE_TONE_HZ)))
        sel = (ft >= 1.0) & (ft <= 4.0)
        mag[k, sel] = BE_TONE_G
    db = 20.0 * np.log10(np.maximum(mag, 1e-9))
    return (freqs, mag, db, ft)


def run_band_edge_tests():
    """Отбраковка вершины на границе полосы (Docs/04 §4 п.4): хвост утечки к низким
    частотам не должен выдаваться за резонансный интервал, а линия внутри полосы —
    должна находиться."""
    rate = float(DEFAULT_SAMPLE_RATE_HZ)
    checks = []
    det_tail = detect_vibration_intervals([_fake_stft_entry(rate, True)], rate,
                                          DEFAULT_FMIN_HZ, DEFAULT_FMAX_HZ,
                                          hp_hz=DEFAULT_HP_HZ)
    checks.append(("только хвост 1/f (%.3f g/f): интервалов %d (ожид. 0 — вершина на "
                   "границе %.1f Гц отбракована, молчание запрещено)"
                   % (BE_TAIL_G, len(det_tail), DEFAULT_FMIN_HZ), len(det_tail) == 0))
    det_mix = detect_vibration_intervals([_fake_stft_entry(rate, False)], rate,
                                         DEFAULT_FMIN_HZ, DEFAULT_FMAX_HZ,
                                         hp_hz=DEFAULT_HP_HZ)
    ok = (len(det_mix) == 1 and abs(det_mix[0]["f_peak"] - BE_TONE_HZ)
          <= rate / float(STFT_WIN) and 1.0 <= det_mix[0]["t0"] and
          det_mix[0]["t1"] <= 4.5)
    checks.append(("хвост 1/f + линия %.1f Гц: интервалов %d, пик %s Гц, окно %s с "
                   "(ожид. 1 интервал на %.1f Гц в окне 1..4 с)"
                   % (BE_TONE_HZ, len(det_mix),
                      [round(d["f_peak"], 2) for d in det_mix],
                      [("%.2f..%.2f" % (d["t0"], d["t1"])) for d in det_mix],
                      BE_TONE_HZ), ok))
    return checks


def run_self_test(args):
    """Docs/04 §4 + Action 2: синтетический VLOG v1 -> проверка отката заголовка,
    resync после битого блока, дырки sample_index, разбиения участков и БПФ,
    новых полей заголовка @0x20/@0x24, ФВЧ, насыщения и SPI slew, тонального
    авто-выбора интервалов (шок 10 g / 0.2 s против трёх резонансов 0.02 g) и
    3-рядного графика (верх — время, середина — спектрограмма, низ — зум-БПФ
    каждого интервала рядом)."""
    if np is None:
        print("[SELF-TEST] ERR: numpy обязателен для проверки БПФ: pip install numpy",
              file=sys.stderr)
        return 1
    fft_len = args.fft_len
    data = build_self_test_bytes()
    warnings = []
    header = parse_file_header(data, warnings)
    blocks, stats = parse_blocks(data, warnings)
    # legacy-заголовок (reserved2 = нули): эффективная частота == номинальная
    eff_rate = effective_rate_hz(header, args.nominal_odr, warnings)
    clip = analyse_clipping(blocks)
    spikes = detect_spikes(blocks, args.spike_lsb)
    print_summary("SELF-TEST (synthetic VLOG v1, %d блоков, %d сэмплов, %.2f Гц синус на X)"
                  % (ST_BLOCKS, ST_BLOCKS * MAX_SAMPLES_PER_BLOCK, ST_SINE_HZ),
                  len(data), header, blocks, stats, warnings, eff_rate=eff_rate,
                  clip=clip, spikes=spikes)

    segments = build_segments(blocks, header["lsb_per_g"], [],
                              spikes["by_block"] if args.spike_drop else None)
    print("[SEG] участков БПФ: %d -> %s" % (len(segments),
                                            ", ".join("%d..%d (%d сэмплов)"
                                                     % (s.first_seq, s.last_seq, len(s.x))
                                                     for s in segments)))
    results = analyse_segments(segments, eff_rate, fft_len, [], args.fft_csv,
                               hp_hz=args.hp_hz)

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
    # Обратная совместимость (Docs/04 §2): legacy-файл, где 0x20..0x27 = нули
    legacy_warnings = []
    legacy_header = parse_file_header(data, legacy_warnings)
    hdr_lines = [w for w in legacy_warnings if w.startswith("[HDR]")]
    warn_lines = [w for w in legacy_warnings if "WARN" in w]
    legacy_eff = effective_rate_hz(legacy_header, False, [])
    checks.append(("обратная совместимость: legacy-файл (reserved2 = нули) разобрался "
                   "без новых предупреждений: measured_odr_mhz=%d (%s), reset_cause=%s, "
                   "новых WARN строк в разборе заголовка: %d"
                   % (legacy_header["measured_odr_mhz"],
                      measured_odr_text(legacy_header["measured_odr_mhz"]),
                      reset_cause_text(legacy_header["reset_cause"]), len(warn_lines)),
                   legacy_header["header_ok"] and legacy_header["measured_odr_mhz"] == 0
                   and legacy_header["reset_cause"] == 0 and len(warn_lines) == 0
                   and any("measured_odr=not measured" in w for w in hdr_lines)
                   and any("reset_cause=0x00 (нет данных)" in w for w in hdr_lines)))
    checks.append(("обратная совместимость частоты: measured_odr_mhz=0 -> effective rate "
                   "%.3f Гц == номинальный sample_rate_hz=%d Гц (corrupt/clipping/spike "
                   "на чистом сигнале: %d / %d / %d при пороге %d LSB)"
                   % (eff_rate, header["sample_rate_hz"], stats["corrupt"],
                      clip["x"]["total"] + clip["y"]["total"] + clip["z"]["total"],
                      spikes["total"], args.spike_lsb),
                   eff_rate == float(header["sample_rate_hz"])
                   and clip["samples"] == (ST_BLOCKS - 1) * MAX_SAMPLES_PER_BLOCK
                   and clip["x"]["total"] == 0 and clip["y"]["total"] == 0
                   and clip["z"]["total"] == 0
                   and (args.spike_lsb == 0 or spikes["total"] == 0)))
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
        write_csv(csv_path, blocks, header["lsb_per_g"], eff_rate, [])
        with open(csv_path, newline="") as f:
            rows = list(csv.reader(f))
        checks.append(("CSV экспорт на stdlib: %d строк данных, заголовок columns, "
                       "единственная формула a_g = raw / lsb_per_g" % (len(rows) - 1),
                       rows[0] == ["sample_index", "time_s", "ax_g", "ay_g", "az_g",
                                   "temp_c", "flags"]
                       and len(rows) - 1 == (ST_BLOCKS - 1) * MAX_SAMPLES_PER_BLOCK
                       and abs(float(rows[1][2]) - ST_DC_G) < 1e-3
                       and abs(float(rows[1][4]) - ST_Z_DC_G) < 1e-3))
        checks.append(("CSV time_s = sample_index / эффективная частота (%.3f Гц), "
                       "index не масштабируется: последняя строка index=%s -> t=%s с"
                       % (eff_rate, rows[-1][0], rows[-1][1]),
                       abs(float(rows[-1][1]) - float(rows[-1][0]) / eff_rate) <= 1e-6))
    checks.extend(run_edge_tests())
    checks.extend(run_transient_tests())
    checks.extend(run_measured_odr_tests())
    checks.extend(run_drift_tests())
    checks.extend(run_spike_clip_tests())
    sw_checks, sw_segs, sw_rate = run_shock_tone_tests(args.max_intervals)
    checks.extend(sw_checks)
    checks.extend(run_band_edge_tests())

    if np is not None and matplotlib_available():
        from types import SimpleNamespace

        def plot_args(**kw):
            base = dict(plot=False, plot_out=None, t_start=None, t_end=None,
                        fmin=DEFAULT_FMIN_HZ, fmax=DEFAULT_FMAX_HZ, hp_hz=args.hp_hz,
                        max_intervals=args.max_intervals, zoom_span=args.zoom_span)
            base.update(kw)
            return SimpleNamespace(**base)

        with tempfile.TemporaryDirectory() as tmp:
            png = os.path.join(tmp, "self_test.png")
            manual = plot_args(plot_out=png, t_start=1.0, t_end=4.0)
            rc, summ = plot_log(segments, eff_rate, manual, "SELF-TEST (ручное окно)")
            size = os.path.getsize(png) if os.path.exists(png) else 0
            checks.append(("3-рядный PNG через --plot-out (бэкенд Agg, %d dpi): "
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
            auto = plot_args(plot_out=png2)
            rc2, summ2 = plot_log(segments, eff_rate, auto, "SELF-TEST (авто-интервалы)")
            size2 = os.path.getsize(png2) if os.path.exists(png2) else 0
            checks.append(("авто-выбор тональных интервалов (без --t-start/--t-end): "
                           "выбрано %d (<= --max-intervals %d), PNG %d Б"
                           % (len(summ2), args.max_intervals, size2),
                           rc2 == 0 and size2 > 1000
                           and 1 <= len(summ2) <= args.max_intervals))
            png3 = os.path.join(tmp, "self_test_shock_tone.png")
            rc4, summ4 = plot_log(sw_segs, sw_rate, plot_args(plot_out=png3),
                                  "SELF-TEST (шок 10 g / 0.2 s + 3 тона 0.02 g)")
            size4 = os.path.getsize(png3) if os.path.exists(png3) else 0
            tops = []
            for s in summ4:
                top = max(s["peaks"].items(), key=lambda kv: kv[1][1])
                tops.append((top[0].upper(), round(top[1][0], 2), round(top[1][1], 4)))
            freq_ok = len(tops) == len(SW_TONES) and all(
                min(abs(f - t[2]) for t in SW_TONES) <= 2.0 for (_, f, _) in tops)
            amp_ok = all(abs(a - SW_TONE_G) <= 0.006 for (_, _, a) in tops)
            checks.append(("нижний ряд рендерит %d зум-БПФ рядом (±%.0f Гц вокруг пика): "
                           "PNG %d Б, пики %s (ожид. %s Гц при %.2f g)"
                           % (len(SW_TONES), args.zoom_span, size4, tops,
                              [t[2] for t in SW_TONES], SW_TONE_G),
                           rc4 == 0 and size4 > 1000 and freq_ok and amp_ok))
            bad = plot_args(plot_out=os.path.join(tmp, "x.png"), t_start=5.0, t_end=2.0)
            rc3, _ = plot_log(segments, eff_rate, bad, "SELF-TEST (ошибка окна)")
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
                                             "+ графический разбор переходных вибраций; "
                                             "частоты/время по эффективной частоте "
                                             "(measured_odr_mhz, Docs/04 §2 @0x20)")
    ap.add_argument("file", nargs="?", help="LOG_XXXX.BIN с карты")
    ap.add_argument("-o", "--csv", metavar="PATH", help="записать CSV")
    ap.add_argument("--fft", action="store_true",
                    help="требовать БПФ (ошибка, если numpy отсутствует)")
    ap.add_argument("--no-fft", action="store_true", help="не строить спектр")
    ap.add_argument("--fft-len", type=int, default=DEFAULT_FFT_LEN,
                    help="длина окна Ханна (Docs/04 §4 п.3: 8192 или 16384)")
    ap.add_argument("--fft-csv", metavar="PATH", help="записать спектр участков")
    ap.add_argument("--nominal-odr", action="store_true",
                    help="принудительно считать частоты/время по номинальному "
                         "sample_rate_hz, игнорируя measured_odr_mhz (Docs/04 §2 @0x20)")
    ap.add_argument("--hp-hz", type=float, metavar="HZ", default=DEFAULT_HP_HZ,
                    help="ФВЧ в БПФ: обнуление бинов ниже HZ Гц (Docs/04 §4 п.3); "
                         "умолч. %.1f Гц, 0 = выключен" % DEFAULT_HP_HZ)
    ap.add_argument("--spike-lsb", type=int, metavar="N", default=DEFAULT_SPIKE_LSB,
                    help="порог SPI slew/спикулы по raw LSB: |raw[j]-raw[j-1]| > N "
                         "помечается (Docs/04 §4, WARN-9); умолч. %d LSB (=%.1f g при "
                         "%d LSB/g), 0 = выключено"
                         % (DEFAULT_SPIKE_LSB,
                            DEFAULT_SPIKE_LSB / float(DEFAULT_LSB_PER_G),
                            DEFAULT_LSB_PER_G))
    ap.add_argument("--spike-drop", action="store_true",
                    help="исключить помеченные спикулой сэмплы ТОЛЬКО из участков БПФ; "
                         "CSV всегда содержит все разобранные сэмплы")
    ap.add_argument("--plot", action="store_true",
                    help="окно matplotlib (plt.show()); требует matplotlib")
    ap.add_argument("--plot-out", metavar="PATH",
                    help="сохранить 3-рядный PNG (Docs/04 §4 п.4, %d dpi)" % PLOT_DPI)
    ap.add_argument("--max-intervals", type=int, metavar="N",
                    default=DEFAULT_MAX_INTERVALS,
                    help="авто-выбор: сколько ТОНАЛЬНЫХ интервалов искать и рисовать "
                         "в нижнем ряду рядами (Docs/04 §4 п.4); умолч. %d, допустимо "
                         "%d..%d" % (DEFAULT_MAX_INTERVALS, MAX_INTERVALS_MIN,
                                     MAX_INTERVALS_MAX))
    ap.add_argument("--zoom-span", type=float, metavar="HZ", default=DEFAULT_ZOOM_SPAN_HZ,
                    help="полуширина зума нижней панели вокруг пика: ось f в "
                         "[peak-HZ, peak+HZ] внутри [fmin, fmax] (Docs/04 §4 п.4); "
                         "умолч. %.1f Гц" % DEFAULT_ZOOM_SPAN_HZ)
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
    if args.hp_hz < 0.0:
        ap.error("--hp-hz не может быть отрицательным (0 = ФВЧ выключен)")
    if args.spike_lsb < 0:
        ap.error("--spike-lsb не может быть отрицательным (0 = детектор выключен)")
    if not (MAX_INTERVALS_MIN <= args.max_intervals <= MAX_INTERVALS_MAX):
        ap.error("--max-intervals обязан быть в %d..%d (Docs/04 §4 п.4)"
                 % (MAX_INTERVALS_MIN, MAX_INTERVALS_MAX))
    if args.zoom_span <= 0.0:
        ap.error("--zoom-span обязан быть положительным (полуширина зума, Гц)")
    if args.zoom_span > args.fmax - args.fmin:
        ap.error("--zoom-span %.1f Гц >= ширины полосы --fmax---fmin (%.1f Гц): "
                 "зум вне отображаемой полосы" % (args.zoom_span, args.fmax - args.fmin))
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
    # Docs/04 §2 @0x20: измеренный ODR используется по умолчанию, --nominal-odr
    # возвращает номинал. Все частотные/временные оси идут от eff_rate.
    eff_rate = effective_rate_hz(header, args.nominal_odr, warnings)
    clip = analyse_clipping(blocks)
    spikes = detect_spikes(blocks, args.spike_lsb)
    if args.csv:
        try:
            write_csv(args.csv, blocks, header["lsb_per_g"], eff_rate, warnings)
        except OSError as exc:
            print("[CSV] ERR: %s" % exc, file=sys.stderr)
            return 1
    print_summary(args.file, size, header, blocks, stats, warnings, eff_rate=eff_rate,
                  clip=clip, spikes=spikes)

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

    segments = build_segments(blocks, header["lsb_per_g"], [],
                              spikes["by_block"] if args.spike_drop else None)
    if args.spike_drop:
        dropped = sum(s.dropped for s in segments)
        print("[FFT] NOTE: --spike-drop — из БПФ исключено сэмплов: %d (помечено "
              "всего %d); CSV содержит все %d разобранных сэмплов"
              % (dropped, spikes["total"], stats["samples"]))
        if spikes["total"] and not dropped:
            print("[FFT] NOTE: помеченные сэмплы не попали в участки БПФ "
                  "(участков нет либо они короче fft_len)")
    if not args.no_fft:
        analyse_segments(segments, eff_rate, args.fft_len, [], args.fft_csv,
                         hp_hz=args.hp_hz)
    if plot_requested:
        rc, _ = plot_log(segments, eff_rate, args, args.file)
        return rc
    return 0


if __name__ == "__main__":
    sys.exit(main())
