/**
 * log_ring.h — кольцевой буфер блоков VLOG (Docs/05 §2, Docs/04 §3).
 *
 * 16 блоков по 4096 байт в D1 SRAM (64 КБ). Протокол ((head + 1) & 15) == tail
 * оставляет доступными 15 полностью сохранённых блоков = 10 200 сэмплов =
 * 6.375 с при 1600 Гц (Docs/05 §2.1, находка A8); шестнадцатый, недозаполненный
 * блок head при переполнении сбрасывается целиком, поэтому запас 6.375 с,
 * а не 6.8 с.
 * Производитель: разбор DMA-буфера (bsp_capture_parse_fifo -> ring_push_sample).
 * Потребитель (f_write по 4096 байт) появляется на этапе SDIO/FatFs.
 *
 * Блок: 16 байт заголовок + 4080 байт сэмплов (680 сэмплов x 6 байт,
 * {int16 x, int16 y, int16 z}, little-endian). Заголовок блока наполняет
 * потребитель перед f_write — stamp_block_header() в src/main.c (M2,
 * Docs/04 §3); производитель (разбор FIFO) трогает только смещение 0x10..
 */

#ifndef LOG_RING_H
#define LOG_RING_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Число блоков в кольце (Docs/05 §2: ring[16][4096]). */
#define RING_BLOCK_COUNT 16u
/** Маска индекса блока: head/tail всегда 0..15. */
#define RING_BLOCK_MASK 0x0Fu
/** Размер блока = 8 секторов SD (Docs/03 §2). */
#define RING_BLOCK_SIZE 4096u
/** Заголовок блока (Docs/04 §3): полезная нагрузка начинается с 0x10. */
#define RING_HEADER_SIZE 16u
/** Сэмплов в одном блоке (Docs/04 §3): 680 * 6 = 4080 байт. */
#define RING_SAMPLES_PER_BLOCK 680u
/** Байт в сэмпле: {x, y, z} как int16 little-endian (Docs/04 §3). */
#define RING_SAMPLE_SIZE 6u

/* Поля 16-байтного заголовка блока, которые заполняет seal (Docs/04 §3):
   consumer (stamp_block_header в src/main.c) заполняет остальные поля. */
/** Смещение sample_count (u16, little-endian) в заголовке блока (Docs/04 §3). */
#define RING_HEADER_SAMPLE_COUNT_OFF 0x08u
/** Смещение sample_index (u32, little-endian) в заголовке блока (Docs/04 §3,
    находка A19): публикуется кольцом на момент seal блока (D1.2b). */
#define RING_HEADER_SAMPLE_INDEX_OFF 0x04u
/** Смещение flags (u8) в заголовке блока (Docs/04 §3). */
#define RING_HEADER_FLAGS_OFF 0x0Au
/** Бит OVERFLOW в flags = 0x01, бит 0 (Docs/04 §3.1, производитель — кольцо):
    выставленный бит лежит в СЛЕДУЮЩЕМ публикуемом слоте (D1.2b). */
#define RING_FLAG_OVERFLOW 0x01u
/** Бит SENSOR_OVR в flags = 0x02, бит 1 (Docs/04 §3.1, производитель — захват):
    выставляет bsp_capture (fifo_bytes >= 1015 или skip-кадр 0x40, Docs/02 §4 B6)
    в ТЕКУЩИЙ набираемый слот (D1.2b). */
#define RING_FLAG_SENSOR_OVR 0x02u
/** Бит PARTIAL в flags = 0x04, бит 2 (Docs/04 §3.1, производитель — seal). */
#define RING_FLAG_PARTIAL 0x04u
/** Sentinel: PARTIAL-блок не публиковался (индексы слотов — 0..15). */
#define RING_NO_SEALED_SLOT 0xFFFFu

/**
 * Состояние кольца. head — блок, в который пишем сейчас; tail — блок,
 * ещё не записанный на карту. Переполнение (Docs/05 §2 п.1): если
 * (head + 1) & 15 == tail, недописанный блок сбрасывается и пересобирается
 * на месте, а потеря фиксируется в overflow_count.
 *
 * sealed_slot/sealed_samples — слепок только что опубликованного PARTIAL-блока
 * (ring_seal_partial): consumer обязан прочитать sample_count именно с того
 * слота, иначе счётчик утёк бы в заголовок целого блока.
 *
 * slot_flags/slot_grid (D1.2b) — состояние ПУБЛИКУЕМОГО слота (slot_grid —
 * индекс слота, а не head/tail):
 *   slot_flags: накопленные биты заголовка Docs/04 §3.1 для этого слота —
 *     SENSOR_OVR выставляется в ТЕКУЩИЙ набираемый слот, OVERFLOW — в слот,
 *     следующий за сброшенным, PARTIAL — seal'ом; consumer читает их через
 *     ring_pending_flags() и гасит только после подтверждения записи картой.
 *   slot_grid: снимок сетки ODR для слота на момент публикации = sample_index
 *     заголовка (Docs/04 §3, находка A19) — позиция ПЕРВОГО сэмпла блока, а не
 *     последнего (исправление этапа M2, bench-тест LOG_0001.BIN): берётся из
 *     block_start_grid. Сетка продвигается на 1 за принятый сэмпл
 *     ring_push_sample() и на учтённую потерю ring_report_sample_loss()/
 *     ring_note_dropped_block() (Docs/04 §3:
 *     lost = sample_index[k+1] - (sample_index[k] + sample_count[k]) >= 0).
 */
typedef struct {
    volatile uint16_t head;
    volatile uint16_t tail;
    volatile uint16_t current_block_samples;
    volatile uint32_t overflow_count;
    volatile uint16_t sealed_slot;
    volatile uint16_t sealed_samples;
    /* Сетка ODR: принятые сэмплы + учтённые потери (Docs/04 §3). monotonically
       increasing; обнуляется только ring_init() (старт сессии). */
    volatile uint32_t grid;
    /* Номинальная позиция ПЕРВОГО сэмпла текущего набираемого блока (Docs/04 §3,
       находка A19). Захватывается, когда в блок пишется первый сэмпл, и
       публикуется в sample_index заголовка при публикации слота (M2 fix:
       прежняя публикация g_ring.grid давала индекс ПОСЛЕДнего сэмпла блока,
       то есть sample_index[k] = (k + 1) * 680 и отрицательный lost на
       PARTIAL-блоке). */
    volatile uint32_t block_start_grid;
    /* Биты заголовка и снимок сетки по слотам (индекс слота 0..15) */
    uint8_t slot_flags[RING_BLOCK_COUNT];
    uint32_t slot_grid[RING_BLOCK_COUNT];
} ring_state_t;

/** Сброс состояния кольца: head = tail = 0, счётчики обнулены. */
void ring_init(void);

/**
 * Записать один сэмпл в текущий блок (6 байт: x, y, z, little-endian).
 * При 680 сэмплов head = (head + 1) & 15, счётчик сэмплов обнуляется.
 * Если кольцо заполнено (next head == tail), блок сбрасывается и пересобирается
 * на месте, overflow_count увеличивается (кольцо не переполняется молча).
 * true — сэмпл записан; false — защитная проверка состояния кольца.
 */
bool ring_push_sample(int16_t x, int16_t y, int16_t z);

/** Число сброшенных из-за переполнения блоков (флаг OVERFLOW для заголовка). */
uint32_t ring_overflow_count(void);

/* --- consumer-API кольца (Docs/05 §2.2, находка B5, этап D1.3) ---
   Имена — строго по таблице Docs/05 §2.2: ring_block_ready / ring_tail_ptr /
   ring_advance_tail. (ring_seal_partial и ring_pending_flags подключаются
   вместе с циклом потребителя: без них PARTIAL и флаги OVERFLOW/SENSOR_OVR
   физически нереализуемы.) */

/** Есть хотя бы один целый опубликованный блок (head != tail). */
bool ring_block_ready(void);

/** Указатель на 4096-байтный слот потребителя ring_buf[tail] (в .d1ram, годится для SDIO-DMA). */
uint8_t *ring_tail_ptr(void);

/** Освободить слот потребителя: tail = (tail + 1) & 15. Вызывать только после подтверждения записи картой. */
void ring_advance_tail(void);

/**
 * Дописать остаток текущего (неполного) блока и опубликовать его как
 * PARTIAL (Docs/05 §2.2, Docs/04 §3.1 бит 2, Docs/06 §1.2 — остановка кнопкой).
 *
 * Если current_block_samples == 0 — неполного блока нет, ничего не публикуется.
 * Иначе: хвост полезной нагрузки (от current_block_samples до 680 сэмплов)
 * заполняется нулями (crc32_payload обязан считаться по всем 4080 байтам,
 * Docs/04 §3 «Полезная нагрузка»), в заголовке ставятся sample_count =
 * current_block_samples и бит PARTIAL, после __DMB() head сдвигается.
 *
 * Нет места: при ((head + 1) & 15) == tail публикация PARTIAL объявила бы
 * кольцо пустым и потеряла бы все ещё не записанные целые блоки — важнее
 * хвоста в 1..679 сэмплов. Такой случай не публикуется, потеря считается в
 * overflow_count, вызывающий обязан напечатать её (запрет молчаливых потерь).
 *
 * Производитель (ISR) на время операции закрыт критической секцией: seal
 * меняет head/current_block_samples, поэтому не должен идти вразрез с
 * ring_push_sample(). Операция конечна (до 4074 байт нуля), бюджет — микросекунды.
 *
 * true — PARTIAL-блок опубликован; false — нечего публиковать либо нет места.
 */
bool ring_seal_partial(void);

/**
 * sample_count только что опубликованного PARTIAL-блока (Docs/04 §3), т.е. 1..679,
 * но ТОЛЬКО когда слот tail — это и есть sealed-слот. 0 — слот tail обычный
 * целый блок; consumer обязан тогда писать sample_count = 680 и бит PARTIAL
 * не выставлять.
 */
uint16_t ring_sealed_samples(void);

/* --- флаги слота и сетка ODR (Docs/04 §3/§3.1, этап D1.2b) --- */

/**
 * Флаги ТЕКУЩЕГО набираемого слота (head): bit 1 SENSOR_OVR (кольцо хранит,
 * выставляет захват), bit 0 OVERFLOW (выставляет кольцо при сбросе блока),
 * bit 2 PARTIAL (выставляет seal в публикуемом слоте).
 * ring_slot_flags() — набираемый слот (производитель);
 * ring_pending_flags() — слот потребителя (tail), готовые в заголовок блока.
 */
uint8_t ring_slot_flags(void);
uint8_t ring_pending_flags(void);

/**
 * Погасить накопленные флаги слота tail. Вызывать ТОЛЬКО после подтверждения
 * записи картой (FR_OK и bw == 4096), сразу после ring_advance_tail():
 * флаги уже отданы своему блоку и не имеют права «протечь» в следующий.
 */
void ring_clear_pending_flags(void);

/**
 * Производитель (ISR-захват) сообщает кольцу об УЧТЁННОЙ ПОТЕРЕ сэмплов
 * сетки ODR (Docs/04 §3): skip-кадр 0x40, потерянный хвост пакета,
 * сброшенный кольцом блок (680). grid += samples — следующий опубликованный
 * блок получит sample_index с видимым скачком (lost >= 0).
 * sensor_ovr != 0 — тот же момент поднимает бит SENSOR_OVR в текущем
 * набираемом слоте (Docs/04 §3.1 бит 1: fifo_bytes >= 1015 или 0x40,
 * находка B6 — один аккумулятор на оба случая).
 */
void ring_report_sample_loss(uint16_t samples, bool sensor_ovr);

/**
 * Кольцо само сообщило о СБРОШЕННОМ БЛОКЕ (переполнение, Docs/05 §2 п.1):
 * overflow_count++, grid += 680 (потеря принятых в сброшенный слот сэмплов),
 * бит OVERFLOW выставляется в СЛЕДУЮЩИЙ публикуемый слот (Docs/04 §3.1 бит 0).
 * Ветки: ring_push_sample (блок заполнен, места нет) и ring_seal_partial
 * (публикация хвоста не прошла). Наружу — ring_overflow_count() (UART-отчёт).
 */
void ring_note_dropped_block(void);

/** Снимок сетки ODR (принятые + учтённые потери). Диагностика UART/STOPPED. */
uint32_t ring_producer_grid(void);

#ifdef __cplusplus
}
#endif

#endif /* LOG_RING_H */
