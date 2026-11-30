/**
 * log_ring.c — кольцевой буфер 16 блоков по 4096 байт (Docs/05 §2, Docs/04 §3).
 *
 * ring_buf — в секции .d1ram: DMA2 обязан видеть эти блоки (Docs/01 §5),
 * в CCM их размещать нельзя.
 *
 * Порядок записи одного блока:
 *   байты 0..15    — заголовок: sample_index публикует кольцо (ring_publish_slot,
 *                    D1.2b) — это позиция ПЕРВОГО сэмпла блока (block_start_grid,
 *                    Docs/04 §3, находка A19; исправление этапа M2), flags
 *                    накапливает кольцо по слотам (Docs/04 §3.1),
 *                    остальные поля заполняет consumer (stamp_block_header в
 *                    src/main.c) перед f_write
 *   байты 16..4095 — 680 сэмплов по 6 байт {x, y, z}, little-endian
 */

#include "log_ring.h"

/* Нужен только ради CMSIS-интринсика __DMB() (core_cm4.h) для барьера перед
   публикацией head (Docs/05 §2 п.1). */
#include "stm32f4xx_hal.h"

/* 16 * 4096 = 65536 байт D1 SRAM. KEEP в скрипте линковщика обязателен:
   к буферу обращается железо (SDIO DMA) без явных ссылок из кода. */
static uint8_t ring_buf[RING_BLOCK_COUNT][RING_BLOCK_SIZE]
    __attribute__((section(".d1ram"), aligned(4)));

static ring_state_t g_ring;

static void ring_put_i16(uint8_t *dst, int16_t value)
{
    uint16_t raw = (uint16_t)value;

    dst[0] = (uint8_t)(raw & 0xFFu);
    dst[1] = (uint8_t)((raw >> 8) & 0xFFu);
}

static void ring_put_u32(uint8_t *dst, uint32_t value)
{
    dst[0] = (uint8_t)(value & 0xFFu);
    dst[1] = (uint8_t)((value >> 8) & 0xFFu);
    dst[2] = (uint8_t)((value >> 16) & 0xFFu);
    dst[3] = (uint8_t)(value >> 24);
}

void ring_init(void)
{
    g_ring.head = 0u;
    g_ring.tail = 0u;
    g_ring.current_block_samples = 0u;
    g_ring.overflow_count = 0u;
    g_ring.sealed_slot = RING_NO_SEALED_SLOT;
    g_ring.sealed_samples = 0u;
    g_ring.grid = 0u;
    /* Блок 0 начинается с позиции 0 сетки ODR (Docs/04 §3, находка A19) */
    g_ring.block_start_grid = 0u;

    /* Флаги и снимки сетки публикуются только из опубликованных слотов;
       после init head == tail == 0, но мусор на всякий случай гасится
       (запрет «молчаливых» состояний, rules/03-discipline) */
    for (uint32_t i = 0u; i < RING_BLOCK_COUNT; i++) {
        g_ring.slot_flags[i] = 0u;
        g_ring.slot_grid[i] = 0u;
    }
}

/**
 * Публикация заполненного слота (Docs/05 §2 п.1): написать снимок сетки
 * ODR в sample_index заголовка (Docs/04 §3, находка A19 — позиция ПЕРВОГО
 * сэмпла слота), __DMB(), и только потом head = (head + 1) & 15.
 *
 * Порядок «заголовок -> барьер -> head» обязателен: consumer увидит блок
 * только после сдвига head и обязан застать уже готовый sample_index.
 * Остальные поля заголовка (block_seq, sample_count, flags, temp_i8,
 * crc32_payload) заполняет consumer (stamp_block_header в src/main.c);
 * seal дописывает sample_count/PARTIAL до вызова этой функции.
 *
 * Значение берётся из block_start_grid (снимок на первом сэмпле блока,
 * см. ring_push_sample), а НЕ из g_ring.grid: grid на момент публикации уже
 * содержит все 680 принятых сэмплов блока, то есть даёт позицию ПОСЛЕДнего
 * сэмпла. Bench-тест M2 (LOG_0001.BIN, 361 блок): прежний снимок давал
 * sample_index[k] = (k + 1) * 680 и PARTIAL-блок с sample_index меньше,
 * чем prev_index + prev_count, то есть нарушение Docs/04 §3.2 п.4
 * (отрицательный lost) и ложный «подозрительный блок» в tools/vlog2csv.py.
 * Публикация недостижима для слота без принятого сэмпла (ветки: блок заполнен
 * 680 сэмплами либо seal при used >= 1), поэтому снимок всегда взят.
 */
static void ring_publish_slot(uint8_t slot)
{
    uint32_t start_grid = g_ring.block_start_grid;

    g_ring.slot_grid[slot] = start_grid;
    ring_put_u32(&ring_buf[slot][RING_HEADER_SAMPLE_INDEX_OFF], start_grid);

    __DMB();

    g_ring.head = (uint16_t)((g_ring.head + 1u) & RING_BLOCK_MASK);
    g_ring.current_block_samples = 0u;
}

/**
 * Кольцо сообщило о СБРОШЕННОМ БЛОКЕ (переполнение, Docs/05 §2 п.1):
 * overflow_count++, grid += 680 (учтённая потеря принятых в сброшенный слот
 * сэмплов — Docs/04 §3), бит OVERFLOW в СЛЕДУЮЩИЙ публикуемый слот
 * (Docs/04 §3.1 бит 0). Вызывается из ring_push_sample (блоку нет места)
 * и из ring_seal_partial (публикации хвоста нет места).
 */
void ring_note_dropped_block(void)
{
    uint8_t next_slot;

    g_ring.overflow_count++;

    /* Целый сброшенный блок = 680 потерянных сэмплов сетки (Docs/04 §3, D1.2b) */
    g_ring.grid += RING_SAMPLES_PER_BLOCK;

    /* OVERFLOW обязан попасть в СЛЕДУЮЩИЙ публикуемый блок (Docs/04 §3.1):
       помечаем будущий слот (head + 1) & 15. Тот же слот уже может нести
       SENSOR_OVR, набранный во время этого блока — биты OR'ятся. */
    next_slot = (uint8_t)((g_ring.head + 1u) & RING_BLOCK_MASK);
    g_ring.slot_flags[next_slot] |= RING_FLAG_OVERFLOW;
}

bool ring_push_sample(int16_t x, int16_t y, int16_t z)
{
    uint16_t slot = g_ring.current_block_samples;
    uint8_t *dst;

    if (slot >= RING_SAMPLES_PER_BLOCK) {
        /* Защита: счётчик не должен перепрыгнуть конец полезной нагрузки */
        g_ring.overflow_count++;
        g_ring.current_block_samples = 0u;
        return false;
    }

    dst = &ring_buf[g_ring.head][RING_HEADER_SIZE + (uint32_t)slot * RING_SAMPLE_SIZE];

    /* Docs/04 §3 (находка A19): sample_index — номинальная позиция ПЕРВОГО
       сэмпла блока, поэтому снимок сетки берётся ДО приёма этого сэмпла.
       Ветка срабатывает и после сброшенного кольцом блока: grid к этому
       моменту уже содержит и принятые в сброшенный слот сэмплы, и учтённую
       потерю ring_note_dropped_block(), значит скачок дырки остаётся видимым
       (lost >= 0) и для парсера §3.2 п.4, и для разбиения участков БПФ
       (tools/vlog2csv.py, Docs/04 §4 п.3). */
    if (slot == 0u) {
        g_ring.block_start_grid = g_ring.grid;
    }

    ring_put_i16(dst, x);
    ring_put_i16(dst + 2u, y);
    ring_put_i16(dst + 4u, z);

    /* Сетка ODR: +1 за каждый принятый сэмпл (Docs/04 §3) */
    g_ring.grid++;

    slot++;
    if (slot < RING_SAMPLES_PER_BLOCK) {
        g_ring.current_block_samples = slot;
        return true;
    }

    /* Блок заполнен (680 сэмплов). Двигаем head, но не наступает на tail:
       Docs/05 §2 п.1 — при полном кольце новый блок сбрасывается, датчик
       не останавливается, потеря помечается флагом OVERFLOW (Docs/04 §3). */
    if ((((g_ring.head + 1u) & RING_BLOCK_MASK) == g_ring.tail)) {
        /* 680 принятых в сброшенный слот сэмплов — учтённая потеря:
           grid += 680 делает скачок видимым в sample_index следующего
           опубликованного блока (Docs/04 §3), бит OVERFLOW уходит в
           СЛЕДУЮЩИЙ публикуемый слот (Docs/04 §3.1 бит 0) */
        ring_note_dropped_block();
        return true;
    }

    /* Барьер перед публикацией индекса (Docs/05 §2 п.1: «заполняем заголовок
       блока, делаем __DMB() и сдвигаем head»): все 4080 байт полезной нагрузки
       блока и снимок sample_index обязаны стать видимыми в памяти ДО того,
       как head объявит блок готовым — потребитель (запись на карту по head/tail,
       SDIO-DMA читает слот напрямую) иначе может начать читать блок раньше,
       чем в нём лежат данные. Ветку переполнения выше это не касается:
       сброшенный блок не публикуется. */
    ring_publish_slot(g_ring.head);

    return true;
}

uint32_t ring_overflow_count(void)
{
    return g_ring.overflow_count;
}

void ring_report_sample_loss(uint16_t samples, bool sensor_ovr)
{
    if (samples != 0u) {
        g_ring.grid += samples;
    }
    if (sensor_ovr) {
        /* Docs/04 §3.1 бит 1: в ТЕКУЩИЙ набираемый слот */
        g_ring.slot_flags[g_ring.head] |= RING_FLAG_SENSOR_OVR;
    }
}

uint8_t ring_slot_flags(void)
{
    return g_ring.slot_flags[g_ring.head];
}

uint8_t ring_pending_flags(void)
{
    return g_ring.slot_flags[g_ring.tail];
}

void ring_clear_pending_flags(void)
{
    uint8_t slot = (uint8_t)g_ring.tail;

    /* Слот гасится ПОСЛЕ ring_advance_tail(): без критической секции ISR-производитель
       мог бы вставить SENSOR_OVR в уже отданный слот между сдвигом tail и
       очисткой (и флаг молча пропал бы, или наоборот протёк в переиспользованный
       слот). Секция короткая — одна запись байта. */
    __disable_irq();
    g_ring.slot_flags[slot] = 0u;
    __enable_irq();
}

uint32_t ring_producer_grid(void)
{
    return g_ring.grid;
}

/* --- consumer-API кольца (Docs/05 §2.2, находка B5, этап D1.3) ---
   published-блоки занимают слоты [tail .. head) по модулю 16; head — слот,
   куда производитель пишет сейчас, он никогда не бывает готов к чтению.
   tail двигает ТОЛЬКО потребитель, head — ТОЛЬКО производитель: пересечения
   индексов нет. */

bool ring_block_ready(void)
{
    /* Целый опубликованный блок есть, пока head ушёл вперёд от tail */
    return g_ring.head != g_ring.tail;
}

uint8_t *ring_tail_ptr(void)
{
    /* Слот потребителя: ring_buf[tail], начало блока (заголовок 0..15 +
       полезная нагрузка 16..4095). .d1ram + aligned(4) — годится для SDIO-DMA */
    return ring_buf[g_ring.tail];
}

void ring_advance_tail(void)
{
    /* Вызывается главным циклом строго после подтверждения записи картой
       (f_write FR_OK и bw == 4096): до этого слот обязан оставаться READY,
       иначе потерянный блок будет перезаписан производителем молча */
    g_ring.tail = (uint16_t)((g_ring.tail + 1u) & RING_BLOCK_MASK);
}

/* --- seal остатка (Docs/05 §2.2, Docs/04 §3.1 бит 2, Docs/06 §1.2) ---
   Вызывается только контекстом потребителя (главный цикл) на остановке
   сессии: head двигает производитель, здесь его двигает потребитель — поэтому
   производитель на время операции закрыт критической секцией. */

bool ring_seal_partial(void)
{
    uint16_t used;
    uint8_t *block;
    bool published = false;

    __disable_irq();

    used = g_ring.current_block_samples;

    /* used == 0 — неполного блока нет. used >= RING_SAMPLES_PER_BLOCK не
       бывает (ring_push_sample обнуляет счётчик на 680), но проверка держит
       seal в рамках полезной нагрузки: писать за 0xFFF нельзя */
    if (used > 0u && used < RING_SAMPLES_PER_BLOCK) {
        if (((g_ring.head + 1u) & RING_BLOCK_MASK) == g_ring.tail) {
            /* Слот tail не освобождён: публикация сделала бы head == tail,
               кольцо объявилось бы пустым и 15 ещё не записанных блоков
               потерялись бы молча. Терять хвост 1..679 сэмплов лучше, чем
               целые блоки; потеря учтена, а не промолчана. Хвост принятых
               сэмплов (used) ещё НЕ учтён в сетке (ring_push_sample считает
               grid по факту записи в слот) — учитываем его здесь; потеря
               ЦЕЛЫХ сброшенных блоков учтена их собственными событиями
               ring_note_dropped_block (Docs/04 §3). */
            ring_note_dropped_block();
            g_ring.grid += used;
            g_ring.current_block_samples = 0u;
        } else {
            block = ring_buf[g_ring.head];

            /* Нулевое дополнение хвоста обязательно: crc32_payload считается
               по всем 4080 байтам нагрузки, включая пустоту (Docs/04 §3) */
            for (uint16_t i = used; i < RING_SAMPLES_PER_BLOCK; i++) {
                uint8_t *dst = &block[RING_HEADER_SIZE + (uint32_t)i * RING_SAMPLE_SIZE];

                dst[0] = 0u;
                dst[1] = 0u;
                dst[2] = 0u;
                dst[3] = 0u;
                dst[4] = 0u;
                dst[5] = 0u;
            }

            block[RING_HEADER_SAMPLE_COUNT_OFF] = (uint8_t)(used & 0xFFu);
            block[RING_HEADER_SAMPLE_COUNT_OFF + 1u] = (uint8_t)(used >> 8);
            block[RING_HEADER_FLAGS_OFF] |= RING_FLAG_PARTIAL;

            g_ring.sealed_slot = g_ring.head;
            g_ring.sealed_samples = used;

            /* Барьер перед публикацией индекса + снимок sample_index —
               то же правило, что у ring_push_sample (Docs/05 §2 п.1) */
            ring_publish_slot(g_ring.head);
            published = true;
        }
    }

    __enable_irq();

    return published;
}

uint16_t ring_sealed_samples(void)
{
    /* Отчёт привязан к слоту: PARTIAL-блок обязан быть именно тем слотом,
       который consumer читает сейчас. Иначе count утёк бы в заголовок целого
       блока, следующего за sealed (нарушение проверки Docs/04 §3.2 п.3). */
    if (g_ring.sealed_slot != g_ring.tail) {
        return 0u;
    }

    return g_ring.sealed_samples;
}
