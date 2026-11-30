/**
 * log_ring.c — кольцевой буфер 16 блоков по 4096 байт (Docs/05 §2, Docs/04 §3).
 *
 * ring_buf — в секции .d1ram: DMA2 обязан видеть эти блоки (Docs/01 §5),
 * в CCM их размещать нельзя.
 *
 * Порядок записи одного блока:
 *   байты 0..15    — заголовок (заполняется на этапе SDIO/FatFs, здесь не трогаем)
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

void ring_init(void)
{
    g_ring.head = 0u;
    g_ring.tail = 0u;
    g_ring.current_block_samples = 0u;
    g_ring.overflow_count = 0u;
    g_ring.sealed_slot = RING_NO_SEALED_SLOT;
    g_ring.sealed_samples = 0u;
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
    ring_put_i16(dst, x);
    ring_put_i16(dst + 2u, y);
    ring_put_i16(dst + 4u, z);

    slot++;
    if (slot < RING_SAMPLES_PER_BLOCK) {
        g_ring.current_block_samples = slot;
        return true;
    }

    /* Блок заполнен (680 сэмплов). Двигаем head, но не наступает на tail:
       Docs/05 §2 п.1 — при полном кольце новый блок сбрасывается, датчик
       не останавливается, потеря помечается флагом OVERFLOW (Docs/04 §3). */
    if ((((g_ring.head + 1u) & RING_BLOCK_MASK) == g_ring.tail)) {
        g_ring.overflow_count++;
        g_ring.current_block_samples = 0u;
        return true;
    }

    /* Барьер перед публикацией индекса (Docs/05 §2 п.1: «заполняем заголовок
       блока, делаем __DMB() и сдвигаем head»): все 4080 байт полезной нагрузки
       блока обязаны стать видимыми в памяти ДО того, как head объявит блок
       готовым — потребитель (запись на карту по head/tail, SDIO-DMA читает слот
       напрямую) иначе может начать читать блок раньше, чем в нём лежат данные.
       Ветку переполнения выше это не касается: сброшенный блок не публикуется. */
    __DMB();

    g_ring.head = (uint16_t)((g_ring.head + 1u) & RING_BLOCK_MASK);
    g_ring.current_block_samples = 0u;

    return true;
}

uint32_t ring_overflow_count(void)
{
    return g_ring.overflow_count;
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
               целые блоки; потеря учтена, а не промолчана. */
            g_ring.overflow_count++;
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

            /* Барьер перед публикацией индекса — то же правило, что у
               ring_push_sample (Docs/05 §2 п.1) */
            __DMB();

            g_ring.head = (uint16_t)((g_ring.head + 1u) & RING_BLOCK_MASK);
            g_ring.current_block_samples = 0u;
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
