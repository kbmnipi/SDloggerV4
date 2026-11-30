/**
 * crc32.c — CRC32 IEEE 802.3 (полином 0xEDB88320), этап D1.5 (Docs/04 §3.2).
 *
 * Таблица 256 x uint32_t = 1 КБ в CCM (Docs/01 §5, находка A23). Секция
 * .ccmram объявлена NOLOAD в scripts/STM32F405RGT6_CCM.ld:181-188 — значения
 * из flash не подтягиваются, таблица строится кодом на лету в crc32_init()
 * сразу после обнуления CCM (bsp_meminit(), src/main.c).
 * KEEP в .ld:185 удерживает таблицу от --gc-sections.
 *
 * Выравнивание не требуется: к таблице обращается только CPU (по индексам
 * 0..255), DMA2 в CCM не бывает.
 */

#include "crc32.h"

/* Отражённый полином IEEE 802.3 (Docs/04 §3.2: «CRC32 (IEEE 802.3, как
   zlib.crc32)») */
#define CRC32_POLY_REFLECTED 0xEDB88320u

static uint32_t crc_table[256] __attribute__((section(".ccmram"), aligned(4)));

void crc32_init(void)
{
    for (uint32_t index = 0u; index < 256u; index++) {
        uint32_t value = index;

        /* 8 сдвигов отражённого алгоритма: при выставленном младшем бите
           значение сдвигается и XOR-ится полиномом */
        for (uint32_t bit = 0u; bit < 8u; bit++) {
            value = (value & 1u) ? ((value >> 1) ^ CRC32_POLY_REFLECTED) : (value >> 1);
        }

        crc_table[index] = value;
    }
}

uint32_t crc32_update(uint32_t crc, const uint8_t *buf, uint32_t len)
{
    for (uint32_t i = 0u; i < len; i++) {
        crc = (crc >> 8) ^ crc_table[(crc ^ buf[i]) & 0xFFu];
    }

    return crc;
}
