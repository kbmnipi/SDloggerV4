/**
 * crc32.h — CRC32 IEEE 802.3 для контейнера VLOG (Docs/04 §3.2, этап D1.5).
 *
 * Полином 0xEDB88320 (отражённый 0x04C11DB7), таблица 256 x uint32_t = 1 КБ
 * (находка A23, Docs/01 §5: вариант slice-by-8 = 8 КБ не выбран). Таблица
 * лежит в CCM (секция .ccmram, NOLOAD): DMA2 туда доступа не имеет, но CRC
 * считается только процессором — это единственный разрешённый содержатель
 * CCM по Docs/01 §5.
 *
 * Соответствие эталону: результат совпадает с zlib.crc32(data), то есть с
 * проверкой ПК-скрипта (Docs/04 §4 шаг 2: crc32_payload == zlib.crc32(block[16:])).
 */

#ifndef CRC32_H
#define CRC32_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Строить таблицу crc_table[] в CCM. ОДНАжды после bsp_meminit(): обнулителем
    CCM старает диапазон .ccmram, а NOLOAD-секция значений из flash не получает. */
void crc32_init(void);

/**
 * Продолжить счёт CRC32 по байтам buf[0..len-1].
 * crc — накопленное значение: новый счёт начинать с 0xFFFFFFFF,
 * итог получить XOR 0xFFFFFFFF снаружи вызывающего кода (та же форма,
 * что zlib.crc32(data) = crc32_update(0xFFFFFFFF, data, len) ^ 0xFFFFFFFF).
 * Таблица обязана быть построена crc32_init() — без этого вернёт мусор.
 */
uint32_t crc32_update(uint32_t crc, const uint8_t *buf, uint32_t len);

#ifdef __cplusplus
}
#endif

#endif /* CRC32_H */
