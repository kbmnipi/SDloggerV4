/**
 * bsp_capture.h — hardware-захват сырых байтов FIFO датчика BMI160 по SPI1 DMA.
 *
 * Назначение этапа (Docs/05 §3 M0/M1): прерывание INT1 (PB5) и пакетная
 * вычитка FIFO_DATA (0x24) потоками DMA2. Разбор фреймов (0x84 / 0x80 / 0x40)
 * и кольцевой буфер выполняются В прерывании завершения приёма
 * (bsp_capture_parse_last_packet(), Docs/05 §2 п.1).
 *
 * Длина одной вычитки определяется самим модулем: FIFO_LENGTH (0x22..0x23)
 * читается после Quiesce, N = min(fifo_bytes, 252) с округлением вниз до 7
 * (Docs/02 §4 п.2..4). Вызывающий длину не передаёт.
 *
 * Назначение потоков (Docs/03_sdio_and_dma.md §1, матрица RM0090):
 *   DMA2 Stream 0 / Channel 3 -> SPI1_RX (периферия -> память)
 *   DMA2 Stream 3 / Channel 3 -> SPI1_TX (память -> периферия, dummy-байты)
 *   PB5 -> EXTI9_5 (нарастающий фронт, INT1 датчика Active HIGH)
 *
 * Все буферы, участвующие в DMA, лежат в D1 SRAM (Docs/01 §5).
 */

#ifndef BSP_CAPTURE_H
#define BSP_CAPTURE_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32f4xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Вычитка в полёте: true с момента bsp_capture_start_dma()
 * до входа в DMA2_Stream0_IRQHandler (TC или ошибка). Повторный вызов
 * bsp_capture_start_dma() при true молча отклоняется — защита от гонки,
 * когда EXTI успевает поднять следующий FWM раньше, чем поток приёма освобождён.
 */
extern volatile bool g_dma_busy;

/** Размер приёмного буфера spi_rx_buf вызывающего (Docs/01 §5). */
#define BSP_CAPTURE_BUF_SIZE 256u

/** Потолок одной DMA-вычитки: 252 = 36 * 7 байт (Docs/02 §4 п.4). */
#define BSP_CAPTURE_MAX_LEN 252u

/** Байт в regular-фрейме BMI160: 1 заголовок + 6 данных (Docs/02 §4). */
#define BSP_CAPTURE_FRAME_BYTES 7u

/** FIFO почти полон: >= 1015 байт -> SENSOR_OVR (Docs/02 §4 п.3). */
#define BSP_CAPTURE_FIFO_OVR_BYTES 1015u

/**
 * Инициализация DMA2 Stream 0 (SPI1_RX) и Stream 3 (SPI1_TX) + NVIC для
 * Stream 0 (прерывание Transfer Complete). Сбой HAL_DMA_Init() увеличивает
 * bsp_capture_error_count().
 */
void bsp_capture_dma_init(void);

/**
 * Инициализация PB5 как EXTI (нарастающий фронт, INT1 датчика Active HIGH)
 * и включение EXTI9_5_IRQn с приоритетом 6.
 */
void bsp_capture_exti_init(void);

/**
 * Запуск пакетного чтения FIFO_DATA (0x24) в dest_buf — порядок Docs/02 §4 п.1..4:
 * Quiesce потоков и очистка SPI1->DR (п.1) -> чтение FIFO_LENGTH (п.2) ->
 * флаг SENSOR_OVR при fifo_bytes >= 1015 (п.3) -> CS = 0, командный байт 0xA4
 * опросом -> RX DMA (SPI1->DR -> dest_buf, N байт) + TX DMA (dummy -> SPI1->DR).
 *
 * N = min(fifo_bytes, BSP_CAPTURE_MAX_LEN), округлено ВНИЗ до кратного
 * BSP_CAPTURE_FRAME_BYTES; принятое N модуль запоминает сам и разбирает
 * пакет по нему в прерывании TC (bsp_capture_parse_last_packet()).
 *
 * Если g_dma_busy (предыдущая вычитка ещё в полёте) — возврат false БЕЗ
 * инкремента ошибок: транзакция не потеряна, просто ещё не завершилась.
 * fifo_bytes < 7 (Читать нечего, Docs/02 §4 п.3) — тоже false без ошибок.
 *
 * CS остаётся активным до прерывания завершения приёма
 * (bsp_capture_dma_complete()). dest_buf обязан лежать в D1 SRAM и иметь
 * размер не меньше BSP_CAPTURE_BUF_SIZE. Сбой (NULL, сбой SPI1/FIFO_LENGTH,
 * сбой HAL_DMA_Start_IT) увеличивает bsp_capture_error_count().
 *
 * Возврат ОБЯЗАТЕЛЕН к проверке (аудит M1, V1): true — транзакция реально
 * стартовала и данные придут в dest_buf; false — буфер не заполнялся.
 */
bool bsp_capture_start_dma(uint8_t *dest_buf);

/**
 * Завершение приёма: вызывается из DMA2_Stream0_IRQHandler после снятия
 * флагов потока. Гасит DMA-запросы SPI1 и поднимает CS (конец транзакции
 * BMI160 определяется по фронту CS = 1).
 */
void bsp_capture_dma_complete(void);

/**
 * Разбор принятого пакета FIFO_DATA (Docs/02 §4, заголовки BMI160):
 *   0x84 Regular Accel Frame : 1 + 6 байт {XL,XH,YL,YH,ZL,ZH} -> ring_push_sample
 *   0x80 Empty / Overread    : конец валидных данных — выход из цикла
 *   0x40 Skip Frame          : 2 байта, потеря сэмплов (счётчик skip-фреймов)
 *   0x44 Sensortime Frame    : 4 байта, игнорируем
 *   0x48 FIFO Config Change  : 2 байта, игнорируем
 *   любой другой заголовок   : сбой SPI / потеря синхронизации — выход
 * За предел принятой длины чтение не выходит: неполный фрейм в конце пакета
 * отбрасывается.
 */
void bsp_capture_parse_fifo(uint8_t *buf, uint16_t len);

/**
 * Разбор пакета последней завершённой DMA-вычитки по буферу и длине, которые
 * модуль запомнил при запуске потоков. Вызывается из DMA2_Stream0_IRQHandler
 * ПОСЛЕ bsp_capture_dma_complete(): пакет обязан попасть в кольцо раньше, чем
 * главный цикл перезапустит вычитку в тот же spi_rx_buf (Docs/05 §2 п.1,
 * аудит M1 BUG-2). Принятой транзакции нет (buf/len не установлены) —
 * bsp_capture_error_count() увеличивается, молчаливого отказа нет.
 */
void bsp_capture_parse_last_packet(void);

/**
 * Инкремент счётчика ошибок из DMA2_Stream0_IRQHandler (TEIF0/FEIF0/DMEIF0):
 * счётчик g_capture_errors статический в bsp_capture.c, наружу — только счётчик
 * и этот raising-хелпер. Ставит код 3 (CAPTURE_ERR_DMA_HW).
 */
void bsp_capture_error_raise(void);

/**
 * Ручки потоков SPI1-вычитки наружу: DMA2_Stream0_IRQHandler обязан привести
 * State обоих потоков в HAL_DMA_STATE_READY (свой и TX), иначе следующий
 * HAL_DMA_Start_IT() вернёт HAL_ERROR.
 */
DMA_HandleTypeDef *bsp_capture_rx_dma_handle(void);
DMA_HandleTypeDef *bsp_capture_tx_dma_handle(void);

/** Число Skip-фреймов (SENSOR_OVR для заголовка блока, Docs/04 §3). */
uint32_t bsp_capture_skip_frame_count(void);

/** Число сбоев инициализации/запуска вычитки (запрет тихих отказов). */
uint32_t bsp_capture_error_count(void);

/**
 * Код последнего сбоя захвата (0 — сбоев ещё не было):
 *   1  — HAL_SPI_Transmit (командный байт 0xA4) не прошёл
 *   2  — HAL_DMA_Start_IT (RX или TX поток) отказал
 *   3  — аппаратная ошибка DMA-потока (stm32f4xx_it.c)
 *   4  — ring_push_sample: авария состояния кольца (НЕ переполнение:
 *        переполнение возвращает true + ring_overflow_count(), Docs/05 §2.2)
 *   5  — dest_buf == NULL
 *   6  — Quiesce: EN потока не сбросился
 *   7  — FIFO_LENGTH прочитан сбоем SPI (0xFFFF)
 *   8  — HAL_DMA_Init() на потоках захвата не прошёл
 *   9  — TC без принятой транзакции
 *   10 — bsp_capture_parse_fifo: неверные аргументы
 */
uint32_t bsp_capture_last_error(void);

/**
 * Последний прочитанный FIFO_LENGTH вычитки (байты). 65535 = SPI-чтение
 * 0x22..0x23 сорвалось (sentinel), 0 = FIFO пуст на момент опроса.
 */
uint32_t bsp_capture_last_fifo_len(void);

/**
 * Число срабатываний INT1 (FWM) датчика за сессию (счётчик ведёт
 * EXTI9_5_IRQHandler, g_int1_count в stm32f4xx_it.c). 0 при растущем
 * счётчике ошибок = датчик не генерирует прерывания водоёма;
 * >0 при тех же ошибках = ломается запуск DMA/SPI, а не датчик.
 */
uint32_t bsp_capture_int1_count(void);

/**
 * Число вычиток, при которых FIFO датчика был почти полон (fifo_bytes >= 1015,
 * Docs/02 §4 п.3): SENSOR_OVR для заголовка блока VLOG (Docs/04 §3).
 */
uint32_t bsp_capture_sensor_ovr_count(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_CAPTURE_H */
