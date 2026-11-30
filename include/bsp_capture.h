/**
 * bsp_capture.h — hardware-захват сырых байтов FIFO датчика BMI160 по SPI1 DMA.
 *
 * Производитель (Docs/05 §2.1, Docs/02 §4 «Кто инициирует вычитку», этап D1.2a):
 * вычитку инициируют ТОЛЬКО прерывания — EXTI9_5 (PB5 FWM), TC-цепочка
 * DMA2_Stream0 (drain) и TIM2 (страховка 10 мс + watchdog транзакции).
 * Единая точка входа — bsp_capture_service_from_isr(). Главный цикл не читает
 * FIFO_LENGTH, не делает Quiesce и не запускает потоки; он обслуживает
 * отложенный сброс g_capture_reset_req (CMD (0x7E) = 0xB0 + 20 мс) и
 * печатает диагностику.
 *
 * Внутри ISR-производителя запрещены HAL_GetTick()/HAL_Delay()/HAL_SPI_*
 * (Docs/02 §4 «Ограничение контекста ISR», TICK_INT_PRIORITY = 0x0F):
 * FIFO_LENGTH и 0xA4 — прямыми регистрами SPI1 с фиксированным числом
 * итераций (drv_bmi160_get_fifo_length_isr / capture_cmd_byte_isr).
 *
 * Разбор фреймов (0x84 / 0x80 / 0x40) и кольцевой буфер выполняются
 * В прерывании завершения приёма (bsp_capture_parse_last_packet(),
 * Docs/05 §2 п.1).
 *
 * Длина одной вычитки определяется самим модулем: FIFO_LENGTH (0x22..0x23)
 * читается после Quiesce, N = min(fifo_bytes, 252) с округлением вниз до 7
 * (Docs/02 §4 п.2..5). Вызывающий длину не передаёт.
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
 * Вычитка в полёте: true с момента запуска потоков (bsp_capture_start_dma()
 * в BOOT-контексте или bsp_capture_start_dma_isr() из производителя) до
 * DMA2_Stream0_IRQHandler (TC или ошибка) либо TIM2-watchdog
 * (bsp_capture_dma_timeout_abort()). Повторный запуск при true отклоняется —
 * защита от гонки, когда EXTI успевает поднять следующий FWM раньше, чем
 * поток приёма освобождён.
 */
extern volatile bool g_dma_busy;

/**
 * Отложенный сброс конвейера (Docs/02 §4 «Сброс при сбое SPI/DMA», D1.2a):
 * ставит ISR (таймаут транзакции — код 11, или hardware error потока 0),
 * снимает main() после CMD (0x7E) = 0xB0 + HAL_Delay(20) +
 * bsp_capture_reset_resume(). Пока true, производитель заперт: EXTI9_5/TIM2/
 * drain-цепочка не запускают вычитку (в ISR HAL_Delay(20) невозможен,
 * Docs/02 §4 «Ограничение контекста ISR»).
 */
extern volatile bool g_capture_reset_req;

/** Размер приёмного буфера spi_rx_buf вызывающего (Docs/01 §5). */
#define BSP_CAPTURE_BUF_SIZE 256u

/** Потолок одной DMA-вычитки: 252 = 36 * 7 байт (Docs/02 §4 п.4). */
#define BSP_CAPTURE_MAX_LEN 252u

/** Байт в regular-фрейме BMI160: 1 заголовок + 6 данных (Docs/02 §4). */
#define BSP_CAPTURE_FRAME_BYTES 7u

/** FIFO почти полон: >= 1015 байт -> SENSOR_OVR (Docs/02 §4 п.3). */
#define BSP_CAPTURE_FIFO_OVR_BYTES 1015u

/**
 * Лимит drain-цепочки: максимум 4 транзакции CS=0..CS=1 подряд за одно
 * входе прерывания производителя (Docs/02 §4 «Правило слива», D1.2a).
 * 4 x 252 Б покрывают весь FIFO датчика (1024 Б); без лимита зависшая MISO
 * (fifo_bytes = 0x7FF навсегда) не завершала бы drain никогда.
 */
#define BSP_CAPTURE_DRAIN_MAX_RESTARTS 4u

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
 * bounded poll прямым DR -> RX DMA (SPI1->DR -> dest_buf, N байт) + TX DMA
 * (dummy -> SPI1->DR).
 *
 * ТОЛЬКО BOOT / отладочный контекст с живым SysTick (D1.2a): вызов из ISR
 * производителя запрещён — путь ISR это bsp_capture_service_from_isr() ниже
 * (в HAL-версии опрос FIFO_LENGTH идёт через HAL_SPI_TransmitReceive с
 * tick-таймаутом, что в preempt 5..6 недопустимо).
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
 * Единая точка входа ISR-производителя (Docs/05 §2.1, Docs/02 §4
 * «Кто инициирует вычитку» + «Правило слива», этап D1.2a).
 * Вызывается ТОЛЬКО из EXTI9_5_IRQHandler, TIM2_IRQHandler и
 * DMA2_Stream0_IRQHandler (после TC и разбора пакета):
 *   fresh_event = true  — свежее событие (EXTI/TIM2): счётчик drain-цепочки
 *                         обнуляется, стартуется полная цепочка;
 *   fresh_event = false — продолжение цепочки после TC: используется остаток
 *                         лимита BSP_CAPTURE_DRAIN_MAX_RESTARTS (4).
 * Пока g_capture_reset_req (ожидает обслуживания main) или g_dma_busy — ничего
 * не делает. Каждая вычитка: Quiesce -> FIFO_LENGTH bounded poll ->
 * 0xA4 прямым DR -> DMA; сбой засчитан кодом capture_fail() (коды 1/2/6/7),
 * молчаливого отказа нет. dest_buf — spi_rx_buf вызывающего (D1 SRAM).
 */
void bsp_capture_service_from_isr(uint8_t *dest_buf, bool fresh_event);

/**
 * Abort зависшей транзакции по TIM2-watchdog (Docs/02 §4 п.7, находка B3,
 * D1.2a): вызывается из TIM2_IRQHandler (через watchdog_tick ниже) при
 * g_dma_busy >= 2 тика (~20 мс). Гасит RXDMAEN/TXDMAEN, поднимает CS = 1,
 * quiesce обоих потоков, код 11, растёт bsp_capture_error_count(), ставит
 * g_capture_reset_req — отложенный CMD (0x7E) = 0xB0 + 20 мс выполняет main
 * вне ISR.
 */
void bsp_capture_dma_timeout_abort(void);

/**
 * Тик TIM2-watchdog: вызвать из TIM2_IRQHandler при g_dma_busy (D1.2a).
 * Считает тики busy; достигнув CAPTURE_DMA_TIMEOUT_TICKS (2 тика ~ 20 мс),
 * вызывает bsp_capture_dma_timeout_abort().
 */
void bsp_capture_dma_timeout_watchdog_tick(void);

/**
 * Запрос отложенного сброса после hardware error потока 0 (TEIF/FEIF/DMEIF):
 * закрытие транзакции (quiesce, CS = 1, снятие pending/флагов) +
 * g_capture_reset_req, БЕЗ второго кода ошибки (код 3 уже поставлен
 * bsp_capture_error_raise). Docs/02 §4 «Сброс при сбое SPI/DMA», D1.2a.
 */
void bsp_capture_hw_error_reset(void);

/**
 * Сброс drain-цепочки и watchdog-счётчика после завершения отложенной
 * процедуры main (bsp_capture_reset_req уже снят вызывающим): следующий
 * свежий FWM получает полный бюджет 4 перезапусков (Docs/02 §4).
 */
void bsp_capture_reset_resume(void);

/**
 * Чтение температуры датчика в тихом окне производителя (Docs/02 §5
 * «предпочтительный вариант», этап D1.2b). Вызывать ТОЛЬКО из TIM2_IRQHandler
 * при g_dma_busy == false: тот же гарантированно тихий кадр (потоки
 * остановлены TC-цепочкой, RXDMAEN/TXDMAEN сброшены, CS = 1). Троттл —
 * счётчик тиков TIM2, не чаще одного чтения на DRV_BMI160_TEMP_PERIOD_MS
 * (500 мс >= 425 мс блока). Результат — g_last_temp_i8 (drv_bmi160.h),
 * потребитель кладёт его в temp_i8 заголовка блока (Docs/04 §3).
 * Прямые регистры SPI1 (bounded poll), ни HAL_GetTick(), ни HAL_Delay(),
 * ни HAL_SPI_*, ни float.
 */
void bsp_capture_service_temperature_isr(void);

/**
 * Завершение приёма: вызывается из DMA2_Stream0_IRQHandler после снятия
 * флагов потока. Гасит DMA-запросы SPI1 и поднимает CS (конец транзакции
 * BMI160 определяется по фронту CS = 1).
 */
void bsp_capture_dma_complete(void);

/**
 * Разбор принятого пакета FIFO_DATA (Docs/02 §4, заголовки BMI160).
 * Заголовок сравнивается ПОСЛЕ маски & 0xFC (BMI160_FIFO_TAG_INTR_MASK,
 * находка A12, этап D1.2b): младшие 2 бита вендорского тега не значимы.
 *   0x84 Regular Accel Frame : 1 + 6 байт {XL,XH,YL,YH,ZL,ZH} -> ring_push_sample
 *   0x80 0x00 Empty/Overread : маркер пустого FIFO — ОБА байта учтены как часть
 *                              маркера; разбор остановлен, хвост пакета засчитан
 *                              в потерянные сэмплы и поднят SENSOR_OVR
 *   0x40 Skip Frame          : 2 байта, skip_cnt пропущенных сэмплов -> сетка
 *                              ODR + ТОТ ЖЕ аккумулятор/флаг SENSOR_OVR (B6)
 *   0x44 Sensortime Frame    : 4 байта, игнорируем
 *   0x48 FIFO Config Change  : 2 байта, игнорируем
 *   любой другой заголовок   : код 12, разбор остановлен, хвост засчитан
 * Неполный кадр в конце пакета — байты уже вычитаны из FIFO датчика и
 * потеряны: хвост ЗАСЧИТАН (bsp_capture_lost_sample_count()), молча
 * бросать пакет запрещено.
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

/**
 * Приёмный буфер производителя g_spi_rx_buf[BSP_CAPTURE_BUF_SIZE] (D1 SRAM,
 * aligned 4, Docs/01 §5.1). С D1.2a буфер принадлежит модулю захвата:
 * ISR-производитель пишет в него сам; наружу он нужен только BOOT/отладочным
 * вызовам bsp_capture_start_dma().
 */
uint8_t *bsp_capture_spi_buffer(void);

/**
 * Учёт потерянных сэмплов сетки ODR со стороны захвата (Docs/04 §3, D1.2b):
 * skip-кадры 0x40 + засчитанные хвосты пакетов (0x80 0x00, неизвестный
 * заголовок, неполный кадр). Сброшенные кольцом блоки (680 за блок) сюда
 * НЕ входят — их считает кольцо (ring_overflow_count()). Наружу — для
 * UART-отчёта; в кольцевую сетку каждый случай уходит немедленно через
 * ring_report_sample_loss() (следующий опубликованный блок получит
 * sample_index с видимым скачком).
 * (Прежний bsp_capture_skip_frame_count() УДАЛЁН на D1.2b, находка B6:
 * отдельного счётчика skip-фреймов больше нет.)
 */
uint32_t bsp_capture_lost_sample_count(void);

/** Число сбоев инициализации/запуска вычитки (запрет тихих отказов). */
uint32_t bsp_capture_error_count(void);

/**
 * Код последнего сбоя захвата (0 — сбоев ещё не было):
 *   1  — командный байт 0xA4 не прошёл (bounded poll исчерпал лимит либо
 *        HAL-таймаут в BOOT-версии)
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
 *   11 — транзакция зависла: TIM2-watchdog (D1.2a, находка B3) ->
 *        abort + g_capture_reset_req -> CMD (0x7E) = 0xB0 в main
 *   12 — разбор пакета встретил заголовок вне списка 0x84/0x80/0x40/0x44/0x48
 *        (D1.2b): вероятный сбой SPI / потеря синхронизации кадров; хвост
 *        пакета засчитан в bsp_capture_lost_sample_count()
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
