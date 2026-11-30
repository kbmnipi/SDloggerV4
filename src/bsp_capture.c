/**
 * bsp_capture.c — захват сырых байтов FIFO BMI160 по SPI1 DMA (Docs/02 §4, Docs/03 §1).
 *
 * ПРОИЗВОДИТЕЛЬ ПОЛНОСТЬЮ В ПРЕРЫВАНИЯХ (Docs/05 §2.1, этап D1.2a):
 *   EXTI9_5_IRQHandler (PB5), DMA2_Stream0_IRQHandler (TC, drain-цепочка)
 *   и TIM2_IRQHandler (10 мс: страховка + watchdog зависшей транзакции)
 *   вызывают bsp_capture_service_from_isr() -> bsp_capture_start_dma_isr().
 *   Главный цикл НЕ читает FIFO_LENGTH, НЕ делает Quiesce и НЕ запускает
 *   потоки; он только обслуживает отложенный сброс g_capture_reset_req
 *   (CMD (0x7E) = 0xB0 + 20 мс, Docs/02 §4 «Сброс при сбое SPI/DMA»).
 *   Внутри ISR-производителя нет HAL_GetTick()/HAL_Delay()/HAL_SPI_*
 *   (Docs/02 §4 «Ограничение контекста ISR», TICK_INT_PRIORITY = 0x0F):
 *   опрос FIFO_LENGTH и командный байт 0xA4 — прямыми регистрами SPI1
 *   с фиксированным числом итераций (drv_bmi160.c, D1.2a). HAL_DMA_* в ISR
 *   допустимы: они не обращаются к SysTick (проверено по исходникам HAL
 *   1.28.3: tick-таймауты есть только в HAL_SPI_* и HAL_SD_*).
 *
 * Транзакция вычитки (одна, непрерывная, пока CS = 0) — порядок Docs/02 §4 п.1..4:
 *   1. Quiesce (п.1): потоки остановлены, SPI1->CR2 RXDMAEN/TXDMAEN сброшены, SPI1->DR пуст.
 *   2. FIFO_LENGTH_0..1 (0x22..0x23) bounded poll (п.2) -> fifo_bytes; SENSOR_OVR >= 1015 (п.3).
 *   3. CS (PA4) = 0 и одиночный байт 0xA4 (0x80 | 0x24) прямым DR — открывается окно FIFO_DATA.
 *   4. DMA2 Stream 0/CH3: SPI1->DR -> dest_buf (N байт, N = min(fifo_bytes, 252), кратно 7) (п.4).
 *   5. DMA2 Stream 3/CH3: массив dummy-байтов -> SPI1->DR (N байт) — тактовые импульсы.
 *   6. TC потока приёма (stm32f4xx_it.c) -> bsp_capture_dma_complete() -> CS = 1.
 *
 * Разбор принятых байтов (заголовки 0x84/0x80/0x40/0x44/0x48 ПОСЛЕ маски
 * & 0xFC — находка A12, кольцевой буфер) выполняется
 * В прерывании завершения приёма: DMA2_Stream0_IRQHandler -> 
 * bsp_capture_parse_last_packet() (Docs/05 §2 п.1). Только так пакет успевает
 * попасть в кольцо до того, как ISR-цепочка перезапустит DMA в тот же буфер.
 *
 * D1.2b (Docs/02 §4 «Разбор фреймов», Docs/04 §3/§3.1): каждый случай разбора
 * учтён — skip-кадр 0x40 и fifo_bytes >= 1015 питают ОДИН аккумулятор
 * SENSOR_OVR (находка B6) и выставляют бит 1 в ТЕКУЩИЙ набираемый слот кольца;
 * потерянные сэмплы (0x40, засчитанные хвосты пакетов) продвигают сетку ODR
 * кольца (ring_report_sample_loss) — sample_index заголовка получает видимый
 * скачок lost >= 0 (Docs/04 §3, находка A19); потеря целого блока (680)
 * учтена самим кольцом (ring_note_dropped_block).
 *
 * D1.2b (Docs/02 §5 «предпочтительный вариант»): температуру датчика читает
 * сам производитель в тихом окне после завершения drain —
 * bsp_capture_service_temperature_isr() из TIM2_IRQHandler при g_dma_busy==false,
 * троттл не чаще одного чтения на CAPTURE_TEMP_TICKS (500 мс), bounded
 * регистрами (drv_bmi160_read_temp_i8_isr), значение — g_last_temp_i8.
 *
 * Drain (Docs/02 §4 «Правило слива», находка A33): после TC приёма ISR сам
 * перечитывает FIFO_LENGTH и перезапускает вычитку, пока fifo_bytes >= 7,
 * НО не более BSP_CAPTURE_DRAIN_MAX_RESTARTS (4) перезапусков подряд за одно
 * входе прерывания (Docs/02 §4 D1.2a): 4 x 252 Б покрывают весь FIFO 1024 Б,
 * а зависшая MISO (fifo_bytes = 0x7FF навсегда) не может удержать drain вечно.
 *
 * Таймаут транзакции (Docs/02 §4 п.7, находка B3): TIM2 считает тики при
 * g_dma_busy; >= CAPTURE_DMA_TIMEOUT_TICKS (2 тика = ~20 мс против < 1 мс
 * штатных 252 Б) — транзакция признана зависшей: потоки abort, CS = 1,
 * код 11, g_capture_reset_req = true -> main делает CMD = 0xB0.
 *
 * Длина вычитки определяется внутри модуля: FIFO_LENGTH читается сразу после
 * Quiesce (Docs/02 §4 п.1..4), вызывающий длину не задаёт.
 * bsp_capture_start_dma() (HAL-путь с таймаутами) остаётся ТОЛЬКО для BOOT
 * и ручных отладочных вычиток — из ISR производителя вызывать запрещено.
 */

#include "bsp_capture.h"

#include "drv_bmi160.h"
#include "log_ring.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_it.h"

/* Пара Stream + Channel обязана быть exactly из матрицы RM0090 (Docs/03 §1):
   неверная пара -> "0 байт передано" без какого-либо флага ошибки. */
#define CAPTURE_RX_DMA_INSTANCE DMA2_Stream0
#define CAPTURE_TX_DMA_INSTANCE DMA2_Stream3
#define CAPTURE_DMA_CHANNEL DMA_CHANNEL_3

/* Docs/03 §1: приоритет SPI1 строго выше SDIO (MEDIUM) — запись на карту
   никогда не должна задерживать чтение датчика. */
#define CAPTURE_DMA_PRIORITY DMA_PRIORITY_VERY_HIGH

/* PB5 = INT1 датчика, Active HIGH (Docs/01 §2, INT_OUT_CTRL = 0x0A) */
#define CAPTURE_INT1_PORT GPIOB
#define CAPTURE_INT1_PIN GPIO_PIN_5
#define CAPTURE_EXTI_IRQn EXTI9_5_IRQn
#define CAPTURE_EXTI_PREEMPT_PRIORITY 6 /* по заданию этапа M0 */
#define CAPTURE_DMA_PREEMPT_PRIORITY 5  /* выше EXTI: конец приёма не ждёт следующего FWM */
#define CAPTURE_SPI1_PREEMPT_PRIORITY 6 /* сбой SPI1 = уровень прерывания датчика */

/* Команда чтения FIFO_DATA: 0x80 | 0x24 (Docs/02 §1). При чтении 0x24 адрес
   не инкрементируется — последовательно выгружается сам FIFO. */
#define BMI160_CMD_READ_FIFO_DATA 0xA4u
#define CAPTURE_DUMMY_BYTE 0xFFu

/* HAL-таймаут вычитки (CAPTURE_SPI_TIMEOUT_MS) удалён на D1.2a: командный
   байт обеих версий (BOOT и ISR) идёт bounded poll прямыми регистрами,
   HAL_SPI_Transmit в пути захвата больше не вызывается. */
/* Ждём сброса бита EN потока: заведомо больше времени последней памяти/DMA операции */
#define CAPTURE_DISABLE_GUARD 200000u

/* Docs/02 §4 «Правило слива» (D1.2a): лимит перезапусков drain-цепочки —
   BSP_CAPTURE_DRAIN_MAX_RESTARTS в bsp_capture.h (4 x 252 Б покрывают весь
   FIFO 1024 Б; без лимита зависшая MISO, fifo_bytes = 0x7FF, не завершает
   drain никогда). */

/* Docs/02 §4 п.7, находка B3 (D1.2a): транзакция обязана иметь таймаут у
   самой себя. Штатный приём 252 Б на 5.25 МГц занимает < 1 мс, TIM2 тикает
   каждые 10 мс (Docs/01 §3), поэтому >= 2 тика busy = транзакция зависла
   (MODF/обрыв MISO: ни TC, ни TE не приходят, CS остаётся LOW, gate
   отбивает все последующие запуски). */
#define CAPTURE_DMA_TIMEOUT_TICKS 2u

/* Флаги потока 0 (LIFCR) и потока 3 (LIFCR) — RM0090 DMA_LISR */
#define CAPTURE_RX_DMA_FLAGS                                                                                   \
    (DMA_FLAG_FEIF0_4 | DMA_FLAG_DMEIF0_4 | DMA_FLAG_TEIF0_4 | DMA_FLAG_HTIF0_4 | DMA_FLAG_TCIF0_4)
#define CAPTURE_TX_DMA_FLAGS                                                                                   \
    (DMA_FLAG_FEIF3_7 | DMA_FLAG_DMEIF3_7 | DMA_FLAG_TEIF3_7 | DMA_FLAG_HTIF3_7 | DMA_FLAG_TCIF3_7)

/* Заголовки фреймов BMI160 в FIFO (Docs/02_bmi160_ref.md §4).
   Сравнение — ПОСЛЕ маски 0xFC (находка A12): Bosch маскирует тег кадровой
   метки именно так (BMI160_FIFO_TAG_INTR_MASK = 0xFC, _Inbox/bmi160_defs.h:250;
   применение — _Inbox/bmi160.c:6177); младшие 2 бита заголовка — флаги
   прерываний и НЕ значимы для разбора. */
#define BMI160_FIFO_TAG_INTR_MASK 0xFCu /* маска тега заголовка (Docs/02 §4 A12) */
#define BMI160_FRAME_REGULAR_ACCEL 0x84u /* 1 + 6 байт {XL,XH,YL,YH,ZL,ZH} */
#define BMI160_FRAME_EMPTY 0x80u         /* маркер пустого FIFO 0x80 0x00 (Docs/02 §4) */
#define BMI160_FRAME_SKIP 0x40u          /* 1 + 1 байт счётчика пропущенных сэмплов */
#define BMI160_FRAME_SENSORTIME 0x44u    /* 1 + 3 байта, игнорируем */
#define BMI160_FRAME_FIFO_CONFIG 0x48u   /* 1 + 1 байт, игнорируем */
#define BMI160_FRAME_SKIP_DATA 1u        /* байт счётчика в skip-кадре */
#define BMI160_FRAME_EMPTY_DATA 1u       /* байт 0x00 в маркере пустого FIFO */
#define BMI160_FRAME_SENSORTIME_DATA 3u  /* байты sensor-time после заголовка */
#define BMI160_FRAME_FIFO_CONFIG_DATA 1u /* байт после заголовка 0x48 */

/* Дюйм-пакет lost-аккаунтинга (Docs/04 §3): недопустимо терять «по байту»,
   сетка ODR считает СЭМПЛЫ. Один accel-фрейм = 7 байт; потерянные байты
   пакета округляются ВВЕРХ до целых сэмплов (ceil), молча бросать пакет
   запрещено (rules/03-discipline «No silent failures»). */
#define CAPTURE_FRAME_TOTAL_BYTES 7u

/* Температура датчика в тихом окне производителя (Docs/02 §5 «предпочтительный
   вариант», этап D1.2b): не чаще одного раза на блок ≈ 425 мс (680 сэмплов
   при 1600 Гц); счётчик тиков TIM2 (10 мс, Docs/01 §3). */
#define CAPTURE_TEMP_TICKS (DRV_BMI160_TEMP_PERIOD_MS / 10u)

static DMA_HandleTypeDef g_hdma_spi1_rx;
static DMA_HandleTypeDef g_hdma_spi1_tx;

/* Dummy-байты тактирования SPI1 (модуль BMI160 отдаёт данные только на фронтах SCLK).
   DMA-буфер -> обязателен D1 SRAM (Docs/01 §5). */
static uint8_t g_tx_dummy[BSP_CAPTURE_MAX_LEN] __attribute__((section(".d1ram"), aligned(4)));

/* Приёмный буфер DMA-вычитки FIFO_DATA (Docs/01 §5.1: spi_rx_buf[256], D1 SRAM,
   aligned 4 — пишет DMA2 Stream0). С D1.2a живёт в модуле захвата: производитель
   исполняется в прерываниях (stm32f4xx_it.c), а main() больше не участвует в
   вычитке и не передаёт буфер (Docs/05 §2.1). Наружу — только через
   bsp_capture_spi_buffer() (BOOT/отладочные вызовы bsp_capture_start_dma()). */
static uint8_t g_spi_rx_buf[BSP_CAPTURE_BUF_SIZE] __attribute__((section(".d1ram"), aligned(4)));

static volatile uint32_t g_capture_errors;

/* Единый аккумулятор SENSOR_OVR (находка B6, этап D1.2b): один счётчик на оба
   случая Docs/02 §4 — fifo_bytes >= 1015 (почти полный FIFO датчика) и
   skip-кадр 0x40. Прежняя пара g_capture_skip_frames / g_capture_sensor_ovr
   описывала одно и то же и никем не читалась — объединена
   (bsp_capture_sensor_ovr_count() остаётся наружу). */
static volatile uint32_t g_capture_sensor_ovr;

/* Учёт ПОТЕРЯННЫХ сэмплов сетки ODR (Docs/04 §3, этап D1.2b): skip-кадры 0x40
   и байты хвоста пакета, разобранные как потеря (0x80 0x00 / неизвестный
   заголовок / неполный кадр). Наружу — bsp_capture_lost_sample_count();
   одновременно каждый случай продвигает сетку кольца (ring_report_sample_loss). */
static volatile uint32_t g_capture_lost_samples;

/* Код последнего сбоя захвата (diagnosis, этап M1). Пишет capture_fail(),
   читает bsp_capture_last_error(). Счётчик g_capture_errors отвечает на
   вопрос «сколько раз», код — на вопрос «почему именно». */
static volatile uint32_t g_last_capture_error;

/* Последний прочитанный FIFO_LENGTH (0x22..0x23) одной вычитки: ставится в
   bsp_capture_start_dma() на КАЖДЫЙ заход, включая отказ SPI-чтения (там
   лежит sentinel 0xFFFF = 65535) и нулевой FIFO. Диагностическая величина
   для строки [RUN] ERR (FIFO = ...): различает «DMA стартует и падает» (FIFO живой)
   от «датчик не отдаёт длину» (65535) и «FWM без данных» (0). */
static volatile uint16_t g_capture_last_fifo_len;

/* Коды capture_fail():
   1  — командный байт 0xA4 не прошёл (BOOT-путь: HAL_SPI_Transmit timeout;
        ISR-путь: bounded poll исчерпал DRV_BMI160_SPI_SPIN_LIMIT)
   2  — HAL_DMA_Start_IT отказал (RX- или TX-поток: HAL_BUSY/HAL_ERROR)
   3  — аппаратная ошибка DMA-потока (TEIF/FEIF/DMEIF потока 0,
        DMA2_Stream0_IRQHandler -> bsp_capture_error_raise(), stm32f4xx_it.c)
   4  — ring_push_sample: авария состояния кольца (счётчик сэмплов вышел за
      680). Переполнение кольца сюда НЕ попадает: оно возвращает true и
       растёт ring_overflow_count() (Docs/05 §2.2, находка B5)
   5  — bsp_capture_start_dma(dest_buf == NULL)
   6  — Quiesce: бит EN потока не сбросился за CAPTURE_DISABLE_GUARD
   7  — FIFO_LENGTH вернул 0xFFFF (SPI1-чтение 0x22..0x23 сбой/таймаут;
        BOOT — HAL-версия, ISR — bounded poll drv_bmi160_get_fifo_length_isr)
   8  — HAL_DMA_Init() на потоках захвата не прошёл (этап init)
   9  — TC потока 0 без принятой транзакции (dest/len не установлены)
   10 — bsp_capture_parse_fifo: buf == NULL || len == 0
    11 — (D1.2a) транзакция зависла: TIM2 watchdog CAPTURE_DMA_TIMEOUT_TICKS
         тиков при g_dma_busy (находка B3) -> abort + g_capture_reset_req
    12 — (D1.2b) разбор пакета встретил заголовок вне списка 0x84/0x80/0x40/
         0x44/0x48: вероятный сбой SPI / потеря синхронизации кадров; хвост
         пакета засчитан в g_capture_lost_samples (запрет молчаливых потерь) */
#define CAPTURE_ERR_SPI_CMD_TX 1u
#define CAPTURE_ERR_DMA_START 2u
#define CAPTURE_ERR_DMA_HW 3u
#define CAPTURE_ERR_RING_FULL 4u
#define CAPTURE_ERR_NULL_BUF 5u
#define CAPTURE_ERR_QUIESCE 6u
#define CAPTURE_ERR_FIFO_LEN_SPI 7u
#define CAPTURE_ERR_DMA_INIT 8u
#define CAPTURE_ERR_TC_NO_TXN 9u
#define CAPTURE_ERR_PARSE_ARGS 10u
#define CAPTURE_ERR_DMA_TIMEOUT 11u
#define CAPTURE_ERR_PARSE_HEADER 12u

/* Принятый пакет последней завершённой вычитки: буфер и длина. Ставятся
   ДО запуска потоков, читаются из прерывания TC (bsp_capture_parse_last_packet). */
static uint8_t *g_capture_dest;
static uint16_t g_capture_accepted_len;

/* Вычитка в полёте: ставит bsp_capture_start_dma() / bsp_capture_start_dma_isr(),
   снимает DMA2_Stream0_IRQHandler (TC или ошибка) или TIM2-watchdog
   (bsp_capture_dma_timeout_abort()). См. bsp_capture.h */
volatile bool g_dma_busy = false;

/* Отложенный сброс конвейера (Docs/02 §4 «Сброс при сбое SPI/DMA», D1.2a):
   ставит ISR (таймаут транзакции код 11 или hardware error потока), снимает
   main() после CMD (0x7E) = 0xB0 + 20 мс. Пока true, производитель (оба
   EXTI9_5 и TIM2 + drain-цепочка) заперт: ISR не имеет права выполнять
   HAL_Delay(20), поэтому сброс выполняет главный цикл, а ISR только
   выставляет флаг и останавливает конвейер. */
volatile bool g_capture_reset_req = false;

/* Тики TIM2, проведённые с g_dma_busy = true (Docs/02 §4 п.7, находка B3).
   Ставит/считает TIM2_IRQHandler, обнуляют TC/ошибка потока 0 и abort. */
static volatile uint8_t g_dma_stuck_ticks;

/* Перезапуски drain-цепочки подряд (Docs/02 §4 «Правило слива»). Обнуляется
   при свежем событии производителя (входе EXTI9_5/TIM2) и при abort;
   bsp_capture_service_from_isr() не делает больше BSP_CAPTURE_DRAIN_MAX_RESTARTS
   циклов CS=0..CS=1 на одно входе прерывания. */
static uint8_t g_drain_chain_count;

static void capture_fail(uint32_t code)
{
    g_last_capture_error = code;
    g_capture_errors++;
}

/**
 * Событие SENSOR_OVR (Docs/02 §4 п.3 + «Разбор фреймов» 0x40; находка B6,
 * этап D1.2b): ОДИН аккумулятор на все случаи переполнения на стороне
 * датчика (fifo_bytes >= 1015 и skip-кадр 0x40) + бит SENSOR_OVR в ТЕКУЩИЙ
 * набираемый слот кольца (Docs/04 §3.1 бит 1) — наружу через 16-байтный
 * заголовок блока VLOG. Тот же путь поднимает маркер пустого FIFO 0x80 0x00
 * и сбой чтения FIFO_LENGTH (0xFFFF): данные гарантированно теряются,
 * флаг обязан быть видим на ПК (Docs/04 §4 — участок БПФ рвётся по флагу),
 * а не только в UART-строке [RUN] ERR.
 */
static void capture_sensor_ovr_event(void)
{
    g_capture_sensor_ovr++;
    ring_report_sample_loss(0u, true);
}

/**
 * Учёт потерянных сэмплов сетки ODR (Docs/04 §3, этап D1.2b): продвигает
 * local-аккумулятор модуля (диагностика UART) и сетку кольца (следующий
 * опубликованный блок получит sample_index с видимым скачком lost >= 0).
 */
static void capture_account_lost(uint16_t samples)
{
    if (samples != 0u) {
        g_capture_lost_samples += samples;
        ring_report_sample_loss(samples, false);
    }
}

/**
 * Потеря хвоста принятого пакета (Docs/02 §4 «0x80 ... хвост обязан попасть
 * в счётчик потерянных байт, а не исчезнуть молча» + «необработанный остаток
 * обязан быть засчитан»): байты уже вычитаны из FIFO датчика и не вернутся;
 * пересчёт в сэмплы — округление ВВЕРХ до целых фреймов (7 байт).
 */
static void capture_account_tail_loss(uint16_t bytes)
{
    if (bytes != 0u) {
        capture_account_lost((uint16_t)((bytes + CAPTURE_FRAME_TOTAL_BYTES - 1u) /
                                       CAPTURE_FRAME_TOTAL_BYTES));
    }
}

void bsp_capture_error_raise(void)
{
    /* Вызывается из DMA2_Stream0_IRQHandler по TEIF0/FEIF0/DMEIF0 —
       аппаратная ошибка потока (код 3) */
    capture_fail(CAPTURE_ERR_DMA_HW);
}

/**
 * Остановить поток и привести HAL-состояние в READY.
 * Наш DMA2_Stream0_IRQHandler снимает флаги сам и НЕ вызывает HAL_DMA_IRQHandler(),
 * поэтому hdma->State сбрасывается здесь явно — иначе HAL_DMA_Start_IT()
 * навсегда вернёт HAL_ERROR после первой вычитки.
 * Lock сбрасывается по той же причине: HAL 1.28.3 HAL_DMA_Start_IT()
 * (stm32f4xx_hal_dma.c:462) ставит __HAL_LOCK и снимает его только в ветке
 * HAL_BUSY (492) — на УСПЕШНОМ старте Lock остаётся HAL_LOCKED до конца
 * навсегда, разблокировка обычно делает HAL_DMA_IRQHandler() через колбэк,
 * а мы его обходим. Без hdma->Lock = HAL_UNLOCKED второй же HAL_DMA_Start_IT()
 * возвращает HAL_BUSY по __HAL_LOCK (code 2) ещё до проверки State.
 */
static bool capture_quiesce_stream(DMA_HandleTypeDef *hdma, uint32_t flags)
{
    uint32_t guard = 0u;

    __HAL_DMA_DISABLE(hdma);
    while ((hdma->Instance->CR & DMA_SxCR_EN) != 0u) {
        if (++guard >= CAPTURE_DISABLE_GUARD) {
            return false;
        }
    }

    __HAL_DMA_CLEAR_FLAG(hdma, flags);

    hdma->ErrorCode = HAL_DMA_ERROR_NONE;
    hdma->State = HAL_DMA_STATE_READY;
    hdma->Lock = HAL_UNLOCKED;

    return true;
}

/**
 * Освободить SPI1->DR от остатков предыдущей транзакции (Docs/02 §4 п.1).
 *
 * Порядок обращений СТРОГО SR -> DR, именно в такой последовательности RM0090
 * снимает OVR («cleared by a software sequence (an additional read) of the
 * SPI_SR register, followed by a read of the SPI_DR register»); чтение DR
 * снимает RXNE. Макрос HAL __HAL_SPI_CLEAR_OVRFLAG делает наоборот, DR -> SR
 * (stm32f4xx_hal_spi.h:430-434), поэтому на HAL-сброс здесь не полагаемся
 * вовсе (аудит M1, W-2). Оба обращения volatile-указатели, порядок между ними
 * компилятор переставить не вправе.
 */
static void capture_flush_spi_rx(void)
{
    uint32_t guard = 0u;

    while (((SPI1->SR & SPI_FLAG_RXNE) != 0u) || ((SPI1->SR & SPI_FLAG_OVR) != 0u)) {
        (void)SPI1->SR; /* 1-е: SR — первая половина сброса OVR (RM0090) */
        (void)SPI1->DR; /* 2-е: DR — снимает RXNE и завершает сброс OVR  */
        if (++guard >= 8u) {
            break;
        }
    }
}

/**
 * Direct-register SPI1: один байт (командный) full-duplex с ограниченным
 * числом попыток — ISR-безопасный путь (Docs/02 §4 «Ограничение контекста
 * ISR», этап D1.2a). Тот же порядок фаз, что bmi160_xfer_bounded() в
 * drv_bmi160.c: TXE -> DR -> RXNE (чтение DR снимает RXNE/OVR) -> BSY = 0.
 * Ответный байт датчика на командном такте здесь не принимается осознанно:
 * его выгребает capture_flush_spi_rx() ДО запуска RX DMA (Docs/02 §4 п.6,
 * находка A11). Командный такт обязан завершиться до подъёма RXDMAEN/TXDMAEN.
 */
static bool capture_cmd_byte_isr(uint8_t cmd)
{
    uint32_t guard = 0u;

    while ((SPI1->SR & SPI_FLAG_TXE) == 0u) {
        if (++guard >= DRV_BMI160_SPI_SPIN_LIMIT) {
            return false;
        }
    }
    SPI1->DR = cmd;

    guard = 0u;
    while ((SPI1->SR & SPI_FLAG_RXNE) == 0u) {
        if (++guard >= DRV_BMI160_SPI_SPIN_LIMIT) {
            return false;
        }
    }
    (void)SPI1->DR; /* снять RXNE/OVR от ответного байта командного такта */

    guard = 0u;
    while ((SPI1->SR & SPI_FLAG_BSY) != 0u) {
        if (++guard >= DRV_BMI160_SPI_SPIN_LIMIT) {
            return false;
        }
    }

    return true;
}

void bsp_capture_dma_init(void)
{
    SPI_HandleTypeDef *hspi = drv_bmi160_spi_handle();

    __HAL_RCC_DMA2_CLK_ENABLE();

    for (uint32_t i = 0u; i < BSP_CAPTURE_MAX_LEN; i++) {
        g_tx_dummy[i] = CAPTURE_DUMMY_BYTE;
    }

    /* SPI1_RX: SPI1->DR -> память, инкремент только по памяти */
    g_hdma_spi1_rx.Instance = CAPTURE_RX_DMA_INSTANCE;
    g_hdma_spi1_rx.Init.Channel = CAPTURE_DMA_CHANNEL;
    g_hdma_spi1_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
    g_hdma_spi1_rx.Init.PeriphInc = DMA_PINC_DISABLE;
    g_hdma_spi1_rx.Init.MemInc = DMA_MINC_ENABLE;
    g_hdma_spi1_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    g_hdma_spi1_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    g_hdma_spi1_rx.Init.Mode = DMA_NORMAL;
    g_hdma_spi1_rx.Init.Priority = CAPTURE_DMA_PRIORITY;
    g_hdma_spi1_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&g_hdma_spi1_rx) != HAL_OK) {
        capture_fail(CAPTURE_ERR_DMA_INIT);
        return;
    }

    /* SPI1_TX: память -> SPI1->DR. Поток 3, Channel 3 — законная пара (Docs/03 §1) */
    g_hdma_spi1_tx.Instance = CAPTURE_TX_DMA_INSTANCE;
    g_hdma_spi1_tx.Init.Channel = CAPTURE_DMA_CHANNEL;
    g_hdma_spi1_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
    g_hdma_spi1_tx.Init.PeriphInc = DMA_PINC_DISABLE;
    g_hdma_spi1_tx.Init.MemInc = DMA_MINC_ENABLE;
    g_hdma_spi1_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    g_hdma_spi1_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    g_hdma_spi1_tx.Init.Mode = DMA_NORMAL;
    g_hdma_spi1_tx.Init.Priority = CAPTURE_DMA_PRIORITY;
    g_hdma_spi1_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&g_hdma_spi1_tx) != HAL_OK) {
        capture_fail(CAPTURE_ERR_DMA_INIT);
        return;
    }

    /* Ручки DMA привязываем к SPI1: корректное состояние HAL-драйвера SPI */
    hspi->hdmarx = &g_hdma_spi1_rx;
    hspi->hdmatx = &g_hdma_spi1_tx;

    (void)capture_quiesce_stream(&g_hdma_spi1_rx, CAPTURE_RX_DMA_FLAGS);
    (void)capture_quiesce_stream(&g_hdma_spi1_tx, CAPTURE_TX_DMA_FLAGS);
    SPI1->CR2 &= (uint32_t)~(SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN);

    /* Прерывание ставим на приём (Transfer Complete потока 0) И на передачу
       (поток 3, он завершается на такт позже): TEIF3/TCIF3 теперь доходят до
       HAL_DMA_IRQHandler (stm32f4xx_it.c) — сбой TX-потока больше не может
       бесследно оставить g_dma_busy = true и CS = LOW (Docs/02 §4 п.1,
       аудит M1 BUG-4). */
    HAL_NVIC_ClearPendingIRQ(DMA2_Stream0_IRQn);
    HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, CAPTURE_DMA_PREEMPT_PRIORITY, 0u);
    HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);

    HAL_NVIC_ClearPendingIRQ(DMA2_Stream3_IRQn);
    HAL_NVIC_SetPriority(DMA2_Stream3_IRQn, CAPTURE_DMA_PREEMPT_PRIORITY, 0u);
    HAL_NVIC_EnableIRQ(DMA2_Stream3_IRQn);

    /* OVR/MODF/FRE на SPI1 во время DMA-вычитки теперь обрабатывает
       HAL_SPI_IRQHandler (stm32f4xx_it.c), а не бесконечный .weak цикл из
       startup (Docs/02 §4 «Сброс при сбое SPI/DMA», аудит M1 BUG-4).
       Честно о границах: HAL_SPI_IRQHandler разбирает эти флаги только когда в
       SPI1->CR2 стоит ERRIE (hal_spi.c:2418 проверяет
       SPI_CHECK_IT_SOURCE(itsource, SPI_IT_ERR)); ERRIE ставят IT/DMA-функции
       HAL, а нашу вычитку потоками мы запускаем сами через HAL_DMA_Start_IT,
       поэтому основным источником отчёта о сбое остаются флаги DMA2 Stream0 ->
       bsp_capture_error_raise() и теперь ещё HAL_DMA_IRQHandler потока 3. */
    HAL_NVIC_ClearPendingIRQ(SPI1_IRQn);
    HAL_NVIC_SetPriority(SPI1_IRQn, CAPTURE_SPI1_PREEMPT_PRIORITY, 0u);
    HAL_NVIC_EnableIRQ(SPI1_IRQn);
}

void bsp_capture_exti_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* PB5: датчик выставил INT1 Active HIGH / push-pull (INT_OUT_CTRL = 0x0A),
       значит значимый фронт — нарастающий. Pull-down — страховка от ложных
       фронтов, когда датчик ещё не подключён (плата только приехала). */
    gpio.Pin = CAPTURE_INT1_PIN;
    gpio.Mode = GPIO_MODE_IT_RISING;
    gpio.Pull = GPIO_PULLDOWN;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(CAPTURE_INT1_PORT, &gpio);

    /* Линии 6..9 на этом этапе не используются, но сбрасываем всю группу:
       мусор после POR не должен выстрелить первым же вызовом. */
    HAL_NVIC_ClearPendingIRQ(CAPTURE_EXTI_IRQn);
    HAL_NVIC_SetPriority(CAPTURE_EXTI_IRQn, CAPTURE_EXTI_PREEMPT_PRIORITY, 0u);
    HAL_NVIC_EnableIRQ(CAPTURE_EXTI_IRQn);
}

bool bsp_capture_start_dma(uint8_t *dest_buf)
{
    uint16_t fifo_bytes;
    uint16_t read_len;

    /* Docs/02 §4 п.1: Reentrancy gate — предыдущая вычитка ещё в полёте
       (FWM мог подняться раньше, чем прерывание TC разберёт пакет). Перезапуск
       потоков на середине транзакции изуродовал бы и буфер, и окно CS —
       отклоняем молча (false без инкремента ошибок: вызывающий не должен был
       считать, что данные пришли). */
    if (g_dma_busy) {
        return false;
    }

    if (dest_buf == NULL) {
        capture_fail(CAPTURE_ERR_NULL_BUF);
        return false;
    }

    /* Docs/02 §4 п.1: Quiesce — потоки остановлены, DMA-запросы SPI1 сброшены,
       SPI1->DR пуст. Обязательно ДО опроса FIFO_LENGTH: иначе остаток прошлой
       транзакции прочитался бы как счётчик байт. */
    SPI1->CR2 &= (uint32_t)~(SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN);
    if (!capture_quiesce_stream(&g_hdma_spi1_rx, CAPTURE_RX_DMA_FLAGS) ||
        !capture_quiesce_stream(&g_hdma_spi1_tx, CAPTURE_TX_DMA_FLAGS)) {
        capture_fail(CAPTURE_ERR_QUIESCE);
        return false;
    }
    capture_flush_spi_rx();

    /* Docs/02 §4 п.2: динамика FIFO читается каждый заход заново */
    fifo_bytes = drv_bmi160_get_fifo_length();
    g_capture_last_fifo_len = fifo_bytes; /* диагностический слепок: и 0xFFFF,
                                             и 0 — наружу через getter */
    if (fifo_bytes == BMI160_FIFO_LENGTH_SPI_ERROR) {
        /* 0xFFFF: линия SPI1 сдохла — вычитку не запускаем, но сбой засчитан
           (запрет тихих отказов), а не проигнорирован */
        capture_fail(CAPTURE_ERR_FIFO_LEN_SPI);
        return false;
    }
    if (fifo_bytes >= BSP_CAPTURE_FIFO_OVR_BYTES) {
        /* Docs/02 §4 п.3 + Docs/04 §3.1 бит 1 (D1.2b): почти полный FIFO —
           единый аккумулятор + бит SENSOR_OVR в ТЕКУЩИЙ набираемый слот кольца */
        capture_sensor_ovr_event();
    }

    /* Docs/02 §4 п.4: N = min(fifo_bytes, 252) */
    read_len = (fifo_bytes > (uint16_t)BSP_CAPTURE_MAX_LEN) ? (uint16_t)BSP_CAPTURE_MAX_LEN
                                                            : fifo_bytes;

    /* Округление ВНИЗ до кратного 7 (Docs/02 §4 п.4). Нечётный хвост 1..6 байт
       — часть фрейма: вычитав его из FIFO, следующая DMA-вычитка начнётся с
       середины фрейма, парсер потеряет синхронизацию и будет сыпать мусором.
       Хвост остаётся в FIFO и дочитывается следующим заходом. */
    read_len = (uint16_t)(read_len - (read_len % BSP_CAPTURE_FRAME_BYTES));
    if (read_len == 0u) {
        /* Docs/02 §4 п.3: fifo_bytes < 7 — прерывание снято, читать нечего.
           Штатный короткий опрос, ошибкой не считается. */
        return false;
    }

    g_dma_busy = true;
    g_dma_stuck_ticks = 0u;

    /* Docs/02 §4 п.4 (D1.2a): CS = 0 и командный байт 0xA4 — прямым
       SPI1->DR с bounded poll (bmi160_xfer_bounded в drv_bmi160.c недоступен
       отсюда, поэтому тот же bounded-порядок TXE -> DR -> RXNE -> BSY здесь;
       BOOT-путь тоже переведён на прямые регистры: единый командный путь,
       и код ISR/BOOT не расходится). HAL_SPI_Transmit больше не используется:
       его tick-таймаут в ISR-варианте был бы запрещён, а два разных пути
       одной команды расходятся при отладке. */
    drv_bmi160_cs_write(true);
    if (!capture_cmd_byte_isr(BMI160_CMD_READ_FIFO_DATA)) {
        drv_bmi160_cs_write(false);
        capture_flush_spi_rx();
        g_dma_busy = false;
        capture_fail(CAPTURE_ERR_SPI_CMD_TX);
        return false;
    }

    /* W-2 (аудит M1): командный байт 0xA4 сам по себе тактирует ОДИН ответный
       байт датчика — он оседает в SPI1 RX (RXNE, при спешке и OVR). Если его
       не выгрести, он станет spi_rx_buf[0] и сдвинет весь пакет на байт:
       парсер увидит мусор в заголовке. Окно CS = 0 это не трогает — чтение
       приёмного регистра SPI не вычитывает FIFO датчика. */
    capture_flush_spi_rx();

    /* CRITICAL FIX (M0 hardening): незакрытый pending-бит NVIC или старый
       TCIF0 потока 0 от прошлой транзакции выстрелили бы прерыванием в первые
       такты НОВОГО приёма и угнали бы его в bsp_capture_dma_complete() раньше
       времени. Снимаем и pending, и все флаги потока 0 в LIFCR (запись 1),
       непосредственно перед стартом потоков. */
    NVIC_ClearPendingIRQ(DMA2_Stream0_IRQn);
    DMA2->LIFCR = CAPTURE_RX_DMA_FLAGS;

    /* Буфер и принятая длина объявляются ДО запуска потоков: прерывание TC
       разбирает пакет по ним, и обязано видеть ровно те данные, которые
       реально пришли (Docs/05 §2 п.1). */
    g_capture_dest = dest_buf;
    g_capture_accepted_len = read_len;

    /* Docs/02 §4 п.4: Сначала включаем запрос и запускаем приём, только потом
       передачу: тактовые импульсы не должны появиться раньше готовности RX DMA. */
    SPI1->CR2 |= SPI_CR2_RXDMAEN;
    if (HAL_DMA_Start_IT(&g_hdma_spi1_rx, (uint32_t)&SPI1->DR, (uint32_t)dest_buf, read_len) != HAL_OK) {
        SPI1->CR2 &= (uint32_t)~SPI_CR2_RXDMAEN;
        drv_bmi160_cs_write(false);
        g_capture_accepted_len = 0u;
        g_capture_dest = NULL;
        g_dma_busy = false;
        capture_fail(CAPTURE_ERR_DMA_START);
        return false;
    }

    SPI1->CR2 |= SPI_CR2_TXDMAEN;
    if (HAL_DMA_Start_IT(&g_hdma_spi1_tx, (uint32_t)&g_tx_dummy[0], (uint32_t)&SPI1->DR, read_len) != HAL_OK) {
        SPI1->CR2 &= (uint32_t)~(SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN);
        (void)capture_quiesce_stream(&g_hdma_spi1_rx, CAPTURE_RX_DMA_FLAGS);
        drv_bmi160_cs_write(false);
        g_capture_accepted_len = 0u;
        g_capture_dest = NULL;
        g_dma_busy = false;
        capture_fail(CAPTURE_ERR_DMA_START);
        return false;
    }

    return true;
}

void bsp_capture_dma_complete(void)
{
    /* Приём завершён: SPI больше не должен просить DMA до следующей вычитки */
    SPI1->CR2 &= (uint32_t)~(SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN);

    /* Транзакция BMI160 заканчивается фронтом CS = 1: без него датчик считает,
       что окно FIFO_DATA ещё открыто, и следующий командный байт будет
       воспринят как продолжение чтения 0x24. */
    drv_bmi160_cs_write(false);
}

/**
 * Разбор принятого пакета FIFO_DATA и складывание сэмплов в кольцо.
 * Вызывается из прерывания завершения приёма через bsp_capture_parse_last_packet()
 * (Docs/05 §2 п.1). Публичная: остаётся точкой ручного разбора буфера вызывающим.
 */
void bsp_capture_parse_fifo(uint8_t *buf, uint16_t len)
{
    uint16_t idx = 0u;
    uint16_t tail;

    if (buf == NULL || len == 0u) {
        capture_fail(CAPTURE_ERR_PARSE_ARGS);
        return;
    }

    while (idx < len) {
        /* Docs/02 §4 (находка A12, D1.2b): заголовок сравнивается ПОСЛЕ маски
           0xFC (BMI160_FIFO_TAG_INTR_MASK, _Inbox/bmi160_defs.h:250) — младшие
           2 бита вендорского тега не значимы: 0x85/0x41 и т. п. легитимны и
           больше не отвергаются как «сбой SPI» (прежняя потеря пакета молча) */
        uint8_t hdr = (uint8_t)(buf[idx] & BMI160_FIFO_TAG_INTR_MASK);

        if (hdr == BMI160_FRAME_REGULAR_ACCEL) {
            int16_t x;
            int16_t y;
            int16_t z;

            if (((uint32_t)idx + CAPTURE_FRAME_TOTAL_BYTES) > (uint32_t)len) {
                /* неполный фрейм на конце пакета: байты уже вычитаны из FIFO
                   датчика и не вернутся — хвост ЗАСЧИТАН (Docs/02 §4), молча
                   бросать пакет запрещено (rules/03-discipline) */
                tail = (uint16_t)(len - idx);
                capture_account_tail_loss(tail);
                break;
            }

            /* {XL,XH,YL,YH,ZL,ZH} little-endian (Docs/02 §4, Docs/04 §3) */
            x = (int16_t)((uint16_t)buf[idx + 1u] | ((uint16_t)buf[idx + 2u] << 8));
            y = (int16_t)((uint16_t)buf[idx + 3u] | ((uint16_t)buf[idx + 4u] << 8));
            z = (int16_t)((uint16_t)buf[idx + 5u] | ((uint16_t)buf[idx + 6u] << 8));

            /* false — только настоящая авария состояния кольца. Переполнение
               кольца ring_push_sample() возвращает true и растёт
               overflow_count (Docs/05 §2.2), т.е. датчик не останавливается */
            if (!ring_push_sample(x, y, z)) {
                capture_fail(CAPTURE_ERR_RING_FULL);
                return;
            }
            idx = (uint16_t)(idx + CAPTURE_FRAME_TOTAL_BYTES);
        } else if (hdr == BMI160_FRAME_EMPTY) {
            /* Маркер пустого FIFO 0x80 0x00 (Docs/02 §4: вендорский
               FIFO_CONFIG_MSB_CHECK/LSB_CHECK, _Inbox/bmi160_defs.h:549-550):
               ОБА байта — часть маркера, «0x00» не разбирается как следующий
               заголовок. Дальше валидных данных в пакете нет; хвост после
               маркера уже вычитан из FIFO — засчитать как потерю (Docs/02 §4),
               молча бросать нельзя. Тот же флаг SENSOR_OVR, что у fifo >= 1015. */
            idx = (uint16_t)(idx + 1u + BMI160_FRAME_EMPTY_DATA);
            if (idx > len) {
                idx = len;
            }
            capture_sensor_ovr_event();
            capture_account_tail_loss((uint16_t)(len - idx));
            break;
        } else if (hdr == BMI160_FRAME_SKIP) {
            uint16_t skipped;

            if (((uint16_t)idx + 1u + BMI160_FRAME_SKIP_DATA) > (uint16_t)len) {
                tail = (uint16_t)(len - idx);
                capture_account_tail_loss(tail);
                break;
            }

            /* skip_cnt = buf[idx + 1] (Docs/02 §4): пропущенные сэмплы —
               в сетку ODR; ТОТ ЖЕ аккумулятор и ТОТ ЖЕ флаг SENSOR_OVR,
               что у fifo_bytes >= 1015 (Docs/04 §3.1, находка B6, D1.2b) */
            skipped = (uint16_t)buf[idx + 1u];
            idx = (uint16_t)(idx + 1u + BMI160_FRAME_SKIP_DATA);
            g_capture_sensor_ovr++;
            g_capture_lost_samples += skipped;
            ring_report_sample_loss(skipped, true);
        } else if (hdr == BMI160_FRAME_SENSORTIME) {
            if (((uint16_t)idx + 1u + BMI160_FRAME_SENSORTIME_DATA) > (uint16_t)len) {
                tail = (uint16_t)(len - idx);
                capture_account_tail_loss(tail);
                break;
            }
            idx = (uint16_t)(idx + 1u + BMI160_FRAME_SENSORTIME_DATA);
        } else if (hdr == BMI160_FRAME_FIFO_CONFIG) {
            if (((uint16_t)idx + 1u + BMI160_FRAME_FIFO_CONFIG_DATA) > (uint16_t)len) {
                tail = (uint16_t)(len - idx);
                capture_account_tail_loss(tail);
                break;
            }
            idx = (uint16_t)(idx + 1u + BMI160_FRAME_FIFO_CONFIG_DATA);
        } else {
            /* Заголовка нет в списке 0x84/0x80/0x40/0x44/0x48 (Docs/02 §4):
               вероятный сбой SPI или потеря синхронизации кадров — разбор
               прекращается, необработанный хвост пакета ЗАСЧИТАН (код 12),
               молча бросать пакет запрещено (rules/03-discipline) */
            capture_fail(CAPTURE_ERR_PARSE_HEADER);
            tail = (uint16_t)(len - idx);
            capture_account_tail_loss(tail);
            break;
        }
    }
}

/**
 * Разбор пакета последней завершённой DMA-вычитки (Docs/05 §2 п.1).
 * Вызывается из DMA2_Stream0_IRQHandler: разбор обязан завершиться ДО того,
 * как производитель перезапустит вычитку в тот же spi_rx_buf (аудит M1, BUG-2).
 */
void bsp_capture_parse_last_packet(void)
{
    if (g_capture_dest == NULL || g_capture_accepted_len == 0u) {
        capture_fail(CAPTURE_ERR_TC_NO_TXN); /* TC без принятой транзакции: состояние буфера неизвестно */
        return;
    }

    bsp_capture_parse_fifo(g_capture_dest, g_capture_accepted_len);
}

/* ==================== D1.2a: производитель в ISR ====================
   Ниже — путь, вызываемый ТОЛЬКО из прерываний preempt 5..6
   (EXTI9_5 / DMA2_Stream0 TC-цепочка / TIM2). Правила Docs/02 §4
   «Ограничение контекста ISR»: нет HAL_GetTick(), HAL_Delay(), HAL_SPI_* ;
   опрос FIFO_LENGTH — drv_bmi160_get_fifo_length_isr() (bounded poll
   прямыми регистрами), командный байт — capture_cmd_byte_isr() (прямой DR).
   HAL_DMA_Start_IT допустим: в HAL 1.28.3 tick-таймауты есть только у
   HAL_SPI_* и HAL_SD_*, у DMA-старта их нет. */

static bool bsp_capture_start_dma_isr(uint8_t *dest_buf);

/**
 * Запуск пакетного чтения FIFO_DATA (0xA4) из ISR — порядок Docs/02 §4 п.1..4,
 * только bounded-регистрами. Вызывается после Quiesce (он здесь же, п.1).
 * Возврат false — транзакция НЕ стартовала (gate закрыт, FIFO короче одного
 * фрейма, либо сбой bounded-SPI/Quiesce/DMA-start; сбой засчитан кодом,
 * молчаливого отказа нет).
 */
static bool bsp_capture_start_dma_isr(uint8_t *dest_buf)
{
    uint16_t fifo_bytes;
    uint16_t read_len;

    /* Docs/02 §4 п.1: reentrancy gate + запор на время отложенного сброса */
    if (g_dma_busy || g_capture_reset_req) {
        return false;
    }

    if (dest_buf == NULL) {
        capture_fail(CAPTURE_ERR_NULL_BUF);
        return false;
    }

    /* Docs/02 §4 п.1: Quiesce — строго ДО опроса FIFO_LENGTH (находка B2) */
    SPI1->CR2 &= (uint32_t)~(SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN);
    if (!capture_quiesce_stream(&g_hdma_spi1_rx, CAPTURE_RX_DMA_FLAGS) ||
        !capture_quiesce_stream(&g_hdma_spi1_tx, CAPTURE_TX_DMA_FLAGS)) {
        capture_fail(CAPTURE_ERR_QUIESCE);
        return false;
    }
    capture_flush_spi_rx();

    /* Docs/02 §4 п.2..3 (D1.2a): bounded poll прямыми регистрами (0x22/0x23
       одним циклом CS = 0); 0xFFFF = линия сдохла — явный код 7, gate закрыт */
    fifo_bytes = drv_bmi160_get_fifo_length_isr();
    g_capture_last_fifo_len = fifo_bytes; /* диагностический слепок и 0xFFFF, и 0 */
    if (fifo_bytes == BMI160_FIFO_LENGTH_SPI_ERROR) {
        capture_fail(CAPTURE_ERR_FIFO_LEN_SPI);
        /* D1.2b: линия SPI1 мертва -> данные теряются гарантированно;
           флаг SENSOR_OVR обязан дойти до заголовка блока (Docs/04 §3.1),
           не только до UART-строки [RUN] ERR (запрет тихих отказов) */
        capture_sensor_ovr_event();
        return false;
    }
    if (fifo_bytes >= BSP_CAPTURE_FIFO_OVR_BYTES) {
        /* Docs/02 §4 п.3 + Docs/04 §3.1 бит 1 (D1.2b): тот же единый
           аккумулятор и бит SENSOR_OVR, что у BOOT-пути и skip-кадров */
        capture_sensor_ovr_event();
    }

    /* Docs/02 §4 п.5: N = min(fifo_bytes, 252), округление ВНИЗ до кратного 7;
       остаток 1..6 байт остаётся в FIFO и дочитывается следующим заходом
       (находка A10). fifo_bytes < 7 — читать нечего, ошибкой не считается. */
    read_len = (fifo_bytes > (uint16_t)BSP_CAPTURE_MAX_LEN) ? (uint16_t)BSP_CAPTURE_MAX_LEN
                                                            : fifo_bytes;
    read_len = (uint16_t)(read_len - (read_len % BSP_CAPTURE_FRAME_BYTES));
    if (read_len == 0u) {
        return false;
    }

    g_dma_busy = true;
    g_dma_stuck_ticks = 0u;

    /* Docs/02 §4 п.6: CS = 0, командный байт 0xA4 прямым DR (bounded poll),
       затем вычистить приёмник SR -> DR: ответный байт командного такта не
       должен лечь в dest_buf[0] и сдвинуть пакет (находка A11) */
    drv_bmi160_cs_write(true);
    if (!capture_cmd_byte_isr(BMI160_CMD_READ_FIFO_DATA)) {
        drv_bmi160_cs_write(false);
        capture_flush_spi_rx();
        g_dma_busy = false;
        capture_fail(CAPTURE_ERR_SPI_CMD_TX);
        return false;
    }
    capture_flush_spi_rx();

    /* Снимем pending NVIC и старые флаги BOTH потоков непосредственно перед
       стартом (M0 hardening): чужой TC прошлой транзакции не должен угнать
       свежий приём в bsp_capture_dma_complete() раньше времени */
    NVIC_ClearPendingIRQ(DMA2_Stream0_IRQn);
    DMA2->LIFCR = CAPTURE_RX_DMA_FLAGS;
    NVIC_ClearPendingIRQ(DMA2_Stream3_IRQn);
    DMA2->LIFCR = CAPTURE_TX_DMA_FLAGS;

    /* Буфер и принятая длина объявляются ДО запуска потоков (Docs/05 §2 п.1) */
    g_capture_dest = dest_buf;
    g_capture_accepted_len = read_len;

    /* Docs/02 §4 п.4: сначала RX-запрос и приём, только потом передача —
       тактовые импульсы не должны появиться раньше готовности RX DMA */
    SPI1->CR2 |= SPI_CR2_RXDMAEN;
    if (HAL_DMA_Start_IT(&g_hdma_spi1_rx, (uint32_t)&SPI1->DR, (uint32_t)dest_buf, read_len) != HAL_OK) {
        SPI1->CR2 &= (uint32_t)~SPI_CR2_RXDMAEN;
        drv_bmi160_cs_write(false);
        g_capture_accepted_len = 0u;
        g_capture_dest = NULL;
        g_dma_busy = false;
        capture_fail(CAPTURE_ERR_DMA_START);
        return false;
    }

    SPI1->CR2 |= SPI_CR2_TXDMAEN;
    if (HAL_DMA_Start_IT(&g_hdma_spi1_tx, (uint32_t)&g_tx_dummy[0], (uint32_t)&SPI1->DR, read_len) != HAL_OK) {
        SPI1->CR2 &= (uint32_t)~(SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN);
        (void)capture_quiesce_stream(&g_hdma_spi1_rx, CAPTURE_RX_DMA_FLAGS);
        drv_bmi160_cs_write(false);
        g_capture_accepted_len = 0u;
        g_capture_dest = NULL;
        g_dma_busy = false;
        capture_fail(CAPTURE_ERR_DMA_START);
        return false;
    }

    return true;
}

/**
 * Запись вычитки из контекста прерываний производителя (Docs/05 §2.1,
 * Docs/02 §4 «Кто инициирует вычитку» + «Правило слива», этап D1.2a).
 *
 * Вызывается из EXTI9_5_IRQHandler (свежий FWM), TIM2_IRQHandler (страховка
 * 10 мс) и DMA2_Stream0_IRQHandler (после TC — drain-цепочка). ФRESH_EVENT =
 * true на входе EXTI/TIM2 (счётчик цепочки обнуляется), false при продолжении
 * цепочки после TC.
 *
 * Drain-цепочка ограничена BSP_CAPTURE_DRAIN_MAX_RESTARTS (4) транзакциями
 * на одно входе прерывания: 4 x 252 Б покрывают весь FIFO 1024 Б, а зависшая
 * MISO (fifo_bytes = 0x7FF навсегда) без лимита не завершила бы drain никогда
 * (Docs/02 §4 «Правило слива»).
 */
void bsp_capture_service_from_isr(uint8_t *dest_buf, bool fresh_event)
{
    /* Docs/02 §4 «Сброс при сбое SPI/DMA»: до завершения отложенной
       процедуры main (CMD = 0xB0 + 20 мс) конвейер заперт из ISR */
    if (g_capture_reset_req) {
        return;
    }

    if (fresh_event) {
        g_drain_chain_count = 0u;
    }

    /* Одна транзакция за проход: после успешного старта g_dma_busy = true и
       цикл выходит; продолжение drain делает TC-цепочка (fresh_event = false) */
    while (!g_dma_busy && !g_capture_reset_req) {
        if (g_drain_chain_count >= BSP_CAPTURE_DRAIN_MAX_RESTARTS) {
            break; /* лимит цепочки: продолжение закроет страховка TIM2 (10 мс) */
        }

        if (!bsp_capture_start_dma_isr(dest_buf)) {
            break; /* FIFO < 7 байт либо сбой: он засчитан кодом capture_fail() */
        }

        g_drain_chain_count++;
    }
}

/**
 * Общий закрытый хвост abort (Docs/02 §4 п.7, D1.2a): потоки остановлены и
 * приведены в READY, DMA-запросы SPI1 погашены, CS = 1 (окно 0x24 закрыто),
 * остаточные pending/флаги обеих цепочек сняты, транзакция объявлена
 * отсутствующей, watchdog-счётчик и drain-цепочка обнулены. Код сбоя и
 * g_capture_reset_req выставляет вызывающий (11 — watchdog, 3 — hardware
 * error уже поставлен bsp_capture_error_raise).
 */
static void capture_abort_common(void)
{
    SPI1->CR2 &= (uint32_t)~(SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN);

    /* bsp_capture_dma_complete() поднимает CS = 1 и гасит DMA-запросы —
       транзакция BMI160 закрыта до того, как потоки будут перезапущены */
    bsp_capture_dma_complete();

    (void)capture_quiesce_stream(&g_hdma_spi1_rx, CAPTURE_RX_DMA_FLAGS);
    (void)capture_quiesce_stream(&g_hdma_spi1_tx, CAPTURE_TX_DMA_FLAGS);

    /* Остаточные pending/флаги обеих цепочек не должны выстрелить после abort */
    NVIC_ClearPendingIRQ(DMA2_Stream0_IRQn);
    NVIC_ClearPendingIRQ(DMA2_Stream3_IRQn);
    DMA2->LIFCR = CAPTURE_RX_DMA_FLAGS;
    DMA2->LIFCR = CAPTURE_TX_DMA_FLAGS;

    g_capture_accepted_len = 0u;
    g_capture_dest = NULL;
    g_dma_busy = false;
    g_dma_stuck_ticks = 0u;
    g_drain_chain_count = 0u;
}

/**
 * Тик TIM2-watchdog (Docs/02 §4 п.7, находка B3, D1.2a): вызвать из
 * TIM2_IRQHandler при g_dma_busy. Считает тики; CAPTURE_DMA_TIMEOUT_TICKS (2
 * тика ~ 20 мс против < 1 мс штатных 252 Б) — транзакция зависла, terminal
 * прерывания не пришли -> bsp_capture_dma_timeout_abort(). Счётчик обнуляется
 * при старте транзакции и при любом её завершении (TC / ошибка / abort).
 */
void bsp_capture_dma_timeout_watchdog_tick(void)
{
    if (!g_dma_busy) {
        g_dma_stuck_ticks = 0u;
        return;
    }

    if (g_dma_stuck_ticks < CAPTURE_DMA_TIMEOUT_TICKS) {
        g_dma_stuck_ticks++;
    }

    if (g_dma_stuck_ticks >= CAPTURE_DMA_TIMEOUT_TICKS) {
        bsp_capture_dma_timeout_abort();
    }
}

/**
 * TIM2-watchdog зависшей транзакции (Docs/02 §4 п.7, находка B3, D1.2a).
 * Вызывается из TIM2_IRQHandler, когда g_dma_busy держится >= 2 тика (~20 мс;
 * штатный приём 252 Б занимает < 1 мс). При MODF/обрыве MISO ни TC, ни TE не
 * приходят, транзакция «висит» вечно, CS остаётся LOW (датчик считает окно
 * 0x24 открытым), и gate отбивает все последующие запуски.
 *
 * Отказ завершается ЯВНО: abort обоих потоков, CS = 1, код 11, инкремент
 * счётчика ошибок, g_capture_reset_req = true — CMD (0x7E) = 0xB0 и паузу
 * 20 мс выполняет main вне ISR (Docs/02 §4 «Сброс при сбое SPI/DMA»).
 */
void bsp_capture_dma_timeout_abort(void)
{
    if (!g_dma_busy) {
        return; /* транзакция уже штатно завершилась: watchdog не нужен */
    }

    capture_abort_common();

    capture_fail(CAPTURE_ERR_DMA_TIMEOUT);
    g_capture_reset_req = true; /* отложенный CMD = 0xB0 выполняет main() */
}

/**
 * Запрос отложенного сброса после hardware error потока 0 (TEIF/FEIF/DMEIF,
 * код 3 уже поставлен bsp_capture_error_raise из DMA2_Stream0_IRQHandler):
 * потоки закрыты, конвейер заперт до CMD (0x7E) = 0xB0 в main (Docs/02 §4
 * «Сброс при сбое SPI/DMA», D1.2a). Код 3 не перебивается кодом 11: причина
 * сбоя — аппаратная ошибка DMA, watchdog здесь ни при чём.
 */
void bsp_capture_hw_error_reset(void)
{
    capture_abort_common();
    g_capture_reset_req = true;
}

/**
 * main() закончил отложенный сброс (CMD = 0xB0 + 20 мс): сбросить счётчик
 * цепочки, чтобы первый же последующий FWM открыл полный drain-бюджет.
 * Вызывается main() сразу после снятия g_capture_reset_req.
 */
void bsp_capture_reset_resume(void)
{
    g_drain_chain_count = 0u;
    g_dma_stuck_ticks = 0u;
}

/**
 * Температура датчика в тихом окне производителя (Docs/02 §5 «предпочтительный
 * вариант», этап D1.2b): вызывается из TIM2_IRQHandler (stm32f4xx_it.c) только
 * когда транзакции НЕТ — тот же гарантированно тихий кадр, что у запуска
 * вычитки: g_dma_busy == false (проверяет вызывающий), потоки остановлены
 * (TC их quiesce'ит), RXDMAEN/TXDMAEN сброшены (bsp_capture_dma_complete),
 * CS = 1 (поднят тем же TC).
 *
 * Троттл — счётчик тиков TIM2 (10 мс): не чаще одного чтения на
 * DRV_BMI160_TEMP_PERIOD_MS (500 мс >= 425 мс блока, Docs/02 §5). Значение
 * кладётся в g_last_temp_i8 (drv_bmi160.c), его забирает потребитель в
 * temp_i8 заголовка блока (Docs/04 §3). Сбой SPI1 — false, прежнее значение
 * сохраняется, молчаливого отказа нет (счётчик ошибок растёт внутри
 * drv_bmi160_read_temp_i8_isr).
 */
void bsp_capture_service_temperature_isr(void)
{
    static uint8_t ticks;

    if (g_dma_busy || g_capture_reset_req) {
        return;
    }

    if (ticks < CAPTURE_TEMP_TICKS) {
        ticks++;
        return;
    }
    /* Счётчик НЕ обнуляется и не переполняется: интервал между чтениями строго
       >= CAPTURE_TEMP_TICKS тихих тиков. Особый случай — кольцо забито и
       производитель молчит (потребитель отстаёт): тихие тики идут подряд,
       счётчик упирается в UINT8_MAX и чтения идут не чаще каждого тика TIM2
       (10 мс). Это осознанно: транзакция короткая (3 bounded-байта), SPI1 в
       это время всё равно простаивает, а данные в этом состоянии теряются
       независимо — молчать о температуре полезнее, чем иметь устаревшее значение. */
    if (ticks < UINT8_MAX) {
        ticks++;
    }

    (void)drv_bmi160_read_temp_i8_isr();
}

DMA_HandleTypeDef *bsp_capture_rx_dma_handle(void)
{
    return &g_hdma_spi1_rx;
}

DMA_HandleTypeDef *bsp_capture_tx_dma_handle(void)
{
    return &g_hdma_spi1_tx;
}

uint8_t *bsp_capture_spi_buffer(void)
{
    /* g_spi_rx_buf: приёмный буфер производителя (D1 SRAM, Docs/01 §5.1) */
    return g_spi_rx_buf;
}

/* bsp_capture_skip_frame_count() УДАЛЁН на D1.2b (находка B6): отдельного
   счётчика skip-фреймов больше нет — 0x40 и fifo_bytes >= 1015 питают один
   аккумулятор g_capture_sensor_ovr (см. bsp_capture_sensor_ovr_count()). */

uint32_t bsp_capture_lost_sample_count(void)
{
    /* Учёт потерянных сэмплов сетки ODR (Docs/04 §3, D1.2b): skip-кадры 0x40
       + засчитанные хвосты пакетов. Сброшенные кольцом блоки (680 за блок)
       сюда НЕ входят — их считается кольцо (ring_overflow_count()). */
    return g_capture_lost_samples;
}

uint32_t bsp_capture_error_count(void)
{
    return g_capture_errors;
}

uint32_t bsp_capture_last_error(void)
{
    return g_last_capture_error;
}

uint32_t bsp_capture_last_fifo_len(void)
{
    return (uint32_t)g_capture_last_fifo_len;
}

uint32_t bsp_capture_int1_count(void)
{
    /* Счётчик поднимает EXTI9_5_IRQHandler (stm32f4xx_it.c) при каждом
       срабатывании линии INT1/FWM — «видит ли модуль вообще прерывания
       датчика». 0 при растущем счётчике ошибок = датчик/FIFO конфигурация
       молчат; >0 = прерывания есть, ломается путь запуска DMA/SPI. */
    return g_int1_count;
}

uint32_t bsp_capture_sensor_ovr_count(void)
{
    return g_capture_sensor_ovr;
}
