/**
 * bsp_capture.c — захват сырых байтов FIFO BMI160 по SPI1 DMA (Docs/02 §4, Docs/03 §1).
 *
 * Транзакция вычитки (одна, непрерывная, пока CS = 0) — порядок Docs/02 §4 п.1..4:
 *   1. Quiesce (п.1): потоки остановлены, SPI1->CR2 RXDMAEN/TXDMAEN сброшены, SPI1->DR пуст.
 *   2. FIFO_LENGTH_0..1 (0x22..0x23) опросом (п.2) -> fifo_bytes; SENSOR_OVR >= 1015 (п.3).
 *   3. CS (PA4) = 0 и одиночный байт 0xA4 (0x80 | 0x24) опросом — открывается окно FIFO_DATA.
 *   4. DMA2 Stream 0/CH3: SPI1->DR -> dest_buf (N байт, N = min(fifo_bytes, 252), кратно 7) (п.4).
 *   5. DMA2 Stream 3/CH3: массив dummy-байтов -> SPI1->DR (N байт) — тактовые импульсы.
 *   6. TC потока приёма (stm32f4xx_it.c) -> bsp_capture_dma_complete() -> CS = 1.
 *
 * Разбор принятых байтов (заголовки 0x84/0x80/0x40, кольцевой буфер) выполняется
 * В прерывании завершения приёма: DMA2_Stream0_IRQHandler -> 
 * bsp_capture_parse_last_packet() (Docs/05 §2 п.1). Только так пакет успевает
 * попасть в кольцо до того, как главный цикл перезапустит DMA в тот же буфер.
 *
 * Длина вычитки определяется внутри bsp_capture_start_dma(): FIFO_LENGTH
 * читается сразу после Quiesce (Docs/02 §4 п.1..4), вызывающий длину не задаёт.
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

#define CAPTURE_SPI_TIMEOUT_MS 10u
/* Ждём сброса бита EN потока: заведомо больше времени последней памяти/DMA операции */
#define CAPTURE_DISABLE_GUARD 200000u

/* Флаги потока 0 (LIFCR) и потока 3 (LIFCR) — RM0090 DMA_LISR */
#define CAPTURE_RX_DMA_FLAGS                                                                                   \
    (DMA_FLAG_FEIF0_4 | DMA_FLAG_DMEIF0_4 | DMA_FLAG_TEIF0_4 | DMA_FLAG_HTIF0_4 | DMA_FLAG_TCIF0_4)
#define CAPTURE_TX_DMA_FLAGS                                                                                   \
    (DMA_FLAG_FEIF3_7 | DMA_FLAG_DMEIF3_7 | DMA_FLAG_TEIF3_7 | DMA_FLAG_HTIF3_7 | DMA_FLAG_TCIF3_7)

/* Заголовки фреймов BMI160 в FIFO (Docs/02_bmi160_ref.md §4) */
#define BMI160_FRAME_REGULAR_ACCEL 0x84u /* 1 + 6 байт {XL,XH,YL,YH,ZL,ZH} */
#define BMI160_FRAME_EMPTY 0x80u         /* конец валидных данных в FIFO     */
#define BMI160_FRAME_SKIP 0x40u          /* 1 + 1 байт счётчика пропусков    */
#define BMI160_FRAME_SENSORTIME 0x44u    /* 4 байта, игнорируем              */
#define BMI160_FRAME_FIFO_CONFIG 0x48u   /* 2 байта, игнорируем              */

static DMA_HandleTypeDef g_hdma_spi1_rx;
static DMA_HandleTypeDef g_hdma_spi1_tx;

/* Dummy-байты тактирования SPI1 (модуль BMI160 отдаёт данные только на фронтах SCLK).
   DMA-буфер -> обязателен D1 SRAM (Docs/01 §5). */
static uint8_t g_tx_dummy[BSP_CAPTURE_MAX_LEN] __attribute__((section(".d1ram"), aligned(4)));

static volatile uint32_t g_capture_errors;
static volatile uint32_t g_capture_skip_frames;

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
   1  — HAL_SPI_Transmit (командный байт 0xA4, CS = 0) не прошёл (timeout)
   2  — HAL_DMA_Start_IT отказал (RX- или TX-поток: HAL_BUSY/HAL_ERROR)
   3  — аппаратная ошибка DMA-потока (TEIF/FEIF/DMEIF потока 0,
        DMA2_Stream0_IRQHandler -> bsp_capture_error_raise(), stm32f4xx_it.c)
   4  — ring_push_sample: авария состояния кольца (счётчик сэмплов вышел за
      680). Переполнение кольца сюда НЕ попадает: оно возвращает true и
      растёт ring_overflow_count() (Docs/05 §2.2, находка B5)
   5  — bsp_capture_start_dma(dest_buf == NULL)
   6  — Quiesce: бит EN потока не сбросился за CAPTURE_DISABLE_GUARD
   7  — drv_bmi160_get_fifo_length вернул 0xFFFF (SPI1-чтение 0x22..0x23
        сбой/таймаут)
   8  — HAL_DMA_Init() на потоках захвата не прошёл (этап init)
   9  — TC потока 0 без принятой транзакции (dest/len не установлены)
   10 — bsp_capture_parse_fifo: buf == NULL || len == 0 */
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

/* SENSOR_OVR: FIFO датчика >= 1015 байт (Docs/02 §4 п.3). Счётчик живёт здесь,
   наружу — bsp_capture_sensor_ovr_count(); войдёт в заголовок блока VLOG
   на этапе контейнера (Docs/04 §3). */
static volatile uint32_t g_capture_sensor_ovr;

/* Принятый пакет последней завершённой вычитки: буфер и длина. Ставятся
   ДО запуска потоков, читаются из прерывания TC (bsp_capture_parse_last_packet). */
static uint8_t *g_capture_dest;
static uint16_t g_capture_accepted_len;

/* Вычитка в полёте: ставит bsp_capture_start_dma(), снимает
   DMA2_Stream0_IRQHandler (TC или ошибка). См. bsp_capture.h */
volatile bool g_dma_busy = false;

static void capture_fail(uint32_t code)
{
    g_last_capture_error = code;
    g_capture_errors++;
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
    SPI_HandleTypeDef *hspi = drv_bmi160_spi_handle();
    uint8_t cmd = BMI160_CMD_READ_FIFO_DATA;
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
        g_capture_sensor_ovr++; /* Docs/02 §4 п.3: SENSOR_OVR */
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
    g_dma_done = false;

    /* Docs/02 §4 п.4: CS = 0 и командный байт. HAL_SPI_Transmit() в
       2-проводном режиме сам гасит RXNE/OVR, но его макрос читает DR -> SR —
       наоборот относительно RM0090 (см. capture_flush_spi_rx), поэтому после
       командного байта флешим SR -> DR сами (аудит M1, W-2). */
    drv_bmi160_cs_write(true);
    if (HAL_SPI_Transmit(hspi, &cmd, 1u, CAPTURE_SPI_TIMEOUT_MS) != HAL_OK) {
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
    uint16_t i = 0u;

    if (buf == NULL || len == 0u) {
        capture_fail(CAPTURE_ERR_PARSE_ARGS);
        return;
    }

    while (i < len) {
        uint8_t hdr = buf[i];

        if (hdr == BMI160_FRAME_REGULAR_ACCEL) {
            int16_t x;
            int16_t y;
            int16_t z;

            if (((uint32_t)i + 7u) > (uint32_t)len) {
                break; /* неполный фрейм на конце пакета — ждём следующую вычитку */
            }

            /* {XL,XH,YL,YH,ZL,ZH} little-endian (Docs/02 §4, Docs/04 §3) */
            x = (int16_t)((uint16_t)buf[i + 1u] | ((uint16_t)buf[i + 2u] << 8));
            y = (int16_t)((uint16_t)buf[i + 3u] | ((uint16_t)buf[i + 4u] << 8));
            z = (int16_t)((uint16_t)buf[i + 5u] | ((uint16_t)buf[i + 6u] << 8));

            /* false — только настоящая авария состояния кольца. Переполнение
               кольца ring_push_sample() возвращает true и растёт
               overflow_count (Docs/05 §2.2), т.е. датчик не останавливается */
            if (!ring_push_sample(x, y, z)) {
                capture_fail(CAPTURE_ERR_RING_FULL);
                return;
            }
            i = (uint16_t)(i + 7u);
        } else if (hdr == BMI160_FRAME_EMPTY) {
            break; /* Overread: Further валидных данных в пакете нет */
        } else if (hdr == BMI160_FRAME_SKIP) {
            if (((uint32_t)i + 2u) > (uint32_t)len) {
                break;
            }
            g_capture_skip_frames++; /* SENSOR_OVR для заголовка блока */
            i = (uint16_t)(i + 2u);
        } else if (hdr == BMI160_FRAME_SENSORTIME) {
            if (((uint32_t)i + 4u) > (uint32_t)len) {
                break;
            }
            i = (uint16_t)(i + 4u);
        } else if (hdr == BMI160_FRAME_FIFO_CONFIG) {
            if (((uint32_t)i + 2u) > (uint32_t)len) {
                break;
            }
            i = (uint16_t)(i + 2u);
        } else {
            break; /* заголовка нет в списке: сбой SPI или потеря синхронизации */
        }
    }
}

/**
 * Разбор пакета последней завершённой DMA-вычитки (Docs/05 §2 п.1).
 * Вызывается из DMA2_Stream0_IRQHandler: разбор обязан завершиться ДО того,
 * как главный цикл перезапустит вычитку в тот же spi_rx_buf (аудит M1, BUG-2).
 */
void bsp_capture_parse_last_packet(void)
{
    if (g_capture_dest == NULL || g_capture_accepted_len == 0u) {
        capture_fail(CAPTURE_ERR_TC_NO_TXN); /* TC без принятой транзакции: состояние буфера неизвестно */
        return;
    }

    bsp_capture_parse_fifo(g_capture_dest, g_capture_accepted_len);
}

DMA_HandleTypeDef *bsp_capture_rx_dma_handle(void)
{
    return &g_hdma_spi1_rx;
}

DMA_HandleTypeDef *bsp_capture_tx_dma_handle(void)
{
    return &g_hdma_spi1_tx;
}

uint32_t bsp_capture_skip_frame_count(void)
{
    return g_capture_skip_frames;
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
