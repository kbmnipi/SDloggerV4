/**
 * stm32f4xx_it.c — обработчики прерываний уровня приложения.
 *
 * Штатный startup_stm32f405xx.S объявляет все обработчики как .weak,
 * поэтому определённые здесь функции перекрывают бесконечные заглушки.
 */

#include "stm32f4xx_it.h"

#include "stm32f4xx_hal.h"

#include "bsp_capture.h"
#include "bsp_sdio.h"
#include "drv_bmi160.h"

/* Фронт INT1 (PB5), конец приёма FIFO по DMA и страховочный тик TIM2 —
   единственные данные, которые прерывания передают главному циклу.
   Сбрасывает их main.c. */
volatile bool g_int1_triggered;
volatile bool g_dma_done;
volatile bool g_tim2_poll_flag;

/* Сколько РАЗ фронт INT1 вообще случилось (диагностика этапа M1): считается
   в EXTI9_5_IRQHandler по флагам линии 5. 0 при реально растущем счётчике
   ошибок захвата = датчик не поднимает FWM (конфиг FIFO/INT не прошёл или линия
   PB5 не в том режиме); >0 = прерывания идут, ломается запуск DMA/SPI.
   Наружу — bsp_capture_int1_count() (bsp_capture.c). */
volatile uint32_t g_int1_count;

/* Линия BMI160 INT1: PB5 = линия EXTI5 (EXTI_PR_PR5, Docs/01 §2) */
#define IT_EXTI_INT1_LINE EXTI_PR_PR5

/* DMA2 Stream 0 = SPI1_RX (Docs/03 §1): флаги потока 0 сидят в DMA2_LIFCR */
#define IT_DMA_S0_FLAGS (DMA_FLAG_FEIF0_4 | DMA_FLAG_DMEIF0_4 | DMA_FLAG_TEIF0_4 | DMA_FLAG_HTIF0_4 | DMA_FLAG_TCIF0_4)

/* Флаги потока (RM0090): у DMA1 и DMA2 позиции битов одинаковые — флаги
   потоков 0..3 в LIFCR, потоков 4..7 в HIFCR. HAL покрывает обе половины
   одной группой масок (DMA_FLAG_FEIF3_7 = поток 3 в LIFCR или поток 7 в HIFCR).
   IT_DMA_S2_FLAGS/IT_DMA_S3_FLAGS нужны только заглушкам DMA1 Stream2/3 —
   альтернативной паре SPI1_RX/SPI1_TX по RM0090, которую прошивка не
   использует. Рабочий SPI1_TX (DMA2 Stream 3, Docs/03 §1) разводит флаги
   сам внутри HAL_DMA_IRQHandler(). */
#define IT_DMA_S2_FLAGS                                                                                  \
    (DMA_FLAG_FEIF2_6 | DMA_FLAG_DMEIF2_6 | DMA_FLAG_TEIF2_6 | DMA_FLAG_HTIF2_6 | DMA_FLAG_TCIF2_6)
#define IT_DMA_S3_FLAGS                                                                                  \
    (DMA_FLAG_FEIF3_7 | DMA_FLAG_DMEIF3_7 | DMA_FLAG_TEIF3_7 | DMA_FLAG_HTIF3_7 | DMA_FLAG_TCIF3_7)

void SysTick_Handler(void)
{
    HAL_IncTick();
}

/* PB2 — маркер краха (Docs/01 §2: Active HIGH). Отдельный define, потому что
 * в fault-контексте нельзя полагаться на определения из main.c. */
#define IT_HARDFAULT_LED_PIN GPIO_PIN_2

/**
 * HardFault — любой hardware fault (невыполнимая инструкция, предельный адрес,
 * некорректный доступ). Без собственного обработчика вектор уходит в .weak
 * Infinite_Loop из startup_stm32f405xx.S: светодиод заморожен в любом
 * состоянии, диагностика нулевая (аудит M1, W-10).
 *
 * Контракт: прерывания выключены, PB2 ГОРИТ ПОСТОЯННО = прошивка крашнулась.
 * Обработчик регистровый и не зовёт HAL: в fault-контексте HAL-конечные
 * автоматы могут быть как раз тем, что сломалось. GPIOB тактируется напрямую
 * (fault мог случиться до led_init), после включения AHB1-такта обязателен
 * __DSB() — RM0090 предписывает два цикла задержки перед доступом к периферии
 * сразу после снятия с неё clock-gate.
 *
 * Кормить IWDG здесь СОЗНАТЕЛЬНО нечем: зависший после краха цикл должен
 * завершиться аппаратным сбросом (Docs/05 §2.3: номинал 8.0 с, наихудший
 * 5.12 с при быстром LSI) — постоянная подсветка
 * PB2 остаётся видимым следом краха до перезапуска.
 */
void HardFault_Handler(void)
{
    __disable_irq();

    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    __DSB();
    GPIOB->BSRR = IT_HARDFAULT_LED_PIN;

    while (1) {
    }
}

/**
 * PB5 = BMI160 INT1 — порог заполнения FIFO (FWM), Active HIGH (Docs/01 §2,
 * Docs/02 §3: INT_MAP_1 = 0x40, INT_OUT_CTRL = 0x0A).
 * Обработчик только поднимает флаг: вычитку запускает главный цикл, чтобы
 * прерывание датчика оставалось коротким и не мешало DMA SDIO.
 *
 * Обрабатываем СТРОГО линию 5: линии 6..9 принадлежат будущим узлам, их
 * флаги снимает только их собственный обработчик — иначе мы тихо украдем
 * чужое событие.
 */
void EXTI9_5_IRQHandler(void)
{
    /* EXTI_PR: запись 1 в бит снимает флаг */
    if ((EXTI->PR & IT_EXTI_INT1_LINE) != 0u) {
        g_int1_triggered = true;
        g_int1_count++;
        EXTI->PR = IT_EXTI_INT1_LINE;
    }
}

/**
 * DMA2 Stream 0 = SPI1_RX: все байты FIFO_DATA приняты (Docs/03 §1).
 * Флаги снимаем сами (HAL_DMA_IRQHandler здесь не вызывается), State обоих
 * потоков приводим в READY — иначе следующий HAL_DMA_Start_IT() вернёт
 * HAL_ERROR.
 */
void DMA2_Stream0_IRQHandler(void)
{
    /* С этого момента новая вычитка разрешена: gate открываем первым, чтобы
       не потерять FWM, пришедший в гоночке с окончанием обработки */
    g_dma_busy = false;

    /* Ошибки — до TC: transfer/direct-mode/FIFO error. Пакет потерян, но
       главный цикл не должен остаться ждать g_dma_done, а SPI1 — вечно
       держать запрос DMA и опущенный CS посреди окна FIFO_DATA. */
    if ((DMA2->LISR & (DMA_LISR_TEIF0 | DMA_LISR_FEIF0 | DMA_LISR_DMEIF0)) != 0u) {
        bsp_capture_error_raise();
        /* DMA2_LIFCR: запись 1 в бит Cxxx снимает флаг потока */
        DMA2->LIFCR = IT_DMA_S0_FLAGS;
        bsp_capture_dma_complete();
        bsp_capture_rx_dma_handle()->State = HAL_DMA_STATE_READY;
        bsp_capture_tx_dma_handle()->State = HAL_DMA_STATE_READY;
        return;
    }

    if ((DMA2->LISR & DMA_LISR_TCIF0) != 0u) {
        DMA2->LIFCR = IT_DMA_S0_FLAGS;
        g_dma_done = true;

        /* Снимает DMA-запросы SPI1 и поднимает CS = 1 — конец транзакции BMI160 */
        bsp_capture_dma_complete();

        bsp_capture_rx_dma_handle()->State = HAL_DMA_STATE_READY;
        bsp_capture_tx_dma_handle()->State = HAL_DMA_STATE_READY;

        /* Разбор пакета в этом же прерывании (Docs/05 §2 п.1): главный цикл не
           должен успеть перезапустить вычитку в spi_rx_buf поверх неразобранных
           байтов (аудит M1, BUG-2). */
        bsp_capture_parse_last_packet();
    }
}

/* ---- обработчики периферии ----
   Работают (NVIC включён самой прошивкой): EXTI9_5_IRQn и DMA2_Stream0_IRQn
   (INT1 датчика и SPI1_RX, bsp_capture.c), DMA2_Stream3_IRQn (SPI1_TX,
   bsp_capture.c), SPI1_IRQn (ошибки шины датчика, bsp_capture.c),
   TIM2_IRQn (страховочный опрос 10 мс, main.c), SDIO_IRQn и DMA2_Stream6_IRQn
   (запись на карту, bsp_sdio.c).
   Заглушками остались DMA1_Stream2_IRQn и DMA1_Stream3_IRQn: альтернативная
   по RM0090 пара SPI1_RX/SPI1_TX, которую прошивка не использует и NVIC которых
   не включён. Вектор обязан существовать: случайный флаговый сброс не должен
   уйти в .weak бесконечный цикл из startup_stm32f405xx.S. */

/**
 * SDIO (запись/чтение блоков MicroSD). Диспетчер HAL обязателен: именно
 * HAL_SD_IRQHandler() доводит конечный автомат до HAL_SD_STATE_READY и
 * останавливает DMA SDIO. Обработчик, который только снимает флаги, оставил бы
 * hsd->State == BUSY навсегда, и каждая следующая запись вернула бы HAL_BUSY.
 * HAL сам снимает флаги SDIO (SDIO_ICR / DICLR) и читает STAT/SR при ошибках.
 */
void SDIO_IRQHandler(void)
{
    HAL_SD_IRQHandler(bsp_sdio_handle());
}

/**
 * DMA2 Stream 6 = SDIO (Docs/03 §1). HAL_DMA_IRQHandler() снимает флаги
 * LIFCR/HIFCR потока и вызывает колбэки SD_DMATransmitCplt / SD_DMAError,
 * которые дальше работают через HAL_SD_IRQHandler.
 */
void DMA2_Stream6_IRQHandler(void)
{
    HAL_DMA_IRQHandler(bsp_sdio_dma_handle());
}

/**
 * TIM2 — страховочный опрос датчика: флаг каждые 10 мс (Docs/01 §3: APB1-таймер
 * 84 МГц, PSC = 83 -> 1 МГц; Docs/02 §4 "Страховка по таймеру (10 мс)").
 * Обработчик только поднимает g_tim2_poll_flag — вычитку запускает главный цикл,
 * прерывание таймера обязано оставаться коротким.
 *
 * TIM_SR (RM0090 §28.3.3): флаг снимается записью 0 в его бит, запись 1 —
 * не изменяет. Обнуление всего регистра ("TIM2->SR = 0") стирает и флаги
 * захвата CC1x, которые появятся на этапе timestamps, поэтому гасим ровно
 * два штатных источника — Update и CC1 (аналог
 * __HAL_TIM_CLEAR_IT(htim, TIM_IT_UPDATE | TIM_IT_CC1); своей htim2 нет).
 */
void TIM2_IRQHandler(void)
{
    uint32_t sr = TIM2->SR;

    if ((sr & TIM_SR_UIF) != 0u) {
        g_tim2_poll_flag = true;
    }

    TIM2->SR = (uint32_t)~(TIM_SR_UIF | TIM_SR_CC1IF);
}

/**
 * SPI1 = шина датчика BMI160 (Docs/01 §2). Разбирает HAL_SPI_IRQHandler(): он
 * читает SPI1->SR и SPI1->DR, чем снимает OVR/MODF/FRE (RM0090), помечает
 * hspi->ErrorCode, а в DMA-фазе гасит RXDMAEN/TXDMAEN и запускает
 * HAL_DMA_Abort_IT() по hdmarx/hdmatx с SPI_DMAAbortOnError (Docs/02 §4
 * «Сброс при сбое SPI/DMA», аудит M1 BUG-4). Работает только при ERRIE в
 * SPI1->CR2 — подробности в комментарии bsp_capture_dma_init().
 * Колбэков HAL_SPI_* в прошивке нет, поэтому счётчик сбоя захвата растёт там,
 * где его видно: по флагам DMA2 Stream0 -> bsp_capture_error_raise() (ставит
 * код 3, CAPTURE_ERR_DMA_HW), а рост bsp_capture_error_count() главный цикл
 * печатает строкой [RUN] ERR с этим кодом — только на изменение счётчика.
 */
void SPI1_IRQHandler(void)
{
    HAL_SPI_IRQHandler(drv_bmi160_spi_handle());
}

void DMA1_Stream2_IRQHandler(void)
{
    /* DMA_LIFCR: запись 1 в бит Cxxx снимает флаг потока */
    DMA1->LIFCR = IT_DMA_S2_FLAGS;
}

void DMA1_Stream3_IRQHandler(void)
{
    DMA1->LIFCR = IT_DMA_S3_FLAGS;
}

/**
 * DMA2 Stream 3 = SPI1_TX (Docs/03 §1). Ведёт HAL_DMA_IRQHandler(): HAL сам
 * снимает флаги потока 3 в DMA2_LIFCR, вызывает назначенные колбэки и — главное
 * при TEIF3 — выключает поток и приводит hdma->State к HAL_DMA_STATE_READY
 * (stm32f4xx_hal_dma.c:922-952). Назначенных колбэков у нас нет, HAL вызывает
 * их только при XferCpltCallback/XferErrorCallback != NULL, так что вызов
 * безопасен.
 * Смысл постановки прерывания: после сбоя TX-потока состояние потока READY, и
 * следующая вычитка не упирается в HAL_ERROR/HAL_BUSY на HAL_DMA_Start_IT() —
 * см. документацию bsp_capture_rx_dma_handle()/bsp_capture_tx_dma_handle()
 * в bsp_capture.h (Docs/02 §4 п.1, аудит M1 BUG-4).
 */
void DMA2_Stream3_IRQHandler(void)
{
    HAL_DMA_IRQHandler(bsp_capture_tx_dma_handle());
}
