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

/* D1.2a (Docs/05 §2.1): прежние флаги g_int1_triggered / g_tim2_poll_flag /
   g_dma_done удалены — производитель теперь НЕ сообщает событиям главному
   циклу, а выполняет вычитку сам в этих обработчиках
   (bsp_capture_service_from_isr(), bsp_capture.c). Единственное, что
   прерывания передают главному циклу: счётчики ошибок захвата и флаг
   отложенного сброса g_capture_reset_req (Docs/02 §4 «Сброс при сбое»). */

/* Сколько РАЗ фронт INT1 вообще случилось (диагностика этапа M1): считается
   в EXTI9_5_IRQHandler по флагам линии 5. 0 при реально растущем счётчике
   ошибок захвата = датчик не поднимает FWM (конфиг FIFO/INT не прошёл или линия
   PB5 не в том режиме); >0 = прерывания идут, ломается путь запуска DMA/SPI.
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
 *
 * D1.2a (Docs/05 §2.1): обработчик — часть производителя. После снятия флага
 * линии он сам запускает вычитку bsp_capture_service_from_isr(spi_rx_buf,
 * fresh): Quiesce -> bounded poll FIFO_LENGTH -> 0xA4 прямым DR -> DMA.
 * Ни HAL_GetTick(), ни HAL_Delay(), ни HAL_SPI_* здесь не вызывается
 * (Docs/02 §4 «Ограничение контекста ISR», TICK_INT_PRIORITY = 0x0F).
 * Gate g_dma_busy / g_capture_reset_req и лимит drain-цепочки (4) держит
 * bsp_capture.c; прерывание остаётся коротким в штатном пути (SPI-такт
 * bounded poll — только при зависшей линии).
 *
 * Обрабатываем СТРОГО линию 5: линии 6..9 принадлежат будущим узлам, их
 * флаги снимает только их собственный обработчик — иначе мы тихо украдем
 * чужое событие.
 */
void EXTI9_5_IRQHandler(void)
{
    /* EXTI_PR: запись 1 в бит снимает флаг */
    if ((EXTI->PR & IT_EXTI_INT1_LINE) != 0u) {
        g_int1_count++;
        EXTI->PR = IT_EXTI_INT1_LINE;

        bsp_capture_service_from_isr(bsp_capture_spi_buffer(), true);
    }
}

/**
 * DMA2 Stream 0 = SPI1_RX: все байты FIFO_DATA приняты (Docs/03 §1).
 * Флаги снимаем сами (HAL_DMA_IRQHandler здесь не вызывается), State обоих
 * потоков приводим в READY — иначе следующий HAL_DMA_Start_IT() вернёт
 * HAL_ERROR.
 *
 * D1.2a (Docs/02 §4 «Правило слива», Docs/05 §2.1): после TC этот обработчик
 * — продолжение производителя: разбор пакета (bsp_capture_parse_last_packet)
 * и САМОСТОЯТЕЛЬНЫЙ перезапуск вычитки (bsp_capture_service_from_isr,
 * fresh_event = false) в ту же g_spi_rx_buf, пока fifo_bytes >= 7, но не более
 * BSP_CAPTURE_DRAIN_MAX_RESTARTS (4) транзакций за одно входе прерывания.
 * Прерывание потока 0 имеет preempt 5 — выше EXTI/TIM2 (preempt 6), поэтому
 * входе TC никто не конкурентен, и счётчик цепочки (bsp_capture.c) не требует
 * критической секции. Никаких HAL_GetTick()/HAL_Delay()/HAL_SPI_* на этом
 * пути нет (Docs/02 §4 «Ограничение контекста ISR»).
 * Hardware error потока (TE/FE/DME): транзакция сорвана извне — цепочку НЕ
 * продолжаем: bsp_capture_hw_error_reset() закрывает транзакцию (CS = 1,
 * quiesce, снятие pending/флагов) и ставит g_capture_reset_req — отложенный
 * CMD (0x7E) = 0xB0 выполняет main (Docs/02 §4 «Сброс при сбое SPI/DMA»);
 * код 3 (bsp_capture_error_raise) остаётся кодом последней ошибки.
 */
void DMA2_Stream0_IRQHandler(void)
{
    /* С этого момента новая вычитка разрешена: gate открываем первым, чтобы
       не потерять FWM, пришедший в гоночке с окончанием обработки */
    g_dma_busy = false;

    /* Ошибки — до TC: transfer/direct-mode/FIFO error. Пакет потерян, но
       SPI1 не должен вечно держать запрос DMA и опущенный CS посреди окна
       FIFO_DATA (Docs/02 §4 п.1, п.7). */
    if ((DMA2->LISR & (DMA_LISR_TEIF0 | DMA_LISR_FEIF0 | DMA_LISR_DMEIF0)) != 0u) {
        bsp_capture_hw_error_reset();
        bsp_capture_error_raise();
        return;
    }

    if ((DMA2->LISR & DMA_LISR_TCIF0) != 0u) {
        DMA2->LIFCR = IT_DMA_S0_FLAGS;

        /* Снимает DMA-запросы SPI1 и поднимает CS = 1 — конец транзакции BMI160 */
        bsp_capture_dma_complete();

        bsp_capture_rx_dma_handle()->State = HAL_DMA_STATE_READY;
        bsp_capture_tx_dma_handle()->State = HAL_DMA_STATE_READY;

        /* Разбор пакета в этом же прерывании (Docs/05 §2 п.1): перезапуск
           вычитки в тот же spi_rx_buf обязан видеть разобранные байты
           (аудит M1, BUG-2). */
        bsp_capture_parse_last_packet();

        /* Drain (Docs/02 §4 «Правило слива», D1.2a): ISR сам перечитывает
           FIFO_LENGTH и перезапускает вычитку, пока fifo_bytes >= 7
           (лимит 4 — в bsp_capture_service_from_isr). Страховка TIM2
           добирает остаток, если цепочка завершилась по лимиту. */
        bsp_capture_service_from_isr(bsp_capture_spi_buffer(), false);
    }
}

/* ---- обработчики периферии ----
   Работают (NVIC включён самой прошивкой): EXTI9_5_IRQn, DMA2_Stream0_IRQn и
   TIM2_IRQn — производитель D1.2a (INT1 датчика, TC-цепочка drain, страховка
   10 мс + watchdog транзакции; bsp_capture.c), DMA2_Stream3_IRQn (SPI1_TX,
   bsp_capture.c), SPI1_IRQn (ошибки шины датчика, bsp_capture.c),
   SDIO_IRQn и DMA2_Stream6_IRQn (запись на карту, bsp_sdio.c),
   PVD_IRQn (контроль питания 2.9 В, bsp_power.c — этап M2.2).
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
 * TIM2 — производитель, вторая роль (Docs/02 §4 «Страховка по таймеру»,
 * Docs/05 §2.1, этап D1.2a): update каждые 10 мс (Docs/01 §3: APB1-таймер
 * 84 МГц, PSC = 83 -> 1 МГц, ARR = 9999). Тот же preempt-уровень 6, что
 * EXTI INT1 (src/main.c TIM2_PREEMPT_PRIORITY, src/bsp_capture.c
 * CAPTURE_EXTI_PREEMPT_PRIORITY), обработчик выполняет ДВЕ вещи:
 *
 * 1) Watchdog зависшей транзакции (Docs/02 §4 п.7, находка B3): при
 *    g_dma_busy считает тики; >= 2 тика (~20 мс против < 1 мс штатных 252 Б)
 *    — транзакция признана зависшей -> bsp_capture_dma_timeout_abort():
 *    abort потоков, CS = 1, код 11, рост счётчика ошибок,
 *    g_capture_reset_req = true. Сам HAL_Delay(20) + CMD (0x7E) = 0xB0 —
 *    вне ISR, в main (Docs/02 §4 «Сброс при сбое SPI/DMA»).
 *
 * 2) Страховочный опрос: если транзакции нет и сброс не запрошен — та же
 *    процедура производителя bsp_capture_service_from_isr(fresh), что у EXTI:
 *    закрытый/потерянный фронт EXTI не должен останавливать захват.
 *    Условие страховки — только fifo_bytes >= 7 («Правило слива» при этом
 *    ограничен лимитом цепочки 4).
 *
 * 3) D1.2b (Docs/02 §5 «предпочтительный вариант»): в том же тихом окне
 *    (g_dma_busy == false, CS = 1, потоки остановлены) производитель читает
 *    температуру датчика — bsp_capture_service_temperature_isr() с троттлом
 *    ~500 мс (счётчик тиков внутри bsp_capture.c). Bounded-регистры
 *    (drv_bmi160_read_temp_i8_isr), молча читать температуру в другом месте
 *    запрещено: SPI1 принадлежит производителю.
 *
 * Главный цикл FIFO_LENGTH больше не опрашивает (Docs/05 §2.1). Прежний
 * g_tim2_poll_flag удалён (D1.2a). Обращений к HAL_GetTick(), HAL_Delay(),
 * HAL_SPI_* в этом ISR нет.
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
        if (g_dma_busy) {
            /* Watchdog транзакции (Docs/02 §4 п.7): штатный приём 252 Б
               на 5.25 МГц занимает < 1 мс, второй тик busy = нереальный срок */
            bsp_capture_dma_timeout_watchdog_tick();
        } else {
            /* Страховка потерянного фронта INT1: та же процедура производителя */
            bsp_capture_service_from_isr(bsp_capture_spi_buffer(), true);
            /* D1.2b: после drain, в тихом окне (g_dma_busy == false) —
               троттлируемое чтение temp_i8 (Docs/02 §5). Если страховка
               только что запустила вычитку, окно уже не тихо: service
               сам проверит g_dma_busy и пропустит чтение */
            bsp_capture_service_temperature_isr();
        }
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

/**
 * PVD_IRQn (вектор 1, stm32f405xx.h) — компаратор контроля питания PVD,
 * порог 2.9 В (PWR_PVDLEVEL_6), настроенный в src/bsp_power.c (Docs/06 §2.1,
 * этап M2.2). PVD действительно маршрутизируется через EXTI линию 16, но
 * линия 16 имеет ОТДЕЛЬНЫЙ вектор: в EXTI15_10_IRQHandler её событие не
 * приходит, а HAL NVIC для PVD не включает сам (Docs/06 §2.1).
 *
 * Работает HAL-диспетчер HAL_PWR_PVD_IRQHandler() (stm32f4xx_hal_pwr.c:509 —
 * в HAL F4 1.28.3 имя именно такое, «HAL_PWR_IRQHandler» у F4 нет): он
 * проверяет флаг EXTI16, вызывает HAL_PWR_PVDCallback() и сам снимает
 * EXTI->PR бит 16 ручной записью. Колбэк живёт в src/bsp_power.c и делает
 * только g_pvd_count++ и g_pvd_latched = true.
 *
 * Здесь ЗАПРЕЩЕНЫ HAL_Delay(), HAL_GetTick() и bsp_uart_printf():
 * TICK_INT_PRIORITY = 0x0F не даёт SysTick preempt'нуть этот ISR, поэтому
 * любой tick-таймаут встал бы насмерть (Docs/03 §1, Docs/02 §4). Печать
 * [RUN] WARN: VDD = ... mV делает главный цикл.
 */
void PVD_IRQHandler(void)
{
    HAL_PWR_PVD_IRQHandler();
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
