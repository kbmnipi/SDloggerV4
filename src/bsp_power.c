/**
 * bsp_power.c — мониторинг питания: ADC1 VREFINT (канал 17, polling, без DMA)
 * + аппаратный PVD 2.9 В с прерыванием PVD_IRQn (Docs/06 §2 п.3, §2.1, этап
 * M2.2; Docs/01 §2 «Контроль питания»; Docs/03 §1 — ADC1 не ведётся через DMA,
 * два потока DMA2 заняты датчиком, отдельный поток под 1 Гц-опрос не нужен).
 *
 * Адрес калибровки VREFINT_CAL: 0x1FFF7A2A (stm32f4xx_ll_adc.h:258, RM0090
 * «Device electronic signature»). Прежняя цифра 0x1FFF7A1A ведёт внутрь
 * 96-битного регистра уникального ID (UID_BASE = 0x1FFF7A10) и читала бы байты
 * UID вместо калибровки (находка Docs/06 §2.1) — здесь используется только
 * именованная константа HAL, чтобы опечатка была невозможна.
 */

#include "bsp_power.h"

#include "stm32f4xx_hal.h"
#include "stm32f4xx_ll_adc.h" /* VREFINT_CAL_ADDR (0x1FFF7A2A), VREFINT_CAL_VREF (3300 мВ) */

/* Docs/06 §2.1: ADCPRE = 01 (PCLK2 / 4). PCLK2 = 84 МГц (Docs/01 §3), значит
   ADCCLK = 21 МГц. ADC_CLOCK_SYNC_PCLK_DIV2 = 42 МГц запрещён: при нём
   ADC_SAMPLETIME_84CYCLES даёт 2.0 мкс вместо обязательных >= 4 мкс. */
#define BSP_POWER_ADC_PRESCALER ADC_CLOCK_SYNC_PCLK_DIV4

/* Docs/06 §2.1: 84 цикла @ 21 МГц = 4.0 мкс >= t_TS_vrefint (Datasheet, 4 мкс) */
#define BSP_POWER_ADC_SAMPLETIME ADC_SAMPLETIME_84CYCLES

/* Ограничение ожидания EOC. Конверсия целиком = (84 + 12) циклов @ 21 МГц
   = 4.57 мкс, поэтому 10 мс — запас в ~2000 раз; зависшая АЦП не имеет права
   остановить BOOT или цикл потребителя (Docs/05 §2.3: бюджет ожидания обязан
   быть конечен) */
#define BSP_POWER_ADC_TIMEOUT_MS 10u

/* Docs/06 §2.1: PLS[2:0] = 110 -> 2.90 В (RM0090, Table "PVD monitoring
   thresholds"). PWR_PVDLEVEL_7 сравнивает VDD с VREFINT — не наш случай */
#define BSP_POWER_PVD_LEVEL PWR_PVDLEVEL_6

/* Оба фронта: падение ниже 2.9 В и возврат выше него. HAL настраивает EXTI
   линию 16 (RTSR/FTSR/IMR) и её PR-флаг снимает сам в HAL_PWR_PVD_IRQHandler */
#define BSP_POWER_PVD_MODE PWR_PVD_MODE_IT_RISING_FALLING

/* Тот же preempt-уровень, что EXTI INT1 / TIM2 / SPI1 / SDIO (Docs/03 §1:
   производитель 5..6, SysTick 15). Равный уровень = нет вложенности: PVD не
   может preempt'нуть ISR датчика и не добавляет третий уровень стека
   (Docs/01 §5.1, Docs/reference/mem_report.txt) */
#define BSP_POWER_PVD_PREEMPT_PRIORITY 6u

/* АЦП-контекст не DMA: g_hadc1 содержит только указатели Instance/Init/Lock,
   буфер DR читается регистром напрямую (Docs/01 §5 требует .d1ram только для
   буферов, которые трогает DMA2) */
static ADC_HandleTypeDef g_hadc1;

static bool g_power_ready;
static volatile uint32_t g_power_error_count;

/* PVD-состояние: пишет только ISR (HAL_PWR_PVDCallback), читает главный цикл */
static volatile uint32_t g_pvd_count;
static volatile bool g_pvd_latched;

/**
 * Одна одиночная конверсия VREFINT. Возвращает raw 12 бит в *raw_out;
 * false — сбой запуска/ожидания (счётчик растёт здесь, а не у вызывающего).
 * Stop обязателен и в успешной, и в сбойной ветке: ADON снимается, аналоговая
 * часть АЦП не потребляёт ток между опросами (полевой режим от ER14505M).
 */
static bool adc_vrefint_raw(uint32_t *raw_out)
{
    HAL_StatusTypeDef st;

    if (HAL_ADC_Start(&g_hadc1) != HAL_OK) {
        g_power_error_count++;
        return false;
    }

    st = HAL_ADC_PollForConversion(&g_hadc1, BSP_POWER_ADC_TIMEOUT_MS);
    if (st != HAL_OK) {
        (void)HAL_ADC_Stop(&g_hadc1);
        g_power_error_count++;
        return false;
    }

    *raw_out = HAL_ADC_GetValue(&g_hadc1);

    if (HAL_ADC_Stop(&g_hadc1) != HAL_OK) {
        g_power_error_count++;
        return false;
    }

    return true;
}

bool bsp_power_init(void)
{
    ADC_InitTypeDef adc_init = {0};
    ADC_ChannelConfTypeDef adc_ch = {0};
    PWR_PVDTypeDef pvd = {0};
    uint32_t raw;

    if (g_power_ready) {
        return true;
    }

    /* HAL_Init() + system_clock_84mhz_hse() уже включили AHB1-такт PWR
       (__HAL_RCC_PWR_CLK_ENABLE перед __HAL_PWR_VOLTAGESCALING_CONFIG);
       повторная запись бита безвредна и держит модуль независимым от порядка
       инициализации в main() */
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_RCC_ADC1_CLK_ENABLE();

    adc_init.ClockPrescaler = BSP_POWER_ADC_PRESCALER;
    adc_init.Resolution = ADC_RESOLUTION_12B;
    adc_init.DataAlign = ADC_DATAALIGN_RIGHT;
    adc_init.ScanConvMode = DISABLE;          /* один канал, секвенсор не нужен */
    adc_init.EOCSelection = ADC_EOC_SINGLE_CONV; /* polling одной конверсии */
    adc_init.ContinuousConvMode = DISABLE;    /* один запуск = одна конверсия */
    adc_init.NbrOfConversion = 1u;
    adc_init.DiscontinuousConvMode = DISABLE;
    adc_init.NbrOfDiscConversion = 0u;
    adc_init.ExternalTrigConv = ADC_SOFTWARE_START;  /* без TIM-триггера: HAL_TIM выключен (Docs/01 §4.2) */
    adc_init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    adc_init.DMAContinuousRequests = DISABLE; /* NO DMA (Docs/03 §1) */

    g_hadc1.Instance = ADC1;
    g_hadc1.Init = adc_init;
    g_hadc1.DMA_Handle = NULL;

    if (HAL_ADC_Init(&g_hadc1) != HAL_OK) {
        g_power_ready = false;
        g_power_error_count++;
        return false;
    }

    adc_ch.Channel = ADC_CHANNEL_VREFINT;        /* канал 17, на вывод MCU не выведен */
    adc_ch.Rank = 1u;
    adc_ch.SamplingTime = BSP_POWER_ADC_SAMPLETIME;
    adc_ch.Offset = 0u;

    if (HAL_ADC_ConfigChannel(&g_hadc1, &adc_ch) != HAL_OK) {
        g_power_ready = false;
        g_power_error_count++;
        return false;
    }

    /* Прогрев: первая после включения конверсия внутреннего канала не идёт в
       измерение (установление VREFINT, Docs/06 §2.1). Сбой прогрева = АЦП не
       работоспособен: init возвращает false, BOOT уходит в код 3 (Docs/06 §3) */
    if (!adc_vrefint_raw(&raw)) {
        g_power_ready = false;
        return false;
    }

    /* PVD: конфигурация компаратора + EXTI16, затем разрешение, затем NVIC.
       HAL_PWR_ConfigPVD() сам NVIC НЕ включает (Docs/06 §2.1) */
    pvd.PVDLevel = BSP_POWER_PVD_LEVEL;
    pvd.Mode = BSP_POWER_PVD_MODE;

    HAL_PWR_ConfigPVD(&pvd);
    HAL_PWR_EnablePVD();

    /* Сброс pending перед включением вектора: фронт, возникший в момент
       включения компаратора, не должен прийти уже после EnableIRQ как
       «настоящее» событие. Живое состояние VDD проверяется отдельно и
       честно — по PWR_CSR_PVDO (bsp_power_pvd_active()) в BOOT */
    HAL_NVIC_ClearPendingIRQ(PVD_IRQn);
    HAL_NVIC_SetPriority(PVD_IRQn, BSP_POWER_PVD_PREEMPT_PRIORITY, 0u);
    HAL_NVIC_EnableIRQ(PVD_IRQn);

    g_power_ready = true;

    return true;
}

bool bsp_power_ready(void)
{
    return g_power_ready;
}

bool bsp_power_read_vdd_mv(uint32_t *out_mv)
{
    uint32_t raw;
    uint32_t cal;

    if (!g_power_ready || out_mv == NULL) {
        g_power_error_count++;
        return false;
    }

    if (!adc_vrefint_raw(&raw)) {
        return false;
    }

    cal = (uint32_t)(*VREFINT_CAL_ADDR);

    /* raw == 0 — конверсии не было (АЦП отдал ноль); cal == 0 — заводское
       слово не читается. Оба случая — отказ измерения, а не «VDD = 0 В»:
       молча выставить низкий порог нельзя (Docs/06 §2.1) */
    if (raw == 0u || cal == 0u) {
        g_power_error_count++;
        return false;
    }

    /* Формула Docs/06 §2.1: VDD_mV = 3300 x VREFINT_CAL / VREFINT_raw.
       VREFINT_CAL_VREF = 3300UL и VREFINT_CAL — из той же сборки АЦП (12 бит),
       поэтому размерность сходится: 3300 x 4095 максимум = 13 513 500 < 2^32 */
    *out_mv = (VREFINT_CAL_VREF * cal) / raw;

    return true;
}

uint32_t bsp_power_error_count(void)
{
    return g_power_error_count;
}

bool bsp_power_pvd_active(void)
{
    /* RM0090 PWR_CSR.PVDO: 1 — VDD НИЖЕ выбранного порога (2.9 В) */
    return (PWR->CSR & PWR_CSR_PVDO) != 0u;
}

bool bsp_power_pvd_latched(void)
{
    return g_pvd_latched;
}

uint32_t bsp_power_pvd_count(void)
{
    return g_pvd_count;
}

void bsp_power_pvd_clear_latch(void)
{
    g_pvd_latched = false;
}

/**
 * Колбэк HAL (вызывается из HAL_PWR_PVD_IRQHandler(), т.е. внутри
 * PVD_IRQHandler). Только счётчик и латч: ни HAL_Delay(), ни HAL_GetTick(),
 * ни bsp_uart_printf() в ISR (Docs/02 §4 «Ограничение контекста ISR»,
 * Docs/06 §2.1). Флаг EXTI16 снимает HAL_PWR_PVD_IRQHandler() сам.
 *
 * Латч липкий: любой фронт (падение ниже 2.9 В или возврат выше) означает,
 * что порог был пересечён, и обязан попасть в заголовки блоков сессии
 * (Docs/04 §3.1 бит 3). Сбрасывается только bsp_power_pvd_clear_latch().
 */
void HAL_PWR_PVDCallback(void)
{
    g_pvd_count++;
    g_pvd_latched = true;
}
