/**
 * bsp_power.h — мониторинг питания: ADC1 канал 17 (VREFINT) + аппаратный PVD 2.9 В
 * (Docs/06 §2 п.3, Docs/06 §2.1, этап M2.2; Docs/01 §2 «Контроль питания»,
 * Docs/03 §1 — ADC1 читается ОПРОСОМ, без DMA).
 *
 * Два независимых механизма (Docs/06 §2.1):
 *   1) VREFINT через ADC1 — предупредительный порог 3.00 В:
 *        VDD_mV = 3300 x VREFINT_CAL / VREFINT_raw,
 *        VREFINT_CAL — заводское 12-битное слово по адресу 0x1FFF7A2A
 *        (VREFINT_CAL_ADDR, stm32f4xx_ll_adc.h:258; НЕ 0x1FFF7A1A — это UID).
 *      Частота опроса — не чаще 1 раза в секунду ( Docs/06 §2.1).
 *   2) PVD (PWR) — аварийный порог 2.9 В (PWR_PVDLEVEL_6, PLS[2:0] = 110),
 *      маршрутизируется через EXTI линию 16, но вектор прерывания —
 *      отдельный PVD_IRQn = 1 (stm32f405xx.h), который HAL сам не включает.
 *      Состояние компаратора видно и без прерывания: PWR->CSR & PWR_CSR_PVDO
 *      (= 1, когда VDD НИЖЕ порога, RM0090 PWR_CSR).
 *
 * Тактирование АЦП (Docs/06 §2.1, обязательное требование к t_TS_vrefint >= 4 мкс):
 * Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4 -> ADCCLK = PCLK2 / 4 =
 * 84 / 4 = 21 МГц (сбросовое ADCPRE = 00 — /2 = 42 МГц — ЗАПРЕЩЁН: 84 цикла
 * дают лишь 2.0 мкс), SamplingTime = ADC_SAMPLETIME_84CYCLES -> 84 / 21 МГц
 * = 4.0 мкс.
 *
 * Контекст вызовов: bsp_power_init() и bsp_power_read_vdd_mv() — только из
 * main(): HAL_ADC_PollForConversion() работает через HAL_GetTick(), а
 * TICK_INT_PRIORITY = 0x0F не даёт SysTick preempt'нуть ISR производителя
 * (Docs/03 §1) — внутри ISR такой опрос стоит насмерть. Из PVD_IRQHandler
 * вызывается только HAL_PWR_PVDCallback() (счётчик + латч).
 */

#ifndef BSP_POWER_H
#define BSP_POWER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Предупредительный порог по VREFINT, мВ (Docs/06 §2 п.3: норма >= 3.00 В). */
#define BSP_POWER_VDD_OK_MV 3000u

/** Аварийный порог аппаратного PVD, мВ: PWR_PVDLEVEL_6 = 2.9 В (Docs/06 §2.1). */
#define BSP_POWER_PVD_TRIP_MV 2900u

/**
 * Инициализация ADC1 (VREFINT, polling, без DMA) и PVD 2.9 В с прерыванием
 * PVD_IRQn. Повторный вызов после успеха ничего не делает.
 *
 * Делает одну сбрасываемую конверсию прогрева: VREFINT — внутренний канал с
 * требованием к времени установления (Docs/06 §2.1), первая выборка после
 * включения АЦП в измерение не идёт.
 *
 * true — ADC1 и PVD настроены; false — сбой HAL (запрет тихих отказов:
 * bsp_power_error_count() растёт, вызывающий обязан сообщить и уйти в код 3,
 * Docs/06 §3).
 */
bool bsp_power_init(void);

/** true если bsp_power_init() прошёл успешно. */
bool bsp_power_ready(void);

/**
 * Одна одиночная выборка VREFINT (polling, таймаут ограничен) и пересчёт в
 * милливольты: VDD_mV = VREFINT_CAL_VREF(3300) x *VREFINT_CAL_ADDR / raw.
 *
 * true — значение записано в *out_mv; false — АЦП не готов, конверсия не
 * завершилась за BSP_POWER_ADC_TIMEOUT_MS, raw == 0 или калибровочное слово
 * factory-области не читается (в всех случаях растёт bsp_power_error_count()).
 * Вызывать только из контекста main().
 */
bool bsp_power_read_vdd_mv(uint32_t *out_mv);

/** Число сбоев инициализации/конверсии АЦП (запрет молчаливых отказов). */
uint32_t bsp_power_error_count(void);

/** Живое состояние компаратора PVD: true когда VDD НИЖЕ 2.9 В (PWR_CSR_PVDO). */
bool bsp_power_pvd_active(void);

/** true если хотя бы один фронт PVD (RISING или FALLING) был обслужен. */
bool bsp_power_pvd_latched(void);

/** Сколько раз PVD_IRQHandler сработал всего (диагностика, не сбрасывается). */
uint32_t bsp_power_pvd_count(void);

/**
 * Погасить латч PVD (счётчик сохраняется). Вызывается на старте сессии:
 * флаг VDD_LOW относится к сессии (Docs/04 §3.1), а латч — липкий.
 */
void bsp_power_pvd_clear_latch(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_POWER_H */
