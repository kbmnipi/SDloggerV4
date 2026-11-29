/**
 * bsp_iwdg.c — IWDG: независимый сторожевой таймер от LSI (Docs/05 §2,
 * аудит M1 W-10). Зависшая прошивка = аппаратный сброс примерно за 2 с.
 */

#include "bsp_iwdg.h"

#include "stm32f4xx_hal.h"

/* Предделитель 64 и перезарядка 1000: LSI ~32 кГц / 64 = 500 Гц ->
   1000 отсчётов = 2.0 с таймаут (расчёт и разброс LSI — в bsp_iwdg.h).
   Поле пересмотра на этапе M2: Docs/05 §2 требует ~8 с боевого таймаута. */
#define BSP_IWDG_PRESCALER IWDG_PRESCALER_64
#define BSP_IWDG_RELOAD 1000u

static IWDG_HandleTypeDef g_hiwdg;

static bool g_iwdg_ready;
static volatile uint32_t g_iwdg_error_count;

void bsp_iwdg_init(void)
{
    if (g_iwdg_ready) {
        return;
    }

    g_hiwdg.Instance = IWDG;
    g_hiwdg.Init.Prescaler = BSP_IWDG_PRESCALER;
    g_hiwdg.Init.Reload = BSP_IWDG_RELOAD;

    /* HAL_IWDG_Init() сам запускает LSI и стартует счётчик записью ключа
       0xCCCC в KR — с этого момента IWDG не остановить (rm0090, IWDG_KR). */
    if (HAL_IWDG_Init(&g_hiwdg) != HAL_OK) {
        g_iwdg_ready = false;
        g_iwdg_error_count++;
        return;
    }

    g_iwdg_ready = true;
}

bool bsp_iwdg_ready(void)
{
    return g_iwdg_ready;
}

uint32_t bsp_iwdg_error_count(void)
{
    return g_iwdg_error_count;
}

void bsp_iwdg_feed(void)
{
    /* До bsp_iwdg_init() и после его сбоя feed() обязан быть безвредным:
       HAL_IWDG_Refresh() по неинициализированному handle пишется в
       hiwdg->Instance->KR, а Instance ещё NULL. */
    if (!g_iwdg_ready) {
        return;
    }

    (void)HAL_IWDG_Refresh(&g_hiwdg);
}
