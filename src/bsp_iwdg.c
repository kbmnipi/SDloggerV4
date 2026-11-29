/**
 * bsp_iwdg.c — IWDG: независимый сторожевой таймер от LSI (Docs/05 §2.3,
 * аудит M1 W-10, этап D1.1). Зависшая прошивка = аппаратный сброс за
 * 5.12…8.53 с (номинал 8.0 с).
 */

#include "bsp_iwdg.h"

#include "stm32f4xx_hal.h"

/* Docs/05 §2.3 (норматив, этап D1.1): IWDG номинально 8.0 с — PSC 64 +
   RLR 4000 при типовом LSI ~32 кГц: 32000 / 64 = 500 Гц, 4000 отсчётов =
   8.0 с. Формула t = RLR × предделитель / f_LSI, поэтому разброс LSI
   (RM0090: 30…50 кГц) даёт 8.53 с … 5.12 с, а не пропорцию от номинала:
   быстрый LSI укорачивает watchdog почти вдвое. Поле RLR — 12 бит
   (максимум 4095), так что 4000 влезает. Порог зависания потребителя —
   4.0 с (Docs/05 §2.3): он обязан быть меньше наихудших 5.12 с, чтобы
   сначала наблюдался код ошибки, а уже потом — аппаратный сброс. */
#define BSP_IWDG_PRESCALER IWDG_PRESCALER_64
#define BSP_IWDG_RELOAD 4000u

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
