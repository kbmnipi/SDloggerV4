/**
 * bsp_button.c — кнопка PC13 с антидребезгом 30 мс (Docs/01 §2, Docs/05 §1,
 * Docs/06 §1.2).
 *
 * Модель состояний: сырой уровень пина наблюдается каждый проход главного
 * цикла. Как только уровень перестал changing и держится не меньше
 * BUTTON_DEBOUNCE_MS, он становится устойчивым. Переход устойчивого уровня
 * «0 -> 1» — одно событие нажатия, которое button_pressed() отдаёт вызывающему
 * один раз (сам флаг после отдачи гасится).
 *
 * Прерываний и HAL_Delay здесь нет: debounce считается по HAL_GetTick(),
 * поэтому главный цикл остаётся неблокирующим и не теряет фронты INT1/DMA.
 */

#include "bsp_button.h"

#include "stm32f4xx_hal.h"

/* Пользовательская кнопка на WeAct STM32F405: PC13, Active HIGH (Docs/01 §2) */
#define BUTTON_PORT GPIOC
#define BUTTON_PIN GPIO_PIN_13

/* Устойчивый уровень: 0 — отпущена, 1 — нажата */
static uint8_t g_button_stable;
/* Последний прочитанный уровень пина */
static uint8_t g_button_raw;
/* Время (мс), когда сырой уровень в последний раз изменился */
static uint32_t g_button_change_ms;
/* Нажатие подтверждено и ещё не отдано вызывающему */
static bool g_button_press_event;

void button_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOC_CLK_ENABLE();

    gpio.Pin = BUTTON_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLDOWN; /* покой = 0, нажатие = 1 (Active HIGH) */
    HAL_GPIO_Init(BUTTON_PORT, &gpio);

    g_button_stable = 0u;
    g_button_raw = (HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN) == GPIO_PIN_SET) ? 1u : 0u;
    g_button_change_ms = HAL_GetTick();
    g_button_press_event = false;
}

bool button_pressed(void)
{
    uint8_t raw = (HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN) == GPIO_PIN_SET) ? 1u : 0u;
    uint32_t now = HAL_GetTick();

    if (raw != g_button_raw) {
        /* Уровень дрогнулся: отсчёт выдержки антидребезга начинается заново */
        g_button_raw = raw;
        g_button_change_ms = now;
    } else if (raw != g_button_stable && (now - g_button_change_ms) >= BUTTON_DEBOUNCE_MS) {
        /* Уровень постоял BUTTON_DEBOUNCE_MS без изменения — он устойчив */
        g_button_stable = raw;
        if (raw == 1u) {
            g_button_press_event = true;
        }
    }

    if (g_button_press_event) {
        g_button_press_event = false;
        return true;
    }

    return false;
}
