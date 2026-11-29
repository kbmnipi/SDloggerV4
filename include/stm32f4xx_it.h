/**
 * stm32f4xx_it.h — обработчики прерываний прошивки (src/stm32f4xx_it.c).
 */

#ifndef STM32F4XX_IT_H
#define STM32F4XX_IT_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** SysTick 1 мс — обязателен, иначе HAL_Delay() зависнет намертво. */
void SysTick_Handler(void);

/**
 * HardFault: прерывания выключены, PB2 горит постоянно (= крах), вечная петля;
 * при запущенном IWDG завершается сбросом (аудит M1, W-10). Подробности —
 * в комментарии обработчика (src/stm32f4xx_it.c).
 */
void HardFault_Handler(void);

/** Фронт INT1 датчика (PB5, порог FIFO FWM) — выставляется из EXTI9_5_IRQHandler. */
extern volatile bool g_int1_triggered;

/** Число fronts INT1 (FWM) за сессию — считается в EXTI9_5_IRQHandler,
 *  читается через bsp_capture_int1_count() (bsp_capture.h). */
extern volatile uint32_t g_int1_count;

/** Приём FIFO по SPI1_RX DMA завершён — выставляется из DMA2_Stream0_IRQHandler. */
extern volatile bool g_dma_done;

/**
 * Страховой опрос датчика каждые 10 мс (TIM2 update, Docs/01 §3, Docs/02 §4) —
 * выставляется из TIM2_IRQHandler, сбрасывает его main.c.
 */
extern volatile bool g_tim2_poll_flag;

/* Векторы прерываний прошивки. Часть из них рабочая (INT1 датчика, SPI1 RX/TX
   DMA, SPI1, TIM2 страховка опроса, SDIO и её DMA), часть — заглушки на
   неиспользуемые потоки DMA1 Stream2/3: они только снимают флаги, чтобы
   случайное срабатывание не ушло в .weak бесконечный цикл из
   startup_stm32f405xx.S. Кто включён и почему — комментарий в src/stm32f4xx_it.c. */
void EXTI9_5_IRQHandler(void);
void TIM2_IRQHandler(void);
void SPI1_IRQHandler(void);
void DMA1_Stream2_IRQHandler(void);
void DMA1_Stream3_IRQHandler(void);
void DMA2_Stream0_IRQHandler(void);
void DMA2_Stream3_IRQHandler(void);
void SDIO_IRQHandler(void);
void DMA2_Stream6_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* STM32F4XX_IT_H */
