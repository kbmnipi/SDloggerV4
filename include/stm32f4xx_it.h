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

/**
 * Число фронтов INT1 (FWM) за сессию — считается в EXTI9_5_IRQHandler,
 * читается через bsp_capture_int1_count() (bsp_capture.h).
 */
extern volatile uint32_t g_int1_count;

/* D1.2a (Docs/05 §2.1): extern-флаги g_int1_triggered / g_dma_done /
   g_tim2_poll_flag УДАЛЕНЫ — производитель (EXTI9_5, TC-цепочка DMA2_Stream0,
   TIM2) исполняет вычитку сам и не передаёт события главному циклу. Главному
   циклу достаточно g_capture_reset_req (bsp_capture.h) и счётчиков ошибок
   bsp_capture_error_count(). */

/* Векторы прерываний прошивки. Часть из них рабочая (INT1 датчика, SPI1 RX/TX
   DMA, SPI1, TIM2 страховка опроса, SDIO и её DMA, PVD — контроль питания
   2.9 В, Docs/06 §2.1, этап M2.2), часть — заглушки на неиспользуемые потоки
   DMA1 Stream2/3: они только снимают флаги, чтобы случайное срабатывание не
   ушло в .weak бесконечный цикл из startup_stm32f405xx.S. Кто включён и
   почему — комментарий в src/stm32f4xx_it.c. */
void EXTI9_5_IRQHandler(void);
void TIM2_IRQHandler(void);
void SPI1_IRQHandler(void);
void DMA1_Stream2_IRQHandler(void);
void DMA1_Stream3_IRQHandler(void);
void DMA2_Stream0_IRQHandler(void);
void DMA2_Stream3_IRQHandler(void);
void SDIO_IRQHandler(void);
void DMA2_Stream6_IRQHandler(void);

/**
 * PVD_IRQn — отдельный вектор EXTI линии 16 (компаратор PVD 2.9 В).
 * Вызывает HAL_PWR_PVD_IRQHandler(); колбэк HAL_PWR_PVDCallback() живёт в
 * src/bsp_power.c и поднимает счётчик + липкий латч VDD_LOW. В ISR нет
 * HAL_Delay()/bsp_uart_printf() (Docs/03 §1, Docs/06 §2.1).
 */
void PVD_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* STM32F4XX_IT_H */
