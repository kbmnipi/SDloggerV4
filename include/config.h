/**
 * config.h — нормализованная конфигурация прошивки: переключатель отладочного
 * вывода (DEBUG_UART) и значения рабочего профиля BMI160.
 *
 * Файл нормативен и является ЕДИНСТВЕННЫМ местом правки профиля 1600 Гц /
 * +/-16 g (Docs/02_bmi160_ref.md раздел 3) и отладки UART1
 * (Docs/01_hardware_and_build.md раздел 2, Docs/06_error.md раздел 4).
 * Постановка файла — находка A15, закрыта на этапе M2.1.
 *
 * Только макросы: состояния нет, HAL не подключается, в сборку ничего не
 * добавляет, кроме значений. Включается из src/main.c, src/drv_bmi160.c и
 * include/bsp_uart.h.
 */

#ifndef CONFIG_H
#define CONFIG_H

/* ===========================================================================
 * 1. Отладочный вывод UART1 (PA9 TX / PA10 RX, AF7, 115200 8N1)
 *    Docs/01 §2, Docs/06 §4.
 *
 *    1 — инициализация USART1 и весь лог работают (дефолт для настольных
 *        тестов:Docs/06 §4 требует печатать шаги BOOT, [RUN]/[L1]/[STOP]).
 *    0 — лог отключён ПОЛНОСТИО: bsp_uart_init() не тактирует USART1 и не
 *        настраивает PA9/PA10, bsp_uart_printf() не порождает ни кода, ни
 *        строк (см. include/bsp_uart.h). Так прибор работает в боевом
 *        автономном режиме и не тратит лишний ток.
 * =========================================================================== */
#define DEBUG_UART 1

/* ===========================================================================
 * 2. Профиль BMI160: 1600 Гц, фильтр OSR2 (-3 дБ на 324 Гц), +/-16 g
 *    (Docs/02 §3). Разбор побитово сверен с официальным Bosch BMI160 API
 *    (_Inbox/bmi160_defs.h, в сборку не входит — Docs/01 §4.4):
 *      ACC_CONF       = BMI160_ACCEL_BW_OSR2_AVG2 (0x01<<4) | BMI160_ACCEL_ODR_1600HZ (0x0C)
 *      ACC_RANGE      = BMI160_ACCEL_RANGE_16G (0x0C)
 *      FIFO_CONFIG_1  = BMI160_FIFO_ACCEL (0x40) | BMI160_FIFO_HEADER (0x10)
 *      INT_OUT_CTRL   = BMI160_INT1_OUTPUT_EN (0x08) | int1_lvl HIGH (0x02);
 *                       BMI160_INT1_OUTPUT_MODE (0x04) = 0 -> Push-Pull, как
 *                       требует Docs/01 §2 (push-pull подтверждён
 *                       _Inbox/bmi160.c:5084-5085: output_mode стоит в бите 0x04)
 *
 *    Смена частоты (Docs/02 §3): для 800 Гц / OSR2 (~162 Гц) —
 *    BMI160_ACC_CONF_VALUE = 0x1B. Диапазон: 0x03 = +/-2 g, 0x05 = +/-4 g,
 *    0x08 = +/-8 g, 0x0C = +/-16 g (масштаб 2048 LSB/g для 16 g).
 *    Заголовок файла VLOG (src/main.c, Docs/04 §2) берёт эти же значения,
 *    поэтому профиль правится здесь и больше нигде.
 * =========================================================================== */
#define BMI160_ACC_CONF_VALUE 0x1Cu    /* acc_bwp = OSR2 (-3 дБ на 324 Гц), acc_odr = 1600 Гц */
#define BMI160_ACC_RANGE_VALUE 0x0Cu   /* +/-16 g, 2048 LSB/g (488.28125 мкг/LSB)             */
#define BMI160_FIFO_CONFIG_0_VALUE 0x0Eu /* fifo_water_mark = 14 * 4 = 56 байт (8 фреймов)     */
#define BMI160_FIFO_CONFIG_1_VALUE 0x50u /* BMI160_FIFO_ACCEL | BMI160_FIFO_HEADER             */
#define BMI160_INT_EN_1_VALUE 0x40u    /* int_fwm_en (бит 6)                                    */
#define BMI160_INT_MAP_1_VALUE 0x40u   /* int1_fwm (бит 6) -> пин INT1 (PB5)                    */

/* INT1 (0x53): output_en (бит 3) | lvl HIGH (бит 1); OUTPUT_MODE (бит 2) = 0
   -> Push-Pull. INT1 — УРОВНЕВЫЙ выход: держит HIGH, пока FIFO >= watermark
   (Docs/02 §3, §4 «Правило слива») */
#define BMI160_INT1_OUTPUT_EN_MASK 0x08u
#define BMI160_INT1_LVL_HIGH_MASK 0x02u
#define BMI160_INT_OUT_CTRL_VALUE (BMI160_INT1_OUTPUT_EN_MASK | BMI160_INT1_LVL_HIGH_MASK)

/* Пауза после CMD = 0x11 (Accel Normal Mode) до проверки PMU_STATUS
   (Docs/02 §4 п.5) */
#define BMI160_ACC_NORMAL_SETTLE_MS 5u

/* Прогрев FIFO после CMD = 0xB0 (Flush) перед началом записи
   (Docs/02 §4 п.7) */
#define BMI160_FIFO_FLUSH_SETTLE_MS 50u

#endif /* CONFIG_H */
