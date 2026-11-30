/**
 * main.c — этап M2 + D1.6: тактирование 84 МГц + BMI160 + SPI1 DMA захват +
 * SDIO/FatFs + машина состояний + потребитель VLOG + живой опрос Card Detect
 * PA8. Настольного тестового файла TEST.BIN и вспышек «успех» БОЛЬШЕ НЕТ
 * (Docs/06 §1.1, этап D1.6): успех BOOT — только строка в UART1.
 *
 * Порядок инициализации (порядок фиксирован аудитом M0):
 *   1)  bsp_meminit()              — обнуление CCM (секция .ccmram — NOLOAD)
 *   2)  crc32_init()               — таблица CRC32 в CCM сразу после обнуления
 *                                    (Docs/04 §3.2, этап D1.5; NOLOAD — значения
 *                                    из flash не подтягиваются)
 *   3)  HAL_Init()                 — SysTick, приоритет grouped, NVIC
 *   4)  led_init()                 — PB2 ДО тактирования: при сбое HSE/PLL код 1
 *                                    должен мигать уже настроенным выходом
 *   5)  system_clock_84mhz_hse()   — любой сбой -> fault_blink_code1()
 *   6)  bsp_uart_init()            — отладочный лог UART1 PA9/PA10 (Docs/06 §4),
 *                                    строго после тактирования: BRR считается
 *                                    от APB2 = 84 МГц; целиком исключается из
 *                                    сборки при DEBUG_UART == 0 (config.h)
 *   6a) boot_report_reset_cause()  — RCC->CSR (этап M3, Docs/06 §4, Docs/04 §2
 *                                    0x24): строка [BOOT] Reset cause + маска
 *                                    причин сброса + RMVF-сброс флагов
 *   7)  drv_bmi160_spi_init()      — false -> fault_blink_code1()
 *   8)  drv_bmi160_init_sensor()   — CHIP_ID != 0xD1 -> fault_blink_code1()
 *   9)  ring_init()                — кольцо 16 x 4096 байт в D1 SRAM
 *   10) drv_bmi160_start_accel()   — Normal Mode + 1600 Гц / OSR2 / +/-16 g
 *   11) drv_bmi160_configure_fifo()— FIFO watermark 56 Б, FWM -> INT1 (Docs/02 §3)
 *   12) bsp_capture_dma_init()     — DMA2 Stream0/CH3 RX + Stream3/CH3 TX (Docs/03 §1)
 *   13) bsp_capture_exti_init()    — PB5 EXTI, приоритет 6
 *   14) tim2_10ms_init()           — TIM2 флаг страховочного опроса каждые 10 мс
 *                                    (Docs/01 §3, Docs/02 §4 "страховка")
 *   15) bsp_capture_error_count()  — любой сбой DMA/EXTI -> fault_blink_code1()
 *   16) bsp_iwdg_init()            — IWDG 8.0 с номинально (PSC 64 + RLR 4000),
 *                                    наихудший 5.12 с при быстром LSI (Docs/05 §2.3,
 *                                    аудит W-10, этап D1.1);
 *                                    сбой init — [BOOT] WARN, не фатален и не молчалив
 *   16a) boot_measure_odr_mhz()    — калибровка фактического ODR по TIM2 1 МГц
 *                                    (этап M3, Docs/04 §2 0x20..0x23, Docs/05 §2.1):
 *                                    окно >= 1600 сэмплов сетки кольца, ждёт через
 *                                    __WFI(), кормит IWDG, предел 2.5 с -> 0 =
 *                                    «не измерено»; ИДЁТ ДО build_file_header()
 *   17) bsp_sdio_init()            — SDIO 4-bit 24 МГц + DMA2 Stream6/CH4 -> код 2
 *   18) f_mount(&fs, "", 1)        — монтирование FAT32 -> код 2 при ошибке
 *
 *   18) f_mount(&fs, "", 1)        — монтирование FAT32 -> код 2 при ошибке
 *   19) fs.csize >= 8              — обязательная пост-монтировочная проверка
 *                                    кластера (>= 4096 Б, Docs/03 §2.1,
 *                                    Docs/06 §2 п.2) -> код 2 при провале
 *   20) bsp_power_init()           — ADC1 VREFINT (канал 17, polling, без DMA)
 *   21) bsp_power_read_vdd_mv()    — замер VDD по VREFINT + живой PVD (2.9 В,
 *                                    PWR_CSR_PVDO) -> код 3 при VDD < 3.00 В,
 *                                    отказе замера или активном PVD
 *                                    (Docs/06 §2 п.3, §2.1, этап M2.2)
 *
 * BOOT (Docs/06 §1 «идёт самодиагностика», §1.1, этап D1.6): единственный
 * легальный рисунок BOOT — PB2 100 мс горит / 200 мс пауза (boot_led_pulse())
 * на каждом шаге самодиагностики. Настольный TEST.BIN (один блок 4096 Б из
 * D1 SRAM, FA_CREATE_ALWAYS) и вспышки 3 («карта смонтирована») / 4
 * («тест записи пройден») УДАЛЕНЫ: служебные рисунки запрещены, а 3 и 4
 * вспышки неотличимы от кодов ошибки 3 и 4 (Docs/06 §1.1, находки A21, B11);
 * успех BOOT — только строка в UART1 (Docs/06 §4). После BOOT — переход в
 * IDLE (см. машину состояний ниже), а цикл захвата датчика работает во всех
 * состояниях (Docs/02 §4 п.1..4, Docs/05 §2.1).
 *
 * D1.2a (Docs/05 §2.1, находка B1): производитель ПЕРЕЕХАЛ В ПРЕРЫВАНИЯ.
 * Вычитку инициируют EXTI9_5 (PB5), TC-цепочка DMA2_Stream0 (drain, лимит 4
 * перезапусков) и TIM2 (страховка 10 мс + watchdog транзакции ~20 мс) через
 * bsp_capture_service_from_isr(); FIFO_LENGTH и командный байт 0xA4 — прямыми
 * регистрами SPI1 с фиксированным числом итераций (drv_bmi160_get_fifo_length_isr /
 * capture_cmd_byte_isr), ни HAL_GetTick(), ни HAL_Delay(), ни HAL_SPI_* в ISR.
 * Прежние need_capture / g_int1_triggered / g_tim2_poll_flag /
 * bsp_capture_start_dma(spi_rx_buf) из главного цикла УДАЛЕНЫ. spi_rx_buf
 * (g_spi_rx_buf) принадлежит модулю захвата (Docs/01 §5.1).
 * Единственное участие main в пути датчика — ОТЛОЖЕННЫЙ СБРОС (Docs/02 §4
 * «Сброс при сбое SPI/DMA», находка A13): по g_capture_reset_req (ставит ISR:
 * таймаут транзакции код 11 либо hardware error потока) main делает Quiesce,
 * CMD (0x7E) = 0xB0 (Flush FIFO) bounded-регистрами под короткой критической
 * секцией, HAL_Delay(20), bsp_capture_reset_resume() и строку
 * [CAP] WARN в UART. Этот цикл так же удерживает весь путь захвата от
 * линкерского --gc-sections.
 *
 * D1.3 потребитель (Docs/05 §2.2, находка B5) живёт в while(1) и собран в
 * функцию write_ring_block(): ring_block_ready() -> f_write ровно 4096 Б из
 * слота ring_buf[tail] -> подтверждение картой (FR_OK и bw == 4096) ->
 * ring_advance_tail(); сбой записи tail НЕ двигает (блок остаётся READY и
 * переписывается), f_sync раз в RUN_SYNC_BLOCKS_STEP блоков, UART-отчёт раз в
 * RUN_LOG_BLOCKS_STEP блоков. Файл сессии открывается НЕ на BOOT, а по нажатию
 * кнопки (старт сессии), имя подбирает open_next_log_file() одним проходом
 * корневого каталога (Docs/04 §1.1).
 * M2 закрыл контейнер (Docs/04 §1.2/§2/§3): заголовок файла VLOG — 4096 Б
 * (64 Б структуры + hdr_crc32) собирается build_file_header() на BOOT один раз
 * (состав заголовка фиксирован профилем датчика) и пишется с f_sync сразу после
 * f_open сессии, до первого блока данных; каждый блок получает 16-байтный
 * заголовок (block_seq, sample_index, sample_count, flags, temp_i8,
 * crc32_payload).
 * M2 закрыл машину состояний (Docs/05 §1, Docs/06 §1/§1.2): см. ниже.
 * D1.4 закрыта лестница сбоев записи (Docs/03 §2.6): L0 (3 попытки одной
 * блочной записи + abort_recover) осталась в disk_write, а L1 (f_sync +
 * f_close -> f_mount(NULL) -> bsp_sdio_reinit() -> f_mount ->
 * f_open(FA_OPEN_EXISTING) + f_lseek на objsize) исполняет потребитель через
 * recover_session(), не более L1_MAX_RECOVERIES раз; «конец места» (FR_OK при
 * bw < btw, Docs/03 §2.5) отделён от сбоя шины и ведёт сессию в STOPPED, а не
 * в код ошибки; кормёжка IWDG в RECORDING идёт только по сдвигу tail
 * (g_blocks_written), порог WRITE_HANG_TIMEOUT_MS -> печать причины + код 4
 * (Docs/05 §2.3, Docs/06 §3.1); время обслуживания блока измеряется и
 * печатается (Docs/03 §2.4 — закрывает открытый пункт приёмки M1: лог пауз
 * CMD13).
 * D1.6 закрыт живой контроль карты (Docs/05 §1, Docs/06 §3 код 2): PA8
 * опрашивается каждым проходом главного цикла антидребезгом 20 мс
 * (card_detect_update(), src/bsp_sdio.c -> bsp_sdio_card_present()).
 *   RECORDING: подтверждённое извлечение карты -> ring_seal_partial() (бит
 *   PARTIAL) -> f_sync + f_close (ЛЕСТНИЦА L1 НЕ запускается: карта уже не
 *   отвечает, повтор лишь съедает бюджет Docs/03 §2.4) -> строка причины ->
 *   код 2. Повторная вставка автоматического продолжения не даёт (Docs/05 §1).
 *   IDLE: подтверждённого старта нет — без карты сессия кнопкой PC13 НЕ
 *   начинается, причина в UART ([IDLE] ERR: no card (PA8=0)), прибор остаётся
 *   в IDLE. Так выбрано сознательно: Docs/06 §3 относит код 2 к BOOT и к
 *   середине RECORDING, а вечное мигание в IDLE лишило бы прибор возможности
 *   продолжить запись после возврата карты без перезапуска.
 *   STOPPED: файл уже закрыт, ничего не теряется — возврат в IDLE разрешён,
 *   а старт следующей сессии блокирует тот же gate.
 * Ещё НЕ делаются (следующие шаги): tools/vlog2csv.py (Docs/04 §4, этап M2).
 * Закрыто на M2.2 (2026-11-30): мониторинг питания — ADC1 VREFINT (1 Гц,
 * polling, без DMA) + аппаратный PVD 2.9 В (PVD_IRQn), код 3 в BOOT, бит
 * VDD_LOW (0x08) в заголовках блоков RECORDING (Docs/06 §2 п.3/§2.1,
 * Docs/04 §3.1 бит 3) — см. bsp_power_init()/bsp_power_read_vdd_mv() ниже и
 * g_vdd_low_active в write_ring_block().
 * Закрыто на D1.2b (2026-11-30): маска заголовков 0xFC в парсере
 * (Docs/02 §4, находка A12); связка SENSOR_OVR -> слот кольца -> flags
 * заголовка блока и учёт потерянных сэмплов в sample_index (Docs/04 §3/§3.1);
 * реальная temp_i8 тихого окна производителя (Docs/02 §5,Docs/04 §3) —
 * g_last_temp_i8 вместо заглушки VLOG_TEMP_I8_DUMMY (удалена).
 *
 * Машина состояний M2 (Docs/05 §1 «Вариант А», Docs/06 §1, §1.2):
 *   BOOT      — самодиагностика (PB2 100 мс горит / 200 мс пауза на каждом
 *               шаге, boot_led_pulse()); PA8, SDIO, f_mount и fs.csize >= 8
 *               проверены; затем питание: VREFINT >= 3.00 В и живой PVD
 *               (Docs/06 §2 п.3/§2.1) — иначе код 3. Успех — только UART.
 *               В конце BOOT:
 *               build_file_header() + button_init() -> IDLE.
 *   IDLE      — PB2 вспышка 50 мс раз в 2.5 с; на SD не пишем; захват датчика
 *               продолжается (FIFO вычитается, чтобы датчик не переполнялся),
 *               данные в кольце просто выбрасываются: ring_init() при старте.
 *               Без карты (PA8 == LOW, 20 мс) нажатие PC13 сессию НЕ открывает.
 *   RECORDING — нажатие PC13 открыло новый LOG_%04u.BIN, заголовок VLOG
 *               записан и f_sync-нут, block_seq = 0, sample_index = 0;
 *               потребитель пишет блоки; PB2 покоится ВЫКЛЮЧЕН и вспыхивает
 *               5 мс на каждый подтверждённый картой блок (решение владельца —
 *               отменило прежнюю норму «LED выключен в RECORDING», Docs/06 §1);
 *               нажатие PC13 -> stop_recording();
 *               извлечение карты (PA8 == LOW, 20 мс) -> seal + f_sync +
 *               f_close -> ERROR код 2.
 *   STOPPED   — ring_seal_partial() (бит PARTIAL), остаток кольца дописан,
 *               f_sync + f_close; PB2 горит ПОСТОЯННО; нажатие PC13 -> IDLE
 *               (следующее нажатие начнёт новую сессию с новым именем файла).
 * Кнопка опрашивается button_pressed() (src/bsp_button.c) антидребезгом 30 мс,
 * одно событие на физическое нажатие (Docs/05 §1).
 *
 * Индикация (Docs/06_error.md):
 *   код 1 (1 вспышка/3 с) -> нет ответа от акселерометра либо сбой SPI1/DMA2
 *                             на этапе инициализации (BOOT)
 *   код 2 (2 вспышки/3 с) -> сбой по карте (Docs/06 §2 п.2, §3): на BOOT —
 *                             PA8 == LOW, SDIO не поднялся, f_mount с ошибкой
 *                             либо fs.csize < 8; в середине RECORDING — карта
 *                             вынута (PA8 == LOW, антидребезг 20 мс) после
 *                             seal + f_sync + f_close
 *   код 3 (3 вспышки/3 с) -> низкое питание на BOOT (этап M2.2, Docs/06 §2
 *                             п.3, §2.1, §3): VREFINT-замер VDD < 3.00 В,
 *                             отказ замера/инициализации АЦП либо живой
 *                             PWR_CSR_PVDO (PVD 2.9 В). Во время RECORDING
 *                             просадка показывается не кодом, а битом VDD_LOW
 *                             в заголовках блоков и строкой [RUN] WARN
 *                             (Docs/04 §3.1 бит 3)
 *   код 4 (4 вспышки/3 с) -> сбой записи во время работы: f_write, f_sync или
 *                             f_close вернули ошибку (Docs/06 §3, код 4)
 *   штатные рисунки BOOT/IDLE/RECORDING/STOPPED — см. машину состояний выше;
 *   служебный рисунок «PB2 переключается на каждый принятый DMA-пакет» УБРАН:
 *   он ломал сердцебиение IDLE, постоянный свет STOPPED и смысл вспышки на
 *   блок в RECORDING (Docs/06 §1.1). Вспышки «карта смонтирована» (3) и
 *   «тест записи пройден» (4) УДАЛЕНЫ на этапе D1.6: они были неотличимы от
 *   кодов 3 и 4, успех подтверждается только строкой в UART1.
 *
 * Сбой вычитки в рабочем цикле (аудит M1, BUG-5) НЕ переводит сессию в код 1:
 * транзакция потеряна локально, FIFO датчика на месте. Такой случай поднимает
 * bsp_capture_error_count() и печатается строкой "[RUN] ERR: capture errors",
 * ТОЛЬКО на изменение счётчика и с кодом bsp_capture_last_error()
 * (расшифровка кодов — bsp_capture.h), захват продолжается.
 */

#include "stm32f4xx_hal.h"

#include "config.h"
#include "drv_bmi160.h"
#include "bsp_button.h"
#include "bsp_capture.h"
#include "bsp_iwdg.h"
#include "bsp_power.h"
#include "bsp_sdio.h"
#include "bsp_uart.h"
#include "crc32.h"
#include "log_ring.h"
#include "stm32f4xx_it.h"

#include "ff.h"

#define LED_PORT GPIOB
#define LED_PIN GPIO_PIN_2

/* --- машина состояний (Docs/05 §1 «Вариант А», Docs/06 §1, §1.2) --- */
typedef enum {
    STATE_IDLE,      /* ожидание нажатия PC13: PB2 50 мс раз в 2.5 с */
    STATE_RECORDING, /* сессия открыта: блоки пишутся на карту */
    STATE_STOPPED    /* файл закрыт: PB2 горит постоянно */
} app_state_t;

/* Docs/06_error.md §3: N вспышек по 200 мс горит / 200 мс пауза, затем длинная
   пауза до конца цикла в 3 с */
#define ERROR_FLASH_ON_MS 200u
#define ERROR_FLASH_OFF_MS 200u
#define ERROR_CYCLE_MS 3000u

/* Кормление watchdog внутри цикла вспышек ошибки обязательно по Docs/05 §2.3
   (аудит M1 W-10): цикл мигания кормит IWDG изнутри, а не «проверяется на
   таймаут». Хвост цикла у кода 1 = 3000 − 400 = 2600 мс; при IWDG 8.0 с
   (наихудшие 5.12 с при быстром LSI, Docs/05 §2.3) он влезает в таймаут, но
   запас обязан сохраняться: ни один интервал без кормления не превышает чанк
   ниже. Вспышка — НЕ зависание: это штатная индикация по Docs/06 §3, она
   обязана продолжаться бесконечно. */
#define IWDG_BLINK_CHUNK_MS 500u

/* IDLE: PB2 короткая вспышка 50 мс раз в 2.5 с (Docs/06 §1, строка IDLE).
   Цикл — период между началами вспышек, горит ровно IDLE_LED_ON_MS. */
#define IDLE_LED_ON_MS 50u
#define IDLE_LED_CYCLE_MS 2500u /* Docs/06 §1: «раз в 2.5 секунды» */

/* RECORDING: PB2 покоится выключен, вспыхивает RECORD_LED_FLASH_MS на каждый
   блок, подтверждённый картой ( Docs/06 §1, решение владельца 2026-11-30 —
   отменило норму «полностью выключен»: вспышка = признак живого потока) */
#define RECORD_LED_FLASH_MS 5u

/* Рисунок BOOT «идёт самодиагностика» (Docs/06 §1, Docs/05 §1 находка A21):
   PB2 100 мс горит / 200 мс пауза на каждом шаге самодиагностики. Других
   рисунков BOOT нет: вспышки «успех» (3 и 4) удалены на этапе D1.6 вместе с
   настольным TEST.BIN — они были неотличимы от кодов 3 и 4 (Docs/06 §1.1) */
#define BOOT_LED_ON_MS 100u
#define BOOT_LED_OFF_MS 200u

/* Живой опрос Card Detect PA8 (Docs/05 §1, Docs/06 §3 код 2, этап D1.6):
   уровень считается подтверждённым, когда держится не меньше 20 мс без
   изменения. Механический концевик слота NC-типа дребезжит ровно на вставке
   и извлечении. Тот же принцип, что у кнопки PC13 (src/bsp_button.c), но
   выдержка своя: 20 мс названа Docs, 30 мс кнопки здесь нормативом не
   является. */
#define CARD_DETECT_DEBOUNCE_MS 20u

/* Пост-монтировочная проверка кластера (Docs/03 §2.1, Docs/06 §2 п.2):
   fs.csize — размер кластера в СЕКТОРАХ (lib/FatFs/ff.h:93), минимум 8 =
   4096 Б. Меньше — один f_write(buf, 4096) молча режется FatFs на несколько
   disk_write (lib/FatFs/ff.c:3672-3677) и каждая часть получает собственный
   бюджет CMD13 (Docs/03 §2.4). Провал — код 2 (Docs/06 §3). */
#define FS_MIN_CLUSTER_SECTORS 8u

/* --- мониторинг питания (этап M2.2, Docs/06 §2 п.3, §2.1, §3 код 3) ---
   BOOT: VREFINT-замер обязан показать >= 3.00 В и компаратор PVD (2.9 В) не
   должен быть активен; иначе код 3. Порог 3000 мВ — предупредительный
   (VREFINT), 2900 мВ — аварийный (PVD, PWR_PVDLEVEL_6): оба зафиксированы в
   include/bsp_power.h (BSP_POWER_VDD_OK_MV / BSP_POWER_PVD_TRIP_MV).
   RECORDING: опрос VREFINT не чаще 1 раза в секунду (Docs/06 §2.1 — «не чаще
   1 раза в секунду», polling без DMA, Docs/03 §1). Один замер стоит ~5 мкс
   АЦП + конечный таймаут 10 мс (bsp_power.c), в бюджет блока (Docs/03 §2.4)
   не вмешивается. */
#define VDD_POLL_PERIOD_MS 1000u

/* Антифлуд строки [RUN] WARN: VDD = ... mV (Docs/06 §3, строка кода 3):
   печатается на вход в просадку и далее не чаще одного раза в
   VDD_WARN_PERIOD_MS, пока просадка держится. В RECORDING выбрана семантика:
   просадка в середине сессии не останавливает
   запись — признак остаётся битом VDD_LOW в заголовке (Docs/04 §3.1) и
   строкой в UART */
#define VDD_WARN_PERIOD_MS 5000u

/* Именование файла сессии (Docs/04 §1.1, решение владельца): каждая сессия =
   НОВЫЙ файл LOG_%04u.BIN (8.3, _USE_LFN = 0 в ffconf.h). Первое свободное
   имя обязано находиться ОДНИМ проходом корневого каталога
   (f_opendir + f_readdir) и открыться FA_CREATE_NEW | FA_WRITE.
   Перебор 9999 вызовов f_stat запрещён (Docs/04 §1.1: каждый f_stat заново
   сканирует корень — миллионы обращений к диску), FA_CREATE_ALWAYS запрещён
   (truncate уже существующего лога, lib/FatFs/ff.c:3363). Свободных имён нет
   (LOG_9999.BIN занят) — сессия не начинается, в UART строка NO_NAME,
   отдельного LED-кода нет (Docs/06 §3.2). */
#define LOG_NAME_PREFIX_LEN 4u  /* длина "LOG_" */
#define LOG_NAME_DIGITS 4u      /* LOG_%04u.BIN */
#define LOG_NAME_MIN_INDEX 1u
#define LOG_NAME_MAX_INDEX 9999u
#define LOG_NAME_BUFFER_SIZE 13u /* "LOG_" + 4 цифры + ".BIN" + '\0' */

/* f_sync раз в 64 блока (Docs/05 §2.2: норматив интервала 10..25 с; при полной
   скорости 1600 Гц 64 блока = 27.2 с — порог выбран владельцем; после обрыва
   питания по имени файла доступны блоки до последнего f_sync). f_sync на каждом
   блоке запрещён задачей: он убивает скорость записи */
#define RUN_SYNC_BLOCKS_STEP 64u

/* Период UART-отчёта "[RUN] Blocks written" в цикле потребителя (задача D1.3:
   каждые 100 блоков; при полной скорости 1600 Гц = 100 * 425 мс ~ 42.5 с,
   Docs/04 §1.3). Независим от RUN_SYNC_BLOCKS_STEP: отчёт дешевле сброса FAT */
#define RUN_LOG_BLOCKS_STEP 100u

/* Сколько раз подряд остановка (stop_recording) обязан переписать блок, который
   карта не принимает, прежде чем признать это и закрыть файл. Лестница ошибок
   записи Docs/03 §2.6 собирается на этапе D1.4; без неё бесконечный retry в
   пути «кнопка нажата» означал бы, что прибор зависает на остановке вместо
   STOPPED, а молча бросить незаписанный блок нельзя (запрет тихих потерь). */
#define STOP_DRAIN_MAX_RETRIES 3u

/* --- лестница ошибок записи (Docs/03 §2.5, §2.6, этап D1.4) ---
   L0 (3 попытки одной блочной записи с abort_recover) живёт внутри disk_write:
   это уровень, который не трогает состояние FatFs. L1 (f_sync + f_close ->
   f_mount(NULL) -> bsp_sdio_reinit() -> f_mount -> f_open(FA_OPEN_EXISTING) +
   f_lseek на конец) исполняет потребитель: изнутри живой операции FatFs ему
   нельзя (Docs/03 §2.6 п.6). */
/* L1 повторяется не более 2 раз (Docs/03 §2.6 п.4); после этого — остановка
   записи и код 4 (Docs/03 §2.6 п.5, Docs/06 §3) */
#define L1_MAX_RECOVERIES 2u

/* Порог зависания записи, мс (Docs/05 §2.3, Docs/06 §3.1). Порядок
   наблюдаемости обязан быть таким: 4000 мс (печать причины + код 4) < 5120 мс
   (наихудший IWDG при быстром LSI) < 6375 мс (ёмкость кольца = потеря данных).
   Порог выбран из разброса IWDG, а не из ёмкости кольца. */
#define WRITE_HANG_TIMEOUT_MS 4000u

/* Бюджет обслуживания одного блока (Docs/03 §2.4): средняя стоимость
   (CMD13-ожидание + CRC32 + амортизация f_sync) обязана быть <= 400 мс, а
   превышение 425 мс — темпа производителя при 1600 Гц (Docs/04 §1.3) —
   считается ошибкой задержки и печатается в UART */
#define BLOCK_SERVICE_WARN_MS 425u

/* --- контейнер VLOG (M2 / D1.5, Docs/04 §2) ---
   Заголовок файла: 64 байта полезной структуры + нули до конца 4096 Б.
   Смещения полей — строго таблица Docs/04 §2. Все многобайтовые поля —
   little-endian (Docs/04 §1.2), поэтому пишем байтами: в заголовке есть
   нечётные смещения (0x0C u2, 0x0E u2, 0x14 u4), access-ширина не спасает. */
#define VLOG_FILE_HEADER_SIZE 4096u /* Docs/04 §1.2: блок данных стартует с 0x1000 */
#define VLOG_MAGIC_OFF 0x00u           /* char[4] "VLOG" */
#define VLOG_VERSION_OFF 0x04u       /* u16 = 1 */
#define VLOG_HEADER_SIZE_OFF 0x06u   /* u16 = 4096 */
#define VLOG_SAMPLE_RATE_OFF 0x08u   /* u32 = 1600 */
#define VLOG_FS_G_OFF 0x0Cu          /* u16 = 16 (диапазон в g) */
#define VLOG_LSB_PER_G_OFF 0x0Eu     /* u16 = 2048 (находка A17, точный масштаб) */
#define VLOG_ACC_CONF_OFF 0x10u      /* u8 = 0x1C (1600 Гц, OSR2) */
#define VLOG_ACC_RANGE_OFF 0x11u     /* u8 = 0x0C (+/-16 g) */
#define VLOG_FIFO_CFG0_OFF 0x12u     /* u8 = 0x0E (порог 56 Б = 8 фреймов) */
#define VLOG_FIFO_CFG1_OFF 0x13u     /* u8 = 0x50 (Accel + Header mode) */
#define VLOG_BLOCK_SIZE_OFF 0x14u    /* u32 = 4096 */
#define VLOG_SAMPLES_PER_BLOCK_OFF 0x18u /* u32 = 680 */
#define VLOG_SENSOR_CHIP_ID_OFF 0x1Cu    /* u8 = 0xD1 (единственный источник, A18) */
#define VLOG_HDR_CRC_OFF 0x3Cu       /* u32: CRC32 от байт 0x00..0x3B */
#define VLOG_HDR_CRC_COVER 0x3Cu     /* длина покрытия hdr_crc32 */

/* --- reserved2[0..4] занят полезными полями (этап M3, Docs/04 §2) ---
   0x20..0x23 — measured_odr_mhz (u32, МИЛЛИгерц): фактический ODR датчика,
   измеренный на BOOT по TIM2 (1 МГц от HSE 8 МГц, Docs/01 §3). 1600000 =
   1600.000 Гц. 0 = не измерено — это же значение стоит во всех файлах,
   записанных до этапа, поэтому version остаётся 1 и старые файлы читаются
   без изменений (Docs/04 §2 «not measured»).
   0x24 — reset_cause_last (u8): маска причин последнего сброса из RCC->CSR
   (Docs/06 §4). Оба поля обязаны быть записаны ДО расчёта hdr_crc32, потому
   что входят в покрытие 0x00..0x3B. */
#define VLOG_MEASURED_ODR_MHZ_OFF 0x20u /* u32 LE: миллигерц (Docs/04 §2) */
#define VLOG_RESET_CAUSE_OFF 0x24u      /* u8: маска RCC->CSR (Docs/04 §2) */

/* Маска причины сброса: биты выбраны по порядку флагов RCC->CSR (RM0090:
   BOR 25, PIN 26, POR 27, SFT 28, IWDG 29, WWDG 30) и зафиксированы в
   Docs/04 §2. 0 — флагов нет (либо файлы этапа до M3). */
#define RST_CAUSE_IWDG 0x01u /* RCC_CSR_IWDGRSTF — сброс независимым watchdog */
#define RST_CAUSE_WWDG 0x02u /* RCC_CSR_WWDGRSTF — окно watchdog */
#define RST_CAUSE_SFTR 0x04u /* RCC_CSR_SFTRSTF  — программный сброс */
#define RST_CAUSE_PIN  0x08u /* RCC_CSR_PINRSTF  — сброс по пину NRST */
#define RST_CAUSE_POR  0x10u /* RCC_CSR_PORRSTF  — включение питания */
#define RST_CAUSE_BOR  0x20u /* RCC_CSR_BORRSTF  — провал бор-детектора */

/* Значения полей формата берутся из профиля include/config.h (Docs/02 §3,
   этап M2.1): заголовок файла обязан описывать ровно тот профиль, которым
   реально работает датчик, поэтому ACC_CONF / ACC_RANGE / FIFO_CONFIG_*
   правятся ОДНИМ местом — в config.h. Производные числа ниже обязаны
   соответствовать этим регистрам (1600 Гц <-> acc_odr = 1100, +/-16 g <->
   2048 LSB/g, Docs/02 §3) и меняются вместе с профилем; расхождение видит
   парсер Docs/04 §4 на ПК. */
#define VLOG_SAMPLE_RATE_HZ 1600u
#define VLOG_FS_G 16u
#define VLOG_LSB_PER_G 2048u
#define VLOG_ACC_CONF BMI160_ACC_CONF_VALUE
#define VLOG_ACC_RANGE BMI160_ACC_RANGE_VALUE
#define VLOG_FIFO_CONFIG_0 BMI160_FIFO_CONFIG_0_VALUE
#define VLOG_FIFO_CONFIG_1 BMI160_FIFO_CONFIG_1_VALUE
#define VLOG_SENSOR_CHIP_ID BMI160_CHIP_ID

/* --- заголовок блока (M2, Docs/04 §3; флаги и sample_index — D1.2b) --- */
#define VLOG_BLOCK_SEQ_OFF 0x00u        /* u32: 0, 1, 2, ... */
#define VLOG_SAMPLE_INDEX_OFF 0x04u     /* u32: НЕ пишет consumer — публикует
                                           кольцо (ring_publish_slot, D1.2b):
                                           снимок сетки ODR слота на момент
                                           публикации (Docs/04 §3, A19) */
#define VLOG_SAMPLE_COUNT_OFF 0x08u     /* u16: 680 для целых блоков */
#define VLOG_FLAGS_OFF 0x0Au            /* u8: биты 3..0, резерв 7..4 обязан быть 0 */
#define VLOG_FLAG_OVERFLOW 0x01u        /* бит 0: кольцо (ring_note_dropped_block),
                                           flag уже лежит в слоте (Docs/04 §3.1, D1.2b) */
#define VLOG_FLAG_SENSOR_OVR 0x02u      /* бит 1: захват (fifo>=1015 / 0x40 / 0x80 0x00),
                                           flag уже лежит в слоте (Docs/04 §3.1, D1.2b) */
#define VLOG_FLAG_PARTIAL 0x04u         /* бит 2: неполный последний блок (§3.1, seal) */
#define VLOG_FLAG_VDD_LOW 0x08u         /* бит 3: питание просело (VREFINT < 3.00 В либо
                                            PVD 2.9 В), Docs/04 §3.1 / Docs/06 §2.1. Выставляет
                                            главный цикл на этапе M2.2: g_vdd_low_active
                                            (1 Гц-опрос VREFINT + латч/живой PVD) дописывает
                                            бит в flags штампуемого блока */
#define VLOG_TEMP_I8_OFF 0x0Bu          /* i8: температура датчика в °C, точность ±1 °C */
#define VLOG_BLOCK_CRC_OFF 0x0Cu        /* u32: CRC32 от байт 0x10..0xFFF (§3.2) */
#define VLOG_PAYLOAD_SIZE (RING_BLOCK_SIZE - RING_HEADER_SIZE) /* 4080 Б */

/* temp_i8 = g_last_temp_i8 (Docs/02 §5,Docs/04 §3, этап D1.2b): производитель
   читает датчик в тихом окне (bsp_capture_service_temperature_isr ->
   drv_bmi160_read_temp_i8_isr), consumer только забирает значение.
   Заглушка VLOG_TEMP_I8_DUMMY = 23 удалена. */

/* Кто выставляет биты flags (Docs/04 §3.1, связка закрыта на D1.2b):
     бит 0 OVERFLOW  — кольцо: ring_note_dropped_block() помечает СЛЕДУЮЩИЙ
                        публикуемый слот; consumer забирает через
                        ring_pending_flags() и гасит после подтверждения записи;
     бит 1 SENSOR_OVR — захват: bsp_capture (fifo >= 1015, skip-кадр 0x40,
                        маркер 0x80 0x00, сбой FIFO_LENGTH) помечает ТЕКУЩИЙ
                        набираемый слот (ring_report_sample_loss);
     бит 2 PARTIAL   — ring_seal_partial() при штатном STOPPED (Docs/05 §1);
     бит 3 VDD_LOW   — монитор питания (Docs/06 §2.1, этап M2.2): главный цикл
                         раз в VDD_POLL_PERIOD_MS замеряет VREFINT и смотрит
                         PVD (липкий латч PVD_IRQn + живой PWR_CSR_PVDO);
                         g_vdd_low_active дописывает бит в flags текущего
                         штампуемого блока (write_ring_block ->
                         stamp_block_header). Латч PVD гасится только стартом
                         сессии, поэтому флаг относится к сессии (Docs/04 §3.1).
     Каждый из выставленных битов обязан попасть в заголовок, а не молчать
     (rules/03-discipline «No silent failures»).
     Все выставленные биты сессии дополнительно собираются ИЛИ-маской
     g_session_flags и печатаются в сводке [STOP] (Docs/06 §4, этап M2.1). */

/* Настольный test_block[4096] (запись TEST.BIN) УДАЛЁН на этапе D1.6:
   тестового файла в прошивке больше нет, настольная проверка пути записи
   делается реальным файлом сессии (Docs/06 §1.1, Docs/04 §1.1). Это же
   освободило 4096 Б .d1ram (Docs/01 §5.1). */

/* Буфер заголовка файла VLOG (Docs/04 §2): заполняется и отдаётся в f_write
   ОДИН раз сразу после f_open, поэтому в DMA не участвует сам — но f_write
   идёт через disk_write -> HAL_SD_WriteBlocks_DMA, и проверка адреса в
   lib/FatFs/diskio.c требует D1 SRAM + aligned(4) (Docs/01 §5). */
static uint8_t log_file_header[VLOG_FILE_HEADER_SIZE] __attribute__((section(".d1ram"), aligned(4)));

/* Фактический ODR датчика, миллигерц (этап M3, Docs/04 §2 0x20..0x23):
   измеряется один раз на BOOT (boot_measure_odr_mhz()) и кладётся в заголовок
   до расчёта hdr_crc32. 0 — не измерено (таймаут окна либо неправдоподобный
   результат); старые файлы имеют там 0 и читаются как прежде. Не DMA-контекст:
   обычная .bss (Docs/01 §5). */
static uint32_t g_measured_odr_mhz;

/* Причина последнего сброса, маска RST_CAUSE_* (этап M3, Docs/04 §2 0x24,
   Docs/06 §4): снимается с RCC->CSR одним из первых действий BOOT и гасится
   RMVF, чтобы следующий сбой наблюдался заново. Не DMA-контекст: .bss. */
static uint8_t g_reset_cause_mask;

/* Контекст тома FatFs: FATFS и FIL содержат по секторному буферу 512 Б и
   участвуют в DMA-путях чтения/записи (fs.win при f_mount/FAT, session_file.buf
   при доменных и недостроенных секторах), поэтому Docs/01 §5 требует их в
   D1 SRAM ЯВНО. FIL переименован из test_file в session_file на этапе D1.6:
   настольного TEST.BIN больше нет, и этот FIL держит только файл сессии
     LOG_%04u.BIN. .d1ram вместо прежнего простого static в .bss: физически они
     и так стояли в D1 (nm по firmware.elf этой сборки: fs @0x2001102C,
     session_file @0x20010DFC, ring_buf @0x20000DFC; spi_rx_buf с D1.2a
     перенесён в модуль захвата как g_spi_rx_buf, log_file_header @0x2001135C —
     Docs/reference/mem_report.txt), но теперь их
    размещение покрывается ASSERT линковщика (ld:207-208 ловят выход за D1 на
    сборке, а не _RES_PARERR в рантайме) и обнулением стартовым циклом
    _sbss.._ebss (_ebss = _ed1ram, тот же растянутый диапазон). */

static FATFS fs __attribute__((section(".d1ram"), aligned(4)));
static FIL session_file __attribute__((section(".d1ram"), aligned(4)));

/* Карта занятых имён LOG_%04u.BIN: по одному биту на индекс 1..9999 ->
   10000 бит = 1250 байт .bss (D1 SRAM). Заполняется ОДНИМ проходом каталога
   внутри open_next_log_file() (Docs/04 §1.1) и в DMA не участвует, поэтому
   остаётся обычным static в .bss (в .d1ram кладывать нечего). */
static uint8_t g_log_name_used[(LOG_NAME_MAX_INDEX + 1u + 7u) / 8u];

/* Счётчики цикла потребителя (D1.3, Docs/05 §2.2):
   g_blocks_written — целых блоков, подтверждённо записанных на карту; задаёт
   период f_sync (RUN_SYNC_BLOCKS_STEP) и период UART-отчёта
   (RUN_LOG_BLOCKS_STEP), а после обрыва питания по нему видно, сколько блоков
   реально лежит в файле.
   g_write_errors — сбоев f_write (повтор без сдвига tail); печатается только
   на изменение счётчика, как и [RUN] ERR захвата (antiflood).
   Оба — не DMA-контекст: обычная .bss, не .d1ram (Docs/01 §5) */
static uint32_t g_blocks_written;
static uint32_t g_write_errors;

/* Последний код FatFs сбойной записи (антифлуд UART): сравнение «изменился ли
   код» живёт в write_ring_block(), которую вызывают и рабочий цикл RECORDING,
   и остановка сессии, — поэтому счётчик файл-области, не локальный static. */
static FRESULT g_last_write_fr;

/* Сколько раз L1 уже выполнен в ТЕКУЩЕЙ сессии (Docs/03 §2.6 п.4: не более
   L1_MAX_RECOVERIES). Обнуляется при старте сессии: счётчик относится к
   файлу/сессии, а не к времени жизни прошивки. */
static uint32_t g_l1_recoveries;

/* ИТОГОВАЯ ИЛИ-МАСКА флагов заголовков блоков ТЕКУЩЕЙ сессии (Docs/06 §4,
   этап M2.1): бит 0 OVERFLOW, бит 1 SENSOR_OVR, бит 2 PARTIAL, бит 3 VDD_LOW
   (M2.2). Сбрасывается в start_recording() и пополняется в stamp_block_header(),
   т.е. флаг виден в сводке [STOP] ровно тогда, когда он реально был поставлен
   в заголовок блока. Не DMA-контекст: обычная .bss (Docs/01 §5). */
static uint8_t g_session_flags;

/* Признак «питание просело» ТЕКУЩЕГО момента (этап M2.2, Docs/06 §2.1,
   Docs/04 §3.1 бит 3): true, если последний 1-секундный замер VREFINT дал
   < 3.00 В, либо компаратор PVD жив (PWR_CSR_PVDO), либо в этой сессии уже
   был фронт PVD (липкий латч bsp_power.c). Пишется только главным циклом,
   читается write_ring_block() и печатается в сводке [STOP] через
   g_session_flags. Сбрасывается в start_recording() (флаг относится к сессии).
   Не DMA-контекст: обычная .bss (Docs/01 §5). */
static bool g_vdd_low_active;

/* Время обслуживания блоков (Docs/03 §2.4): пик и сумма в мс. Это же закрывает
   открытый пункт приёмки M1 — «замерного лога пауз CMD13 в репозитории нет»
   (Docs/05 §3 п.2): измеренное значение печатается в периодическом отчёте
   [RUN] и в итоговой строке [STOP]. Сумма в uint32 мс: даже 124 часа записи
   (потолок FAT32 при 1e6 блоков) дают ~4.3e8 мс — влезает с запасом. */
static uint32_t g_service_max_ms;
static uint32_t g_service_total_ms;
/* Служебный признак «WARN о превышении 425 мс уже напечатан» (антифлуд: одна
   строка на сессию, остальное видно по max в отчётах) */
static bool g_service_warn_shown;

/* Имя файла текущей сессии (Docs/04 §1.1). Нужна строка при переходе в
   STOPPED: Docs/06 §4 требует печатать имя созданного файла и причину
   остановки. Пустая строка («\0») — сессии нет. */
static char g_log_name[LOG_NAME_BUFFER_SIZE];

/* Текущее состояние машины (Docs/05 §1). Файл-область, потому что его читают
   ветки главного цикла и пишет обработчик нажатия кнопки. */
static app_state_t g_state;

/* Текущий уровень PB2 (true — горит) и дедлайн, когда вспышка обязана
   погаснуть. HAL_GPIO_ReadPin на выход использовать не хочется: состояние
   LED держим явно. HAL_GetTick() за 49.7 суток (32 бит) не переносится:
   сессия длится 1..2 часа (Docs/04 §1.3), wrap не обрабатывается. */
static bool g_led_on;
static uint32_t g_led_off_ms;
/* Момент начала последней IDLE-вспышки: период 2.5 с (Docs/06 §1) */
static uint32_t g_idle_blink_ms;

/* --- живой опрос Card Detect PA8 (Docs/05 §1, Docs/06 §3 код 2, этап D1.6) ---
   Модель состояний та же, что у кнопки PC13 (src/bsp_button.c): сырой уровень
   пина читается каждым проходом главного цикла; как только уровень держится
   CARD_DETECT_DEBOUNCE_MS без изменения, он становится устойчивым, и смена
   устойчивого уровня — одно событие (карта вынута / карта вставлена).
   Прерываний и HAL_Delay здесь нет: опрос не имеет права удлинить проход
   цикла или потерять фронты INT1/DMA. */
typedef enum {
    CARD_EVT_NONE,     /* устойчивое состояние не менялось */
    CARD_EVT_REMOVED,  /* PA8 подтверждён LOW >= 20 мс: карта вынута */
    CARD_EVT_INSERTED  /* PA8 подтверждён HIGH >= 20 мс: карта вставлена */
} card_event_t;

static bool g_card_present;     /* устойчивое (дебаунсированное) состояние */
static bool g_card_raw;         /* последний прочитанный уровень PA8 */
static uint32_t g_card_change_ms; /* момент, когда сырой уровень в последний раз изменился */

/* Приёмный буфер DMA-вычитки FIFO_DATA перенесён в модуль захвата
   (g_spi_rx_buf, src/bsp_capture.c): с D1.2a производитель живёт в
   прерываниях и не принимает буфер от main (Docs/01 §5.1, Docs/05 §2.1). */

/* TIM2 — страховочный опрос датчика каждые 10 мс (Docs/01 §3, Docs/02 §4):
   потерянный фронт INT1 не должен останавливать захват; с D1.2a тот же TIM2
   держит watchdog зависшей транзакции (src/stm32f4xx_it.c). */
#define TIM2_PSC_VALUE 83u   /* Docs/01 §3: APB1 timer clock 84 MHz / (83+1) = 1 MHz */
#define TIM2_ARR_VALUE 9999u /* 10000 ticks = 10 мс (Docs/01 §3 'прерывание/флаг каждые 10 мс', Docs/02 §4 страховка) */
#define TIM2_PREEMPT_PRIORITY 6u /* тот же уровень, что EXTI INT1: страховка не затыкает датчик */


/* Границы секции .ccmram из scripts/STM32F405RGT6_CCM.ld. Секция NOLOAD:
   startup_stm32f405xx.S обнуляет только _sbss.._ebss в D1 SRAM и до CCM
   не доходит, поэтому CCM обнуляем явно (Docs/01 §5). */
extern uint32_t _sccmram;
extern uint32_t _eccmram;

/**
 * Код ошибки N вспышками (Docs/06_error.md §3): N вспышек по 200 мс, затем
 * пауза до конца цикла в 3 с. Бесконечно, пока питание не перезапустили.
 *   1 — нет ответа от акселерометра (Docs/06 §3)
 *   2 — проблема с SD-картой: на BOOT — PA8 == LOW, SDIO не инициализирован,
 *       f_mount с ошибкой либо fs.csize < 8 (Docs/06 §2 п.2, §3); в середине
 *       RECORDING — карта вынута (PA8 == LOW, антидребезг 20 мс) после
 *       ring_seal_partial() + f_sync + f_close (Docs/05 §1, этап D1.6)
 *   3 — низкое питание на BOOT (Docs/06 §2 п.3, §2.1, этап M2.2): VREFINT
 *       показал VDD < 3.00 В, замер/инициализация АЦП сорвались либо жив
 *       PWR_CSR_PVDO (аппаратный PVD 2.9 В). В RECORDING просадка — бит
 *       VDD_LOW в заголовках блоков + [RUN] WARN, не мигание (Docs/04 §3.1)
 *   4 — сбой записи во время работы: f_write / f_sync / f_close (Docs/06 §3)
 */
static void fault_blink_code(uint32_t flash_count)
{
    uint32_t rest;

    while (1) {
        /* Каждая итерация начинается с кормления: watchdog запущен (IWDG
           включается до инициализации карты) или ещё не запущен (feed
           безвреден) — цикл обязан мигать вечно по Docs/06 §3, а не уходить
           в reset. */
        bsp_iwdg_feed();

        for (uint32_t i = 0u; i < flash_count; i++) {
            HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);
            HAL_Delay(ERROR_FLASH_ON_MS);
            HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);
            HAL_Delay(ERROR_FLASH_OFF_MS);
        }

        bsp_iwdg_feed();

        /* Длинная пауза до конца цикла дробится чанками: ни один интервал
           без кормления не превышает IWDG_BLINK_CHUNK_MS (см. define выше). */
        rest = ERROR_CYCLE_MS - (flash_count * (ERROR_FLASH_ON_MS + ERROR_FLASH_OFF_MS));
        while (rest > 0u) {
            uint32_t chunk = (rest > IWDG_BLINK_CHUNK_MS) ? IWDG_BLINK_CHUNK_MS : rest;

            HAL_Delay(chunk);
            rest -= chunk;
            bsp_iwdg_feed();
        }
    }
}

static void fault_blink_code1(void)
{
    fault_blink_code(1u);
}

static void fault_blink_code2(void)
{
    /* Docs/06 §3: карты нет (PA8 == LOW), SDIO не поднялся, не FAT32,
       fs.csize < 8 — либо карта вынута в середине RECORDING (Docs/05 §1) */
    fault_blink_code(2u);
}

/**
 * HSE 8 МГц -> SYSCLK 84 МГц (PLL M=8, N=336, P=4, Q=7), AHB 84, APB1 42,
 * APB2 84 (SPI1), PLL48CK 48 МГц (будущий SDIO). Динамическое переключение
 * частоты запрещено — сбивается тактирование SDIO.
 */
static void system_clock_84mhz_hse(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState = RCC_HSE_ON;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM = 8;
    osc.PLL.PLLN = 336;
    osc.PLL.PLLP = RCC_PLLP_DIV4;
    osc.PLL.PLLQ = 7;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        fault_blink_code1();
    }

    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 |
                    RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV2; /* APB1 = 42 МГц, но вход таймеров APB1
                                           удвоен: TIM2 считается от 84 МГц
                                           (Docs/01 §3, находка B12) */
    clk.APB2CLKDivider = RCC_HCLK_DIV1; /* 84 МГц: SPI1 = 84 / 16 = 5.25 МГц */
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) != HAL_OK) {
        fault_blink_code1();
    }
}

static void led_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    gpio.Pin = LED_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LED_PORT, &gpio);
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);
}

/**
 * Обнулить CCM (0x10000000): секция .ccmram объявлена NOLOAD и лежит вне
 * диапазана обнуления startup (_sbss.._ebss — только D1 SRAM). Любое
 * состояние в CCM обязано стартовать с нуля, а не с мусора после POR.
 * Сейчас в .ccmram ничего не размещено (диапазон пуст), функция работает
 * и на последующих этапах (таблица CRC32, состояние FIFO).
 */
static void bsp_meminit(void)
{
    uint32_t *ccm = &_sccmram;

    while (ccm < &_eccmram) {
        *ccm++ = 0u;
    }
}

/* fill_test_block() и тестовый паттерн 0xAA/сквозной счётчик УДАЛЕНЫ вместе
   с TEST.BIN (этап D1.6): контроль пути записи делает файл сессии, его
   блоки проверяются crc32_payload (Docs/04 §3.2) и PC-скриптом (Docs/04 §4) */

/* --- служебные функции контейнера VLOG (M2, Docs/04 §2..§3) --- */

/** Записать u16 little-endian (Docs/04 §1.2). */
static void vlog_put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)(v >> 8);
}

/** Записать u32 little-endian (Docs/04 §1.2). */
static void vlog_put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)(v >> 24);
}

/**
 * Собрать 4096-байтный заголовок файла (Docs/04 §2): 64 байта структуры +
 * нули до конца. hdr_crc32 (0x3C) = CRC32 IEEE 802.3 от байт 0x00..0x3B в
 * форме zlib.crc32: начальное значение 0xFFFFFFFF, итог XOR 0xFFFFFFFF.
 * Заголовок пишется ОДИН раз до первого блока данных (Docs/04 §1.2) и больше
 * не переписывается в течение сессии.
 */
static void build_file_header(void)
{
    for (uint32_t i = 0u; i < VLOG_FILE_HEADER_SIZE; i++) {
        log_file_header[i] = 0u;
    }

    log_file_header[VLOG_MAGIC_OFF + 0u] = 'V';
    log_file_header[VLOG_MAGIC_OFF + 1u] = 'L';
    log_file_header[VLOG_MAGIC_OFF + 2u] = 'O';
    log_file_header[VLOG_MAGIC_OFF + 3u] = 'G';

    vlog_put_u16(&log_file_header[VLOG_VERSION_OFF], 1u);
    vlog_put_u16(&log_file_header[VLOG_HEADER_SIZE_OFF], VLOG_FILE_HEADER_SIZE);
    vlog_put_u32(&log_file_header[VLOG_SAMPLE_RATE_OFF], VLOG_SAMPLE_RATE_HZ);
    vlog_put_u16(&log_file_header[VLOG_FS_G_OFF], VLOG_FS_G);
    vlog_put_u16(&log_file_header[VLOG_LSB_PER_G_OFF], VLOG_LSB_PER_G);

    log_file_header[VLOG_ACC_CONF_OFF] = VLOG_ACC_CONF;
    log_file_header[VLOG_ACC_RANGE_OFF] = VLOG_ACC_RANGE;
    log_file_header[VLOG_FIFO_CFG0_OFF] = VLOG_FIFO_CONFIG_0;
    log_file_header[VLOG_FIFO_CFG1_OFF] = VLOG_FIFO_CONFIG_1;

    vlog_put_u32(&log_file_header[VLOG_BLOCK_SIZE_OFF], RING_BLOCK_SIZE);
    vlog_put_u32(&log_file_header[VLOG_SAMPLES_PER_BLOCK_OFF], RING_SAMPLES_PER_BLOCK);

    log_file_header[VLOG_SENSOR_CHIP_ID_OFF] = VLOG_SENSOR_CHIP_ID;

    /* reserved2[0..4] (этап M3, Docs/04 §2): ОБА поля обязаны быть записаны
       ДО hdr_crc32 — они входят в покрытие 0x00..0x3B. g_measured_odr_mhz
       заполняется калибровкой BOOT (boot_measure_odr_mhz()), которая выполняется
       РАНЬШЕ этого вызова; 0 = «не измерено» (обратная совместимость). */
    vlog_put_u32(&log_file_header[VLOG_MEASURED_ODR_MHZ_OFF], g_measured_odr_mhz);
    log_file_header[VLOG_RESET_CAUSE_OFF] = g_reset_cause_mask;

    vlog_put_u32(&log_file_header[VLOG_HDR_CRC_OFF],
                 crc32_update(0xFFFFFFFFu, log_file_header, VLOG_HDR_CRC_COVER) ^ 0xFFFFFFFFu);
}

/**
  * Заполнить поля 16-байтного заголовка блока, кроме sample_index (Docs/04 §3):
  *   block_seq      — счётчик целых блоков, первый блок данных = 0;
  *   sample_index   — НЕ пишет consumer (D1.2b): кольцо публикует снимок сетки
  *                    ODR в ring_publish_slot() на момент публикации слота
  *                    (Docs/04 §3, находка A19: продвигается на 1 за принятый
  *                    сэмпл и за каждый учтённый потерянный — skip-кадр 0x40,
  *                    засчитанный хвост пакета, 680 за сброшенный блок);
  *   sample_count   — 680 для целого блока; 1..679 для PARTIAL-блока, который
  *                    опубликовал ring_seal_partial(). Значение передаётся
  *                    ЯВНО (из ring_sealed_samples()), иначе stamp затёр бы
  *                    счётчик seal'а и нарушил проверку Docs/04 §3.2 п.3;
  *   flags          — накопленные кольцом биты слота (Docs/04 §3.1, D1.2b):
  *                    бит 0 OVERFLOW и бит 1 SENSOR_OVR уже лежат в слоте
  *                    (ring_pending_flags()), бит 2 PARTIAL дописывает seal.
  *                    Consumer обязан сохранить эти биты как есть — ни один
  *                    выставленный событие flag не имеет права остаться нулём;
  *   temp_i8        — g_last_temp_i8 (Docs/02 §5,Docs/04 §3, D1.2b): значение
  *                    читает производитель в тихом окне (drv_bmi160_read_temp_i8_isr,
  *                    пересчёт с явной обработкой знака, находка A32);
  *   crc32_payload  — CRC32 от 4080 байт нагрузки 0x10..0xFFF, заголовок CRC
  *                    не покрыт (решение §3.2 — не расширять).
  * Порядок фиксирован: поля заголовка -> CRC по нагрузке -> crc32_payload.
  * Стоимость: 4080 байт ~ 0.15..0.3 мс на 84 МГц, в бюджет блока (Docs/03 §2.4)
  * входит; f_write идёт сразу после и получает слот в неизменном виде.
  */
static void stamp_block_header(uint8_t *block, uint32_t block_seq, uint16_t sample_count,
                               uint8_t flags)
{
    vlog_put_u32(&block[VLOG_BLOCK_SEQ_OFF], block_seq);
    vlog_put_u16(&block[VLOG_SAMPLE_COUNT_OFF], sample_count);
    block[VLOG_FLAGS_OFF] = flags;
    block[VLOG_TEMP_I8_OFF] = (uint8_t)g_last_temp_i8;

    /* Сводка сессии (Docs/06 §4, этап M2.1): каждый выставленный флаг заголовка
       дополнительно попадает в ИЛИ-маску сессии и будет напечатан в [STOP].
       Маска пополняется именно здесь, а не в вызывающем: единственный путь
       флагов в файл — этот штамп, значит маска не может разминуться с тем,
       что реально записано в заголовок (в т.ч. бит 3 VDD_LOW, который с M2.2
       выставляет vdd_monitor_update() через g_vdd_low_active) */
    g_session_flags |= flags;

    /* CRC считается ПОСЛЕ заполнения заголовка и только по нагрузке
       0x10..0xFFF (заголовок CRC не покрыт, Docs/04 §3.2) */
    vlog_put_u32(&block[VLOG_BLOCK_CRC_OFF],
                 crc32_update(0xFFFFFFFFu, block + RING_HEADER_SIZE, VLOG_PAYLOAD_SIZE) ^
                     0xFFFFFFFFu);
}

/**
 * Включить/погасить PB2 (Active HIGH, Docs/01 §2) и запомнить его состояние.
 * Состояние держится явно: читать IDROutput-пин сравнением с HAL-состоянием
 * неудобно, а решение «погасить по дедлайну» обязан видеть главный цикл.
 */
static void led_write(bool on)
{
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    g_led_on = on;
}

/**
 * IDLE: PB2 короткая вспышка 50 мс раз в 2.5 с (Docs/06 §1, строка IDLE).
 * Неблокирующе: один проход = одно решение, главный цикл продолжает опрашивать
 * кнопку и обслуживать захват. Ветки if/else исключают «вспышка и гашение в
 * одном проходе»: новый цикл стартует с обновлением g_idle_blink_ms.
 */
static void led_idle_update(uint32_t now)
{
    if (g_led_on) {
        if ((now - g_idle_blink_ms) >= IDLE_LED_ON_MS) {
            led_write(false);
        }
    } else if ((now - g_idle_blink_ms) >= IDLE_LED_CYCLE_MS) {
        g_idle_blink_ms = now;
        led_write(true);
    }
}

/**
 * RECORDING: PB2 покоится ВЫКЛЮЧЕН, вспыхивает RECORD_LED_FLASH_MS на каждый
 * блок, подтверждённый картой (Docs/06 §1 — вспышку ставит write_ring_block()).
 * Здесь вспышка только гасится по дедлайну.
 */
static void led_recording_update(uint32_t now)
{
    if (g_led_on && now >= g_led_off_ms) {
        led_write(false);
    }
}

/** Вспышка подтверждения блока в RECORDING (Docs/06 §1). */
static void led_record_flash(uint32_t now)
{
    led_write(true);
    g_led_off_ms = now + RECORD_LED_FLASH_MS;
}

/**
 * Базовый рисунок PB2 для входа в состояние (Docs/06 §1):
 *   STOPPED   — горит постоянно;
 *   RECORDING — погашен (вспышки добавляет write_ring_block);
 *   IDLE      — погашен, фаза вспышки выставлена так, что первая вспышка
 *               происходит сразу при входе в состояние.
 */
static void led_apply_state(app_state_t state, uint32_t now)
{
    if (state == STATE_STOPPED) {
        led_write(true);
        return;
    }

    led_write(false);
    /* Разница беззнаковая и перенос не важна: (now - (now - CYCLE)) == CYCLE */
    g_idle_blink_ms = (state == STATE_IDLE) ? (now - IDLE_LED_CYCLE_MS) : now;
}

/**
 * Рисунок BOOT «идёт самодиагностика» (Docs/06 §1 строка BOOT, Docs/05 §1
 * находка A21): PB2 100 мс горит / 200 мс пауза. Вызывается на каждом шаге
 * самодиагностики. BOOT блокирующий по природе и этим ничего не нарушает:
 * данных и бюджетов реального цикла записи в этот момент ещё нет. Кормление
 * IWDG стоит с обеих сторон паузы: после bsp_iwdg_init() ни один интервал без
 * feed() не превышает 200 мс, до bsp_iwdg_init() feed() безвреден
 * (src/bsp_iwdg.c). Других вспышек BOOT нет: успех — только строка в UART1
 * (Docs/06 §1.1, §4).
 */
static void boot_led_pulse(void)
{
    led_write(true);
    HAL_Delay(BOOT_LED_ON_MS);
    bsp_iwdg_feed();
    led_write(false);
    HAL_Delay(BOOT_LED_OFF_MS);
    bsp_iwdg_feed();
}

/**
 * Живой опрос Card Detect PA8 (Docs/01 §2 «Card Detect», Active HIGH =
 * вставлена; Docs/05 §1, Docs/06 §3 код 2, этап D1.6). Модель состояний —
 * как у кнопки PC13 (src/bsp_button.c):
 *   сырой уровень пина читается каждым проходом главного цикла;
 *   смена сырого уровня перезапускает отсчёт выдержки (дребезг);
 *   уровень становится устойчивым, когда не менялся CARD_DETECT_DEBOUNCE_MS
 *   (20 мс по Docs);
 *   смена УСТОЙЧИВОГО состояния отдаётся вызывающему ОДНИМ событием, чтобы
 *   главный цикл не останавливал сессию и не печатал по каждому дребезгу
 *   концевого выключателя слота.
 * Здесь нет HAL_Delay и прерываний: проход главного цикла не имеет права
 * удлинять бюджет обслуживания блока (Docs/03 §2.4) или терять флаги
 * INT1/DMA. Сам пин (INPUT + PULLUP) настраивает bsp_sdio.c, и его настройка
 * переживает bsp_sdio_reinit().
 */
static card_event_t card_detect_update(uint32_t now)
{
    bool raw = bsp_sdio_card_present();
    card_event_t event = CARD_EVT_NONE;

    if (raw != g_card_raw) {
        g_card_raw = raw;
        g_card_change_ms = now;
    } else if (raw != g_card_present && (now - g_card_change_ms) >= CARD_DETECT_DEBOUNCE_MS) {
        g_card_present = raw;
        event = raw ? CARD_EVT_INSERTED : CARD_EVT_REMOVED;
    }

    return event;
}

/**
 * Относится ли короткое имя из каталога к схеме LOG_%04u.BIN (Docs/04 §1.1)
 * и какой номер оно занимает. _USE_LFN = 0, поэтому FILINFO.fname — всегда
 * 8.3-форма в верхнем регистре. Имена вида "LOG_000~1.BIN" (хвост для имени,
 * не влезшего в 8.3) в счёт не идут: мы создаём строго "LOG_%04u.BIN", и
 * занятость проверяется по той же форме.
 * true — имя занято, *index_out = 1..9999.
 */
static bool log_name_is_taken(const char *fname, uint16_t *index_out)
{
    uint16_t value = 0u;
    uint16_t i;

    if (fname[0] != 'L' || fname[1] != 'O' || fname[2] != 'G' || fname[3] != '_') {
        return false;
    }

    for (i = 0u; i < LOG_NAME_DIGITS; i++) {
        char c = fname[LOG_NAME_PREFIX_LEN + i];

        if (c < '0' || c > '9') {
            return false;
        }
        value = (uint16_t)(value * 10u + (uint16_t)(c - '0'));
    }

    if (fname[LOG_NAME_PREFIX_LEN + LOG_NAME_DIGITS] != '.') {
        return false;
    }
    if (fname[LOG_NAME_PREFIX_LEN + LOG_NAME_DIGITS + 1u] != 'B' ||
        fname[LOG_NAME_PREFIX_LEN + LOG_NAME_DIGITS + 2u] != 'I' ||
        fname[LOG_NAME_PREFIX_LEN + LOG_NAME_DIGITS + 3u] != 'N' ||
        fname[LOG_NAME_PREFIX_LEN + LOG_NAME_DIGITS + 4u] != 0) {
        return false;
    }

    if (value < LOG_NAME_MIN_INDEX || value > LOG_NAME_MAX_INDEX) {
        return false;
    }

    *index_out = value;

    return true;
}

/**
 * Открыть файл следующей сессии (Docs/04 §1.1, решение владельца).
 *
 * Первое свободное имя находится ОДНИМ проходом корневого каталога
 * (f_opendir + f_readdir): из занятых LOG_%04u.BIN выбирается минимальный
 * свободный номер, имя собирается вручную (f_open без LFN, _USE_LFN = 0) и
 * открывается FA_CREATE_NEW | FA_WRITE.
 *   - перебор 9999 вызовов f_stat запрещён Docs/04 §1.1 (каждый f_stat заново
 *     сканирует корень: ~625 секторных disk_read на поиск, минуты в BOOT);
 *   - FA_CREATE_ALWAYS запрещён (truncate существующего лога, ff.c:3363);
 *   - f_lseek к концу файла здесь НЕ нужен: файл новый. Он понадобится только
 *     в переоткрытии после L1 (Docs/03 §2.6 шаг 4: FA_OPEN_EXISTING | FA_WRITE
 *     + f_lseek(&fil, fil.obj.objsize)) — это часть лестницы потребителя.
 * Возврат: FR_OK — файл создан, name_out заполнен; FR_NO_FILE — свободных
 * имён нет (все LOG_0001..LOG_9999 заняты) -> NO_NAME, сессия не начинается;
 * иной код — сбой FatFs/каталога (Docs/06 §3 код 2 на этапе BOOT).
 */
static FRESULT open_next_log_file(FIL *fil, char *name_out)
{
    DIR dir;
    FILINFO fno;
    FRESULT fr;
    uint16_t index;
    uint16_t free_index = 0u; /* 0 — не найден; рабочие индексы 1..9999 */

    for (index = 0u; index < (uint16_t)sizeof(g_log_name_used); index++) {
        g_log_name_used[index] = 0u;
    }

    fr = f_opendir(&dir, "");
    if (fr != FR_OK) {
        return fr;
    }

    for (;;) {
        bsp_iwdg_feed(); /* проход каталога — ожидание карты (Docs/05 §2.3) */

        fr = f_readdir(&dir, &fno);
        if (fr != FR_OK) {
            (void)f_closedir(&dir);
            return fr;
        }
        if (fno.fname[0] == 0) {
            break; /* конец каталога */
        }
        if (log_name_is_taken(fno.fname, &index)) {
            g_log_name_used[index >> 3] |= (uint8_t)(1u << (index & 7u));
        }
    }

    (void)f_closedir(&dir);

    for (index = LOG_NAME_MIN_INDEX; index <= LOG_NAME_MAX_INDEX; index++) {
        if ((g_log_name_used[index >> 3] & (uint8_t)(1u << (index & 7u))) == 0u) {
            free_index = index;
            break;
        }
    }

    if (free_index == 0u) {
        return FR_NO_FILE;
    }

    name_out[0] = 'L';
    name_out[1] = 'O';
    name_out[2] = 'G';
    name_out[3] = '_';
    for (index = LOG_NAME_DIGITS; index > 0u; index--) {
        name_out[LOG_NAME_PREFIX_LEN + index - 1u] = (char)('0' + (free_index % 10u));
        free_index = (uint16_t)(free_index / 10u);
    }
    name_out[LOG_NAME_PREFIX_LEN + LOG_NAME_DIGITS] = '.';
    name_out[LOG_NAME_PREFIX_LEN + LOG_NAME_DIGITS + 1u] = 'B';
    name_out[LOG_NAME_PREFIX_LEN + LOG_NAME_DIGITS + 2u] = 'I';
    name_out[LOG_NAME_PREFIX_LEN + LOG_NAME_DIGITS + 3u] = 'N';
    name_out[LOG_NAME_BUFFER_SIZE - 1u] = '\0';

    return f_open(fil, name_out, FA_CREATE_NEW | FA_WRITE);
}

/**
 * Итог попытки записать один блок. Различать «сбой шины» и «место кончилось»
 * обязательно: иначе конец места уехал бы в лестницу L1 и закончился кодом 4
 * вместо штатного STOPPED (Docs/03 §2.5, Docs/06 §3.2).
 */
typedef enum {
    WRITE_OK,     /* FR_OK && bw == 4096 — блок подтверждён картой, tail сдвинут */
    WRITE_FAILED, /* FR_DISK_ERR и пр. — повтор/лестница L1 уровнем выше */
    WRITE_FULL    /* FR_OK при bw < btw — место на карте кончилось (Docs/03 §2.5) */
} write_result_t;

/**
 * Обновить признак просадки питания в рабочем цикле (этап M2.2,
 * Docs/06 §2.1, Docs/04 §3.1 бит 3).
 *
 * Три источника, два порога (Docs/06 §2.1):
 *   1) VREFINT (предупредительный, 3.00 В): не чаще одного замера в
 *      VDD_POLL_PERIOD_MS (1 с). Ниже порога — g_vdd_low_active = true,
 *      выше — снимается (флаг описывает момент формирования блока,
 *      Docs/04 §3.1: «любой блок, сформированный при VDD < 3.00 В»).
 *   2) живой выход компаратора PWR_CSR_PVDO (аварийный, 2.9 В): опрашивается
 *      каждым проходом цикла — это один регистр, он дешевле антидребезга
 *      карты и не имеет права удлинять бюджет блока (Docs/03 §2.4).
 *   3) липкий латч PVD_IRQn (любой пересечённый фронт 2.9 В в этой сессии):
 *      раз поднят — держит флаг до конца сессии (старта батареи ER14505M под
 *      импульсом карты может не остаться в одном 1-секундном окне).
 * Отказ замера (таймаут АЦП) состояние флага НЕ меняет, но печатается и
 * увеличивает bsp_power_error_count() — молчаливого отказа нет.
 *
 * Печать [RUN] WARN: VDD = ... mV — на вход в просадку и далее не чаще раза в
 * VDD_WARN_PERIOD_MS. Код 3 вспышками здесь НЕ включается: Docs/06 §3 даёт код 3
 * для замера при старте, а просадка в середине сессии оплачивается флагом
 * заголовка, чтобы не останавливать запись (Docs/05 §1).
 */
static void vdd_monitor_update(uint32_t now)
{
    static uint32_t last_poll_ms;
    static uint32_t last_warn_ms;
    static uint32_t last_mv;
    static uint32_t last_adc_err;
    bool was_low = g_vdd_low_active;
    bool measured;

    measured = false;

    if ((now - last_poll_ms) >= VDD_POLL_PERIOD_MS) {
        last_poll_ms = now;
        measured = bsp_power_read_vdd_mv(&last_mv);

        if (measured) {
            g_vdd_low_active = last_mv < BSP_POWER_VDD_OK_MV;
        } else {
            /* Отказ замера: прежнее значение не имеет права печататься как
               текущее — гасим снимок, чтобы [RUN] WARN шёл веткой "n/a" */
            last_mv = 0u;
        }
    }

    if (bsp_power_pvd_latched() || bsp_power_pvd_active()) {
        g_vdd_low_active = true;
    }

    if (g_vdd_low_active &&
        (!was_low || (now - last_warn_ms) >= VDD_WARN_PERIOD_MS)) {
        last_warn_ms = now;
        if (last_mv != 0u) {
            bsp_uart_printf("[RUN] WARN: VDD = %u mV (< %u mV), PVD trips = %u, PVD active = %u\r\n",
                            (unsigned int)last_mv, (unsigned int)BSP_POWER_VDD_OK_MV,
                            (unsigned int)bsp_power_pvd_count(),
                            (unsigned int)(bsp_power_pvd_active() ? 1u : 0u));
        } else {
            /* Замера ещё нет либо последний не удался: признак выставлен по PVD,
               печатается то, что реально наблюдалось (Docs/06 §3.1: обязан
               печататься наблюдаемый признак) */
            bsp_uart_printf("[RUN] WARN: VDD = n/a (adc errors = %u), PVD trips = %u, PVD active = %u\r\n",
                            (unsigned int)bsp_power_error_count(),
                            (unsigned int)bsp_power_pvd_count(),
                            (unsigned int)(bsp_power_pvd_active() ? 1u : 0u));
        }
    }

    if (!measured && (now - last_poll_ms) == 0u) {
        /* Замер предпринимался в этом проходе и не удался: молчать нельзя,
           печатается на смену счётчика ошибок АЦП (антифлуд как у [RUN] ERR
           захвата) */
        if (bsp_power_error_count() != last_adc_err) {
            last_adc_err = bsp_power_error_count();
            bsp_uart_printf("[RUN] ERR: VREFINT read failed, adc errors = %u\r\n",
                            (unsigned int)last_adc_err);
        }
    }
}

/**
 * Записать ОДИН блок из слота tail на карту (Docs/05 §2.2, находка B5).
 * Вызывается из рабочего цикла RECORDING и из stop_recording() — один и тот же
 * путь для целого и для PARTIAL-блока.
 *
 * Порядок: ring_tail_ptr() -> stamp_block_header() -> f_write РОВНО 4096 байт
 * (Docs/03 §2.3: 4096 Б = 8 секторов FatFs за один вызов = один
 * HAL_SD_WriteBlocks_DMA; слот в .d1ram + aligned(4) проходит проверку буфера
 * в lib/FatFs/diskio.c) -> только после подтверждения картой (FR_OK И
 * bw == 4096) ring_advance_tail() (Docs/05 §2.2: пока блок не принят, слот
 * обязан оставаться READY, иначе он был бы молча перезаписан производителем).
 *
 * sample_count/бит PARTIAL берутся из ring_sealed_samples(): 0 — обычный целый
 * блок (680), иначе seal опубликовал неполный блок и его счётчик обязан попасть
 * в заголовок вместо 680 (Docs/04 §3.2 п.3). Флаги OVERFLOW/SENSOR_OVR берутся
 * из кольца (ring_pending_flags(),Docs/04 §3.1, D1.2b) и гасятся только после
 * подтверждения записи (ring_clear_pending_flags): выставленный событие flag
 * не имеет права «протечь» в следующий блок или молча потеряться.
 *
 * Внутри f_write работает L0 — 3 попытки с abort_recover (Docs/03 §2.6 п.1,
 * lib/FatFs/diskio.c). Сюда возвращается FR_DISK_ERR, и лестница продолжается
 * уровнем выше (recover_session()).
 */
static write_result_t write_ring_block(void)
{
    uint8_t *block_ptr = ring_tail_ptr();
    uint32_t svc_start = HAL_GetTick();
    uint16_t sealed = ring_sealed_samples();
    uint16_t sample_count = RING_SAMPLES_PER_BLOCK;
    uint8_t flags = ring_pending_flags(); /* Docs/04 §3.1 биты 0..1 из слота (D1.2b) */
    uint32_t svc;
    UINT bw = 0u;
    FRESULT wr;

    /* Docs/04 §3.1 бит 2: слот tail — опубликованный seal'ом PARTIAL-блок */
    if (sealed != 0u) {
        sample_count = sealed;
        flags |= VLOG_FLAG_PARTIAL;
    }

    /* Docs/04 §3.1 бит 3 (этап M2.2): блок, штамбуемый при активном признаке
       просадки (VREFINT < 3.00 В, живой PWR_CSR_PVDO либо фронт PVD в этой
       сессии — vdd_monitor_update()), получает VDD_LOW. Флаг обязан попасть в
       заголовок, а не остаться в UART (запрет молчаливых признаков); он же
       попадает в g_session_flags и в сводку [STOP] под именем VDD
       (Docs/06 §4, этап M2.1) */
    if (g_vdd_low_active) {
        flags |= VLOG_FLAG_VDD_LOW;
    }

    stamp_block_header(block_ptr, g_blocks_written, sample_count, flags);

    bsp_iwdg_feed();
    wr = f_write(&session_file, block_ptr, (UINT)RING_BLOCK_SIZE, &bw);

    if (wr == FR_OK && bw != (UINT)RING_BLOCK_SIZE) {
        /* Docs/03 §2.5: FR_OK при bw < btw — это НЕ сбой шины. В FatFs R0.12c
           нет кода FR_DISK_FULL: create_chain() не смог выделить кластер,
           f_write прервал цикл (lib/FatFs/ff.c:3655) и вернул FR_OK с недосчитанными
           байтами. Норматив потребителя: это штатный конец сессии -> STOPPED
           (Docs/06 §3.2), а НЕ лестница L1: карта жива, повтор ничего не меняет.
           tail НЕ двигаем: в файл блок не лёг целиком, он остаётся READY и
           будет учтён seal'ом. */
        return WRITE_FULL;
    }

    if (wr != FR_OK) {
        /* Сбой записи: tail НЕ двигаем, блок остаётся READY. Печать — на первом
           сбое и на смену кода (антифлуд: retry без прогресса каждый цикл).
           Лестница: L0 уже отработана внутри disk_write, L1 делает вызывающий. */
        g_write_errors++;
        if (g_write_errors == 1u || wr != g_last_write_fr) {
            bsp_uart_printf("[RUN] ERR: f_write failed (code %u, bytes %u, errors %u)\r\n",
                            (unsigned int)wr, (unsigned int)bw, (unsigned int)g_write_errors);
            g_last_write_fr = wr;
        }
        return WRITE_FAILED;
    }

    ring_advance_tail();
    g_blocks_written++;
    /* Флаги OVERFLOW/SENSOR_OVR отданы этому блоку: накопленные биты слота
       гасятся только здесь — после подтверждения записи картой (Docs/04 §3.1,
       D1.2b), следующий блок стартует с пустого набора флагов */
    ring_clear_pending_flags();

    /* PB2: вспышка на подтверждённый блок (Docs/06 §1, RECORDING) */
    led_record_flash(HAL_GetTick());

    if ((g_blocks_written % RUN_LOG_BLOCKS_STEP) == 0u) {
        bsp_uart_printf("[RUN] Blocks written: %u\r\n", (unsigned int)g_blocks_written);
    }

    /* f_sync раз в 64 блока (~27.2 с при полной скорости): после обрыва
       питания по имени файла доступны блоки только до последнего f_sync,
       поэтому интервал — объём допустимой потери, а не косметика
       (Docs/05 §2.2). f_sync на каждом блоке запрещён: он убивает скорость. */
    if ((g_blocks_written % RUN_SYNC_BLOCKS_STEP) == 0u) {
        bsp_iwdg_feed();
        wr = f_sync(&session_file);
        if (wr != FR_OK) {
            /* Сбой сброса FAT/DIR — ошибка записи (Docs/06 §3 код 4). Данные
               блока на карте, под вопросом только метаданные этого момента.
               Возврат WRITE_FAILED: лестница §2.6 относится к сбою записи в
               целом, а f_sync — часть пути записи. Код 4 здесь НЕ ставим
               сразу: L1 ещё может вернуть карту к жизни. */
            bsp_uart_printf("[RUN] ERR: f_sync failed (%u)\r\n", (unsigned int)wr);
            g_write_errors++;
        } else {
            bsp_uart_printf("[RUN] Blocks written: %u (synced)\r\n",
                            (unsigned int)g_blocks_written);
        }
    }

    /* Бюджет обслуживания блока (Docs/03 §2.4): CMD13-ожидание + CRC32 +
       амортизация f_sync, т.е. всё, что блок стоит потребителю. Средняя
       стоимость обязана быть <= 400 мс, превышение 425 мс (темп производителя)
       — ошибка задержки, печатается один раз за сессию (остальное видно по max) */
    svc = HAL_GetTick() - svc_start;
    if (svc > g_service_max_ms) {
        g_service_max_ms = svc;
    }
    if (g_service_total_ms <= (0xFFFFFFFFu - svc)) {
        g_service_total_ms += svc;
    }
    if (svc > BLOCK_SERVICE_WARN_MS && !g_service_warn_shown) {
        g_service_warn_shown = true;
        bsp_uart_printf("[RUN] WARN: block %u service = %u ms > %u ms (Docs/03 §2.4)\r\n",
                        (unsigned int)(g_blocks_written - 1u), (unsigned int)svc,
                        (unsigned int)BLOCK_SERVICE_WARN_MS);
    }
    if ((g_blocks_written % RUN_LOG_BLOCKS_STEP) == 0u) {
        bsp_uart_printf("[RUN] Block service: last = %u ms, max = %u ms, avg = %u ms\r\n",
                        (unsigned int)svc, (unsigned int)g_service_max_ms,
                        (unsigned int)(g_service_total_ms / g_blocks_written));
    }

    if (wr != FR_OK) {
        /* f_sync выше уже напечатан: блоки на карте, метаданные под вопросом */
        return WRITE_FAILED;
    }

    return WRITE_OK;
}

/**
 * L1 — единственный полный цикл восстановления после сбоя записи
 * (Docs/03 §2.6 пп.2..4). Исполняется ПОТРЕБИТЕЛЕМ, а не из disk_write:
 * к этому моменту f_write/f_sync уже вернули FR_DISK_ERR и FatFs к диску не
 * обращается, поэтому размонтирование безопасно (Docs/03 §2.6 п.6).
 *
 * Порядок фиксирован:
 *   п.2 f_sync + f_close — штатно закрыть FatFs, пока он ещё жив: только этот
 *       путь сбрасывает грязное окно тома (sync_window(), lib/FatFs/ff.c:883-895)
 *       и освобождает слот _FS_LOCK (_FS_LOCK = 2 в ffconf.h);
 *   п.3 f_mount(NULL, "", 0) -> bsp_sdio_reinit() -> f_mount(&fs, "", 1).
 *       Именно bsp_sdio_reinit(): bsp_sdio_init() имеет идемпотентный guard
 *       g_sdio_ready и после HAL_SD_MspDeInit() переинициализацией не является;
 *   п.4 f_open(FA_OPEN_EXISTING | FA_WRITE) того же файла + f_lseek на
 *       fil.obj.objsize, чтобы продолжить с конца. FA_CREATE_NEW дал бы
 *       FR_EXIST, FA_CREATE_ALWAYS уничтожил бы сессию (Docs/03 §2.6 п.4).
 *
 * Цена: возобновляемся с конца, который ВИДЕН FAT'у, т.е. с момента последнего
 * успешного f_sync — блоки после него перезаписываются. Это ровно та потеря,
 * которую задаёт интервал RUN_SYNC_BLOCKS_STEP (Docs/05 §2.2).
 *
 * Возврат: true — сессия снова пишется (файл открыт, указатель в конце);
 * false — карта не ожила, вызывающий обязан остановиться и уйти в код 4
 * (Docs/03 §2.6 п.5); файл при этом уже закрыт на шаге п.2, поэтому
 * терминальные f_sync/f_close во втором проходе не нужны.
 */
static bool recover_session(void)
{
    FRESULT fr;

    bsp_uart_printf("[L1] recovery: close -> re-init card -> remount -> reopen\r\n");

    bsp_iwdg_feed();
    (void)f_sync(&session_file);
    (void)f_close(&session_file);

    bsp_iwdg_feed();
    (void)f_mount(NULL, "", 0u);
    bsp_sdio_reinit();

    bsp_iwdg_feed();
    fr = f_mount(&fs, "", 1u);
    if (fr != FR_OK) {
        bsp_uart_printf("[L1] ERR: f_mount failed (%u)\r\n", (unsigned int)fr);
        return false;
    }

    bsp_iwdg_feed();
    fr = f_open(&session_file, g_log_name, FA_OPEN_EXISTING | FA_WRITE);
    if (fr != FR_OK) {
        bsp_uart_printf("[L1] ERR: f_open failed (%u)\r\n", (unsigned int)fr);
        return false;
    }

    fr = f_lseek(&session_file, session_file.obj.objsize);
    if (fr != FR_OK) {
        bsp_uart_printf("[L1] ERR: f_lseek failed (%u)\r\n", (unsigned int)fr);
        (void)f_close(&session_file);
        return false;
    }

    /* uart_fmt() понимает только %s/%c/%d/%u/%x/%X (src/bsp_uart.c): %lu
       печатался дословно и не съедал аргумент */
    bsp_uart_printf("[L1] OK: resuming at byte %u\r\n", (unsigned int)session_file.obj.objsize);

    return true;
}

/**
 * Начать новую сессию — нажатие PC13 в STATE_IDLE (Docs/06 §1.2, Docs/05 §1).
 *
 * Кольцо обнуляется ПЕРЕД стартом: в IDLE захват продолжал вычитку FIFO, и в
 * кольце лежит мусор «до нажатия», который в файл сессии попасть не имеет
 * права (задача: данные в IDLE сбрасываются). Обнуление — под __disable_irq(),
 * иначе ISR-производитель может двигать head/current_block_samples вразрез.
 *
 * Файл сессии — НОВЫЙ LOG_%04u.BIN (Docs/04 §1.1), заголовок VLOG пишется и
 * f_sync-ится до первого блока данных (Docs/04 §1.2).
 *
 * Возврат: true — сессия открыта, вызывающий переходит в RECORDING;
 * false — сессия НЕ начата (свободных имён нет либо f_open отклонил), прибор
 * остаётся в IDLE: состояние и строка в UART, отдельного LED-кода нет
 * (Docs/06 §3.2).
 */
static bool start_recording(void)
{
    FRESULT fr;
    UINT bw = 0u;

    __disable_irq();
    ring_init();
    __enable_irq();

    g_blocks_written = 0u;
    g_write_errors = 0u;
    g_last_write_fr = FR_OK;
    /* ring_init() обнулил сетку ODR, флаги слотов и снимки sample_index
       (Docs/04 §3, D1.2b) — сессия стартует с grid = 0 и пустых флагов */
    g_l1_recoveries = 0u;
    /* ИЛИ-маска флагов сессии начинается пустой (Docs/06 §4, M2.1): сводка
       [STOP] обязана относится только к этой сессии, а не к предыдущей */
    g_session_flags = 0u;
    /* Монитор питания начинает сессию чисто (Docs/04 §3.1, Docs/06 §2.1):
       липкий латч PVD относится к сессии, а не ко времени жизни прошивки —
       иначе просадка, бывшая в прошлой сессии, метила бы блоки новой */
    g_vdd_low_active = false;
    bsp_power_pvd_clear_latch();
    g_service_max_ms = 0u;
    g_service_total_ms = 0u;
    g_service_warn_shown = false;
    g_log_name[0] = '\0';

    bsp_iwdg_feed();
    fr = open_next_log_file(&session_file, g_log_name);
    if (fr == FR_NO_FILE) {
        /* Docs/06 §3.2: все 9999 имён заняты — сессия не начинается, остаёмся
           в IDLE, отдельного LED-кода нет */
        bsp_uart_printf("[REC] NO_NAME\r\n");
        return false;
    }
    if (fr != FR_OK) {
        bsp_uart_printf("[REC] ERR: f_open failed (%u)\r\n", (unsigned int)fr);
        return false;
    }

    /* Заголовок файла VLOG до первого блока данных (Docs/04 §1.2): без него
       часы CRC-валидных блоков нечитаемы (Docs/04 §4 шаг 1 требует magic).
       Сбой записи/сброса — код 4 (Docs/06 §3), молчать нельзя. */
    bsp_iwdg_feed();
    fr = f_write(&session_file, log_file_header, (UINT)VLOG_FILE_HEADER_SIZE, &bw);
    if (fr != FR_OK || bw != (UINT)VLOG_FILE_HEADER_SIZE) {
        bsp_uart_printf("[REC] ERR: file header write failed (%u, bytes=%u)\r\n",
                        (unsigned int)fr, (unsigned int)bw);
        (void)f_close(&session_file);
        fault_blink_code(4u);
    }

    bsp_iwdg_feed();
    fr = f_sync(&session_file);
    if (fr != FR_OK) {
        bsp_uart_printf("[REC] ERR: file header sync failed (%u)\r\n", (unsigned int)fr);
        (void)f_close(&session_file);
        fault_blink_code(4u);
    }

    bsp_uart_printf("[REC] LOG file: %s\r\n", g_log_name);

    return true;
}

/**
 * Штатно остановить сессию — нажатие PC13 в STATE_RECORDING (Docs/05 §1
 * STOPPED, Docs/06 §1.2). Порядок фиксирован:
 *   1) дописать ЦЕЛЫЕ блоки, оставшиеся в кольце: seal двигает head, и если
 *      слот tail не освобождён, публикация PARTIAL объявила бы кольцо пустым
 *      (защита внутри ring_seal_partial, потеря считается в overflow_count);
 *   2) ring_seal_partial() — остаток 1..679 сэмплов нулями, sample_count и
 *      бит PARTIAL в заголовке (Docs/04 §3.1 бит 2);
 *   3) дописать опубликованный PARTIAL-блок («last block written to SD»);
 *   4) f_sync + f_close (Docs/05 §1: файл корректно закрыт, питание можно
 *      снимать), отчёт в UART с именем файла и счётчиками (Docs/06 §4).
 * Retry bounded (STOP_DRAIN_MAX_RETRIES): лестница Docs/03 §2.6 ещё не собрана
 * (этап D1.4), а зависать на остановке нельзя — сбой печатается, файл
 * закрывается с тем, что реально легло на карту.
 */
static void stop_recording(void)
{
    uint32_t stall = 0u;
    uint32_t ovr_before;
    write_result_t res;
    FRESULT fr;

    while (ring_block_ready()) {
        bsp_iwdg_feed();
        res = write_ring_block();

        if (res == WRITE_OK) {
            stall = 0u;
        } else if (res == WRITE_FULL) {
            /* Место кончилось прямо во время дописывания: карта жива, повтор
               ничего не добавит (Docs/03 §2.5) — закрываемся с тем, что легло */
            break;
        } else {
            /* L1 в пути остановки НЕ запускается: остановка обязана быть
               ограниченной по времени (STOP_DRAIN_MAX_RETRIES), а не
               превращаться в нескончаемое восстановление карты */
            stall++;
            if (stall >= STOP_DRAIN_MAX_RETRIES) {
                bsp_uart_printf("[STOP] ERR: card stopped accepting blocks\r\n");
                break;
            }
        }
    }

    ovr_before = ring_overflow_count();
    if (ring_seal_partial()) {
        stall = 0u;
        while (ring_block_ready()) {
            bsp_iwdg_feed();
            res = write_ring_block();

            if (res == WRITE_OK) {
                stall = 0u;
            } else if (res == WRITE_FULL) {
                break;
            } else {
                stall++;
                if (stall >= STOP_DRAIN_MAX_RETRIES) {
                    bsp_uart_printf("[STOP] ERR: PARTIAL block not written\r\n");
                    break;
                }
            }
        }
    } else if (ring_overflow_count() != ovr_before) {
        /* seal не смог опубликовать хвост: места в кольце не было. Потеря
           учтена кольцом, обязан сообщить и здесь (Docs/05 §2.2) */
        bsp_uart_printf("[STOP] WARN: tail block dropped, ring full\r\n");
    }

    bsp_iwdg_feed();
    fr = f_sync(&session_file);
    if (fr != FR_OK) {
        bsp_uart_printf("[STOP] ERR: f_sync failed (%u)\r\n", (unsigned int)fr);
    }

    bsp_iwdg_feed();
    fr = f_close(&session_file);
    if (fr != FR_OK) {
        /* FAT/DIR не дописаны: данные блоков на карте, но размер файла по FAT
           мог не соврать — код 4 по Docs/06 §3 не ставим (лестница D1.4),
           теряем только метаданные закрытия; случай печатается */
        bsp_uart_printf("[STOP] ERR: f_close failed (%u)\r\n", (unsigned int)fr);
    }

    /* Итог сессии (Docs/06 §4: имя файла, кол-во блоков, переполнения, наличие
       флагов заголовков блоков и причина остановки). Время обслуживания блоков —
       замер бюджета Docs/03 §2.4 и ответ на открытый пункт приёмки M1
       («замерного лога пауз CMD13 нет»). ИТОГ ДВЕ СТРОКИ: буфер форматтера
       128 байт (UART_PRINT_BUF_SIZE, src/bsp_uart.c), а переполнение буфера
       bsp_uart_printf() считает ошибкой и печатает строку усечённой — одна
       строка со всеми счётчиками уже упиралась в потолок, поэтому сводка
       флагов (этап M2.1) выведена отдельной строкой. Причина остановки —
       строки выше ([RUN] FULL / [STOP] ERR / [RUN] ERR: card removed). */
    bsp_uart_printf("[STOP] LOG file: %s, blocks = %u, write errors = %u, L1 = %u, ring dropped = %u\r\n",
                    g_log_name, (unsigned int)g_blocks_written, (unsigned int)g_write_errors,
                    (unsigned int)g_l1_recoveries, (unsigned int)ring_overflow_count());
    bsp_uart_printf("[STOP] svc max = %u ms, svc avg = %u ms, flags = 0x%02X%s%s%s%s\r\n",
                    (unsigned int)g_service_max_ms,
                    (unsigned int)(g_blocks_written != 0u ? (g_service_total_ms / g_blocks_written)
                                                          : 0u),
                    (unsigned int)g_session_flags,
                    ((g_session_flags & VLOG_FLAG_OVERFLOW) != 0u) ? " OVF" : "",
                    ((g_session_flags & VLOG_FLAG_SENSOR_OVR) != 0u) ? " SOVR" : "",
                    ((g_session_flags & VLOG_FLAG_PARTIAL) != 0u) ? " PART" : "",
                    ((g_session_flags & VLOG_FLAG_VDD_LOW) != 0u) ? " VDD" : "");
    g_log_name[0] = '\0';
}

/**
 * Экстренная остановка сессии из-за извлечения карты (Docs/05 §1 «карта
 * вынута в середине записи», Docs/06 §3 код 2 ветка (б), этап D1.6).
 * Вызывается только когда card_detect_update() подтвердил PA8 == LOW не менее
 * CARD_DETECT_DEBOUNCE_MS (20 мс).
 *
 * Порядок фиксирован Docs/05 §1: ring_seal_partial() (бит PARTIAL) -> f_sync ->
 * f_close -> печать наблюдаемой причины -> код 2.
 *   - лестница L1 (recover_session()) ЗДЕСЬ НЕ ЗАПУСКАЕТСЯ: L1 предназначена
 *     для сбоя шины ЖИВОЙ карты, а здесь карта физически отсутствует —
 *     remount + f_open(FA_OPEN_EXISTING) вернули бы FR_NOT_READY/FR_DISK_ERR
 *     и только съели бы бюджет (Docs/03 §2.4) и время IWDG;
 *   - f_sync/f_close выполняются штатно, но их код FatFs НЕ трактуется как
 *     сбой записи (код 4 не ставится): на отсутствующей карте FR_DISK_ERR
 *     ожидаем, и молчать о нём нельзя — код печатается;
 *   - зависания нет: каждая операция FatFs ограничена таймаутами diskio.c
 *     (DISK_XFER_TIMEOUT_MS, DISK_CARD_STATE_MS_PER_BLOCK, DISK_SYNC_TIMEOUT_MS),
 *     а циклы ожидания кормят IWDG изнутри (Docs/03 §2.4, Docs/05 §2.3);
 *   - PARTIAL-блок опубликован в кольце, но на карту он попасть уже не может:
 *     повторная запись на отсутствующую карту не выполняется — это
 *     документированный итог остановки (Docs/05 §1), он и печатается.
 * Функция НЕ возвращается: fault_blink_code2() мигает бесконечно и кормит
 * IWDG изнутри (Docs/06 §3). Повторная вставка карты автоматического
 * продолжения не даёт (Docs/05 §1) — только перезапуск питания.
 */
static void card_removed_halt(void)
{
    uint32_t sealed;

    bsp_uart_printf("[RUN] ERR: card removed (PA8=0) -> code 2\r\n");

    bsp_iwdg_feed();
    if (ring_seal_partial()) {
        sealed = ring_sealed_samples();
        bsp_uart_printf("[RUN] seal: PARTIAL block %u samples published, not writable (card gone)\r\n",
                        (unsigned int)sealed);
    }

    bsp_iwdg_feed();
    if (f_sync(&session_file) != FR_OK) {
        bsp_uart_printf("[RUN] f_sync after card removal: FR_DISK_ERR expected\r\n");
    }

    bsp_iwdg_feed();
    if (f_close(&session_file) != FR_OK) {
        bsp_uart_printf("[RUN] f_close after card removal: FR_DISK_ERR expected\r\n");
    }

    bsp_uart_printf("[RUN] blocks written = %u, write errors = %u, file = %s\r\n",
                    (unsigned int)g_blocks_written, (unsigned int)g_write_errors, g_log_name);

    /* Docs/06 §3 код 2: проблема с SD-картой (ветка «карта вынута в середине
       RECORDING»), а не код 4: записи как таковой не было — карта снята */
    fault_blink_code2();
}

/**
 * TIM2 — страховочный опрос датчика: update-флаг каждые 10 мс (Docs/01 §3,
 * Docs/02 §4 "Страховка по таймеру"). С D1.2a (Docs/05 §2.1) обработчик
 * TIM2 (src/stm32f4xx_it.c) исполняет ДВЕ роли сам, без флагов для main:
 *   1) watchdog зависшей DMA-транзакции (Docs/02 §4 п.7, находка B3) ->
 *      bsp_capture_dma_timeout_abort() -> g_capture_reset_req ->
 *      handle_capture_reset() ниже;
 *   2) страховочный запуск вычитки (bsp_capture_service_from_isr) при
 *      потерянном фронте INT1.
 *
 * Регистры CMSIS заданы напрямую, а не через HAL_TIM: модуль HAL TIM в
 * lib/stm32f4xx_hal_conf.h сознательно ВЫКЛЮЧЕН (HAL_TIM_MODULE_ENABLED
 * закомментирован) и включать его ради одного тика нельзя — это htim2 с
 * конечным автоматом и лишние КБ кода в прошивке настольного этапа.
 */
static void tim2_10ms_init(void)
{
    __HAL_RCC_TIM2_CLK_ENABLE();

    TIM2->PSC = TIM2_PSC_VALUE;
    TIM2->ARR = TIM2_ARR_VALUE;
    TIM2->EGR = TIM_EGR_UG; /* генерирует update: PSC/ARR загружаются сразу,
                               не в конце следующего цикла счётчика (RM0090) */
    TIM2->SR = 0u;          /* снятие UIF, поставленного этим EGR: первый тик
                               обязан быть полным 10 мс */
    TIM2->DIER = TIM_DIER_UIE;
    TIM2->CR1 = TIM_CR1_CEN;

    HAL_NVIC_ClearPendingIRQ(TIM2_IRQn);
    HAL_NVIC_SetPriority(TIM2_IRQn, TIM2_PREEMPT_PRIORITY, 0u);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);
}

/* --- причина последнего сброса (этап M3, Docs/06 §4, Docs/04 §2 0x24) ---
   RCC->CSR читается ОДНИМ из первых действий BOOT и сразу гасится RMVF
   (__HAL_RCC_CLEAR_RESET_FLAGS()), иначе флаг «висел» бы до следующего
   перезапуска питания и каждый лог показывал бы одну и ту же причину.
   Смысл: молчаливые сбросы по IWDG и провалы BOR становятся наблюдаемыми —
   строкой в UART и байтом reset_cause_last в заголовке следующей сессии. */
static void boot_report_reset_cause(void)
{
    uint32_t csr = RCC->CSR;
    uint8_t mask = 0u;

    if ((csr & RCC_CSR_IWDGRSTF) != 0u) {
        mask |= RST_CAUSE_IWDG;
    }
    if ((csr & RCC_CSR_WWDGRSTF) != 0u) {
        mask |= RST_CAUSE_WWDG;
    }
    if ((csr & RCC_CSR_SFTRSTF) != 0u) {
        mask |= RST_CAUSE_SFTR;
    }
    if ((csr & RCC_CSR_PINRSTF) != 0u) {
        mask |= RST_CAUSE_PIN;
    }
    if ((csr & RCC_CSR_PORRSTF) != 0u) {
        mask |= RST_CAUSE_POR;
    }
    if ((csr & RCC_CSR_BORRSTF) != 0u) {
        mask |= RST_CAUSE_BOR;
    }

    g_reset_cause_mask = mask;
    __HAL_RCC_CLEAR_RESET_FLAGS();

    bsp_uart_printf("[BOOT] Reset cause: 0x%02X (%s%s%s%s%s%s), CSR = 0x%08X\r\n",
                    (unsigned int)mask,
                    ((mask & RST_CAUSE_IWDG) != 0u) ? " IWDG" : "",
                    ((mask & RST_CAUSE_WWDG) != 0u) ? " WWDG" : "",
                    ((mask & RST_CAUSE_SFTR) != 0u) ? " SFTR" : "",
                    ((mask & RST_CAUSE_PIN) != 0u) ? " PIN" : "",
                    ((mask & RST_CAUSE_POR) != 0u) ? " POR" : "",
                    ((mask & RST_CAUSE_BOR) != 0u) ? " BOR" : "",
                    (unsigned int)csr);

    /* Отдельное предупреждение на два «тихих» случая: прибор сам решил, что
       завис (IWDG), либо питание провалилось ниже бор-порога (BOR). Оба
       иначе выглядят как обычное включение. */
    if ((mask & (RST_CAUSE_IWDG | RST_CAUSE_BOR)) != 0u) {
        bsp_uart_printf("[BOOT] WARN: unattended reset (IWDG/BOR) -> reset_cause 0x%02X in VLOG header\r\n",
                        (unsigned int)mask);
    }
}

/* --- калибровка фактического ODR по TIM2 (этап M3, Docs/04 §2 0x20..0x23,
   Docs/05 §2.1) ---
   TIM2 считает от 84 МГц / (PSC 83 + 1) = 1 МГц (Docs/01 §3, находка B12),
   т.е. TIM2->CNT — кристалльные микросекунды, но 16-битный счётчик с обёртыванием
   каждые ARR + 1 = 10000 отсчётов (10 мс). Обёртки считаются сравнением соседних
   снимков CNT: главный цикл опрашивает счётчик в разы чаще оборота (10 мс),
   пропустить обёртку нечем. Считаются СЭМПЛЫ СЕТКИ ODR кольца
   (ring_producer_grid(): +1 за принятый сэмпл и +1 за каждую учтённую потерю,
   Docs/04 §3) — именно сетка отвечает на вопрос «сколько датчик должен был
   выдать», поэтому пропуски окна не искажают оценку.
   Зачем: bench-тест LOG_0001.BIN (SDloggerV3_1 / прежние сборки) показал, что
   внутренний RC-генератор BMI160 уходит на 1..2 % (150 Гц -> 153,1 Гц,
   236 Гц -> 233,0 Гц). Номинал 1600 Гц в заголовке без замера вносит ту же
   ошибку в частоту пиков БПФ (Docs/04 §4 п.3). */
#define ODR_CAL_MIN_SAMPLES 1600u   /* окно >= 1600 сэмплов сетки (~1 с при 1600 Гц) */
#define ODR_CAL_TIMEOUT_MS 2500u    /* внешний предел всего замера (Docs/05 §2.3) */
#define ODR_CAL_SETTLE_MS 250u      /* отброс установления: первый drain переполненного FIFO */
#define ODR_CAL_MIN_MHZ 500000u     /* правдоподобие результата, 500.000 Гц (Docs/04 §2) */
#define ODR_CAL_MAX_MHZ 4000000u    /* правдоподобие результата, 4000.000 Гц (Docs/04 §2) */
#define TIM2_CNT_WRAP (TIM2_ARR_VALUE + 1u) /* 10000 отсчётов = 10 мс при 1 МГц */

/**
 * Измерить фактический ODR датчика окном >= ODR_CAL_MIN_SAMPLES сэмплов сетки.
 * Возврат: миллигерц либо 0 («не измерено»: таймаут окна, нет ни одного сэмпла,
 * нулевая длительность окна или неправдоподобное число). *samples_out / *us_out
 * заполняются всегда — печать обязана показывать наблюдаемое, а не ноль
 * (Docs/06 §3.1). Вызывается ТОЛЬКО из BOOT после запуска производителя и
 * после bsp_iwdg_init(): цикл ждёт прерываний через __WFI() и кормит IWDG.
 */
static uint32_t boot_measure_odr_mhz(uint32_t *samples_out, uint32_t *us_out)
{
    uint32_t last_cnt = TIM2->CNT;
    uint32_t elapsed_us = 0u;
    uint32_t start_ms = HAL_GetTick();
    uint32_t t0_us = 0u;
    uint32_t s0 = 0u;
    uint32_t s1 = 0u;
    uint32_t window_us;
    uint32_t samples;
    uint64_t mhz;

    for (;;) {
        uint32_t cnt = TIM2->CNT;

        /* микросекунды с учётом обёртывания 16-битного CNT (10 мс) */
        if (cnt >= last_cnt) {
            elapsed_us += cnt - last_cnt;
        } else {
            elapsed_us += TIM2_CNT_WRAP - last_cnt + cnt;
        }
        last_cnt = cnt;

        bsp_iwdg_feed();

        s1 = ring_producer_grid();

        if (s0 == 0u) {
            /* фаза 1: дождаться первого сэмпла (производитель обязан работать);
               фаза 2: отбросить установление — первые вычитки сливают FIFO,
               переполненный пока SPI1-путь не был поднят */
            if (s1 != 0u && (HAL_GetTick() - start_ms) >= ODR_CAL_SETTLE_MS) {
                s0 = s1;
                t0_us = elapsed_us;
            }
        } else if ((s1 - s0) >= ODR_CAL_MIN_SAMPLES) {
            break;
        }

        if ((HAL_GetTick() - start_ms) >= ODR_CAL_TIMEOUT_MS) {
            *samples_out = (s0 != 0u) ? (s1 - s0) : 0u;
            *us_out = (s0 != 0u) ? (elapsed_us - t0_us) : 0u;
            return 0u;
        }

        /* Ожидание — сон, не кручение CPU: будят TIM2 (10 мс), EXTI9_5 (5 мс),
           DMA2 Stream0 и SysTick (1 мс). Прерывания включены, поэтому флаг,
           вставший после чтения колец, не теряется: pending-прерывание
           обслуживается и WFI выходит немедленно */
        __WFI();
    }

    samples = s1 - s0;
    window_us = elapsed_us - t0_us;

    *samples_out = samples;
    *us_out = window_us;

    if (window_us == 0u) {
        return 0u;
    }

    /* миллигерц: samples / window_us * 1e6 Гц = samples * 1e9 / window_us */
    mhz = ((uint64_t)samples * 1000000000ULL) / (uint64_t)window_us;

    if (mhz < (uint64_t)ODR_CAL_MIN_MHZ || mhz > (uint64_t)ODR_CAL_MAX_MHZ) {
        return 0u;
    }

    return (uint32_t)mhz;
}

/**
 * Сон главного цикла (этап M3, Docs/05 §1): между прерываниями CPU обязан не
 * крутить цикл, а спать в WFI.
 *   IDLE / STOPPED — спим всегда: будят SysTick (1 мс, HAL_GetTick), TIM2
 *   (10 мс), EXTI9_5 (5 мс), DMA2 Stream0/6 и PVD; сердцебиение PB2, антидребезг
 *   кнопки PC13 (30 мс) и PA8 (20 мс) считаются по HAL_GetTick(), т.е. по
 *   SysTick — проспать их нечем.
 *   RECORDING — спим только когда делать нечего: нет готового блока
 *   (ring_block_ready()) и нет запроса отложенного сброса (g_capture_reset_req).
 *   Готовый блок публикует ISR сдвигом head (DMA2 Stream0, preempt 5) и он же
 *   есть причина пробуждения, поэтому флаг не «проспится»: прерывание, вставшее
 *   после проверки, обработано до входа в сон либо разбудит WFI немедленно.
 *   Кормёжка IWDG от этого не зависит: в RECORDING она привязана к сдвигу tail
 *   (Docs/05 §2.3, находка A9), а порог зависания 4.0 с проверяется каждым
 *   проходом цикла, который SysTick гарантирует не реже 1 мс.
 */
static void main_sleep_wait(void)
{
    if (g_state == STATE_RECORDING) {
        if (ring_block_ready() || g_capture_reset_req) {
            return;
        }
    }

    __WFI();
}

/* Норматив паузы после Flush FIFO при сбросе (Docs/02 §4 «Сброс при сбое
   SPI/DMA»): 20 мс. HAL_Delay доступен только здесь, в main — в ISR
   производителя он запрещён (Docs/02 §4 «Ограничение контекста ISR»). */
#define CAPTURE_RESET_FLUSH_DELAY_MS 20u

/* Ограничение ожидания «транзакция дорешивается на прерываниях» в
   handle_capture_reset(): 50 мс = 5 тиков TIM2. Заведомо меньше порога
   зависания карты (4.0 с), меньше наихудшего IWDG (5.12 с) и меньше
   ёмкости FIFO (91.4 мс, Docs/05 §2.1) — ждём ровно столько, сколько
   может честно продолжаться начатая SPI-транзакция. */
#define CAPTURE_RESET_DRAIN_WAIT_MS 50u

/**
 * Отложенный сброс конвейера датчика (Docs/02 §4 «Сброс при сбое SPI/DMA»,
 * находка A13, этап D1.2a). Выполняет ИСКЛЮЧИТЕЛЬНО главный цикл: ISR может
 * только выставить g_capture_reset_req и остановить конвейер (HAL_Delay(20)
 * в ISR не работает, Docs/02 §4 «Ограничение контекста ISR»), а команда
 * CMD (0x7E) = 0xB0 (Flush FIFO) и пауза 20 мс живут здесь.
 *
 * Порядок (Docs/02 §4 «Сброс при сбое» + п.1..2):
 *   1) дождаться конца транзакции, которую watchdog не сумел убить напрямую
 *      (g_dma_busy снимает TC/ошибка потока; ожидание короткое, с feed IWDG);
 *   2) критическая секция: bsp_capture_dma_timeout_abort() идемпотентно
 *      делает Quiesce потоков и гасит DMA-запросы SPI1 (п.1; no-op, если
 *      транзакции уже нет), затем bounded-запись CMD = 0xB0 прямыми
 *      регистрами (drv_bmi160_flush_fifo_isr — без HAL_SPI_*, без
 *      tick-зависимости) и снятие g_capture_reset_req + сброс drain-цепочки
 *      (bsp_capture_reset_resume). Сбой 0xB0 (SPI мертва) — флаг остаётся
 *      поднятым, конвейер заперт, цикл попробует снова после паузы: молча
 *      не сдаёмся (запрет тихих отказов).
 *   3) HAL_Delay(20) — нормативные 20 мс после Flush — при восстановленных
 *      прерываниях с кормёжкой IWDG: в это время производитель или уже
 *      разрешён (флаг снят, следующая вычитка начнётся по FWM/TIM2), или
 *      всё ещё заперт (флаг поднят). В обоих случаях SPI1 во время паузы
 *      не используется main.
 * Печать [CAP] WARN — по Docs/06 §4 (диагностика в UART), счётчик ошибок
 * в ней — bsp_capture_error_count() (Docs/02 §4: «счётчик при этом растёт»).
 */
static void handle_capture_reset(void)
{
    uint32_t wait_start;

    if (!g_capture_reset_req) {
        return;
    }

    /* Шаг 1. Транзакция, снятая watchdog-ом, уже закрыта самим abort.
       Здесь ждём только rare-случай: TC/ошибка потока пришла между тиком
       TIM2 и входом в main. HAL_GetTick() в main — легально (SysTick жив). */
    if (g_dma_busy) {
        wait_start = HAL_GetTick();
        while (g_dma_busy) {
            if ((HAL_GetTick() - wait_start) >= CAPTURE_RESET_DRAIN_WAIT_MS) {
                break; /* дальше Quiesce abort'ит поток принудительно */
            }
            if (bsp_iwdg_ready()) {
                bsp_iwdg_feed();
            }
        }
    }

    /* Шаг 2. Команда сброса — в короткой критической секции: между Quiesce
       и снятием флага ни EXTI9_5, ни TIM2 не должны успеть поднять вычитку
       (их gate — g_capture_reset_req; секция держит это атомарным). */
    __disable_irq();
    bsp_capture_dma_timeout_abort(); /* идемпотентно: no-op, если транзакции нет */
    if (drv_bmi160_flush_fifo_isr()) {
        g_capture_reset_req = false;
        bsp_capture_reset_resume(); /* полный бюджет drain (4) для следующего FWM */
    }
    __enable_irq();

    /* Шаг 3. Нормативные 20 мс после Flush (Docs/02 §4 «Сброс при сбое
       SPI/DMA») — вне критической секции, с кормёжкой IWDG ( Docs/05 §2.3).
       Производитель в это время заперт: g_dma_busy == false и свежий FWM
       откроет вычитку только после паузы (если флаг снят) либо останется
       запертым (если 0xB0 не прошла). */
    if (bsp_iwdg_ready()) {
        bsp_iwdg_feed();
    }
    HAL_Delay(CAPTURE_RESET_FLUSH_DELAY_MS);
    if (bsp_iwdg_ready()) {
        bsp_iwdg_feed();
    }

    /* %lu здесь печатался дословно: uart_fmt() поддерживает только
       %s/%c/%d/%u/%x/%X (src/bsp_uart.c) */
    bsp_uart_printf("[CAP] WARN: SPI/DMA reset (CMD=0xB0), err=%u\r\n",
                    (unsigned int)bsp_capture_error_count());
}

int main(void)
{
    uint8_t chip_id;
    FRESULT fr;
    card_event_t card_evt;
    uint32_t vdd_mv;
    bool vdd_ok;
    bool pvd_live;

    /* Сообщённые главному циклу сбои вычитки (аудит M1, BUG-5): печатаем ТОЛЬКО
       при ИЗМЕНЕНИИ счётчика (стоп флуда [RUN]) и с конкретным кодом сбоя
       bsp_capture_last_error() (расшифровка кодов — bsp_capture.h) — потеря
       одной транзакции не переводит сессию в код 1. */
    static uint32_t last_capture_err = 0u;

    /* Сброшенные производителем блоки (Docs/05 §2.1): единственный признак
       того, что запись на карту отстаёт от захвата. Печать — только на
       изменение счётчика и только в RECORDING (в IDLE/STOPPED кольцо
       сознательно переполняется: данные там не нужны). Антифлуд записи
       (g_last_write_fr) переехал в write_ring_block(). */
    static uint32_t last_ring_ovr = 0u;

    /* Кормёжка IWDG по реальному прогрессу в RECORDING (Docs/05 §2.3, этап
       D1.4): единственный признак прогресса — сдвиг tail кольца, то есть рост
       g_blocks_written (число блоков, подтверждённых картой). Признак «кольцо
       не полно» из определения ИСКЛЮЧЁН (находка A9): при мёртвом
       производителе кольцо никогда не наполняется, и кормёжка по такому
       признаку превратила бы watchdog в бесполезный. */
    static uint32_t last_progress_blocks = 0u;
    static uint32_t last_progress_ms = 0u;

    bsp_meminit();

    /* Таблица CRC32 строится СРАЗУ после обнуления CCM: .ccmram — NOLOAD,
       значения из flash не подтягиваются (Docs/01 §5, Docs/04 §3.2, этап D1.5) */
    crc32_init();

    HAL_Init();

    /* PB2 настраиваем до тактирования: сбой HSE/PLL должен отмигать код 1
       уже настроенным выходом (Docs/06_error.md §3) */
    led_init();

    system_clock_84mhz_hse();

    /* Отладочный лог включаем сразу после тактирования: USART1 висит на
       APB2 = 84 МГц, поэтому BRR обязан считаться уже от новых частот.
       Сбой UART не фатален (лог — вспомогательное средство, прошивка обязана
       работать и без него), но и не молчит: поднимается bsp_uart_error_count(),
       весь дальнейший лог вернёт -1, диагностика останется на вспышках PB2 */
    bsp_uart_init();

    bsp_uart_printf("[BOOT] System started\r\n");

    /* Причина последнего сброса — самое первое диагностическое действие после
       включённого UART (этап M3, Docs/06 §4): флаги RCC->CSR читаются и гасятся
       до того, как любой новый сброс (IWDG-лестница BOOT, сбой карты) начнёт
       копить свои. Иначе молчаливый IWDG/BOR-сброс прошлой сессии вообще не
       был бы виден (Docs/04 §2 0x24). */
    boot_report_reset_cause();

    if (!drv_bmi160_spi_init()) {
        bsp_uart_printf("[BOOT] ERR: SPI1 init failed\r\n");
        fault_blink_code1();
    }
    boot_led_pulse(); /* самодиагностика, шаг 1 (Docs/06 §1) */

    chip_id = drv_bmi160_init_sensor();
    bsp_uart_printf("[BOOT] BMI160 CHIP_ID: 0x%02X\r\n", (unsigned int)chip_id);

    if (chip_id != BMI160_CHIP_ID) {
        bsp_uart_printf("[BOOT] ERR: CHIP_ID != 0xD1\r\n");
        fault_blink_code1();
    }
    boot_led_pulse(); /* шаг 2: датчик ответил */

    ring_init();

    /* Акселерометр в Normal Mode + профиль 1600 Гц / OSR2 / +/-16 g (Docs/02 §4 п.5).
       Строго ДО конфигурации FIFO: без Normal Mode FIFO не заполняется и
       порог FWM никогда не поднимает INT1 (PB5). */
    if (!drv_bmi160_start_accel()) {
        bsp_uart_printf("[BOOT] ERR: accel Normal Mode failed\r\n");
        fault_blink_code1();
    }
    boot_led_pulse(); /* шаг 3: Normal Mode */

    /* FIFO: watermark 56 байт, acc+header, FWM -> INT1 (PB5), Flush FIFO */
    if (!drv_bmi160_configure_fifo()) {
        bsp_uart_printf("[BOOT] ERR: FIFO config failed\r\n");
        fault_blink_code1();
    }
    boot_led_pulse(); /* шаг 4: FIFO + FWM -> INT1 */

    bsp_capture_dma_init();  /* DMA2 Stream0/CH3 = SPI1_RX, Stream3/CH3 = SPI1_TX */
    bsp_capture_exti_init(); /* PB5 = EXTI5, нарастающий фронт, NVIC приоритет 6  */
    tim2_10ms_init();        /* TIM2 flag каждые 10 мс — страховка опроса (Docs/01 §3) */

    if (bsp_capture_error_count() != 0u) {
        bsp_uart_printf("[BOOT] ERR: SPI1 DMA/EXTI failed\r\n");
        fault_blink_code1();
    }
    boot_led_pulse(); /* шаг 5: SPI1 DMA + EXTI */

     /* IWDG запускается непосредственно перед самой долгой и рискованной фазой
        BOOT — инициализацией карты (лесенка CMD0..CMD7 с таймаутами, Docs/03 §2):
        с этой строки любой зависший этап заканчивается аппаратным сбросом за
        8.0 с номинально, за наихудшие 5.12 с при быстром LSI (Docs/05 §2.3,
        аудит M1 W-10, этап D1.1). Сбой init не молчит ([BOOT] WARN +
        счётчик) и не фатален: самодиагностика Docs/06 §2 покрывает датчик/
        карту/питание, но не watchdog. После bsp_iwdg_init() feed() обязателен
        на каждой длинной фазе и внутри каждого цикла ожидания карты
        (diskio.c/wait_card_transfer, bsp_sdio_wait_transfer — Docs/03 §2.4). */
    bsp_iwdg_init();
    if (!bsp_iwdg_ready()) {
        bsp_uart_printf("[BOOT] WARN: IWDG init failed\r\n");
    }

    /* --- калибровка фактического ODR по TIM2 (этап M3, Docs/04 §2 0x20..0x23) ---
       Исполняется ЗДЕСЬ, а не в конце BOOT: производитель уже жив (шаг 5:
       DMA2 Stream0/3 + EXTI9_5 + TIM2), FIFO датчика сконфигурирован и слит
       (шаг 4), а IWDG только что запущен — окно до 2.5 с кормится изнутри
       цикла (Docs/05 §2.3). build_file_header() вызывается ниже, после замера,
       поэтому measured_odr_mhz успевает попасть в заголовок ДО hdr_crc32. */
    {
        uint32_t cal_samples = 0u;
        uint32_t cal_us = 0u;
        uint32_t mhz = boot_measure_odr_mhz(&cal_samples, &cal_us);

        g_measured_odr_mhz = mhz;

        if (mhz == 0u) {
            /* Отказ не молчит: в заголовок идёт 0 = «не измерено», парсер
               (Docs/04 §4) печатает, что анализ идёт по номиналу */
            bsp_uart_printf("[BOOT] WARN: ODR not measured (samples = %u, window = %u us) -> header 0\r\n",
                            (unsigned int)cal_samples, (unsigned int)cal_us);
        } else {
            /* %u, не %lu: uart_fmt() модификаторы длины не поддерживает
               (находка A38). Целое и милли — два отдельных %u */
            bsp_uart_printf("[BOOT] Measured ODR: %u.%03u Hz (nom %u Hz, %u samples / %u us)\r\n",
                            (unsigned int)(mhz / 1000u), (unsigned int)(mhz % 1000u),
                            (unsigned int)VLOG_SAMPLE_RATE_HZ,
                            (unsigned int)cal_samples, (unsigned int)cal_us);
        }
    }

    /* Кольцо после окна чистится: в IDLE захват продолжается, и оставшиеся
       1..2 блока BOOT-окна только зациклили бы переполнение. Сброс под
       __disable_irq() — тот же порядок, что у start_recording() */
    __disable_irq();
    ring_init();
    __enable_irq();
    boot_led_pulse(); /* шаг 5b: ODR откалиброван (Docs/06 §1) */

    /* SDIO + DMA2 Stream6/CH4 (Docs/03 §1-2), код 2 при любой проблеме с
       картой (Docs/06 §3): bsp_sdio_init() первым делом читает PA8 и
       отказывает на пустом слоте, не тратя лесенку CMD0..CMD7. С этого же
       момента тот же пин опрашивается каждым проходом главного цикла
       (card_detect_update(), Docs/05 §1, этап D1.6) */
    bsp_iwdg_feed();
    if (!bsp_sdio_init()) {
        bsp_uart_printf("[BOOT] ERR: SDIO init failed (PA8/SDIO/HAL)\r\n");
        fault_blink_code2();
    }
    boot_led_pulse(); /* шаг 6: карта инициализирована */

    /* f_mount(&fs, "", 1): третий аргумент 1 = монтировать том сразу, т.е.
       читать MBR/BOOT-сектор прямо здесь. Путь "" = логический диск 0
       (_VOLUMES = 1, ffconf.h) */
    bsp_iwdg_feed();
    fr = f_mount(&fs, "", 1u);
    if (fr != FR_OK) {
        bsp_uart_printf("[BOOT] ERR: f_mount failed (%u)\r\n", (unsigned int)fr);
        fault_blink_code2();
    }

    /* Обязательная пост-монтировочная проверка кластера (Docs/03 §2.1,
       Docs/06 §2 п.2): fs.csize — кластер в СЕКТОРАХ (lib/FatFs/ff.h:93),
       минимум 8 = 4096 Б. При меньшем кластере один f_write(4096) молча
       режется FatFs на несколько disk_write (lib/FatFs/ff.c:3672-3677) и
       каждая часть получает свой бюджет CMD13 (Docs/03 §2.4), т.е. легальная
       пауза карты умножается на число частей. Провал — код 2 (Docs/06 §3) */
    if (fs.csize < FS_MIN_CLUSTER_SECTORS) {
        bsp_uart_printf("[BOOT] ERR: cluster too small (csize=%u sectors < %u)\r\n",
                        (unsigned int)fs.csize, (unsigned int)FS_MIN_CLUSTER_SECTORS);
        fault_blink_code2();
    }

    /* Успех BOOT — только строка в UART1 (Docs/06 §1.1, §4): вспышек «карта
       смонтирована» больше нет. Размер кластера в байтах печатается %u, а не
       %lu: uart_fmt() (src/bsp_uart.c) модификаторы длины не поддерживает и
       раньше выдавал дословное «%lu B/cluster» (bench-тест M2) */
    bsp_uart_printf("[BOOT] SD PA8=1, SDIO init + f_mount OK, csize=%u sectors (%u B/cluster)\r\n",
                    (unsigned int)fs.csize,
                    (unsigned int)((uint32_t)fs.csize * 512u));
    boot_led_pulse(); /* шаг 7: том смонтирован, кластер годен */

    /* --- п.3 самодиагностики: питание (Docs/06 §2 п.3, §2.1, этап M2.2) ---
       Проверяется ПОСЛЕ датчика и карты: порядок пунктов фиксирован Docs/06 §2
       («проверяются по порядку, первый неуспешный узел определяет код»).
       bsp_power_init() настраивает ADC1 (VREFINT, канал 17, ADCCLK = PCLK2/4 =
       21 МГц, выборка 84 циклов = 4.0 мкс, polling, БЕЗ DMA — Docs/03 §1) и
       PVD 2.9 В с вектором PVD_IRQn. bsp_power_read_vdd_mv() делает одну
       конверсию и пересчитывает VDD_mV = 3300 x VREFINT_CAL / raw по заводскому
       слову 0x1FFF7A2A (stm32f4xx_ll_adc.h:258).
       Отказ любого из трёх признаков — код 3 (Docs/06 §3, строка 3 вспышки):
         - инициализация ADC1/PVD не прошла;
         - замер не удался (raw == 0, таймаут АЦП, калибровочное слово нулевое);
         - VDD < 3.00 В (предупредительный порог VREFINT);
         - PWR_CSR_PVDO == 1, т.е. компаратор уже видит VDD < 2.9 В (аварийный
           порог). Живой PVDO читается напрямую, а не через латч PVD_IRQn:
           bsp_power_init() снимает pending-флаг вектора перед включением, чтобы
           фронт момента включения компаратора не был принят за реальную
           просадку (Docs/06 §2.1). */
    bsp_iwdg_feed();
    if (!bsp_power_init()) {
        bsp_uart_printf("[BOOT] ERR: ADC1/PVD init failed (adc errors = %u) -> code 3\r\n",
                        (unsigned int)bsp_power_error_count());
        fault_blink_code(3u);
    }

    bsp_iwdg_feed();
    vdd_mv = 0u; /* при отказе замера bsp_power_read_vdd_mv() значение не пишет */
    vdd_ok = bsp_power_read_vdd_mv(&vdd_mv);
    pvd_live = bsp_power_pvd_active();

    if (!vdd_ok || vdd_mv < BSP_POWER_VDD_OK_MV || pvd_live) {
        bsp_uart_printf("[BOOT] ERR: VDD = %u mV%s%s -> code 3\r\n",
                        (unsigned int)vdd_mv,
                        vdd_ok ? "" : " (read failed)",
                        pvd_live ? ", PVD 2900 mV active" : "");
        fault_blink_code(3u);
    }

    /* Успех тоже только строка UART (Docs/06 §1.1, §4): «[BOOT] VDD = 3280 mV OK» */
    bsp_uart_printf("[BOOT] VDD = %u mV OK (VREFINT raw OK, PVD armed at %u mV)\r\n",
                    (unsigned int)vdd_mv, (unsigned int)BSP_POWER_PVD_TRIP_MV);
    boot_led_pulse(); /* шаг 8: питание в норме */

    /* --- настольный TEST.BIN (FA_CREATE_ALWAYS, один блок 4096 Б) УДАЛЁН ---
       (Docs/04 §1.1: FA_CREATE_ALWAYS truncate-ит лог и в прошивке ему не
       место; Docs/06 §1.1: служебные вспышки «успех» запрещены). Путь записи
       проверяется файлом сессии: каждый блок несёт crc32_payload
       (Docs/04 §3.2), заголовок файла — hdr_crc32, а читает результат
       PC-скрипт (Docs/04 §4). Это же освободило 4096 Б .d1ram (Docs/01 §5.1) */


    /* --- конец BOOT: заголовок VLOG готовится один раз, сессия НЕ открыта ---
       build_file_header() заполняет 64 байта структуры (Docs/04 §2) и нули до
       конца 4096 Б; hdr_crc32 — CRC32 от байт 0x00..0x3B. Состав заголовка
       фиксирован профилем датчика (Docs/02 §4), поэтому буфер собирается ОДИН
       раз здесь, а на карту пишется при каждом старте сессии — сразу после
       f_open, до первого блока данных (Docs/04 §1.2), см. start_recording().
       Файл сессии открывается нажатием PC13 (Docs/06 §1.2), а не на BOOT:
       прибор не начинает запись сразу после включения и не зависит от того,
       когда питание снимут. Имя подбирает open_next_log_file() одним проходом
       корневого каталога, FA_CREATE_NEW | FA_WRITE (Docs/04 §1.1); свободных
       имён нет -> [REC] NO_NAME и остаёмся в IDLE (Docs/06 §3.2). */
    build_file_header();

    button_init();

    /* Живой опрос Card Detect PA8 начинается вместе с IDLE (Docs/05 §1,
       Docs/06 §3 код 2, этап D1.6). Устойчивое состояние инициализируется
       фактическим уровнем пина, а не предположением: bsp_sdio_init() уже
       отказал бы по PA8 == LOW (код 2), но антидребезг обязан стартовать с
       честного снимка, иначе первое же событие читалось бы как дребезг */
    g_card_present = bsp_sdio_card_present();
    g_card_raw = g_card_present;
    g_card_change_ms = HAL_GetTick();

    g_state = STATE_IDLE;
    led_apply_state(g_state, HAL_GetTick());
    bsp_uart_printf("[BOOT] IDLE: press PC13 to record\r\n");

    /* --- рабочий цикл: производитель в прерываниях (D1.2a) + потребитель
       (D1.3) + машина состояний IDLE/RECORDING/STOPPED (Docs/05 §1,
       Docs/06 §1, §1.2) ---
       Захват (Docs/02 §4 п.1..4, Docs/05 §2.1, D1.2a): EXTI9_5 (PB5),
       TC-цепочка DMA2_Stream0 (drain, лимит 4) и TIM2 (страховка 10 мс +
       watchdog транзакции) вызывают bsp_capture_service_from_isr():
       Quiesce -> FIFO_LENGTH bounded poll -> 0xA4 прямым DR -> N = min(
       fifo_bytes, 252) кратно 7 -> DMA RX/TX. Разбор фреймов и складывание
       в кольцо — В прерывании завершения приёма. Главный цикл НЕ читает
       FIFO_LENGTH, НЕ делает Quiesce и НЕ запускает потоки (находка B1).
       Динамика FIFO читается заново каждый заход — внутри ISR.
       Вычитка сознательно НЕ остановлена в IDLE/STOPPED: FIFO датчика (1024 Б)
       обязан вычитаться и в покое, иначе датчик переполняет его сам; данные,
       накопленные в кольце вне RECORDING, не пишутся на карту, а выбрасываются
       ring_init() при старте сессии ( Docs/06 §1.2, Docs/05 §1).
       Единственное участие main в пути датчика — отложенный сброс
       handle_capture_reset() по g_capture_reset_req (Docs/02 §4
       «Сброс при сбое SPI/DMA», находка A13), ниже.
       Потребитель (Docs/05 §2.2, находка B5) — в ветке RECORDING ниже: ОДИН
       блок за итерацию (write_ring_block()). Захват и запись не блокируют друг
       друга: вычитка не ждёт карту (SPI1-DMA в прерываниях), карта не ждёт
       датчика (кольцо 16 слотов = 15 целых блоков = 6.375 с запаса,
       Docs/05 §2.1), поэтому f_write спокойно берёт свой бюджет карты (до
       450 мс на блок, Docs/03 §2.4), а датчик продолжает наполнять кольцо.
       Кнопка PC13 опрашивается каждый проход: button_pressed() отдаёт одно
       событие на физическое нажатие, антидребезг 30 мс (src/bsp_button.c).
       Card Detect PA8 опрашивается этим же проходом: card_detect_update(),
       антидребезг 20 мс, подтверждённое извлечение карты в RECORDING ->
       seal + f_sync + f_close -> код 2, в IDLE — старт сессии запрещён
       (Docs/05 §1, Docs/06 §3 код 2, этап D1.6).

       Этот цикл так же удерживает весь путь захвата от линкерского
       --gc-sections. */
    while (1) {
        uint32_t now = HAL_GetTick();
        bool pressed = button_pressed();

        /* Живой Card Detect PA8 (Docs/05 §1, Docs/06 §3 код 2, этап D1.6):
           пин читается каждым проходом цикла антидребезгом 20 мс, событие
           отдаётся только на смену УСТОЙЧИВОГО состояния. Здесь же, а не в
           прерывании: EXTI на PA8 не задействован, и обработчик с HAL_Delay
           был бы запрещён (Docs/05 §2.1). Событие печатается один раз на смену
           состояния, чтобы не флудить UART дребезгом концевого выключателя. */
        card_evt = card_detect_update(now);
        if (card_evt == CARD_EVT_REMOVED && g_state != STATE_RECORDING) {
            bsp_uart_printf("[RUN] WARN: card removed (PA8=0)\r\n");
        } else if (card_evt == CARD_EVT_INSERTED) {
            bsp_uart_printf("[RUN] INFO: card inserted (PA8=1)\r\n");
        }

        /* D1.2a: обслуживание отложенного сброса конвейера датчика
           (Docs/02 §4 «Сброс при сбое SPI/DMA») — раньше потребителя и
           раньше машины состояний: сброс короткий (20 мс) и возвращает
           производителю работоспособный путь. */
        handle_capture_reset();

        /* D1.2a: мониторинг сбоев захвата — каждый проход цикла, БЕЗ gate
           по флагам (флагов больше нет: производитель сам и стартует, и
           косячит). Печать — только на ИЗМЕНЕНИЕ счётчика (стоп флуда) с
           кодом bsp_capture_last_error() (расшифровка кодов — bsp_capture.h):
           INT1s: 0 = датчик не поднимает FWM (винят конфиг FIFO/INT),
           >0 = прерывания есть, ломается путь запуска DMA/SPI;
           FIFO: последний прочитанный FIFO_LENGTH (65535 = само чтение
           0x22..0x23 сорвалось, 0 = FIFO пуст). Сбой мог родиться и в TC
           (разбор пакета, код 4/9), и в watchdog TIM2 (код 11) — всё видно
           по счётчику здесь. */
        uint32_t current_err = bsp_capture_error_count();
        if (current_err != last_capture_err) {
            bsp_uart_printf("[RUN] ERR: capture errors = %u, code = %u, INT1s = %u, FIFO = %u\r\n",
                            (unsigned int)current_err,
                            (unsigned int)bsp_capture_last_error(),
                            (unsigned int)bsp_capture_int1_count(),
                            (unsigned int)bsp_capture_last_fifo_len());
            last_capture_err = current_err;
        }

        /* Сбой вычитки (аудит M1, BUG-5): предупреждение печатается выше —
           один мониторинговый блок на каждый проход цикла, строго на
           изменение счётчика. Код 1 внутри рабочего цикла НЕ ставим: он
           останавливал запись из-за одной потерянной транзакции, тогда как
           FIFO датчика на месте и следующая вычитка возможна; для сбоя
           транзакции существует отложенный сброс handle_capture_reset()
           (Docs/02 §4 «Сброс при сбое SPI/DMA», D1.2a). Фатальным сбой
           захвата остаётся только на этапе BOOT. */

        switch (g_state) {
        case STATE_IDLE:
            /* PB2 50 мс раз в 2.5 с (Docs/06 §1); на карту не пишем ничего */
            led_idle_update(now);

            if (pressed) {
                if (!g_card_present) {
                    /* Gate живой карты (Docs/05 §1, Docs/06 §3, этап D1.6):
                       PA8 подтверждён LOW >= 20 мс — сессию не открываем.
                       Выбрано сознательно: остаёмся в IDLE с обычным
                       сердцебиением, а НЕ уходим в код 2. Docs/06 §3 даёт код 2
                       для BOOT и для середины RECORDING; вечное мигание в IDLE
                       лишило бы прибор возможности начать запись после возврата
                       карты без перезапуска питания. Причина — в UART */
                    bsp_uart_printf("[IDLE] ERR: no card (PA8=0)\r\n");
                } else if (start_recording()) {
                    /* Новый файл + заголовок VLOG (Docs/04 §1.1, §1.2). Отказ —
                       остаёмся в IDLE, причина в UART (Docs/06 §3.2) */
                    g_state = STATE_RECORDING;
                    led_apply_state(g_state, now);
                    /* Счётчик сброшенных блоков обнулён ring_init() в
                       start_recording(): антифлуд-снимок обязан стартовать с 0,
                       иначе первый же проход RECORDING напечатал бы
                       «ring blocks dropped = 0» */
                    last_ring_ovr = 0u;
                    /* Отсчёт порога зависания (Docs/05 §2.3) стартует с момента
                       входа в сессию: g_blocks_written после старта = 0 */
                    last_progress_blocks = 0u;
                    last_progress_ms = now;
                }
            }
            break;

        case STATE_RECORDING: {
            bool session_end = false;

            /* Живая карта проверена этим же проходом цикла (card_detect_update,
               антидребезг 20 мс). Подтверждённое извлечение карты — самая
               срочная вещь в RECORDING: раньше потребителя, раньше L1
               (Docs/05 §1, Docs/06 §3 код 2, этап D1.6). card_removed_halt()
               не возвращает управление */
            if (!g_card_present) {
                card_removed_halt();
            }

            /* PB2 покоится выключен; вспышку 5 мс ставит write_ring_block()
               на каждый подтверждённый картой блок (Docs/06 §1) */
            led_recording_update(now);

            /* Монитор питания (этап M2.2, Docs/06 §2.1): не чаще 1 замера
               VREFINT в VDD_POLL_PERIOD_MS + живой/латчевый PVD на каждом
               проходе. Дешевле антидребезга карты и не трогает SPI1/DMA2,
               поэтому бюджет блока (Docs/03 §2.4) не удлиняет. Ставится РАНЬШЕ
               потребителя, чтобы флаг успел попасть в штамп этого блока */
            vdd_monitor_update(now);

            /* Потребитель (Docs/05 §2.2) gated состоянием: ОДИН блок за
               итерацию, включая stamp_block_header() с block_seq =
               g_blocks_written; sample_index публикует кольцо (снимок сетки
               ODR слота, D1.2b), флаги OVERFLOW/SENSOR_OVR — из слота,
               temp_i8 — из g_last_temp_i8 (Docs/04 §3) */
            if (ring_block_ready()) {
                switch (write_ring_block()) {
                case WRITE_OK:
                    break;

                case WRITE_FULL:
                    /* Docs/03 §2.5, Docs/06 §3.2: FR_OK при bw < btw — место
                       кончилось. Это НЕ сбой шины и НЕ код ошибки, и в лестницу
                       L1 оно не идёт: f_write уже вернул FR_OK. Штатный финал:
                       seal (бит PARTIAL) + f_sync + f_close -> STOPPED */
                    bsp_uart_printf("[RUN] FULL: card full at block %u\r\n",
                                    (unsigned int)g_blocks_written);
                    session_end = true;
                    break;

                case WRITE_FAILED:
                default:
                    /* L0 (3 попытки + abort_recover) исчерпана внутри
                       disk_write (Docs/03 §2.6 п.1). Теперь L1 уровнем выше —
                       он имеет право идти только здесь, когда f_write/f_sync
                       уже вернули ошибку и FatFs к диску не обращается
                       (Docs/03 §2.6 п.6). Повтор L1 — не более
                       L1_MAX_RECOVERIES раз (Docs/03 §2.6 п.4), после чего —
                       остановка записи и код 4 (Docs/03 §2.6 п.5, Docs/06 §3).
                       Файл закрыт внутри recover_session(), поэтому второй
                       проход терминальных f_sync/f_close не нужен. */
                    if (g_l1_recoveries >= L1_MAX_RECOVERIES) {
                        bsp_uart_printf("[RUN] ERR: card not recovered, L1 = %u, blocks = %u, errors = %u -> code 4\r\n",
                                        (unsigned int)g_l1_recoveries,
                                        (unsigned int)g_blocks_written,
                                        (unsigned int)g_write_errors);
                        fault_blink_code(4u);
                    }
                    if (!recover_session()) {
                        bsp_uart_printf("[RUN] ERR: L1 failed, blocks = %u, errors = %u -> code 4\r\n",
                                        (unsigned int)g_blocks_written,
                                        (unsigned int)g_write_errors);
                        fault_blink_code(4u);
                    }
                    g_l1_recoveries++;
                    /* Отсчёт порога зависания начинается заново: L1 сам
                       занимает время (по бюджету Docs/03 §2.4 он влезает в
                       4.0 с целиком), и кормёжка вернётся, когда tail снова
                       сдвинется */
                    last_progress_ms = now;
                    break;
                }
            }

            if (!session_end) {
                /* Отставание записи от захвата видно по кольцу: сброшенных
                   блоков нет — consumer успевает, есть — карта медленнее
                   профиля (Docs/03 §2.4). Печать — только на изменение
                   счётчика и только здесь: в IDLE/STOPPED переполнение кольца
                   штатно (данные там не нужны) и печататься не должно. */
                if (ring_overflow_count() != last_ring_ovr) {
                    last_ring_ovr = ring_overflow_count();
                    bsp_uart_printf("[RUN] WARN: ring blocks dropped = %u\r\n",
                                    (unsigned int)last_ring_ovr);
                }

                if (pressed) {
                    /* Штатная остановка кнопкой (Docs/06 §1.2) */
                    session_end = true;
                }
            }

            if (session_end) {
                stop_recording();
                g_state = STATE_STOPPED;
                led_apply_state(g_state, now);
            }
            break;
        }

        case STATE_STOPPED:
        default:
            /* PB2 горит ПОСТОЯННО (Docs/06 §1): файл закрыт, питание можно
               снимать. Файл сессии уже закрыт в stop_recording() */
            led_write(true);

            /* Извлечение карты здесь уже неопасно: файл закрыт, терять нечего
               (сам факт печатается строкой [RUN] WARN: card removed выше).
               Возврат в IDLE разрешён даже без карты — следующую сессию всё
               равно не откроет gate в STATE_IDLE (Docs/05 §1, этап D1.6) */
            if (pressed) {
                /* Возврат в IDLE (Docs/06 §1.2): следующая сессия — следующим
                   нажатием, с новым именем LOG_%04u.BIN */
                g_state = STATE_IDLE;
                led_apply_state(g_state, now);
                bsp_uart_printf("[STOP] -> IDLE\r\n");
            }
            break;
        }

        /* Кормление watchdog (Docs/05 §2.3, этап D1.4).
           BOOT, IDLE, STOPPED и циклы мигания кодов ошибки — безусловно.
           RECORDING — ТОЛЬКО при реальном прогрессе: сдвиг tail, то есть рост
           g_blocks_written. Кормёжка «потому что кольцо не полно» запрещена
           (находка A9). Циклы ожидания карты (diskio.c/wait_card_transfer,
           bsp_sdio.c/bsp_sdio_wait_transfer) кормят watchdog и дальше: легальная
           пауза карты не имеет права сама сбрасывать прошивку, а суммарно ladder
           по бюджету Docs/03 §2.4 влезает в 3500 мс < 4000 мс порога.

           Если WRITE_HANG_TIMEOUT_MS прошли без сдвига tail — это зависание
           карты: печать НАБЛЮДАЕМОЙ причины (Docs/06 §3.1: код f_write, число
           ошибок, застывший tail, счётчик сбоев захвата) и уход в код 4; сам
           цикл мигания кормит watchdog изнутри (Docs/05 §2.3), так что порядок
           наблюдаем: 4.0 с (код 4) < 5.12 с (наихудший IWDG) < 6.375 с (потеря
           данных в кольце). */
        if (g_state == STATE_RECORDING) {
            if (g_blocks_written != last_progress_blocks) {
                last_progress_blocks = g_blocks_written;
                last_progress_ms = now;
                bsp_iwdg_feed();
            } else if ((now - last_progress_ms) >= WRITE_HANG_TIMEOUT_MS) {
                bsp_uart_printf("[RUN] ERR: no card progress %u ms, tail stuck at block %u, f_write code %u, write errors %u, capture errors %u -> code 4\r\n",
                                (unsigned int)(now - last_progress_ms),
                                (unsigned int)g_blocks_written,
                                (unsigned int)g_last_write_fr,
                                (unsigned int)g_write_errors,
                                (unsigned int)bsp_capture_error_count());
                fault_blink_code(4u);
            }
        } else {
            bsp_iwdg_feed();
        }

        /* Низкое энергопотребление между прерываниями (этап M3, Docs/05 §1):
           IDLE/STOPPED спят всегда, RECORDING — только когда нет готового блока
           и нет запроса отложенного сброса. Решение принимается ПОСЛЕ
           обслуживания всех флагов этого прохода (кнопка PC13, Card Detect PA8,
           ring_block_ready(), g_capture_reset_req, мониторинг VDD), поэтому
           проспать готовую работу нечем (см. main_sleep_wait()). */
        main_sleep_wait();
    }
}
