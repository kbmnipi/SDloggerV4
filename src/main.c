/**
 * main.c — этап M1, настольная проверка платы: тактирование 84 МГц + BMI160 +
 * SPI1 DMA захват + SDIO/FatFs + тестовая запись одного блока 4096 байт.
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
 *                                    от APB2 = 84 МГц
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
 *   17) bsp_sdio_init()            — SDIO 4-bit 24 МГц + DMA2 Stream6/CH4 -> код 2
 *   18) f_mount(&fs, "", 1)        — монтирование FAT32 -> код 2 при ошибке
 *
 * Настольный тест (TEST.BIN — НЕ файл сессии, контейнер VLOG на него не
 * распространяется): TEST.BIN открывается на
 * FA_CREATE_ALWAYS|FA_WRITE, в него пишется ОДИН блок 4096 байт из D1 SRAM
 * (16 байт заголовка заполнены 0xAA, далее сквозной счётчик), далее f_sync +
 * f_close, 4 быстрые вспышки PB2. После теста — переход в IDLE (см. машину
 * состояний ниже), а цикл захвата датчика работает во всех состояниях
 * (Docs/02 §4 п.1..4, Docs/05 §2 п.1):
 *   INT1 (или флаг TIM2 каждые 10 мс) -> bsp_capture_start_dma(spi_rx_buf):
 *   Quiesce -> FIFO_LENGTH -> N = min(fifo_bytes, 252) кратно 7 -> DMA RX/TX;
 *   разбор фреймов и складывание в кольцо — В прерывании завершения DMA
 *   (bsp_capture_parse_last_packet), главный цикл перезапускает вычитку и
 *   обслуживает consumer-запись на карту (D1.3, ниже).
 * Этот цикл так же удерживает весь путь захвата от линкерского --gc-sections.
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
 * Ещё НЕ делаются (следующие шаги): извлечение карты в середине записи
 * (PA8, антидребезг 20 мс) -> seal + STOPPED/ERROR — D1.6, удаление настольного
 * TEST.BIN и вспышек «успех» — D1.6, флаги SENSOR_OVR/VDD_LOW и реальная
 * temp_i8 (Docs/04 §3.1, §3).
 *
 * Машина состояний M2 (Docs/05 §1 «Вариант А», Docs/06 §1, §1.2):
 *   BOOT      — самодиагностика и настольный тест пути записи, ниже;
 *               в конце BOOT: build_file_header() + button_init() -> IDLE.
 *   IDLE      — PB2 вспышка 50 мс раз в 2.5 с; на SD не пишем; захват датчика
 *               продолжается (FIFO вычитается, чтобы датчик не переполнялся),
 *               данные в кольце просто выбрасываются: ring_init() при старте.
 *   RECORDING — нажатие PC13 открыло новый LOG_%04u.BIN, заголовок VLOG
 *               записан и f_sync-нут, block_seq = 0, sample_index = 0;
 *               потребитель пишет блоки; PB2 покоится ВЫКЛЮЧЕН и вспыхивает
 *               5 мс на каждый подтверждённый картой блок (решение владельца —
 *               отменило прежнюю норму «LED выключен в RECORDING», Docs/06 §1);
 *               нажатие PC13 -> stop_recording().
 *   STOPPED   — ring_seal_partial() (бит PARTIAL), остаток кольца дописан,
 *               f_sync + f_close; PB2 горит ПОСТОЯННО; нажатие PC13 -> IDLE
 *               (следующее нажатие начнёт новую сессию с новым именем файла).
 * Кнопка опрашивается button_pressed() (src/bsp_button.c) антидребезгом 30 мс,
 * одно событие на физическое нажатие (Docs/05 §1).
 *
 * Индикация (Docs/06_error.md):
 *   код 1 (1 вспышка/3 с) -> нет ответа от акселерометра либо сбой SPI1/DMA2
 *                             на этапе инициализации (BOOT)
 *   код 2 (2 вспышки/3 с) -> сбой BOOT по карте: SDIO не поднялся либо f_mount
 *                             с ошибкой (Docs/06 §2 п.2, §3)
 *   код 4 (4 вспышки/3 с) -> сбой записи во время работы: f_write, f_sync или
 *                             f_close вернули ошибку (Docs/06 §3, код 4)
 *   штатные рисунки IDLE/RECORDING/STOPPED — см. машину состояний выше;
 *   служебный рисунок «PB2 переключается на каждый принятый DMA-пакет» УБРАН:
 *   он ломал сердцебиение IDLE, постоянный свет STOPPED и смысл вспышки на
 *   блок в RECORDING (Docs/06 §1.1). Вспышки «карта смонтирована» (3) и
 *   «тест записи пройден» (4) остались как настольные до этапа D1.6.
 *
 * Сбой вычитки в рабочем цикле (аудит M1, BUG-5) НЕ переводит сессию в код 1:
 * транзакция потеряна локально, FIFO датчика на месте. Такой случай поднимает
 * bsp_capture_error_count() и печатается строкой "[RUN] ERR: capture errors",
 * ТОЛЬКО на изменение счётчика и с кодом bsp_capture_last_error()
 * (расшифровка кодов — bsp_capture.h), захват продолжается.
 */

#include "stm32f4xx_hal.h"

#include "drv_bmi160.h"
#include "bsp_button.h"
#include "bsp_capture.h"
#include "bsp_iwdg.h"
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

/* Быстрые вспышки подтверждения: карта смонтирована / тест записи пройден */
#define MOUNT_OK_FLASHES 3u
#define TEST_OK_FLASHES 4u
#define OK_FLASH_MS 100u

/* Настольный тест: имя в 8.3 (_USE_LFN = 0 в ffconf.h) и один блок 4096 Б
   = 8 секторов FatFs за один вызов f_write (Docs/03 §2).
   TEST.BIN — НЕ файл сессии (Docs/05 §3 M1), поэтому FA_CREATE_ALWAYS здесь
   допустим как сброс тестового файла. Docs/04 §1.1 запрещает FA_CREATE_ALWAYS
   для файла сессии (truncate, lib/FatFs/ff.c:3363) и относит правку этой
   строки к этапу D1.6.
   TODO (Docs/04 §1.1, Docs/01 §5.2): FA_CREATE_ALWAYS убирается на этапе D1.6. */
#define TEST_FILE_NAME "TEST.BIN"
#define TEST_WRITE_BYTES BSP_SDIO_BLOCK_BYTES

/* 16 байт — размер заголовка блока VLOG (Docs/04 §3): в тесте он заполнен
   константой, чтобы на PC было видно границу заголовка и сквозного счётчика */
#define TEST_HEADER_BYTES 16u
#define TEST_HEADER_FILL 0xAAu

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

/* Значения полей формата: соответствуют конфигурации датчика (Docs/02 §4 п.5) */
#define VLOG_SAMPLE_RATE_HZ 1600u
#define VLOG_FS_G 16u
#define VLOG_LSB_PER_G 2048u
#define VLOG_ACC_CONF 0x1Cu
#define VLOG_ACC_RANGE 0x0Cu
#define VLOG_FIFO_CONFIG_0 0x0Eu
#define VLOG_FIFO_CONFIG_1 0x50u
#define VLOG_SENSOR_CHIP_ID BMI160_CHIP_ID

/* --- заголовок блока (M2, Docs/04 §3) --- */
#define VLOG_BLOCK_SEQ_OFF 0x00u        /* u32: 0, 1, 2, ... */
#define VLOG_SAMPLE_INDEX_OFF 0x04u     /* u32: позиция в сетке ODR (находка A19) */
#define VLOG_SAMPLE_COUNT_OFF 0x08u     /* u16: 680 для целых блоков */
#define VLOG_FLAGS_OFF 0x0Au            /* u8: биты 3..0, резерв 7..4 обязан быть 0 */
#define VLOG_FLAG_OVERFLOW 0x01u        /* бит 0: блоки, сброшенные кольцом (§3.1) */
#define VLOG_FLAG_PARTIAL 0x04u         /* бит 2: неполный последний блок (§3.1, seal) */
#define VLOG_TEMP_I8_OFF 0x0Bu          /* i8: температура датчика в °C, точность ±1 °C */
#define VLOG_BLOCK_CRC_OFF 0x0Cu        /* u32: CRC32 от байт 0x10..0xFFF (§3.2) */
#define VLOG_PAYLOAD_SIZE (RING_BLOCK_SIZE - RING_HEADER_SIZE) /* 4080 Б */

/* temp_i8 = 23 °C — ВРЕМЕННОЕ ЗНАЧЕНИЕ (dummy): регистр температуры датчика
   (TEMP8, Docs/02 §5) bsp_capture ещё не передаёт потребителю. Реальное значение
   подключается вместе с флагом SENSOR_OVR (этап D1.2/D1.3). */
#define VLOG_TEMP_I8_DUMMY 23

/* Кто выставляет биты flags (Docs/04 §3.1):
   бит 0 OVERFLOW  — ring_overflow_count(), реализован ниже;
   бит 1 SENSOR_OVR — bsp_capture_sensor_ovr_count() / skip-кадр 0x40 (D1.2/D1.3);
   бит 2 PARTIAL   — ring_seal_partial() при штатном STOPPED (Docs/05 §1);
   бит 3 VDD_LOW   — монитор питания VREFINT/PVD (Docs/06 §2.1).
   Каждый из них обязан попасть в заголовок на своём этапе, а не молчать
   (rules/03-discipline «No silent failures»). */

/* Тестовый блок 4096 байт. f_write -> disk_write -> HAL_SD_WriteBlocks_DMA,
   поэтому буфер обязан лежать в D1 SRAM и быть выровнен по 4 (Docs/01 §5,
   Docs/03 §1); проверка буфера в lib/FatFs/diskio.c иначе вернёт RES_PARERR */
static uint8_t test_block[TEST_WRITE_BYTES] __attribute__((section(".d1ram"), aligned(4)));

/* Буфер заголовка файла VLOG (Docs/04 §2): заполняется и отдаётся в f_write
   ОДИН раз сразу после f_open, поэтому в DMA не участвует сам — но f_write
   идёт через disk_write -> HAL_SD_WriteBlocks_DMA, и проверка адреса в
   lib/FatFs/diskio.c требует D1 SRAM + aligned(4) (Docs/01 §5). */
static uint8_t log_file_header[VLOG_FILE_HEADER_SIZE] __attribute__((section(".d1ram"), aligned(4)));

/* Контекст тома FatFs: FATFS и FIL содержат по секторному буферу 512 Б и
   участвуют в DMA-путях чтения/записи (fs.win при f_mount/FAT, test_file.buf
   при доменных и недостроенных секторах), поэтому Docs/01 §5 требует их в
   D1 SRAM ЯВНО. .d1ram вместо прежнего простого static в .bss: физически они
   и так стояли в D1 (аудит M1, map: fs @0x2000073C), но теперь их размещение
   покрывается ASSERT линковщика (ld:206-207 ловят выход за D1 на сборке, а не
  _RES_PARERR в рантайме) и обнулением стартовым циклом _sbss.._ebss
   (_ebss = _ed1ram, тот же растянутый диапазон). */
static FATFS fs __attribute__((section(".d1ram"), aligned(4)));
static FIL test_file __attribute__((section(".d1ram"), aligned(4)));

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

/* Снимок ring_overflow_count() на момент последнего сдвига tail (Docs/04 §3.1,
   бит 0 OVERFLOW): прирост счётчика между блоками = сброшенные производителем
   блоки, флаг обязан попасть в СЛЕДУЮЩИЙ публикуемый блок, а не молчать.
   Это НЕ DMA-контекст: обычная .bss (Docs/01 §5). */
static uint32_t g_ring_ovr_at_last_advance;

/* Последний код FatFs сбойной записи (антифлуд UART): сравнение «изменился ли
   код» живёт в write_ring_block(), которую вызывают и рабочий цикл RECORDING,
   и остановка сессии, — поэтому счётчик файл-области, не локальный static. */
static FRESULT g_last_write_fr;

/* Сколько раз L1 уже выполнен в ТЕКУЩЕЙ сессии (Docs/03 §2.6 п.4: не более
   L1_MAX_RECOVERIES). Обнуляется при старте сессии: счётчик относится к
   файлу/сессии, а не к времени жизни прошивки. */
static uint32_t g_l1_recoveries;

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

/* Приёмный буфер DMA-вычитки FIFO_DATA. Участвует в DMA2 Stream0 -> только
   D1 SRAM, выравнивание 4 (Docs/01 §5) */
static uint8_t spi_rx_buf[BSP_CAPTURE_BUF_SIZE] __attribute__((section(".d1ram"), aligned(4)));

/* TIM2 — страховочный опрос датчика каждые 10 мс (Docs/01 §3, Docs/02 §4):
   потерянный фронт INT1 не должен останавливать захват. */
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
 *   2 — проблема с SD-картой на этапе BOOT: SDIO не инициализирован либо
 *       f_mount с ошибкой (Docs/06 §2 п.2, §3)
 *   4 — сбой записи во время работы: f_write / f_sync / f_close (Docs/06 §3)
 */
static void fault_blink_code(uint32_t flash_count)
{
    uint32_t rest;

    while (1) {
        /* Каждая итерация начинается с кормления: watchdog запущен (IWDG
           включается до test-записи) или ещё не запущен (feed безвреден) —
           цикл обязан мигать вечно по Docs/06 §3, а не уходить в reset. */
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
    /* Docs/06_error.md §3: карта не вставлена, SDIO не поднялся или не FAT32 */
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

/**
 * Заполнить тестовый блок: первые 16 байт (размер заголовка блока VLOG по
 * Docs/04 §3) константой 0xAA, далее сквозной счётчик по модулю 256. Такая
 * картина на PC сразу показывает: пропущенный сектор (разрыв счёта на 512),
 * сдвиг данных (смещение счёта) и подмену сектора (повтор участка).
 */
static void fill_test_block(void)
{
    for (uint32_t i = 0u; i < TEST_WRITE_BYTES; i++) {
        test_block[i] = (i < TEST_HEADER_BYTES) ? (uint8_t)TEST_HEADER_FILL : (uint8_t)i;
    }
}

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

    vlog_put_u32(&log_file_header[VLOG_HDR_CRC_OFF],
                 crc32_update(0xFFFFFFFFu, log_file_header, VLOG_HDR_CRC_COVER) ^ 0xFFFFFFFFu);
}

/**
  * Заполнить 16-байтный заголовок блока (Docs/04 §3).
  *   block_seq      — счётчик целых блоков, первый блок данных = 0;
  *   sample_index   — номинальная позиция в сетке ODR (находка A19). На этом
  *                    этапе потерь нет, поэтому строго k * 680; когда
  *                    производитель начнёт учитывать потерянные сэмплы, шаг
  *                    становится 1 + lost (правило §3: lost >= 0);
  *   sample_count   — 680 для целого блока; 1..679 для PARTIAL-блока, который
  *                    опубликовал ring_seal_partial(). Значение передаётся
  *                    ЯВНО (из ring_sealed_samples()), иначе stamp затёр бы
  *                    счётчик seal'а и нарушил проверку Docs/04 §3.2 п.3;
  *   flags          — бит 0 OVERFLOW: кольцо сообщило о сброшенном блоке после
  *                    последнего сдвига tail -> флаг идёт в СЛЕДУЮЩИЙ
  *                    публикуемый блок (Docs/04 §3.1); бит 2 PARTIAL — seal
  *                    (Docs/04 §3.1); биты 1, 3 — на своих этапах
  *                    (см. define VLOG_FLAGS_OFF выше);
  *   temp_i8        — 23 °C, временное значение (реальный пересчёт температуры
  *                    датчика — Docs/02 §5, bsp_capture его ещё не передаёт);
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
    vlog_put_u32(&block[VLOG_SAMPLE_INDEX_OFF], block_seq * RING_SAMPLES_PER_BLOCK);
    vlog_put_u16(&block[VLOG_SAMPLE_COUNT_OFF], sample_count);
    block[VLOG_FLAGS_OFF] = flags;
    block[VLOG_TEMP_I8_OFF] = (uint8_t)VLOG_TEMP_I8_DUMMY;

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
 * в заголовок вместо 680 (Docs/04 §3.2 п.3).
 *
 * Внутри f_write работает L0 — 3 попытки с abort_recover (Docs/03 §2.6 п.1,
 * lib/FatFs/diskio.c). Сюда возвращается FR_DISK_ERR, и лестница продолжается
 * уровнем выше (recover_session()).
 */
static write_result_t write_ring_block(void)
{
    uint8_t *block_ptr = ring_tail_ptr();
    uint32_t ovr = ring_overflow_count();
    uint32_t svc_start = HAL_GetTick();
    uint16_t sealed = ring_sealed_samples();
    uint16_t sample_count = RING_SAMPLES_PER_BLOCK;
    uint8_t flags = 0u;
    uint32_t svc;
    UINT bw = 0u;
    FRESULT wr;

    /* Docs/04 §3.1 бит 0: кольцо сбросило блок после последнего подтверждения
       записи -> OVERFLOW в этот (следующий) блок */
    if (ovr != g_ring_ovr_at_last_advance) {
        flags |= VLOG_FLAG_OVERFLOW;
    }

    /* Docs/04 §3.1 бит 2: слот tail — опубликованный seal'ом PARTIAL-блок */
    if (sealed != 0u) {
        sample_count = sealed;
        flags |= VLOG_FLAG_PARTIAL;
    }

    stamp_block_header(block_ptr, g_blocks_written, sample_count, flags);

    bsp_iwdg_feed();
    wr = f_write(&test_file, block_ptr, (UINT)RING_BLOCK_SIZE, &bw);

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
    /* Флаг OVERFLOW отдан этому блоку: снимок счётчика переносится на момент
       подтверждения записи (следующий блок стартует с 0 по бит 0) */
    g_ring_ovr_at_last_advance = ovr;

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
        wr = f_sync(&test_file);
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
    (void)f_sync(&test_file);
    (void)f_close(&test_file);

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
    fr = f_open(&test_file, g_log_name, FA_OPEN_EXISTING | FA_WRITE);
    if (fr != FR_OK) {
        bsp_uart_printf("[L1] ERR: f_open failed (%u)\r\n", (unsigned int)fr);
        return false;
    }

    fr = f_lseek(&test_file, test_file.obj.objsize);
    if (fr != FR_OK) {
        bsp_uart_printf("[L1] ERR: f_lseek failed (%u)\r\n", (unsigned int)fr);
        (void)f_close(&test_file);
        return false;
    }

    bsp_uart_printf("[L1] OK: resuming at byte %lu\r\n", (unsigned long)test_file.obj.objsize);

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
    g_ring_ovr_at_last_advance = ring_overflow_count(); /* 0 после ring_init */
    g_l1_recoveries = 0u;
    g_service_max_ms = 0u;
    g_service_total_ms = 0u;
    g_service_warn_shown = false;
    g_log_name[0] = '\0';

    bsp_iwdg_feed();
    fr = open_next_log_file(&test_file, g_log_name);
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
    fr = f_write(&test_file, log_file_header, (UINT)VLOG_FILE_HEADER_SIZE, &bw);
    if (fr != FR_OK || bw != (UINT)VLOG_FILE_HEADER_SIZE) {
        bsp_uart_printf("[REC] ERR: file header write failed (%u, bytes=%u)\r\n",
                        (unsigned int)fr, (unsigned int)bw);
        (void)f_close(&test_file);
        fault_blink_code(4u);
    }

    bsp_iwdg_feed();
    fr = f_sync(&test_file);
    if (fr != FR_OK) {
        bsp_uart_printf("[REC] ERR: file header sync failed (%u)\r\n", (unsigned int)fr);
        (void)f_close(&test_file);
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
    fr = f_sync(&test_file);
    if (fr != FR_OK) {
        bsp_uart_printf("[STOP] ERR: f_sync failed (%u)\r\n", (unsigned int)fr);
    }

    bsp_iwdg_feed();
    fr = f_close(&test_file);
    if (fr != FR_OK) {
        /* FAT/DIR не дописаны: данные блоков на карте, но размер файла по FAT
           мог не соврать — код 4 по Docs/06 §3 не ставим (лестница D1.4),
           теряем только метаданные закрытия; случай печатается */
        bsp_uart_printf("[STOP] ERR: f_close failed (%u)\r\n", (unsigned int)fr);
    }

    /* Итог сессии (Docs/06 §4: имя файла, кол-во блоков, переполнения, причина
       остановки). Время обслуживания блоков — замер бюджета Docs/03 §2.4 и
       ответ на открытый пункт приёмки M1 («замерного лога пауз CMD13 нет») */
    bsp_uart_printf("[STOP] LOG file: %s, blocks = %u, write errors = %u, L1 = %u, ring dropped = %u, svc max = %u ms, svc avg = %u ms\r\n",
                    g_log_name, (unsigned int)g_blocks_written, (unsigned int)g_write_errors,
                    (unsigned int)g_l1_recoveries, (unsigned int)ring_overflow_count(),
                    (unsigned int)g_service_max_ms,
                    (unsigned int)(g_blocks_written != 0u ? (g_service_total_ms / g_blocks_written)
                                                          : 0u));
    g_log_name[0] = '\0';
}

/**
 * TIM2 — страховочный опрос датчика: update-флаг каждые 10 мс (Docs/01 §3,
 * Docs/02 §4 "Страховка по таймеру"). Если фронт FWM на PB5 потерян, главный
 * цикл всё равно раз в 10 мс попробует вычитку (g_tim2_poll_flag).
 *
 * Регистры CMSIS заданы напрямую, а не через HAL_TIM: модуль HAL TIM в
 * lib/stm32f4xx_hal_conf.h сознательно ВЫКЛЮЧЕН (HAL_TIM_MODULE_ENABLED
 * закомментирован) и включать его ради одного флага нельзя — это htim2 с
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

int main(void)
{
    uint8_t chip_id;
    FRESULT fr;
    UINT bw;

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

    if (!drv_bmi160_spi_init()) {
        bsp_uart_printf("[BOOT] ERR: SPI1 init failed\r\n");
        fault_blink_code1();
    }

    chip_id = drv_bmi160_init_sensor();
    bsp_uart_printf("[BOOT] BMI160 CHIP_ID: 0x%02X\r\n", (unsigned int)chip_id);

    if (chip_id != BMI160_CHIP_ID) {
        bsp_uart_printf("[BOOT] ERR: CHIP_ID != 0xD1\r\n");
        fault_blink_code1();
    }

    ring_init();

    /* Акселерометр в Normal Mode + профиль 1600 Гц / OSR2 / +/-16 g (Docs/02 §4 п.5).
       Строго ДО конфигурации FIFO: без Normal Mode FIFO не заполняется и
       порог FWM никогда не поднимает INT1 (PB5). */
    if (!drv_bmi160_start_accel()) {
        bsp_uart_printf("[BOOT] ERR: accel Normal Mode failed\r\n");
        fault_blink_code1();
    }

    /* FIFO: watermark 56 байт, acc+header, FWM -> INT1 (PB5), Flush FIFO */
    if (!drv_bmi160_configure_fifo()) {
        bsp_uart_printf("[BOOT] ERR: FIFO config failed\r\n");
        fault_blink_code1();
    }

    bsp_capture_dma_init();  /* DMA2 Stream0/CH3 = SPI1_RX, Stream3/CH3 = SPI1_TX */
    bsp_capture_exti_init(); /* PB5 = EXTI5, нарастающий фронт, NVIC приоритет 6  */
    tim2_10ms_init();        /* TIM2 flag каждые 10 мс — страховка опроса (Docs/01 §3) */

    if (bsp_capture_error_count() != 0u) {
        bsp_uart_printf("[BOOT] ERR: SPI1 DMA/EXTI failed\r\n");
        fault_blink_code1();
    }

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

    /* SDIO 4-bit + DMA2 Stream6/CH4 (Docs/03 §1-2), код 2 при любой проблеме
       с картой (Docs/06 §3) */
    bsp_iwdg_feed();
    if (!bsp_sdio_init()) {
        bsp_uart_printf("[BOOT] ERR: SDIO init failed\r\n");
        fault_blink_code2();
    }

    /* f_mount(&fs, "", 1): третий аргумент 1 = монтировать том сразу, т.е.
       читать MBR/BOOT-сектор прямо здесь. Путь "" = логический диск 0
       (_VOLUMES = 1, ffconf.h) */
    bsp_iwdg_feed();
    fr = f_mount(&fs, "", 1u);
    if (fr != FR_OK) {
        bsp_uart_printf("[BOOT] ERR: f_mount failed (%u)\r\n", (unsigned int)fr);
        fault_blink_code2();
    }

    bsp_uart_printf("[BOOT] SDIO init and Mount OK\r\n");

    /* 3 быстрые вспышки PB2 — карта смонтирована (Docs/06 §2: штатно IDLE
       мигает раз в 2.5 с, но состояние кнопки PC13 появляется позже) */
    bsp_iwdg_feed();
    for (uint32_t i = 0u; i < MOUNT_OK_FLASHES; i++) {
        HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);
        HAL_Delay(OK_FLASH_MS);
        HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);
        HAL_Delay(OK_FLASH_MS);
    }

    /* --- настольный тест пути записи: один блок 4096 байт в TEST.BIN --- */
    bsp_uart_printf("[BOOT] Writing test file...\r\n");

    fill_test_block();

    /* FA_CREATE_ALWAYS = создать заново (или стереть старый TEST.BIN),
       FA_WRITE = запись. Имя 8.3 — _USE_LFN = 0 в ffconf.h */
    bsp_iwdg_feed();
    fr = f_open(&test_file, TEST_FILE_NAME, FA_CREATE_ALWAYS | FA_WRITE);
    if (fr != FR_OK) {
        bsp_uart_printf("[TEST] ERR: f_open failed (%u)\r\n", (unsigned int)fr);
        fault_blink_code2();
    }

    /* 4096 байт = 8 секторов FatFs за один вызов, т.е. один HAL_SD_WriteBlocks_DMA
       (Docs/03 §2). Файл начинается с границы кластера (кластер 32 КБ), поэтому
       FatFs не дробит этот запрос */
    bw = 0u;
    bsp_iwdg_feed();
    fr = f_write(&test_file, test_block, TEST_WRITE_BYTES, &bw);
    if (fr != FR_OK || bw != (UINT)TEST_WRITE_BYTES) {
        bsp_uart_printf("[TEST] ERR: f_write failed (%u, bytes=%u)\r\n", (unsigned int)fr,
                        (unsigned int)bw);
        /* Сбой записи во время работы — код 4 (Docs/06 §3), а не код 2 */
        fault_blink_code(4u);
    }

    bsp_uart_printf("[TEST] Write successful, bytes written: %u\r\n", (unsigned int)bw);

    /* f_sync — добить данные из окна FatFs на карту, f_close — дописать FAT/DIR.
       Обе проверяются: молчаливая потеря данных на этом тесте недопустима */
    bsp_iwdg_feed();
    fr = f_sync(&test_file);
    if (fr != FR_OK) {
        bsp_uart_printf("[TEST] ERR: f_sync failed (%u)\r\n", (unsigned int)fr);
        /* Сбой сброса FAT/DIR на карту — код 4 (Docs/06 §3) */
        fault_blink_code(4u);
    }

    bsp_iwdg_feed();
    fr = f_close(&test_file);
    if (fr != FR_OK) {
        bsp_uart_printf("[TEST] ERR: f_close failed (%u)\r\n", (unsigned int)fr);
        /* Сбой закрытия файла (FAT/DIR не дописаны) — код 4 (Docs/06 §3) */
        fault_blink_code(4u);
    }

    bsp_uart_printf("[TEST] File write OK\r\n");

    /* 4 быстрые вспышки PB2 — путь записи пройден полностью */
    bsp_iwdg_feed();
    for (uint32_t i = 0u; i < TEST_OK_FLASHES; i++) {
        HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);
        HAL_Delay(OK_FLASH_MS);
        HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);
        HAL_Delay(OK_FLASH_MS);
    }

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
    g_state = STATE_IDLE;
    led_apply_state(g_state, HAL_GetTick());
    bsp_uart_printf("[BOOT] IDLE: press PC13 to record\r\n");

    /* --- рабочий цикл: производитель в прерываниях + потребитель (D1.3) +
       машина состояний IDLE/RECORDING/STOPPED (Docs/05 §1, Docs/06 §1, §1.2) ---
       Захват (Docs/02 §4 п.1..4, Docs/05 §2 п.1): INT1 (или флаг TIM2 каждые
       10 мс) -> bsp_capture_start_dma(): Quiesce -> FIFO_LENGTH ->
       N = min(fifo_bytes, 252) кратно 7 -> DMA RX/TX. Разбор фреймов и
       складывание в кольцо — В прерывании завершения приёма. Здесь только
       запуск следующей вычитки. Динамика FIFO читается заново каждый заход.
       Вычитка сознательно НЕ остановлена в IDLE/STOPPED: FIFO датчика (1024 Б)
       обязан вычитаться и в покое, иначе датчик переполняет его сам; данные,
       накопленные в кольце вне RECORDING, не пишутся на карту, а выбрасываются
       ring_init() при старте сессии ( Docs/06 §1.2, Docs/05 §1).
       Потребитель (Docs/05 §2.2, находка B5) — в ветке RECORDING ниже: ОДИН
       блок за итерацию (write_ring_block()). Захват и запись не блокируют друг
       друга: вычитка не ждёт карту (SPI1-DMA в прерываниях), карта не ждёт
       датчика (кольцо 16 слотов = 15 целых блоков = 6.375 с запаса,
       Docs/05 §2.1), поэтому f_write спокойно берёт свой бюджет карты (до
       450 мс на блок, Docs/03 §2.4), а датчик продолжает наполнять кольцо.
       Кнопка PC13 опрашивается каждый проход: button_pressed() отдаёт одно
       событие на физическое нажатие, антидребезг 30 мс (src/bsp_button.c).
       Этот цикл так же удерживает весь путь захвата от линкерского
       --gc-sections. */
    while (1) {
        uint32_t now = HAL_GetTick();
        bool pressed = button_pressed();
        bool need_capture;

        /* Проверка и сброс флагов — ОДНА атомарная операция (аудит M1, K3).
           INT1 датчика — УРОВЕНЬ (Active HIGH), а EXTI настроен на нарастающий
           фронт: если EXTI9_5_IRQHandler успеет взвести g_int1_triggered между
           чтением и обнулением, флаг будет потерян, а новых фронтов не будет
           никогда (линия уже HIGH) — захват вставал навечно при полном FIFO.
           Критическая секция = 4 инструкции, захвату это не мешает. Страховой
           флаг TIM2 (10 мс, Docs/01 §3) снимается в той же секции. */
        __disable_irq();
        need_capture = g_int1_triggered || g_tim2_poll_flag;
        g_int1_triggered = false;
        g_tim2_poll_flag = false;
        __enable_irq();

        if (need_capture) {
            /* Длину выбирает сам модуль захвата (Docs/02 §4 п.2..4). Молчаливый
               false — это "вычитка ещё в полёте" (g_dma_busy) либо "FIFO меньше
               одного фрейма" (Docs/02 §4 п.3): буфер в обоих случаях не заполнялся,
               разбирать его по прежней длине нельзя (аудит M1, V1). */
            (void)bsp_capture_start_dma(spi_rx_buf);

            /* [RUN] ERR — только на ИЗМЕНЕНИЕ счётчика (стоп флуда): рост
               счётчика на каждой итерации печатался бы каждый цикл.
               Код bsp_capture_last_error() говорит, ГДЕ именно сорвалось;
               INT1s: 0 = датчик не поднимает FWM (винят конфиг FIFO/INT),
               >0 = прерывания есть, ломается путь запуска DMA/SPI;
               FIFO: последний прочитанный FIFO_LENGTH (65535 = само чтение
               0x22..0x23 сорвалось, 0 = FIFO пуст). */
            uint32_t current_err = bsp_capture_error_count();
            if (current_err != last_capture_err) {
                bsp_uart_printf("[RUN] ERR: capture errors = %u, code = %u, INT1s = %u, FIFO = %u\r\n",
                                (unsigned int)current_err,
                                (unsigned int)bsp_capture_last_error(),
                                (unsigned int)bsp_capture_int1_count(),
                                (unsigned int)bsp_capture_last_fifo_len());
                last_capture_err = current_err;
            }
        }

        /* Разбор принятого пакета уже выполнен в DMA2_Stream0_IRQHandler через
           bsp_capture_parse_last_packet() (Docs/05 §2 п.1) — до того, как сюда
           добрался бы перезапуск DMA в тот же spi_rx_buf (аудит M1, BUG-2).
           Прежний служебный рисунок «PB2 переключается на каждый принятый
           пакет» УБРАН (Docs/06 §1.1): он ломал сердцебиение IDLE, постоянный
           свет STOPPED и вспышку на подтверждённый блок в RECORDING. Флаг
           остался признаком завершённой транзакции — проверка сбоя ниже. */
        if (g_dma_done) {
            g_dma_done = false;

            /* Сбой мог родиться в прерывании TC (разбор пакета, код 4/9) уже
               после проверки в блоке запуска — проверяем и здесь, по той же
               схеме «только на изменение», с теми же диагностическими полями */
            uint32_t current_err = bsp_capture_error_count();
            if (current_err != last_capture_err) {
                bsp_uart_printf("[RUN] ERR: capture errors = %u, code = %u, INT1s = %u, FIFO = %u\r\n",
                                (unsigned int)current_err,
                                (unsigned int)bsp_capture_last_error(),
                                (unsigned int)bsp_capture_int1_count(),
                                (unsigned int)bsp_capture_last_fifo_len());
                last_capture_err = current_err;
            }
        }

        /* Сбой вычитки (аудит M1, BUG-5): предупреждение печатается выше —
           в блоках запуска и завершения, строго на изменение счётчика.
           Код 1 внутри рабочего цикла НЕ ставим: он останавливал запись из-за
           одной потерянной транзакции, тогда как FIFO датчика на месте и
           следующая вычитка возможна. Фатальным сбой захвата остаётся только
           на этапе BOOT. */

        switch (g_state) {
        case STATE_IDLE:
            /* PB2 50 мс раз в 2.5 с (Docs/06 §1); на карту не пишем ничего */
            led_idle_update(now);

            if (pressed) {
                /* Новый файл + заголовок VLOG (Docs/04 §1.1, §1.2). Отказ —
                   остаёмся в IDLE, причина в UART (Docs/06 §3.2) */
                if (start_recording()) {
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

            /* PB2 покоится выключен; вспышку 5 мс ставит write_ring_block()
               на каждый подтверждённый картой блок (Docs/06 §1) */
            led_recording_update(now);

            /* Потребитель (Docs/05 §2.2) gated состоянием: ОДИН блок за
               итерацию, включая stamp_block_header() с block_seq =
               g_blocks_written и sample_index = k * 680 (Docs/04 §3) */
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
    }
}
