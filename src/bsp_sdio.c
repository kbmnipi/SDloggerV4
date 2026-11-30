/**
 * bsp_sdio.c — MicroSD на SDIO 4-bit + DMA2 Stream6/Channel 4 (Docs/03 §1-2).
 *
 * Тактирование SDIOCLK = PLL48CK 48 МГц (PLLQ = 7, main.c). Инициализация карты
 * и переход в 4 бит идут на SDIO_CK = 48 / (118 + 2) = 400 кГц
 * (SDIO_CLOCK_DIV_INIT = SDIO_INIT_CLK_DIV), переносы данных — на
 * 48 / (0 + 2) = 24 МГц (Docs/01 §2, Docs/03 §2.2).
 *
 * Приоритеты (Docs/03 §1): приоритет самого DMA-потока SDIO = MEDIUM, т.е.
 * строго ниже SPI1_RX/SPI1_TX (VERY_HIGH) — это про арбитраж DMA2, а не про
 * NVIC. В NVIC прерывание завершения потока обязано быть ВЫШЕ прерывания
 * самой SDIO-шины (ниже числом): транзакцию доводит до READY колбэк DMA
 * (SD_DMATransmitCplt -> SD_EndTransfer -> HAL_SD_TxCpltCallback), и TC
 * потока не должен ждать разбора SDIO-флагов, иначе HAL_SD_GetCardState() и
 * следующая запись стартуют с джиттером (аудит SDIO, M1):
 *   DMA2_Stream6 = 5, SDIO = 6.
 * Захват датчика от этого не страдает: SPI1_RX (DMA2_Stream0) тоже 5, а при
 * равном приоритете NVIC решает номер вектора — 56 (DMA2_Stream0_IRQn) <
 * 69 (DMA2_Stream6_IRQn), т.е. вычитка FIFO выбирается первой; EXTI INT1 = 6
 * и SDIO = 6 — тоже равны, и там EXTI выигрывает по номеру 23 < 49
 * (номера векторов — stm32f405xx.h, IRQn_Type).
 */

#include "bsp_sdio.h"

#include "bsp_uart.h"
#include "bsp_iwdg.h"

/* PC8..PC11 = D0..D3, PC12 = CK, PD2 = CMD, всё AF12 (Docs/01 §2) */
#define SDIO_GPIO_PORT GPIOC
#define SDIO_DATA_PINS (GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11)
#define SDIO_CLK_PIN GPIO_PIN_12
#define SDIO_CMD_PORT GPIOD
#define SDIO_CMD_PIN GPIO_PIN_2

/* Стандартный блок карты (Docs/03 §2). В HAL это BLOCKSIZE = 512U
   (stm32f4xx_hal_sd.c:289), но define локален .c-файлу HAL и в заголовки
   не вынесен — для явного SDMMC_CmdBlockLength() в BSP нужна своя копия */
#define SDIO_CARD_BLOCK_SIZE 512u

/* Card Detect слота (Docs/01 §2 "Card Detect": вход, обязательно GPIO_PULLUP,
   карта вставлена = HIGH). Механический переключатель слота NC-типа: без
   карты пин замкнут на GND. */
#define SDIO_CD_PORT GPIOA
#define SDIO_CD_PIN GPIO_PIN_8

/* SDIO_CK = SDIOCLK / (ClockDiv + 2): 48 МГц / (0 + 2) = 24 МГц — рабочая
   частота переносов данных (Docs/01 §2, Docs/03 §2.2) */
#define SDIO_CLOCK_DIV 0u

/* Делитель фазы инициализации и перехода в 4 бит — тот же, которым HAL держит
   лесенку CMD0..CMD7: SDIO_INIT_CLK_DIV = 0x76 = 118 ->
   SDIO_CK = 48 / (118 + 2) = 400 кГц (stm32f4xx_ll_sdmmc.h:723-724).
   Проверено по вендорскому HAL 1.28.3: SDIO_Init(hsd->Instance, hsd->Init)
   вызывается в КОНЦЕ лесенки (SD_InitCard, stm32f4xx_hal_sd.c:2752), т.е. ровно
   этим ClockDiv работают ACMD51 (чтение SCR в SD_FindSCR) и CMD55+ACMD6 (сам
   переход в 4 бит) внутри HAL_SD_ConfigWideBusOperation
   (stm32f4xx_hal_sd.c:2260..2298).
   Хронология сбоя: 24 МГц -> ErrorCode 0x8; 8 МГц -> 0xC при STA = 0x200.
   0x200 = SDIO_STA_STBITERR (stm32f405xx.h:10939-10940), НЕ SDIOIT (бит 22).
   В HAL ветка SD_FindSCR объявляет HAL_SD_ERROR_DATA_TIMEOUT по STBITERR тоже
   (#if defined(SDIO_STA_STBITERR), stm32f4xx_hal_sd.c:3157..3165) и снимает при
   этом только DTIMEOUT, поэтому STBITERR остаётся висеть в STA. 400 кГц —
   следующий шаг: окно SDIO-таймаутов данных и фронты на дорогах слота
   становятся в 20 раз длиннее по времени, чем на 8 МГц. */
#define SDIO_CLOCK_DIV_INIT ((uint32_t)SDIO_INIT_CLK_DIV)

/* ---------------------------------------------------------------
 * ДИАГНОСТИКА (SDIO-расследование, STBITERR на ACMD51)
 *
 * 1 = пробовать HAL_SD_ConfigWideBusOperation() (4 бит).
 * 0 = пропустить WideBus полностью, работать в 1 бит.
 *
 * НАЙДЕННЫЙ КОРЕНЬ ПРОБЛЕМЫ (по исходнику HAL 1.28.3 этой сборки):
 * hsd->Init.BusWide = SDIO_BUS_WIDE_4B приводит к тому, что static
 * SD_InitCard() в КОНЦЕ лесенки выполняет
 *   SDIO_Init(hsd->Instance, hsd->Init)   (stm32f4xx_hal_sd.c:2752)
 * и CLKCR.WIDBUS (биты 12:11) ставится = 01 (4 бит) ДО того, как карта
 * переключена командой ACMD6. Сам ACMD6 оттуда же, НО ПОСЛЕ чтения SCR:
 * HAL_SD_ConfigWideBusOperation -> SD_WideBus_Enable -> СНАЧАЛА
 * SD_FindSCR (stm32f4xx_hal_sd.c:3016 -> 3101): CMD16(8) + CMD55 +
 * SDIO_ConfigData(DPSM = ON, ширина по CLKCR) + ACMD51, и только если SCR
 * прочитан — CMD55+ACMD6 (3026..3033), и только затем SDIO_Init с
 * BusWide = WideMode (2292..2298).
 * Итог: чтение 64-бит SCR идёт DPSM в 4-битном режиме, когда карта ещё
 * в 1 бит: стартовый бит на DAT0 не совпадает со стартовым условием
 * 4-битного приёмника (по SD-спецификации старт 4 бит = DAT0='0' при
 * '1' на DAT1; карта ведёт ТОЛЬКО DAT0, DAT1..3 висят на pull-up), окно
 * старт-бита (data watchdog) истекает -> SDIO STA бит 9 STBITERR = 0x200.
 * Далее по HAL: ветка STBITERR в SD_FindSCR (3157..3166) объявляет
 * DATA_TIMEOUT (0x8) и снимает ТОЛЬКО DTIMEOUT -> STBITERR остаётся в STA
 * (замер 0x200!), DPSM остаётся включённым; итоговый CMD16(512) после
 * неудачного перехода (2301..2309) не получает ответа ->
 * CMD_RSP_TIMEOUT (0x4). ErrorCode = 0x8|0x4 = 0xC. Это СОВСЕМ НЕ
 * сигналная проблема: идентичный отказ при 24/8/0,4 МГц подтверждает,
 * что виновна ширина шины в момент чтения SCR, а не фронты дорог.
 *
 * ДОКАТЕЛЬСТВО ЭТО: все эталонные BSP ST для F4 задают
 * Init.BusWide = SDIO_BUS_WIDE_1B и лишь затем зовут
 * HAL_SD_ConfigWideBusOperation(4B): stm324xg_eval_sd.c:104,
 * stm32469i_discovery_sd.c:134, stm32412g_discovery_sd.c:103 и др.
 * Следовательно: если нигде не указывать 4B в hsd->Init, SDIO остаётся
 * в 1 бит на всей лесенке и на SCR, а 4 бит включается исключительно
 * после успешного ACMD6.
 * --------------------------------------------------------------- */
#define BSP_SDIO_WIDE_BUS 0u

/* DMA2 Stream 6 + Channel 4 = SDIO по матрице RM0090 (Docs/03 §1) */
#define SDIO_DMA_INSTANCE DMA2_Stream6
#define SDIO_DMA_CHANNEL DMA_CHANNEL_4
#define SDIO_DMA_PRIORITY DMA_PRIORITY_MEDIUM

/* NVIC (аудит SDIO): TC потока (5) обязан быть выше прерывания самой SDIO-шины
   (6) — транзакцию доводит до READY колбэк DMA. Захват датчика не затыкается:
   SPI1_RX = 5 (тот же уровень, победа по номеру вектора), EXTI INT1 = 6 (тот же
   уровень, что SDIO, победа по номеру вектора). См. комментарий файла выше. */
#define SDIO_IRQn_PRIORITY 6u
#define SDIO_DMA_IRQn_PRIORITY 5u

/* Отдельной константы таймаута ожидания переноса здесь НЕТ (Docs/03 §2.4,
   этап D1.4): прежняя SDIO_XFER_TIMEOUT_MS была определена и никем не
   использовалась, а нормативный бюджет передаёт аргументом вызывающий —
   diskio.c зовёт bsp_sdio_wait_transfer(DISK_XFER_TIMEOUT_MS). Держать
   неиспользуемое число, близкое к нормативному, нельзя: оно неминуемо
   разошлось бы с реальным бюджетом. */

static SD_HandleTypeDef g_hsd;
static DMA_HandleTypeDef g_hdma_sdio;

static bool g_sdio_ready;
static bool g_sdio_msp_error;
static volatile bool g_sdio_xfer_done;
static volatile bool g_sdio_xfer_error;
/* PA8 (Card Detect) настроен ровно один раз: главный цикл опрашивает пин
   начиная с IDLE (Docs/05 §1, этап D1.6) и обязан видеть вход с pull-up
   независимо от того, сколько раз прошла bsp_sdio_reinit() */
static bool g_cd_configured;

/**
 * PA8 Card Detect: вход с обязательным GPIO_PULLUP (Docs/01 §2).
 * Идемпотентен: повторный вызов ничего не переписывает. Вызывается из
 * bsp_sdio_init() (до любой работы с SDIO) и из bsp_sdio_card_present()
 * (гарантия, что пин настроен до первого чтения главным циклом).
 */
static void sdio_card_detect_init(void)
{
    GPIO_InitTypeDef cd = {0};

    if (g_cd_configured) {
        return;
    }

    __HAL_RCC_GPIOA_CLK_ENABLE();

    cd.Pin = SDIO_CD_PIN;
    cd.Mode = GPIO_MODE_INPUT;
    cd.Pull = GPIO_PULLUP;
    cd.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(SDIO_CD_PORT, &cd);

    g_cd_configured = true;
}

bool bsp_sdio_card_present(void)
{
    sdio_card_detect_init();

    return HAL_GPIO_ReadPin(SDIO_CD_PORT, SDIO_CD_PIN) == GPIO_PIN_SET;
}

void HAL_SD_MspInit(SD_HandleTypeDef *hsd)
{
    GPIO_InitTypeDef gpio = {0};

    if (hsd->Instance != SDIO) {
        return;
    }

    __HAL_RCC_SDIO_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();

    /* D0..D3 и CMD: обязательный внутренний GPIO_PULLUP — на плате WeAct
       резисторов нет (Docs/01 §2); на D3 дополнительно внешний R11 100 кОм */
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF12_SDIO;

    gpio.Pin = SDIO_DATA_PINS;
    HAL_GPIO_Init(SDIO_GPIO_PORT, &gpio);

    gpio.Pin = SDIO_CMD_PIN;
    HAL_GPIO_Init(SDIO_CMD_PORT, &gpio);

    /* CK — выход SDIO, подтяжка не используется (Docs/01 §2: GPIO_NOPULL) */
    gpio.Pin = SDIO_CLK_PIN;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(SDIO_GPIO_PORT, &gpio);

    /* Одинаковый поток на чтение и запись: HAL_SD сам переключает биты DIR
       (stm32f4xx_hal_sd.c: MODIFY_REG(..., DMA_SxCR_DIR, ...)) перед стартом.
       SDIO требует FIFO-режим DMA и word-переносы через регистр FIFO.

       PFCTRL = 1 — прямое требование строки SDIO таблицы Docs/03 §1 и паттерн
       эталонного BSP ST (Drivers/BSP/STM324xG_EVAL/stm324xg_eval_sd.c:376-381:
       DMA_PFCTRL + DMA_FIFO_THRESHOLD_FULL + DMA_MBURST_INC4 + DMA_PBURST_INC4).
       Peripheral flow control: поток сам останавливается на запросах SDIO, а не
       гонит данные в периферию на своей скорости. Когда AHB перегружен (одновременный
       SPI1_RX/TX DMA захвата датчика), SDIO FIFO не опустошается раньше, чем
       контроллер SDIO успевает его выбрать, и на карте не возникает TXUNDERR —
       единственная тихая потеря данных на пути записи.
       Threshold FULL + INCR4 — законная пара для word-переносов: DMA_CheckFifoParam()
       (stm32f4xx_hal_dma.c:1213..1283) для MDATAALIGN_WORD запрещает HALFFULL /
       1QUARTER / 3QUARTER целиком, а на FULL допускает только SINGLE и INCR4. */
    g_hdma_sdio.Instance = SDIO_DMA_INSTANCE;
    g_hdma_sdio.Init.Channel = SDIO_DMA_CHANNEL;
    g_hdma_sdio.Init.Direction = DMA_MEMORY_TO_PERIPH;
    g_hdma_sdio.Init.PeriphInc = DMA_PINC_DISABLE;
    g_hdma_sdio.Init.MemInc = DMA_MINC_ENABLE;
    g_hdma_sdio.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
    g_hdma_sdio.Init.MemDataAlignment = DMA_MDATAALIGN_WORD;
    g_hdma_sdio.Init.Mode = DMA_PFCTRL;
    g_hdma_sdio.Init.Priority = SDIO_DMA_PRIORITY;
    g_hdma_sdio.Init.FIFOMode = DMA_FIFOMODE_ENABLE;
    g_hdma_sdio.Init.FIFOThreshold = DMA_FIFO_THRESHOLD_FULL;
    g_hdma_sdio.Init.MemBurst = DMA_MBURST_INC4;
    g_hdma_sdio.Init.PeriphBurst = DMA_PBURST_INC4;
    if (HAL_DMA_Init(&g_hdma_sdio) != HAL_OK) {
        g_sdio_msp_error = true;
    } else {
        /* belt-and-braces: повторная явная установка бита PFCTRL. Проверено по
           вендорскому HAL 1.28.3 этой сборки: HAL_DMA_Init() сам записывает
           Init.Mode в CR (stm32f4xx_hal_dma.c:237-250, макрос DMA_PFCTRL —
           это и есть бит DMA_SxCR_PFCTRL, stm32f4xx_hal_dma.h:282), т.е. строка
           ниже избыточна. Оставлена как гарантия PFCTRL независимо от версии HAL
           и от остатков CR предыдущей транзакции (Docs/03 §1). */
        g_hdma_sdio.Instance->CR |= DMA_SxCR_PFCTRL;
    }

    __HAL_LINKDMA(hsd, hdmarx, g_hdma_sdio);
    __HAL_LINKDMA(hsd, hdmatx, g_hdma_sdio);

    HAL_NVIC_ClearPendingIRQ(SDIO_IRQn);
    HAL_NVIC_SetPriority(SDIO_IRQn, SDIO_IRQn_PRIORITY, 0u);
    HAL_NVIC_EnableIRQ(SDIO_IRQn);

    HAL_NVIC_ClearPendingIRQ(DMA2_Stream6_IRQn);
    HAL_NVIC_SetPriority(DMA2_Stream6_IRQn, SDIO_DMA_IRQn_PRIORITY, 0u);
    HAL_NVIC_EnableIRQ(DMA2_Stream6_IRQn);

    /* Диагностика (Action 1): HAL не даёт слабых точек между командами
       лесенки CMD0..CMD7 — единственный hook до неё есть здесь: RCC SDIO
       уже включён, пины настроены, но SD_PowerON ещё не запускался, карта
       не запитана. STA обязан быть 0x0; ненулевой STA до лесенки — залипший
       флаг предыдущего захода. POWER = 0 подтверждает, что питания карты
       ещё нет. CLKCR здесь — ещё прежний (после SDIO_Init() из прошлой
       попытки), его переписывает SDIO_Init(hsd->Instance, Init) внутри
       HAL_SD_InitCard (stm32f4xx_hal_sd.c:2752). */
    bsp_uart_printf("[SDIO] MspInit: POWER: 0x%X, CLKCR: 0x%X, DCTRL: 0x%X, STA: 0x%X\r\n",
                    (unsigned int)SDIO->POWER, (unsigned int)SDIO->CLKCR,
                    (unsigned int)SDIO->DCTRL, (unsigned int)SDIO->STA);
}

void HAL_SD_MspDeInit(SD_HandleTypeDef *hsd)
{
    if (hsd->Instance != SDIO) {
        return;
    }

    HAL_NVIC_DisableIRQ(DMA2_Stream6_IRQn);
    HAL_NVIC_DisableIRQ(SDIO_IRQn);
    __HAL_RCC_SDIO_CLK_DISABLE();
    HAL_GPIO_DeInit(SDIO_GPIO_PORT, SDIO_DATA_PINS | SDIO_CLK_PIN);
    HAL_GPIO_DeInit(SDIO_CMD_PORT, SDIO_CMD_PIN);
}

void HAL_SD_TxCpltCallback(SD_HandleTypeDef *hsd)
{
    (void)hsd;
    g_sdio_xfer_done = true;
}

void HAL_SD_RxCpltCallback(SD_HandleTypeDef *hsd)
{
    (void)hsd;
    g_sdio_xfer_done = true;
}

void HAL_SD_ErrorCallback(SD_HandleTypeDef *hsd)
{
    (void)hsd;
    g_sdio_xfer_error = true;
    g_sdio_xfer_done = true;
}

void HAL_SD_AbortCallback(SD_HandleTypeDef *hsd)
{
    (void)hsd;
    g_sdio_xfer_done = true;
}

bool bsp_sdio_init(void)
{
    HAL_StatusTypeDef status;
    bool card_present;

    if (g_sdio_ready) {
        return true;
    }

    /* Card Detect PA8 ДО любой работы с SDIO (Docs/06 §2 п.2: проверка карты
       идёт раньше инициализации SDIO). Вход обязательно с GPIO_PULLUP
       (Docs/01 §2): слот NC-типа, карта вставлена -> PA8 = HIGH, карты нет ->
       переключатель замыкает пин на GND. Отказ по LOW — это код 2 (Docs/06 §3),
       и мы не прогоняем зря всю лесенку CMD0/CMD8/ACMD41/CMD2/CMD3/CMD9/CMD10/
       CMD7 со всеми её таймаутами на пустом слоте.
       HAL_SD_MspDeInit() снимает только GPIOC/GPIOD, поэтому PA8 остаётся
       настроенным между bsp_sdio_reinit() заходами (guard g_cd_configured),
       а главный цикл опрашивает его тем же bsp_sdio_card_present() (D1.6). */
    sdio_card_detect_init();
    card_present = (HAL_GPIO_ReadPin(SDIO_CD_PORT, SDIO_CD_PIN) == GPIO_PIN_SET);

    /* Уровень PA8 печатается первым: это единственный способ отличить
       «карты нет / полярность CD не та» (Docs/01 §2, открытый вопрос D2) от
       «SDIO/HAL не поднялся». Без этой строки оба сбоя выглядят одинаково:
       [BOOT] ERR: SDIO init failed */
    bsp_uart_printf("[SDIO] Card detect PA8: %s\r\n", card_present ? "HIGH" : "LOW");

    if (!card_present) {
        return false; /* карты нет: быстрый отказ, таймаутная лесенка не тратится */
    }

    g_sdio_msp_error = false;
    g_sdio_xfer_done = false;
    g_sdio_xfer_error = false;

    g_hsd.Instance = SDIO;
    g_hsd.Init.ClockEdge = SDIO_CLOCK_EDGE_RISING;
    g_hsd.Init.ClockBypass = SDIO_CLOCK_BYPASS_DISABLE;
    g_hsd.Init.ClockPowerSave = SDIO_CLOCK_POWER_SAVE_DISABLE;
    /* КЛЮЧЕВАЯ ПРАВКА (расследование STBITERR): 1 бит, не 4. static
       SD_InitCard() применяет hsd->Init к CLKCR в конце лесенки
       (stm32f4xx_hal_sd.c:2752); с BusWide = 4B SDIO переходил в 4 бит ДО
       ACMD6, и SD_FindSCR читал SCR 4-битным DPSM у 1-битной карты ->
       STBITERR (STA 0x200) на ACMD51. Эталонные BSP ST (stm324xg_eval_sd.c:104)
       держат в hsd->Init только 1B; 4 бит включает сам
       HAL_SD_ConfigWideBusOperation после успешного ACMD6
       (stm32f4xx_hal_sd.c:2292..2298). См. блок DIAGNOSTIKA выше. */
    g_hsd.Init.BusWide = SDIO_BUS_WIDE_1B;
    g_hsd.Init.HardwareFlowControl = SDIO_HARDWARE_FLOW_CONTROL_DISABLE;
    /* Инициализация карты — на 400 кГц
       (SDIO_CLOCK_DIV_INIT = SDIO_INIT_CLK_DIV = 118), не на 24 МГц: HAL
       применяет именно hsd->Init.ClockDiv к моменту ACMD51 + CMD55/ACMD6
       (см. define SDIO_CLOCK_DIV_INIT). Рабочие 24 МГц ставятся ниже, после
       успешной инициализации. */
    g_hsd.Init.ClockDiv = SDIO_CLOCK_DIV_INIT;

    /* Print ДО HAL_SD_Init: подтверждает, что до инициализации карты реально
       дошло, и что HAL_SD_MspInit() будет вызван. MspInit вызывается только
       при State == RESET (stm32f4xx_hal_sd.c:352-374); HAL_SD_STATE_RESET == 0,
       так что на первом заходе тут обязано быть 0. Не-ноль = MspInit (пины
       PC8..PC12/PD2, DMA2 Stream6/CH4, NVIC) молча не выполняется.
       POWER/CLKCR/DCTRL до Init: на первом заходе RCC SDIO ещё не включён
       (его включает MspInit ВНУТРИ HAL_SD_Init) — снимается то, что реально
        читается: нули или остатки прошлой попытки. Раньше этого замера
        момент питания/тактирования SDIO был слепой зоной. */
    bsp_uart_printf("[SDIO] Before HAL_SD_Init: POWER: 0x%X, CLKCR: 0x%X, DCTRL: 0x%X\r\n",
                    (unsigned int)SDIO->POWER, (unsigned int)SDIO->CLKCR,
                    (unsigned int)SDIO->DCTRL);
    bsp_uart_printf("[SDIO] Calling HAL_SD_Init (State: %u, ClockDiv: %u, BusWide: 1-bit)\r\n",
                    (unsigned int)g_hsd.State, (unsigned int)g_hsd.Init.ClockDiv);

    /* HAL_SD_Init() вызывает HAL_SD_MspInit(): пины, DMA2 Stream6/CH4, NVIC.
       Внутри: CMD0/8/ACMD41/CMD2/CMD3/CMD9/CMD10/CMD7 на 400 кГц
       (SDIO_INIT_CLK_DIV = 0x76, stm32f4xx_ll_sdmmc.h:724), и в конце
       SD_InitCard() применяет hsd->Init целиком (stm32f4xx_hal_sd.c:2752) —
       теперь это тот же 400 кГц, т.е. частота на всей инициализации одинакова.
       ErrorCode — маска SDMMC_ERROR_* (stm32f4xx_ll_sdmmc.h:132..166):
       0x1 = CMD_CRC_FAIL, 0x4 = CMD_RSP_TIMEOUT (карта молчит на команду),
       0x8 = DATA_TIMEOUT (карта молчит на данных), 0x2000 = ILLEGAL_CMD,
       0x1000000 = INVALID_VOLTRANGE (OCR/ACMD41), 0x80000000 = TIMEOUT. */
    status = HAL_SD_Init(&g_hsd);
    if (status != HAL_OK) {
        bsp_uart_printf("[SDIO] HAL_SD_Init failed. Status: %d, ErrorCode: 0x%X, STA: 0x%X\r\n",
                        (int)status, (unsigned int)g_hsd.ErrorCode, (unsigned int)SDIO->STA);
        return false;
    }
    if (g_sdio_msp_error) {
        /* MspInit отработал, но HAL_DMA_Init() на потоке SDIO не прошёл:
           сама лесенка CMD0..CMD7 это не останавливает (DMA в init не
           участвует), поэтому виден только по этому флагу */
        bsp_uart_printf("[SDIO] HAL_SD_MspInit: HAL_DMA_Init failed. ErrorCode: 0x%X\r\n",
                        (unsigned int)g_hsd.ErrorCode);
        return false;
    }

    /* РЕШАЮЩАЯ ПРОВЕРКА Action 1: HAL_SD_Init() при успехе ОБНУЛЯЕТ
       ErrorCode (stm32f4xx_hal_sd.c:385) — т.е. ErrorCode == 0 здесь
       означает, что CMD0, CMD8, ACMD41, CMD2, CMD3, CMD9, CMD10, CMD7 и
       финальный CMD16(512) из HAL_SD_InitCard (450) прошли ПОЛНОСТЬЮ.
       Карта жива, проблема не в питании и не в CMD-лесенке.
       Снимок регистров СРАЗУ после Init фиксирует состояние, в котором
       карта осталась: CLKCR.WIDBUS (биты 12:11) — какой шириной SDIO
       закрыл инициализацию, CLKDIV (биты 7:0) — с какой частотой,
       DCTRL — активен ли DPSM после неудачных попыток прошлых прогонов,
       STA — залипшие флаги (STBITERR = бит 9 = 0x200).
       IDR (Action 3): в AF-режиме входной буфер продолжает отражать
       уровень линии. В покое (карта запитана, передачи нет) CMD и
       D0..D3 обязаны быть HIGH (pull-up: внутренний ~30..50 кОм
       (stm32f4xx_hal_sd MspInit GPIO_PULLUP) параллельно с внешними
       33 кОм на PC8/PD2).        LOW на любой из линий = КЗ/обрыв дорожки или карта держит DAT0 busy —
       это исключает «слишком сильную подтяжку»:
       карточный выход 4 мА продавит любые 33 кОм, а STBITERR — флаг
       DPSM-приёмника, он не возникает от подтяжки CMD. */
    bsp_uart_printf("[SDIO] HAL_SD_Init OK: ErrorCode: 0x%X, STA: 0x%X\r\n",
                    (unsigned int)g_hsd.ErrorCode, (unsigned int)SDIO->STA);
    bsp_uart_printf("[SDIO] After Init: POWER: 0x%X, CLKCR: 0x%X (WIDBUS: %u, CLKDIV: %u), DCTRL: 0x%X\r\n",
                    (unsigned int)SDIO->POWER, (unsigned int)SDIO->CLKCR,
                    (unsigned int)((SDIO->CLKCR >> 11) & 0x3u),
                    (unsigned int)(SDIO->CLKCR & 0xFFu),
                    (unsigned int)SDIO->DCTRL);
    bsp_uart_printf("[SDIO] Line idle: GPIOC IDR: 0x%X (D0..D3 bits 8..11, CK bit 12), GPIOD IDR: 0x%X (CMD bit 2)\r\n",
                    (unsigned int)GPIOC->IDR, (unsigned int)GPIOD->IDR);

#if BSP_SDIO_WIDE_BUS
    /* CMD55 + ACMD6 (BUS_WIDTH[3:2] = 01) — сам переход в 4 бит и предварительное
       чтение SCR (ACMD51). Частота на этом шаге = SDIO_CLOCK_DIV_INIT = 400 кГц.
       С hsd->Init.BusWide = 1B (правка выше) SDIO на этом шаге 1-битный:
       SCR читается той же шириной, в которой находится карта, STBITERR больше
       неоткуда взяться; 4 бит применится к CLKCR только внутри
       HAL_SD_ConfigWideBusOperation после успешного ACMD6
       (stm32f4xx_hal_sd.c:2292..2298).

       Флаги SDIO снимаются ЯВНО, и STA печатается до и после: переход в 4 бит
       в HAL 1.28.3 не использует DMA вообще — HAL_SD_ConfigWideBusOperation ->
       SD_WideBus_Enable -> SD_FindSCR (stm32f4xx_hal_sd.c:3005..3045,
       3101..3194) настраивает DPSM без SDIO_DCTRL_DMAEN и читает FIFO опросом
       SDIO_ReadFIFO(), поэтому Alignment потока DMA2_Stream6 на этот шаг
       влиять не может. Решающий факт: цикл SD_FindSCR выходит по любому из
       RXOVERR|DCRCFAIL|DTIMEOUT (stm32f4xx_hal_sd.c:3139) и объявляет
       HAL_SD_ERROR_DATA_TIMEOUT, если флаг залился от РАННИХ фаз: CMD9/CMD10
       (CSD/CID) читаются SDMMC_GetCmdResp2(), которая снимает только
       SDIO_STATIC_CMD_FLAGS, т.е. командные биты (stm32f4xx_ll_sdmmc.c:1359),
       а дата-флаги остаются висеть в STA. Без очистки залипший флаг даёт
       ложный отказ до того, как карта успела ответить на ACMD51.

       STBITERR снимается ОТДЕЛЬНО: в SDIO_STATIC_FLAGS его нет
       (stm32f4xx_ll_sdmmc.h:623-626), зато ветка проверки SD_FindSCR трактует
       STBITERR как HAL_SD_ERROR_DATA_TIMEOUT и гасит при этом только DTIMEOUT
       (#if defined(SDIO_STA_STBITERR), stm32f4xx_hal_sd.c:3157..3166). Замер
       STA = 0x200 после отказа — это именно STBITERR (бит 9), он не был снят
       ни HAL'ом, ни нашей очисткой, и на следующем заходе снова выдал бы 0x8.
       Итого ErrorCode 0xC = 0x8 | 0x4 = SDMMC_ERROR_DATA_TIMEOUT |
       SDMMC_ERROR_CMD_RSP_TIMEOUT (stm32f4xx_ll_sdmmc.h:134-135), а НЕ
       TX_UNDERRUN (0x10): 0x8 приносит SD_FindSCR по STBITERR, 0x4 — безусловный
       CMD16(512) в конце HAL_SD_ConfigWideBusOperation (stm32f4xx_hal_sd.c
       :2301..2309), который выполняется и после неудачи перехода.
       Биты STA (stm32f405xx.h:10912..10982): 0 CCRCFAIL, 1 DCRCFAIL, 2 CTIMEOUT,
       3 DTIMEOUT, 4 TXUNDERR, 5 RXOVERR, 6 CMDREND, 8 DATAEND, 9 STBITERR,
       10 DBCKEND, 11 CMDACT, 12 TXACT, 13 RXACT, 21 RXDAVL, 22 SDIOIT. */
    __HAL_SD_CLEAR_FLAG(&g_hsd, (SDIO_STATIC_FLAGS | SDIO_FLAG_STBITERR));
    bsp_uart_printf("[SDIO] STA before WideBus: 0x%X\r\n", (unsigned int)SDIO->STA);

    status = HAL_SD_ConfigWideBusOperation(&g_hsd, SDIO_BUS_WIDE_4B);

    /* Печатается ДО разбора status: при отказе STA важнее всего */
    bsp_uart_printf("[SDIO] STA after WideBus: 0x%X\r\n", (unsigned int)SDIO->STA);

    if (status != HAL_OK) {
        bsp_uart_printf("[SDIO] WideBus failed. Status: %d, ErrorCode: 0x%X\r\n",
                        (int)status, (unsigned int)g_hsd.ErrorCode);
        return false;
    }
#else
    /* Action 2: WideBus ПРОПУСКАЕМ полностью (BSP_SDIO_WIDE_BUS = 0).
       Карта уже инициализирована лесенкой CMD0..CMD7 на 400 кГц в 1 бит и
       HAL_SD_Init вернул HAL_OK — это единственный способ проверить, что
       проблема была чисто в переходе на 4 бит: если f_mount() смонтирует
       том на чтении CMD17/ACMD18 в 1 бит, карта жива, и разбирать надо
       только последовательность ACMD51/ACMD6.

       Дополнительно: лесенка HAL_SD_InitCard заканчивала каждый прогон
       явным CMD16(512) (stm32f4xx_hal_sd.c:450), а HAL_SD_ConfigWideBusOperation
       при отказе оставлял карту после CMD16(8) внутри SD_FindSCR
       (stm32f4xx_hal_sd.c:3111). Без перехода в 4 бит никто блок-сайз не
       восстанавливает — ставим 512 ЯВНО, иначе первая же CMD17/CMD24
       читала бы/писала бы по 8-байтовый блок-сайз карты. Возврат
       SDMMC_ERROR_ILLEGAL_CMD от SDMMC_CmdBlockLength(512) — это потерянный
       ответ на CMD16 (карта залипла в состоянии передачи после прошлых
       STBITERR-прогонов): сорвать через HAL_SD_Abort() и вернуть false,
       main.c отмигает код 2 (Docs/06 §3) — молчаливой записи с неверным
       блок-сайзом не будет. */
    bsp_uart_printf("[SDIO] Skipping WideBus. Card initialized in 1-bit mode at 400 kHz.\r\n");

    uint32_t errorstate;

    errorstate = SDMMC_CmdBlockLength(SDIO, SDIO_CARD_BLOCK_SIZE);
    if (errorstate != HAL_SD_ERROR_NONE) {
        bsp_uart_printf("[SDIO] CMD16(512) failed. ErrorState: 0x%X, STA: 0x%X\r\n",
                        (unsigned int)errorstate, (unsigned int)SDIO->STA);
        (void)HAL_SD_Abort(&g_hsd);
        return false;
    }
#endif

    /* Action 4: рабочая частота переносов — SDIO_CK = 24 МГц (Docs/01 §2,
       Docs/03 §2.2). HAL применяет ClockDiv = 118 (400 кГц) и в конце
       ConfigWideBusOperation (stm32f4xx_hal_sd.c:2291..2298, WideBus=1), и в
       SD_InitCard (2752, WideBus=0), т.е. карта осталась на 400 кГц, а
       HAL_SD_ReadBlocks_DMA()/HAL_SD_WriteBlocks_DMA() делитель больше не
       меняют — 24 МГц обязан выставить BSP. Для 1-битного режима это
       законная частота Default Speed (максимум 25 МГц, SD-спецификация
       физический слой), карта переключается на неё без команд.

       Это тот же LL-вызов, которым пользуется сам HAL (stm32f4xx_hal_sd.c:2752:
       SDIO_Init(hsd->Instance, hsd->Init)): MODIFY_REG по CLKCR_CLEAR_MASK
       (stm32f4xx_ll_sdmmc.h:708) переставляет только CLKDIV/PWRSAV/BYPASS/WIDBUS/
       NEGEDGE/HWFC_EN и НЕ трогает CLKEN и PWRBIT — питание карты и разрешённый
       SDIO_CK остаются как были. Ручная запись в SDIO->CLKCR (пару строк
       "&= ~SDIO_CLKCR_CLKDIV" + "|= 0 << SDIO_CLKCR_CLKDIV_Pos", где вторая строка
       вообще ничего не делает) дала бы тот же CLKDIV, но в обход проверок
       IS_SDIO_CLKDIV()/IS_SDIO_BUS_WIDE(), поэтому выбрана SDIO_Init(). */
    g_hsd.Init.ClockDiv = SDIO_CLOCK_DIV;

    if (SDIO_Init(g_hsd.Instance, g_hsd.Init) != HAL_OK) {
        bsp_uart_printf("[SDIO] SDIO_Init(24 MHz) failed. CLKCR: 0x%X\r\n",
                        (unsigned int)g_hsd.Instance->CLKCR);
        return false;
    }

    g_sdio_ready = true;

    /* CLKCR (stm32f405xx.h:10768..10791): биты 7:0 = CLKDIV[7:0] (0 ->
       48/(0+2) = 24 МГц), бит 8 = CLKEN, биты 12:11 = WIDBUS[1:0]
       (00 -> 1 бит). Строка нужна, чтобы частота и ширина были фактом из
       регистра, а не предположением: WIDBUS обязан быть 00 в этом прогоне */
#if BSP_SDIO_WIDE_BUS
    bsp_uart_printf("[SDIO] OK: 4-bit, 24 MHz, CLKCR: 0x%X, ErrorCode: 0x%X\r\n",
#else
    bsp_uart_printf("[SDIO] OK: 1-bit, 24 MHz, CLKCR: 0x%X, ErrorCode: 0x%X\r\n",
#endif
                    (unsigned int)g_hsd.Instance->CLKCR, (unsigned int)g_hsd.ErrorCode);

    return true;
}

bool bsp_sdio_ready(void)
{
    return g_sdio_ready;
}

SD_HandleTypeDef *bsp_sdio_handle(void)
{
    return &g_hsd;
}

DMA_HandleTypeDef *bsp_sdio_dma_handle(void)
{
    return &g_hdma_sdio;
}

void bsp_sdio_transfer_begin(void)
{
    g_sdio_xfer_done = false;
    g_sdio_xfer_error = false;
}

bool bsp_sdio_wait_transfer(uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();

    while (!g_sdio_xfer_done) {
        if ((HAL_GetTick() - start) > timeout_ms) {
            /* Транзакцию снимаем и восстанавливаем DMA-обвязку, иначе HAL_SD
               навсегда останется BUSY и следующая запись вернёт HAL_BUSY
               (Docs/03 §2 — обработка сбоев). abort_recover() сам гасит
               g_sdio_xfer_done/g_sdio_xfer_error */
            (void)bsp_sdio_abort_recover();
            return false;
        }

        /* Кормление watchdog внутри ожидания DMA-переноса обязательно по
           Docs/03 §2.4 и Docs/05 §2.3. Стоит после проверки таймаута, чтобы
           накормленным оставался только бюджет этого ожидания: таймаут ожидания
           карты не имеет права превращаться в сброс прошивки, но и не имеет
           права бесконечно откладывать обнаружение зависания */
        bsp_iwdg_feed();
    }

    if (g_sdio_xfer_error) {
        (void)bsp_sdio_abort_recover();
        return false;
    }

    return true;
}

bool bsp_sdio_abort_recover(void)
{
    (void)HAL_SD_Abort(&g_hsd);

    /* Проверено по вендорскому HAL 1.28.3, который реально лежит в этой сборке:
       HAL_SD_Abort() САМ вызывает HAL_DMA_Abort(hsd->hdmatx) для записи и
       HAL_DMA_Abort(hsd->hdmarx) для чтения (stm32f4xx_hal_sd.c:2367, 2375) и
       САМ ставит hsd->State = HAL_SD_STATE_READY (stm32f4xx_hal_sd.c:2386),
       так что претензия к состоянию самого hsd несостоятельна.
       Настоящая причина повторного HAL_SD_MspInit() — состояние РЕГИСТРОВ
       потока, а не hsd: HAL_DMA_Abort() на потоке, который не был в BUSY,
       только выставляет ErrorCode = HAL_DMA_ERROR_NO_XFER, разблокирует handle
       и возвращает HAL_ERROR, ничего не переписывая в CR и не снимая флаги
       LIFCR/HIFCR (stm32f4xx_hal_dma.c:520-528). Хвост прошлой транзакции
       (необнуленный NDTR, зависшие флаги, DIR не переключён) разгребает только
       HAL_DMA_Init(): он заново пишет CR и FCR и принудительно ставит
       HAL_DMA_STATE_READY (stm32f4xx_hal_dma.c:237-298), плюс заново
       __HAL_LINKDMA() для hdmarx/hdmatx. Без этого следующая запись упирается
       в HAL_ERROR/HAL_BUSY на HAL_DMA_Start_IT() и карта «умирает» до
       перезапуска питания (Docs/03 §2 — обработка сбоев). */
    g_sdio_msp_error = false;
    HAL_SD_MspInit(&g_hsd);

    /* Флаги колбэков в чистую: старый done/не-снят-done не должен
       «проскочить» в следующую транзакцию */
    g_sdio_xfer_done = false;
    g_sdio_xfer_error = false;

    if (g_sdio_msp_error) {
        /* Переинициализация DMA-потока не удалась: карта неработоспособна,
           bsp_sdio_init() обязан пройти заново */
        g_sdio_ready = false;
        return false;
    }

    return true;
}

/**
 * L1 (Docs/03 §2): полный перезапуск инициализации карты.
 *
 * Обход идемпотентного guard'а bsp_sdio_init() обязателен: иначе после 3
 * неудач записи «переинициализация» была бы пустым вызовом.
 *
 * HAL_SD_DeInit() обязана стоять ПЕРВОЙ. Проверено по вендорскому HAL 1.28.3:
 * HAL_SD_Init() вызывает HAL_SD_MspInit() ТОЛЬКО когда hsd->State ==
 * HAL_SD_STATE_RESET (stm32f4xx_hal_sd.c:352-374), а HAL_SD_Abort() оставляет
 * State = HAL_SD_STATE_READY (stm32f4xx_hal_sd.c:2386). Без возврата в RESET
 * весь низкий уровень — пины SDIO, NVIC (SDIO_IRQn / DMA2_Stream6_IRQn) и,
 * главное, HAL_DMA_Init() с PFCTRL + FIFO FULL + INCR4 (Docs/03 §1) — не
 * перенастраивался бы никогда, и «переинициализация» не починила бы ни поток,
 * ни окно SDIO.
 *
 * Что делает HAL_SD_DeInit(): гасит питание SDIO (SD_PowerOFF) и вызывает
 * HAL_SD_MspDeInit() — реализацию из этого файла — после чего ставит
 * hsd->State = HAL_SD_STATE_RESET (stm32f4xx_hal_sd.c:468-499). Сама она
 * транзакцию не прерывает: отмену незавершённой записи выполняет
 * bsp_sdio_abort_recover() (HAL_SD_Abort), который вызывается раньше.
 *
 * Круг MspDeInit -> MspInit восстанавливает GPIOC/GPIOD, DMA2 Stream6/CH4 и
 * оба NVIC. PA8 (Card Detect) в HAL_SD_MspDeInit() НЕ снимается: тот деинит
 * трогает только GPIOC/GPIOD, поэтому пин детекта карты переживает reinit без
 * повторной настройки, а bsp_sdio_init() внутри reinit проходит через
 * идемпотентный sdio_card_detect_init() (guard g_cd_configured). Главный цикл
 * опрашивает тот же пин через bsp_sdio_card_present() (Docs/05 §1, этап D1.6).
 */
void bsp_sdio_reinit(void)
{
    (void)HAL_SD_DeInit(&g_hsd);

    g_sdio_ready = false;

    (void)bsp_sdio_init();
}
