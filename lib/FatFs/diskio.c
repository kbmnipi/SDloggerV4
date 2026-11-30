/**
 * diskio.c — связка FatFs R0.12c <-> SDIO (bsp_sdio.c) для SDloggerV4.
 *
 * Правила (Docs/03_sdio_and_dma.md §2):
 *   - буфер, который уходит в HAL_SD_WriteBlocks_DMA(), обязан лежать в
 *     D1 SRAM (0x20000000..0x20020000) и быть выровнен на 4 байта: DMA2 не
 *     видит CCM (Docs/01 §5), а SDIO-DMA работает словами;
 *   - после конца DMA обязательно опрашивать состояние карты (CMD13) до
 *     HAL_SD_CARD_TRANSFER: карта держит DAT0, пока программирует флеш,
 *     нормальная задержка сборки мусора — до 450 мс на блок.
 *
 * Прототипы берутся из vendored diskio.h (R0.12c): сектор — DWORD, не LBA_t.
 */

#include "diskio.h"

#include "stm32f4xx_hal.h"

#include "bsp_sdio.h"
#include "bsp_iwdg.h"

/** Единственный физический диск проекта: MicroSD на SDIO (Docs/01 §2). */
#define PD_DRV_SDIO 0u

/* D1 SRAM: 0x20000000 + 128 KiB (Docs/01 §5) */
#define D1_SRAM_START 0x20000000u
#define D1_SRAM_END 0x20020000u

/* Ожидание конца DMA-транзакции (Docs/03 §2.4: 550 мс). Перенос 4096 Б на
   24 МГц занимает ~0.34 мс, поэтому 550 мс — огромный запас. Прежнее значение
   1000 мс ломало бюджет всего ladder (Docs/03 §2.4): 3 x (1000 + 450) + 500 =
   4850 мс, то есть лестница сама выводила прибор за порог зависания 4.0 с
   (Docs/05 §2.3) и провоцировала IWDG-сброс вместо наблюдаемого кода 4. */
#define DISK_XFER_TIMEOUT_MS 550u
/* Пауза карты (CMD13 до HAL_SD_CARD_TRANSFER) на ОДИН 4096-байтный блок VLOG
   (Docs/03 §2.4). Единица — блок VLOG, НЕ сектор 512 Б: прежний код умножал
   450 мс на число секторов и получал 450 x 8 = 3600 мс на один disk_write */
#define DISK_CARD_STATE_MS_PER_BLOCK 450u
/* CTRL_SYNC: бюджет ожидания HAL_SD_CARD_TRANSFER при сбросе окна FatFs
   (Docs/03 §2: программирование до 450 мс на блок; Docs/05 §2: f_sync/f_close) */
#define DISK_SYNC_TIMEOUT_MS 500u
/* L0: число попыток одной блочной записи до возврата ошибки (Docs/03 §2.6 п.1).
   Переинициализация карты (L1) отсюда ВЫНЕСЕНА на этапе D1.4: см. disk_write()
   ниже и Docs/03 §2.6 п.6 */
#define DISK_WRITE_RETRY_COUNT 3u

static bool buf_is_dmable(const void *buf, uint32_t bytes)
{
    uint32_t addr = (uint32_t)buf;
    uint32_t last;

    if (buf == NULL) {
        return false;
    }
    if ((addr % 4u) != 0u) {
        return false; /* SDIO-DMA ходит словами (bsp_sdio.c: MDATAALIGN_WORD) */
    }
    if (addr < D1_SRAM_START || addr >= D1_SRAM_END) {
        return false;
    }

    /* Защита от переноса: bytes > размера D1 (0x20020000) обязан быть
       отвергнут ДО сложения — иначе addr + bytes заворачивается по uint32_t
       и «влезшая» в конец SRAM хвостом проверка врёт о чужом буфере */
    if (bytes > D1_SRAM_END) {
        return false;
    }

    last = addr + bytes;

    return (last <= D1_SRAM_END);
}

/**
 * CMD13 до HAL_SD_CARD_TRANSFER (Docs/03 §2.4). Бюджет считается на один
 * 4096-байтный блок VLOG, а не на сектор 512 Б: `bytes` округляется вверх до
 * блоков VLOG (наш вызов — ровно 8 секторов = 4096 Б = один бюджет 450 мс).
 * Округление вверх, а не вниз: если FatFs когда-нибудь разрежет запись на
 * части, бюджет не должен оказаться занижен.
 */
static bool wait_card_transfer(SD_HandleTypeDef *hsd, uint32_t bytes)
{
    uint32_t vlog_blocks = (bytes + BSP_SDIO_BLOCK_BYTES - 1u) / BSP_SDIO_BLOCK_BYTES;
    uint32_t timeout = DISK_CARD_STATE_MS_PER_BLOCK * vlog_blocks;
    uint32_t start = HAL_GetTick();

    while (HAL_SD_GetCardState(hsd) != HAL_SD_CARD_TRANSFER) {
        if ((HAL_GetTick() - start) > timeout) {
            return false;
        }

        /* Кормление watchdog внутри цикла ожидания карты обязательно по
           Docs/03 §2.4 и Docs/05 §2.3: легальная пауза карты (до 450 мс на
           4096-Б блок) не имеет права сама по себе сбрасывать прошивку
           (IWDG 8.0 с номинально, наихудшие 5.12 с при быстром LSI).
           Кормление стоит ПОСЛЕ проверки таймаута, чтобы суммарно накормленным
           оставался только бюджет ожидания этого цикла, а не неограниченное
           время: порог зависания 4.0 с потребитель считает по сдвигу tail
           (Docs/05 §2.3), и кормёжка в ожидании прогрессом не считается. */
        bsp_iwdg_feed();
    }

    return true;
}

DSTATUS disk_initialize(BYTE pdrv)
{
    if (pdrv != PD_DRV_SDIO) {
        return STA_NOINIT;
    }

    /* bsp_sdio_init(): HAL_SD_Init() (CMD0/8/ACMD41/CMD2/CMD3/CMD9/CMD10/CMD7)
       + HAL_SD_ConfigWideBusOperation(SDIO_BUS_WIDE_4B), Docs/03 §2 */
    if (!bsp_sdio_init()) {
        return STA_NOINIT;
    }

    return 0u;
}

DSTATUS disk_status(BYTE pdrv)
{
    if (pdrv != PD_DRV_SDIO) {
        return STA_NOINIT;
    }

    /* Готовность уже обеспечена disk_initialize(); извлечение карты на ходу
       на этапе M1 не отслеживается (после записи 3 повторов, Docs/03 §2) */
    return 0u;
}

DRESULT disk_read(BYTE pdrv, BYTE *buff, DWORD sector, UINT count)
{
    SD_HandleTypeDef *hsd;

    if (pdrv != PD_DRV_SDIO) {
        return RES_PARERR;
    }
    if (count == 0u) {
        return RES_PARERR;
    }
    if (!buf_is_dmable(buff, (uint32_t)count * 512u)) {
        return RES_PARERR; /* Docs/01 §5: DMA-буфер только в D1 SRAM */
    }

    hsd = bsp_sdio_handle();
    bsp_sdio_transfer_begin();

    if (HAL_SD_ReadBlocks_DMA(hsd, buff, sector, count) != HAL_OK) {
        /* Срыв транзакции обязателен (аудит M1, V4): иначе hsd остаётся BUSY и
           каждая следующая операция чтения будет возвращать RES_ERROR до
           перезапуска питания. abort_recover() = HAL_SD_Abort() + перепривязка
           DMA-потока */
        (void)bsp_sdio_abort_recover();
        return RES_ERROR;
    }
    if (!bsp_sdio_wait_transfer(DISK_XFER_TIMEOUT_MS)) {
        /* При таймауте/ошибке bsp_sdio_wait_transfer() срывает транзакцию и
           восстанавливает DMA-обвязку самостоятельно */
        return RES_ERROR;
    }

    return RES_OK;
}

/**
 * Одна попытка блочной записи: DMA -> ожидание конца -> CMD13 до TRANSFER.
 * Любой сбой — bsp_sdio_abort_recover() (= HAL_SD_Abort() + перепривязка
 * DMA-потока): иначе hsd остаётся BUSY и следующая попытка
 * гарантированно вернёт HAL_BUSY вместо новой транзакции (Docs/03 §2).
 */
static DRESULT sd_write_once(SD_HandleTypeDef *hsd, const BYTE *buff, DWORD sector, UINT count)
{
    bsp_sdio_transfer_begin();

    if (HAL_SD_WriteBlocks_DMA(hsd, (uint8_t *)buff, sector, count) != HAL_OK) {
        (void)bsp_sdio_abort_recover();
        return RES_ERROR;
    }
    if (!bsp_sdio_wait_transfer(DISK_XFER_TIMEOUT_MS)) {
        /* При таймауте/ошибке bsp_sdio_wait_transfer() сам срывает транзакцию
           и перепривязывает DMA-поток — повторно срыв не нужен, повторный
           HAL_SD_MspInit() по уже READY-потоку только съел бы время */
        return RES_ERROR;
    }

    /* Docs/03 §2: DMA закончен, когда данные ушли в буфер карты — сама карта
       ещё может программировать флеш (CMD13 до HAL_SD_CARD_TRANSFER). Бюджет —
       на 4096-байтный блок VLOG (Docs/03 §2.4), поэтому передаём объём в байтах */
    if (!wait_card_transfer(hsd, (uint32_t)count * 512u)) {
        (void)bsp_sdio_abort_recover();
        return RES_ERROR;
    }

    return RES_OK;
}

DRESULT disk_write(BYTE pdrv, const BYTE *buff, DWORD sector, UINT count)
{
    SD_HandleTypeDef *hsd;

    if (pdrv != PD_DRV_SDIO) {
        return RES_PARERR;
    }
    if (count == 0u) {
        return RES_PARERR;
    }
    if (!buf_is_dmable(buff, (uint32_t)count * 512u)) {
        /* Docs/03 §2 требует копировать в промежуточный выровненный буфер
           4096 Б; намеренно не делаем: все буферы прошивки (ring_buf,
           spi_rx_buf) уже лежат в .d1ram и выровнены на 4 — лишние 4 КБ
           D1 SRAM дороже. Вызывающий обязан передавать такой буфер. */
        return RES_PARERR;
    }

    hsd = bsp_sdio_handle();

    /* L0 (Docs/03 §2.6 п.1): три попытки DMA-записи с ожиданием CMD13.
       Требование «перед повтором обязателен bsp_sdio_abort_recover()»
       выполняется инвариантом sd_write_once(): ЛЮБАЯ неудачная попытка уже
       сорвала транзакцию и перепривязала DMA-поток (при сбое
       HAL_SD_WriteBlocks_DMA() — напрямую, при таймауте wait_card_transfer() —
       напрямую, при сбое bsp_sdio_wait_transfer() — внутри него). Поэтому
       каждая следующая попытка стартует с восстановленной обвязкой, а второй
       abort_recover() только повторно прогнал бы HAL_SD_MspInit() по уже
       READY-потоку (аудит M1, W-15). */
    for (uint32_t attempt = 0u; attempt < DISK_WRITE_RETRY_COUNT; attempt++) {
        if (sd_write_once(hsd, buff, sector, count) == RES_OK) {
            return RES_OK;
        }
    }

    /* L1 ЗДЕСЬ НЕ ВЫПОЛНЯЕТСЯ (Docs/03 §2.6 п.6, этап D1.4).
       Шаги L1 (f_sync/f_close -> f_mount(NULL) -> bsp_sdio_reinit() ->
       f_mount -> f_open(FA_OPEN_EXISTING) + f_lseek) не имеют права идти из
       живой операции FatFs: пока disk_write не вернулся, FatFs держит окно
       win[] и состояние FATFS, а размонтирование обнуляет fs->fs_type
       (lib/FatFs/ff.c:3285) — всё, что осталось в FatFs, перестаёт быть
       валидным. Прежний вызов bsp_sdio_reinit() прямо отсюда (бывш. :218)
       нарушал этот запрет; L1 исполняет потребитель — recover_session() в
       src/main.c, после того как f_write/f_sync вернули FR_DISK_ERR и FatFs
       к диску больше не обращается. Сюда, в disk_write, возвращается
       RES_ERROR -> FR_DISK_ERR, и лестница продолжается уровнем выше. */
    return RES_ERROR;
}

DRESULT disk_ioctl(BYTE pdrv, BYTE cmd, void *buff)
{
    SD_HandleTypeDef *hsd;
    uint32_t start;

    if (pdrv != PD_DRV_SDIO) {
        return RES_PARERR;
    }

    hsd = bsp_sdio_handle();

    switch (cmd) {
    case CTRL_SYNC:
        /* HAL_SD_GetCardState() возвращает сырое поле CURRENT_STATE из ответа R1
           на CMD13, т.е. ((resp1 >> 9) & 0x0F) (stm32f4xx_hal_sd.c:2322-2337),
           а не состояние конечного автомата HAL.
           HAL_SD_CARD_PROGRAMMING (7) — ШТАТНОЕ занятое состояние: по Docs/03 §2
           карта программирует флеш до ~450 мс на блок, и Docs/05 §2 (f_sync,
           f_close, f_sync раз в 10..25 с) требует дождаться конца, а не отказывать.
           Отказ здесь тем более губителен: ff.c:968 sync_window() вызывает
           CTRL_SYNC на каждом сбросе окна FAT/DIR, поэтому немедленный RES_ERROR
           превращал бы здоровую карту в FR_DISK_ERR.
           Опрос: пока PROGRAMMING — повторять CMD13; за DISK_SYNC_TIMEOUT_MS
           уйти в RES_ERROR. Любой другой код состояния (в т.ч. 0, которое
           GetCardState возвращает при сбое самой CMD13) даёт RES_ERROR сразу,
           так что бесконечного цикла нет. Граница времени проверяется МЕЖДУ
           вызовами CMD13: внутренняя SDMMC_CmdSendStatus() сидит на
           SDIO_CMDTIMEOUT (ll_sdmmc.h:325) и сама этот бюджет не уменьшает. */
        start = HAL_GetTick();
        while (HAL_SD_GetCardState(hsd) == HAL_SD_CARD_PROGRAMMING) {
            if ((HAL_GetTick() - start) > DISK_SYNC_TIMEOUT_MS) {
                return RES_ERROR;
            }
        }

        return (HAL_SD_GetCardState(hsd) == HAL_SD_CARD_TRANSFER) ? RES_OK : RES_ERROR;

    case GET_SECTOR_COUNT:
        if (buff == NULL) {
            return RES_PARERR;
        }
        *(DWORD *)buff = hsd->SdCard.LogBlockNbr;

        return RES_OK;

    case GET_SECTOR_SIZE:
        if (buff == NULL) {
            return RES_PARERR;
        }
        *(WORD *)buff = 512u; /* _MIN_SS == _MAX_SS == 512 (ffconf.h) */

        return RES_OK;

    case GET_BLOCK_SIZE:
        if (buff == NULL) {
            return RES_PARERR;
        }
        *(DWORD *)buff = 1u; /* f_mkfs() не используется (_USE_MKFS = 0) */

        return RES_OK;

    default:
        return RES_PARERR;
    }
}

DWORD get_fattime(void)
{
    /* Часов в приборе нет (_FS_NORTC = 1 в ffconf.h), формат VLOG timestamp
       не использует (Docs/04). Функция оставлена, чтобы объявление в diskio.h
       было закрыто, если _FS_NORTC когда-нибудь выключат. */
    return 0u;
}
