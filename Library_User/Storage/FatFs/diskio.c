#include "diskio.h"
#include "sdcard_spi.h"
#include "boat_log.h"
#include "realtime.h"

DSTATUS disk_status(BYTE pdrv)
{
    if (pdrv != 0u) {
        return STA_NOINIT;
    }
    return SDCard_IsReadyForFs() ? 0u : STA_NOINIT;
}

DSTATUS disk_initialize(BYTE pdrv)
{
    if (pdrv != 0u) {
        return STA_NOINIT;
    }
    /* Quá trình khởi tạo SPI của thẻ SD đã được SDCard_Task() thực hiện non-blocking trước khi mount */
    return SDCard_IsReadyForFs() ? 0u : STA_NOINIT;
}

DRESULT disk_read(BYTE pdrv, BYTE *buff, DWORD sector, UINT count)
{
    if ((pdrv != 0u) || (buff == NULL) || (count == 0u)) {
        return RES_PARERR;
    }
    if (!SDCard_IsReadyForFs()) {
        return RES_NOTRDY;
    }
    return SDCard_ReadBlocks((uint32_t)sector, (uint8_t *)buff, (uint32_t)count)
           ? RES_OK : RES_ERROR;
}

#if _USE_WRITE == 1
DRESULT disk_write(BYTE pdrv, const BYTE *buff, DWORD sector, UINT count)
{
    if ((pdrv != 0u) || (buff == NULL) || (count == 0u)) {
        return RES_PARERR;
    }
    if (!SDCard_IsReadyForFs()) {
        return RES_NOTRDY;
    }
    return SDCard_WriteBlocks((uint32_t)sector, (const uint8_t *)buff, (uint32_t)count)
           ? RES_OK : RES_ERROR;
}
#endif

#if _USE_IOCTL == 1
DRESULT disk_ioctl(BYTE pdrv, BYTE cmd, void *buff)
{
    if (pdrv != 0u) {
        return RES_PARERR;
    }
    if (!SDCard_IsReadyForFs()) {
        return RES_NOTRDY;
    }

    switch (cmd) {
    case CTRL_SYNC:
        return SDCard_Sync() ? RES_OK : RES_ERROR;

    case GET_SECTOR_COUNT:
        if (buff == NULL) {
            return RES_PARERR;
        }
        *(DWORD *)buff = (DWORD)SDCard_GetTotalSectors();
        return RES_OK;

    case GET_SECTOR_SIZE:
        if (buff == NULL) {
            return RES_PARERR;
        }
        *(WORD *)buff = 512u;
        return RES_OK;

    case GET_BLOCK_SIZE:
        if (buff == NULL) {
            return RES_PARERR;
        }
        *(DWORD *)buff = 1u;
        return RES_OK;

    default:
        return RES_PARERR;
    }
}
#endif

DWORD get_fattime(void)
{
    realtime_t t;
    Boat_GetEffectiveTime(&t);

    uint32_t year = (uint32_t)t.year + 2000u;
    if (year < 1980u) {
        year = 2026u;
    }
    uint32_t mon = (t.month >= 1u && t.month <= 12u) ? t.month : 1u;
    uint32_t day = (t.day >= 1u && t.day <= 31u) ? t.day : 1u;
    uint32_t hr  = (t.hour < 24u) ? t.hour : 0u;
    uint32_t min = (t.minute < 60u) ? t.minute : 0u;
    uint32_t sec = (t.sec < 60u) ? t.sec : 0u;

    return ((DWORD)(year - 1980u) << 25)
         | ((DWORD)mon << 21)
         | ((DWORD)day << 16)
         | ((DWORD)hr << 11)
         | ((DWORD)min << 5)
         | ((DWORD)(sec >> 1));
}
