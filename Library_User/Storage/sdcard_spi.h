#ifndef SDCARD_SPI_H
#define SDCARD_SPI_H

#include <stdint.h>
#include <stdbool.h>
#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Trạng thái vật lý của thẻ MicroSD */
#define SD_STATUS_NO_CARD        0u  /* Chưa cắm thẻ */
#define SD_STATUS_BUSY           1u  /* Đang khởi tạo SPI */
#define SD_STATUS_READY          2u  /* Đã khởi tạo xong, sẵn sàng cho FatFs */
#define SD_STATUS_ERROR          3u  /* Lỗi giao tiếp thẻ */

void     SDCard_Init(void);
void     SDCard_Task(void);
bool     SDCard_IsBusy(void);
uint16_t SDCard_GetStatus(void);
uint32_t SDCard_GetCapacityMB(void);

/* Giao diện tầng Block I/O phục vụ FatFs (diskio.c) và SD Logger */
bool     SDCard_IsReadyForFs(void);
uint32_t SDCard_GetInitGeneration(void);
uint32_t SDCard_GetTotalSectors(void);
bool     SDCard_ReadBlocks(uint32_t lba, uint8_t *buf, uint32_t count);
bool     SDCard_WriteBlocks(uint32_t lba, const uint8_t *buf, uint32_t count);
bool     SDCard_Sync(void);
void     SDCard_NotifyFsWriteOk(void);

#ifdef __cplusplus
}
#endif

#endif /* SDCARD_SPI_H */
