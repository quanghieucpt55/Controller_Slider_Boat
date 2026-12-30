#ifndef SD_LOGGER_H
#define SD_LOGGER_H

#include <stdint.h>
#include <stdbool.h>
#include "boat_log.h"
#include "event_sync.h"
#include "realtime.h"
#include "trip_manager.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Chu kỳ ghi file CSV thông số vận hành định kỳ (ms) */
#define SD_LOGGER_TELEMETRY_PERIOD_MS  5000u

/* Trạng thái mount FatFs (FC04 Reg 251: SD_LOG_MOUNTED) */
#define SD_LOG_STATE_UNMOUNTED         0u
#define SD_LOG_STATE_MOUNTED_OK        1u
#define SD_LOG_STATE_FS_ERROR          2u

typedef struct {
    uint16_t mount_state;      /* 0=Unmounted, 1=Mounted OK, 2=FatFs Error */
    uint16_t csv_write_count;  /* Số dòng thông số định kỳ 5s đã ghi vào DYYMMDD.CSV */
    uint16_t evt_write_count;  /* Số dòng sự kiện/lỗi đã ghi vào EVENTS.CSV */
    uint16_t offline_pending;  /* Số sự kiện offline đang chờ trong EVT_Q.BIN để đẩy bù MQTT */
} sd_logger_diag_t;

void SDLogger_Init(void);
void SDLogger_Task(void);

/* Đẩy nhanh sự kiện vào hàng đợi RAM để ghi tức thời vào EVENTS.CSV (non-blocking) */
void SDLogger_EnqueueCsvEvent(e_event_log_t event, uint32_t event_data,
                              const realtime_t *ts, bool has_real_date);

/* Phiên bản Đợt 3 đầy đủ (kèm BootID, EventSeq, Source, PrevValue) để hậu kiểm hộp đen */
void SDLogger_EnqueueCsvEventEx(e_event_log_t event, uint32_t event_data, uint32_t prev_data,
                                uint8_t source, uint32_t boot_id, uint32_t event_seq,
                                const realtime_t *ts, bool has_real_date);

/* Đẩy sự kiện vào hàng đợi lưu đệm EVT_Q.BIN (giữ tương thích API cũ -> chuyển tiếp EventSync) */
bool SDLogger_EnqueueOfflineMqttEvent(const boat_event_log_t *ev);

void SDLogger_GetDiag(sd_logger_diag_t *out);

/* Giao diện lưu trữ bền vững cho TripManager (TRIP_CHK.BIN 2 khe A/B + TRIPS.CSV) */
const trip_storage_ops_t *SDLogger_GetTripStorageOps(void);

/* Giao diện lưu trữ bền vững cho EventSync (EVT_Q.BIN 2 khe A/B + bản ghi CRC32) */
const event_sync_storage_ops_t *SDLogger_GetEventStorageOps(void);

/* Giao diện lưu trữ bền vững cho TelemBackfill (TEL_Q.BIN 30s/điểm -> scharge/backup/<ID>) */
const telem_backfill_storage_ops_t *SDLogger_GetTelemBackfillStorageOps(void);

#ifdef __cplusplus
}
#endif

#endif /* SD_LOGGER_H */
