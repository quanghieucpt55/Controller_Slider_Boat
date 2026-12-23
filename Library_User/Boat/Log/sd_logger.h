#ifndef SD_LOGGER_H
#define SD_LOGGER_H

#include <stdint.h>
#include <stdbool.h>
#include "boat_log.h"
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

/* Đẩy sự kiện vào hàng đợi lưu đệm EVT_Q.BIN khi mất kết nối 4G MQTT */
bool SDLogger_EnqueueOfflineMqttEvent(const boat_event_log_t *ev);

void SDLogger_GetDiag(sd_logger_diag_t *out);

/* Giao diện lưu trữ bền vững cho TripManager (TRIP_CHK.BIN 2 khe A/B + TRIPS.CSV) */
const trip_storage_ops_t *SDLogger_GetTripStorageOps(void);

#ifdef __cplusplus
}
#endif

#endif /* SD_LOGGER_H */
