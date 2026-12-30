#ifndef EVENT_SYNC_H
#define EVENT_SYNC_H

#include <stdint.h>
#include <stdbool.h>
#include "realtime.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 *  DOT 3: HANG DOI SU KIEN BEN VUNG (SD A/B HEADER + CRC32) & DONG BO MQTT
 *  THUAN C — KHONG PHU THUOC HAL / FATFS (KIEM THU TRUC TIEP TREN PC)
 * ========================================================================= */

#define EVT_SYNC_HDR_MAGIC          0x45514832UL /* 'EQH2' */
#define EVT_SYNC_REC_MAGIC          0x45565232UL /* 'EVR2' */
#define EVT_SYNC_VERSION            2u

/* Dung luong mac dinh (co the tuy chinh qua event_sync_config_t trong test) */
#define EVT_SYNC_DEFAULT_SD_CAP     32768u /* 32,768 * 40B = 1.31 MB (> 3 tuan mat 4G) */
#define EVT_SYNC_RAM_STAGING_CAP    64u    /* Bo dem RAM truoc khi flush xuong SD */
#define EVT_SYNC_HDR_SLOTS          2u     /* 2 khe A/B luan phien chong mat nguon */

/* Thoi gian & dieu tiet gui bu (ms) */
#define EVT_SYNC_DEFAULT_ACK_TIMEOUT_MS    6000u
#define EVT_SYNC_DEFAULT_BACKOFF_MIN_MS    1000u
#define EVT_SYNC_DEFAULT_BACKOFF_MAX_MS    8000u
#define EVT_SYNC_DEFAULT_BURST_PACE_MS     200u
#define EVT_SYNC_HIGH_WATER_PCT            80u

/* Co trang thai trong snapshot & FC04 ADR_INPUT_D3_FLAGS (187) */
#define EVT_SYNC_FLAG_SD_MOUNTED        (1u << 0)
#define EVT_SYNC_FLAG_QUEUE_LOADED      (1u << 1)
#define EVT_SYNC_FLAG_QUEUE_FULL        (1u << 2)
#define EVT_SYNC_FLAG_QUEUE_HIGH_WATER  (1u << 3)
#define EVT_SYNC_FLAG_SD_WRITE_ERR      (1u << 4)
#define EVT_SYNC_FLAG_IN_FLIGHT         (1u << 5)
#define EVT_SYNC_FLAG_MQTT_LINK_UP      (1u << 6)
#define EVT_SYNC_FLAG_TLS_ACTIVE        (1u << 7)
#define EVT_SYNC_FLAG_CORRUPT_RECOVERED (1u << 8)
#define EVT_SYNC_FLAG_RAM_FALLBACK      (1u << 9)
#define EVT_SYNC_FLAG_TEL_PENDING       (1u << 10)

/* ==================== CAU HINH HANG DOI TELEMETRY BU 30S (TEL_Q.BIN) ==================== */
#define TEL_SYNC_HDR_MAGIC              0x54514831UL /* 'TQH1' */
#define TEL_SYNC_REC_MAGIC              0x54424631UL /* 'TBF1' */
#define TEL_SYNC_VERSION                1u
#define TEL_SYNC_FRAME_SIZE             350u
#define TEL_SYNC_DEFAULT_SD_CAP         16384u       /* 16,384 * 30s = 136.5 gio (~5.7 ngay 24/24, ~6.09 MB) */
#define TEL_SYNC_RAM_STAGING_CAP        4u           /* 4 * 372B = 1.48 KB RAM staging */
#define TEL_SYNC_SAMPLE_PERIOD_MS       30000u       /* Luu 1 diem moi 30 giay khi mat 4G */
#define TEL_SYNC_DEFAULT_PACE_MS        1000u        /* Rai 1 diem bu moi 1 giay (uu tien thap) */

#define TEL_REC_FLAG_GPS_FIXED          (1u << 0)
#define TEL_REC_FLAG_TIME_SYNCED        (1u << 1)

/* Co ly do reset STM32 RCC->CSR (FC04 ADR_INPUT_D3_RESET_REASON = 185) */
#define EVT_RESET_PIN                   (1u << 0)
#define EVT_RESET_POR                   (1u << 1)
#define EVT_RESET_SFT                   (1u << 2)
#define EVT_RESET_IWDG                  (1u << 3)
#define EVT_RESET_WWDG                  (1u << 4)
#define EVT_RESET_LPWR                  (1u << 5)

/* Nguon phat sinh su kien */
typedef enum {
    EVT_SRC_VCU      = 0u,
    EVT_SRC_BMS      = 1u,
    EVT_SRC_DRIVER   = 2u,
    EVT_SRC_GPS      = 3u,
    EVT_SRC_IMD      = 4u,
    EVT_SRC_SYSTEM   = 5u,
    EVT_SRC_CAN_DIAG = 6u,
    EVT_SRC_NET      = 7u,
    EVT_SRC_MPPT     = 8u
} event_sync_source_t;

/* Trang thai may dong bo MQTT (FC04 ADR_INPUT_D3_SYNC_STATE = 186) */
typedef enum {
    EVT_SYNC_STATE_IDLE           = 0u,
    EVT_SYNC_STATE_WAIT_LINK      = 1u,
    EVT_SYNC_STATE_IN_FLIGHT      = 2u,
    EVT_SYNC_STATE_BACKOFF        = 3u,
    EVT_SYNC_STATE_COMMIT_PENDING = 4u
} event_sync_state_t;

/* Co trong tung ban ghi su kien */
#define EVT_REC_FLAG_MQTT_REQUIRED      (1u << 0)
#define EVT_REC_FLAG_CRITICAL_ALARM     (1u << 1)
#define EVT_REC_FLAG_PERSISTED_SD       (1u << 2)

/* Ban ghi su kien ben vung trong EVT_Q.BIN (dung 40 byte, co CRC32 rieng) */
typedef struct {
    uint32_t magic;            /* EVT_SYNC_REC_MAGIC */
    uint32_t boot_session_id;  /* Ma phien boot tang don dieu qua tung lan khoi dong */
    uint32_t event_seq;        /* Thu tu su kien tang don dieu trong phien boot (1..) */
    uint32_t uptime_s;         /* Giay don dieu tu luc bat nguon */
    uint32_t event_data;       /* Gia tri / ma loi moi */
    uint32_t prev_data;        /* Gia tri truoc do (neu co) */
    uint8_t  date_time[6];     /* [sec, min, hour, day, month, year] khop realtime_t */
    uint8_t  event_code;       /* e_event_log_t */
    uint8_t  time_quality;     /* 0 = uptime fallback, 1 = RTC/GPS dong bo thuc */
    uint8_t  source;           /* event_sync_source_t */
    uint8_t  flags;            /* EVT_REC_FLAG_* */
    uint16_t reserved;
    uint32_t crc32;            /* IEEE 802.3 CRC32 tren 36 byte dau */
} event_sync_record_t;

/* Header metadata A/B cua EVT_Q.BIN (dung 48 byte x 2 khe = 96 byte dau file) */
typedef struct {
    uint32_t magic;            /* EVT_SYNC_HDR_MAGIC */
    uint16_t version;          /* EVT_SYNC_VERSION */
    uint16_t flags;            /* Co trang thai luu tru */
    uint32_t hdr_seq;          /* So thu tu ghi header A/B tang don dieu */
    uint32_t boot_session_id;  /* Phien boot lon nhat da ghi nhan */
    uint32_t write_idx;        /* Chi so ghi don dieu (slot = idx % capacity) */
    uint32_t read_idx;         /* Chi so doc/commit don dieu (read_idx <= write_idx) */
    uint32_t last_written_seq; /* event_seq cua ban ghi cuoi cung da commit header */
    uint32_t total_persisted;  /* Tong so ban ghi da luu xuong SD */
    uint32_t total_acked;      /* Tong so ban ghi da duoc MQTT PUBACK xac nhan */
    uint32_t total_dropped;    /* Tong so ban ghi bi tu choi do day hang doi */
    uint32_t corrupt_skipped;  /* Tong so ban ghi loi CRC da co lap bo qua */
    uint32_t crc32;            /* IEEE 802.3 CRC32 tren 44 byte dau */
} event_sync_hdr_t;

/* Cau hinh module (cho phep thu nho dung luong khi kiem thu day hang doi) */
typedef struct {
    uint32_t sd_capacity;        /* So ban ghi toi da trong EVT_Q.BIN (mac dinh 4096) */
    uint32_t ram_capacity;       /* So ban ghi toi da trong RAM staging (<= EVT_SYNC_RAM_STAGING_CAP) */
    uint32_t ack_timeout_ms;     /* Qua han cho PUBACK */
    uint32_t backoff_min_ms;     /* Backoff ban dau sau timeout */
    uint32_t backoff_max_ms;     /* Backoff toi da */
    uint32_t burst_pace_ms;      /* Gian cach toi thieu giua 2 su kien khi day bu */
    uint8_t  high_water_pct;     /* Nguong canh bao gan day (%) */
} event_sync_config_t;

/* Giao dien luu tru tiem phu thuoc (FatFs tren STM32, RAM image gia lap tren PC) */
typedef struct {
    bool (*is_ready)(void *ctx);
    bool (*read_hdr_slot)(void *ctx, uint8_t slot_idx, event_sync_hdr_t *out);
    bool (*write_hdr_slot)(void *ctx, uint8_t slot_idx, const event_sync_hdr_t *hdr);
    bool (*read_record)(void *ctx, uint32_t slot_idx, event_sync_record_t *out);
    bool (*write_record)(void *ctx, uint32_t slot_idx, const event_sync_record_t *rec);
    bool (*compact_queue)(void *ctx); /* Optional: thu gon file khi hang doi rong */
    void *ctx;
} event_sync_storage_ops_t;

/* Ban chup nhat quan cho Modbus FC04 (184..199) */
typedef struct {
    uint32_t boot_session_id;
    uint16_t reset_reason;
    uint16_t sync_state;
    uint16_t flags;
    uint32_t events_generated;
    uint32_t events_persisted;
    uint32_t events_acked;
    uint32_t events_pending;
    uint32_t events_dropped;
    uint32_t retry_cnt;
    uint32_t bad_ack_cnt;
    uint32_t sd_err_cnt;
    uint16_t last_pkt_id;
    uint32_t last_ack_seq;
    uint32_t link_drop_cycles;
    uint32_t tel_generated;
    uint32_t tel_persisted;
    uint32_t tel_acked;
    uint32_t tel_pending;
    uint32_t tel_overwritten;
} event_sync_snapshot_t;

/* Ban ghi telemetry 350B luu dem trong TEL_Q.BIN (372 byte, co CRC32 rieng) */
typedef struct {
    uint32_t magic;                         /* TEL_SYNC_REC_MAGIC */
    uint32_t boot_session_id;
    uint32_t sample_seq;
    uint16_t payload_len;                   /* 350 */
    uint16_t flags;                         /* TEL_REC_FLAG_* */
    uint8_t  payload[TEL_SYNC_FRAME_SIZE];  /* Khung 350B gui thang len scharge/backup/<ID> */
    uint16_t reserved;
    uint32_t crc32;                         /* IEEE 802.3 CRC32 tren 368 byte dau */
} telem_backfill_record_t;

/* Header A/B cua TEL_Q.BIN (48 byte x 2 khe = 96 byte dau file) */
typedef struct {
    uint32_t magic;            /* TEL_SYNC_HDR_MAGIC */
    uint16_t version;          /* TEL_SYNC_VERSION */
    uint16_t flags;
    uint32_t hdr_seq;
    uint32_t boot_session_id;
    uint32_t write_idx;
    uint32_t read_idx;
    uint32_t last_written_seq;
    uint32_t total_persisted;
    uint32_t total_acked;
    uint32_t total_overwritten;
    uint32_t corrupt_skipped;
    uint32_t crc32;
} telem_backfill_hdr_t;

typedef struct {
    uint32_t sd_capacity;         /* Mac dinh 1024 diem (ghi vong ring khi day) */
    uint32_t ram_capacity;        /* <= TEL_SYNC_RAM_STAGING_CAP */
    uint32_t sample_period_ms;    /* Mac dinh 30000 ms */
    uint32_t send_pace_ms;        /* Mac dinh 1000 ms */
    uint32_t ack_timeout_ms;      /* Mac dinh 6000 ms */
    bool     require_valid_time;  /* Chi luu khi co gio thuc (RTC/GPS) de Server backup nhan */
} telem_backfill_config_t;

typedef struct {
    bool (*is_ready)(void *ctx);
    bool (*read_hdr_slot)(void *ctx, uint8_t slot_idx, telem_backfill_hdr_t *out);
    bool (*write_hdr_slot)(void *ctx, uint8_t slot_idx, const telem_backfill_hdr_t *hdr);
    bool (*read_record)(void *ctx, uint32_t slot_idx, telem_backfill_record_t *out);
    bool (*write_record)(void *ctx, uint32_t slot_idx, const telem_backfill_record_t *rec);
    bool (*compact_queue)(void *ctx);
    void *ctx;
} telem_backfill_storage_ops_t;

/* Bien Live Expressions theo doi truc tiep tren STM32CubeIDE */
typedef struct {
    uint32_t boot_session_id;
    uint16_t reset_reason;
    uint8_t  sync_state;
    uint8_t  active_hdr_slot;
    uint16_t flags;
    uint16_t last_pkt_id;
    uint32_t events_generated;
    uint32_t events_persisted;
    uint32_t events_acked;
    uint32_t events_pending_sd;
    uint32_t events_pending_ram;
    uint32_t events_dropped_full;
    uint32_t sd_read_idx;
    uint32_t sd_write_idx;
    uint32_t in_flight_seq;
    uint32_t in_flight_boot_id;
    uint32_t last_ack_seq;
    uint32_t retry_cnt;
    uint32_t timeout_cnt;
    uint32_t wrong_ack_cnt;
    uint32_t dup_or_late_ack_cnt;
    uint32_t sd_io_err_cnt;
    uint32_t corrupt_rec_skipped_cnt;
    uint32_t tail_rec_recovered_cnt;
    uint32_t link_drop_cnt;
    uint32_t link_recover_cnt;
    /* Bo dem hang doi telemetry bu 30s/diem (TEL_Q.BIN -> scharge/backup/<ID>) */
    uint32_t tel_generated;
    uint32_t tel_persisted;
    uint32_t tel_acked;
    uint32_t tel_pending_sd;
    uint32_t tel_pending_ram;
    uint32_t tel_overwritten_cnt;
    uint32_t tel_corrupt_skipped_cnt;
    uint32_t tel_retry_cnt;
} event_sync_live_debug_t;

extern event_sync_live_debug_t g_evt_sync_live;

/* Khoi tao cau hinh mac dinh & module */
void EventSync_GetDefaultConfig(event_sync_config_t *cfg);
void EventSync_Init(const event_sync_config_t *cfg, const event_sync_storage_ops_t *ops);
void EventSync_SetResetReason(uint16_t reset_reason_mask);
uint16_t EventSync_GetResetReason(void);
uint32_t EventSync_GetBootSessionId(void);

/* Bao trang thai mount / unmount the SD (goi tu SDLogger_Task) */
void EventSync_OnStorageMounted(uint32_t now_ms);
void EventSync_OnStorageUnmounted(void);

/* Day 1 su kien moi vao hang doi ben vung (KHONG ghi de im lang khi day).
 * Tra true neu duoc tiep nhan; out_rec (tuy chon) nhan ban ghi da gan BootID & EventSeq. */
bool EventSync_Enqueue(uint8_t event_code,
                       uint32_t event_data,
                       uint32_t prev_data,
                       event_sync_source_t source,
                       const realtime_t *ts,
                       bool time_synced,
                       uint32_t uptime_s,
                       bool critical_alarm,
                       event_sync_record_t *out_rec);

/* Thuc hien toi da 1 thao tac I/O SD (commit header / ghi 1 ban ghi / nap san 1 ban ghi head).
 * Tra true neu da thuc hien thao tac I/O SD trong nhip nay. */
bool EventSync_ServiceStorage(uint32_t now_ms);

/* Cap nhat trang thai ket noi 4G/MQTT (tu dong huy in-flight KHONG tang read_idx khi rot mang) */
void EventSync_OnLinkStateChanged(bool connected, uint32_t now_ms);

/* Kiem tra con su kien san sang gui MQTT hay khong (O(1) RAM, khong I/O SD) */
bool EventSync_HasPendingToSend(void);

/* Peek ban ghi dau hang doi de gui MQTT QoS-1 (KHONG xoa khoi hang doi).
 * Cap phat packet_id don dieu 1..65535 va co dup (0=lan dau, 1=gui lai). */
bool EventSync_BeginSend(uint32_t now_ms,
                         event_sync_record_t *out_rec,
                         uint16_t *out_packet_id,
                         uint8_t *out_dup);

/* Xac nhan khi nhan goi PUBACK tu MQTT Broker.
 * CHI commit (tang read_idx) khi packet_id khop chinh xac voi ban tin dang cho ACK. */
bool EventSync_OnPuback(uint16_t packet_id, uint32_t now_ms);

/* Xu ly qua han PUBACK hoac dut lien ket giua chung (giu nguyen read_idx, tang retry & backoff) */
void EventSync_OnSendTimeout(uint32_t now_ms, bool link_lost);

/* Kiem tra timeout chu dong (tuy chon neu tang tren khong tu dem timer) */
void EventSync_PollTimeout(uint32_t now_ms);

/* Lay ban chup nhat quan cho Modbus FC04 & SDLogger_GetDiag */
void EventSync_CaptureSnapshot(event_sync_snapshot_t *out);
uint32_t EventSync_GetPendingCount(void);
bool EventSync_IsQueueFullWarning(void);

/* Tien ich CRC32 & kiem tra toan ven (xuat ra cho unit test) */
uint32_t EventSync_CalcCrc32(const void *data, uint32_t len);
uint32_t EventSync_CalcHdrCrc32(const event_sync_hdr_t *hdr);
uint32_t EventSync_CalcRecCrc32(const event_sync_record_t *rec);
bool     EventSync_ValidateHdr(const event_sync_hdr_t *hdr, uint32_t max_cap);
bool     EventSync_ValidateRec(const event_sync_record_t *rec);

/* ==================== API HANG DOI TELEMETRY BU 30S (TEL_Q.BIN -> scharge/backup/<ID>) ====================
 * Hoan toan tach biet voi EVT_Q.BIN va LUON co uu tien thap hon su kien/canh bao:
 *  - Chi lay mau khi mat ket noi 4G (moi 30s) va da co gio thuc (RTC/GPS).
 *  - Khi day 1024 diem (>8.5 gio), cho phep ghi vong (ring) giu 8.5 gio quy dao gan nhat.
 *  - Chi cho phep BeginSend khi EventSync_GetPendingCount() == 0 (da day het 100% su kien!). */
void     TelemBackfill_GetDefaultConfig(telem_backfill_config_t *cfg);
void     TelemBackfill_Init(const telem_backfill_config_t *cfg, const telem_backfill_storage_ops_t *ops);
void     TelemBackfill_OnStorageMounted(uint32_t now_ms);
void     TelemBackfill_OnStorageUnmounted(void);
bool     TelemBackfill_ShouldSampleOffline(uint32_t now_ms);
bool     TelemBackfill_EnqueueFrame(const uint8_t *frame350, uint16_t len,
                                    bool time_synced, bool gps_fixed, uint32_t now_ms);
bool     TelemBackfill_ServiceStorage(uint32_t now_ms);
bool     TelemBackfill_HasPendingToSend(void);
uint32_t TelemBackfill_GetPendingCount(void);
bool     TelemBackfill_BeginSend(uint32_t now_ms,
                                 telem_backfill_record_t *out_rec,
                                 uint16_t *out_packet_id,
                                 uint8_t *out_dup);
bool     TelemBackfill_OnPuback(uint16_t packet_id, uint32_t now_ms);
void     TelemBackfill_OnSendTimeout(uint32_t now_ms, bool link_lost);
uint32_t TelemBackfill_CalcHdrCrc32(const telem_backfill_hdr_t *hdr);
uint32_t TelemBackfill_CalcRecCrc32(const telem_backfill_record_t *rec);
bool     TelemBackfill_ValidateHdr(const telem_backfill_hdr_t *hdr, uint32_t max_cap);
bool     TelemBackfill_ValidateRec(const telem_backfill_record_t *rec);

#ifdef __cplusplus
}
#endif

#endif /* EVENT_SYNC_H */
