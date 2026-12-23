#ifndef TRIP_MANAGER_H
#define TRIP_MANAGER_H

#include <stdint.h>
#include <stdbool.h>
#include "gps_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 *  QUẢN LÝ CHUYẾN ĐI TỰ ĐỘNG & LỌC TRÔI GPS (THUẦN C — KHÔNG PHỤ THUỘC HAL)
 * =========================================================================
 *  Toàn bộ ngưỡng cấu hình mặc định tập trung tại đây kèm đơn vị rõ ràng.
 *  Đây là giá trị khởi đầu để hiệu chỉnh bằng log thực tế trên canô.
 */
#define TRIP_CFG_START_SOG_KMH_X100      100u    /* 1.00 km/h: SOG đã lọc > ngưỡng để xác nhận di chuyển */
#define TRIP_CFG_STOP_SOG_KMH_X100       50u     /* 0.50 km/h: SOG đã lọc < ngưỡng để xác nhận tạm dừng */
#define TRIP_CFG_CONFIRM_START_MS        3000u   /* 3000 ms: thời gian liên tục > 1.00 km/h */
#define TRIP_CFG_CONFIRM_STOP_MS         3000u   /* 3000 ms: thời gian liên tục < 0.50 km/h */
#define TRIP_CFG_RMC_TIMEOUT_MS          2500u   /* 2500 ms: quá hạn RMC (GPS 1 Hz) => GPS_LOST */
#define TRIP_CFG_MAX_SAMPLE_DT_MS        2500u   /* 2500 ms: khoảng mẫu tối đa được tích phân liên tiếp */
#define TRIP_CFG_MIN_SAMPLE_DT_MS        100u    /* 100 ms: ngưỡng chặn burst gói dồn trong cùng nhịp */
#define TRIP_CFG_MAX_UTC_MONO_SKEW_MS    1000u   /* 1000 ms: lệch tối đa |dt_utc - dt_mono| */
#define TRIP_CFG_MAX_SOG_KMH_X100        12000u  /* 120.00 km/h: ngưỡng loại xung tốc độ phi thực tế */
#define TRIP_CFG_MAX_POS_SPEED_KMH       140u    /* 140 km/h: ngưỡng tốc độ bước nhảy tọa độ phi thực tế */
#define TRIP_CFG_POS_JUMP_MARGIN_M       35u     /* 35 m: biên dung sai bước nhảy tọa độ GPS */
#define TRIP_CFG_IGN_OFF_CONFIRM_MS      100u    /* 100 ms: xác nhận khóa OFF (sau chống dội 20 ms) */
#define TRIP_CFG_CHECKPOINT_PERIOD_MS    30000u  /* 30000 ms (30 s): chu kỳ lưu checkpoint MicroSD */
#define TRIP_CFG_STORAGE_RETRY_MS        5000u   /* 5000 ms: chu kỳ thử ghi lại khi thẻ lỗi/chưa sẵn */
#define TRIP_CFG_MIN_CONFIRM_SAMPLES     3u      /* >= 3 mẫu mới hợp lệ trong đợt xác nhận */

#define TRIP_DIST_START_INVALID_U32      0xFFFFFFFFUL
#define TRIP_SOG_FILT_INVALID_U16        0xFFFFu

#define TRIP_PERSIST_MAGIC               0x54524950UL /* 'TRIP' */
#define TRIP_PERSIST_VERSION             1u

/* Trạng thái chuyến đi (tách riêng với trạng thái chuyển động & GPS) */
typedef enum {
    TRIP_STATE_IDLE             = 0u, /* Chưa tạo chuyến (chờ di chuyển) */
    TRIP_STATE_CONFIRMING_START = 1u, /* Đang xác nhận bắt đầu di chuyển (>1.0 km/h, <3s) */
    TRIP_STATE_ACTIVE_MOVING    = 2u, /* Đang trong chuyến & đang di chuyển */
    TRIP_STATE_ACTIVE_PAUSED    = 3u  /* Đang trong chuyến & tạm dừng / mất GPS */
} trip_state_t;

/* Trạng thái chuyển động */
typedef enum {
    TRIP_MOTION_STATIONARY      = 0u,
    TRIP_MOTION_CONFIRMING_MOVE = 1u,
    TRIP_MOTION_MOVING          = 2u,
    TRIP_MOTION_CONFIRMING_STOP = 3u,
    TRIP_MOTION_GPS_LOST        = 4u
} trip_motion_state_t;

/* Chất lượng GPS cho quản lý chuyến đi */
typedef enum {
    TRIP_GPS_NO_DATA    = 0u, /* Chưa có RMC hoặc quá hạn >= rmc_timeout_ms */
    TRIP_GPS_NO_FIX     = 1u, /* Nhận RMC trạng thái V / mode N */
    TRIP_GPS_BAD_SAMPLE = 2u, /* Mẫu thiếu SOG / lỗi tọa độ / xung nhiễu */
    TRIP_GPS_FIX_OK     = 3u  /* Mẫu RMC mới, trạng thái A, tọa độ & SOG hợp lệ */
} trip_gps_quality_t;

/* Lý do kết thúc chuyến */
typedef enum {
    TRIP_END_NONE                   = 0u,
    TRIP_END_IGN_OFF                = 1u, /* Tắt khóa điện về OFF được xác nhận */
    TRIP_END_POWER_LOSS_INTERRUPTED = 2u  /* Mất nguồn giữa chuyến (phục hồi từ checkpoint) */
} trip_end_reason_t;

/* Trạng thái khóa điện đã giải mã + chống dội cấp vào TripManager */
typedef enum {
    TRIP_IGN_UNINIT  = 0u, /* Chưa chạy VCU_StateTask lần đầu */
    TRIP_IGN_OFF     = 1u, /* IGNITION_LEVEL_0 */
    TRIP_IGN_ON_L1   = 2u, /* IGNITION_LEVEL_1 */
    TRIP_IGN_ON_L2   = 3u, /* IGNITION_LEVEL_2 */
    TRIP_IGN_INVALID = 4u  /* IGNITION_LEVEL_INVALID (tổ hợp chân lỗi/chuyển nấc) */
} trip_ign_state_t;

/* Trạng thái bản ghi lưu trữ bền vững */
typedef enum {
    TRIP_REC_STATE_EMPTY       = 0u,
    TRIP_REC_STATE_ACTIVE      = 1u,
    TRIP_REC_STATE_FINAL       = 2u,
    TRIP_REC_STATE_INTERRUPTED = 3u
} trip_rec_state_t;

/* Cờ bitmask xuất trong snapshot & Modbus FC04 ADR_INPUT_TRIP_FLAGS */
#define TRIP_FLAG_HAS_START_POINT        (1u << 0)
#define TRIP_FLAG_DIST_START_VALID       (1u << 1)
#define TRIP_FLAG_GPS_FRESH              (1u << 2)
#define TRIP_FLAG_GPS_GAP_OCCURRED       (1u << 3)
#define TRIP_FLAG_TIME_SYNCED            (1u << 4)
#define TRIP_FLAG_NO_STORAGE             (1u << 5)
#define TRIP_FLAG_STORAGE_ERR            (1u << 6)
#define TRIP_FLAG_PENDING_SAVE           (1u << 7)
#define TRIP_FLAG_LAST_TRIP_VALID        (1u << 8)
#define TRIP_FLAG_LAST_TRIP_INTERRUPTED  (1u << 9)
#define TRIP_FLAG_IGN_VALID_ON           (1u << 10)
#define TRIP_FLAG_IGN_OFF_CONFIRMED      (1u << 11)

/* Cấu hình tập trung (có thể hiệu chỉnh bằng dữ liệu chạy thật) */
typedef struct {
    uint16_t start_sog_kmh_x100;     /* 0.01 km/h */
    uint16_t stop_sog_kmh_x100;      /* 0.01 km/h */
    uint32_t confirm_start_ms;       /* ms */
    uint32_t confirm_stop_ms;        /* ms */
    uint32_t rmc_timeout_ms;         /* ms */
    uint32_t max_sample_dt_ms;       /* ms */
    uint32_t min_sample_dt_ms;       /* ms */
    uint32_t max_utc_mono_skew_ms;   /* ms */
    uint16_t max_sog_kmh_x100;       /* 0.01 km/h */
    uint16_t max_pos_speed_kmh;      /* km/h */
    uint16_t pos_jump_margin_m;      /* m */
    uint32_t ign_off_confirm_ms;     /* ms */
    uint32_t checkpoint_period_ms;   /* ms */
    uint32_t storage_retry_ms;       /* ms */
    uint8_t  min_confirm_samples;    /* số mẫu mới tối thiểu */
} trip_config_t;

/* Mốc thời gian đồng hồ hiệu lực để lưu nhật ký (không dùng đo khoảng thời gian) */
typedef struct {
    uint8_t  dt[6];       /* [yy(0..99), month(1..12), day(1..31), hour(0..23), min(0..59), sec(0..59)] */
    uint8_t  time_synced; /* 1 = RTC/GPS thực, 0 = chỉ có uptime */
    uint32_t uptime_s;    /* giây đơn điệu từ lúc bật nguồn */
} trip_clock_t;

/* Bản ghi lưu bền vững (2 khe A/B luân phiên có phiên bản, số thứ tự, CRC32) */
typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t record_state;          /* trip_rec_state_t */
    uint32_t seq;                   /* số thứ tự ghi tăng đơn điệu */
    uint32_t trip_id;
    uint16_t end_reason;            /* trip_end_reason_t */
    uint16_t flags;                 /* cờ chất lượng tại thời điểm lưu */
    uint8_t  start_dt[6];
    uint8_t  end_dt[6];
    uint8_t  start_time_quality;    /* 0=uptime, 1=real clock */
    uint8_t  end_time_quality;      /* 0=uptime, 1=real clock */
    uint16_t reserved0;
    uint32_t start_uptime_s;
    uint32_t end_uptime_s;
    int32_t  start_lat_1e7;
    int32_t  start_lon_1e7;
    int32_t  last_lat_1e7;
    int32_t  last_lon_1e7;
    uint32_t last_pos_uptime_s;
    uint8_t  last_pos_dt[6];
    uint8_t  last_pos_valid;
    uint8_t  last_pos_time_quality;
    uint32_t dist_m;
    uint32_t duration_s;
    uint32_t moving_s;
    uint32_t gps_lost_s;
    uint32_t crc32;                 /* IEEE 802.3 CRC32 trên toàn bộ trường phía trước */
} trip_persist_record_t;

/* Giao diện lưu trữ tiêm phụ thuộc (SD trên STM32, RAM giả lập trên PC test) */
typedef struct {
    bool (*is_card_present)(void *ctx);
    bool (*is_ready)(void *ctx);
    bool (*read_slot)(void *ctx, uint8_t slot_idx, trip_persist_record_t *out);
    bool (*write_slot)(void *ctx, uint8_t slot_idx, const trip_persist_record_t *rec);
    bool (*append_trip_csv)(void *ctx, const trip_persist_record_t *rec);
    void *ctx;
} trip_storage_ops_t;

/* Bản chụp nhất quán xuất qua Modbus FC04 & Live Expressions */
typedef struct {
    uint32_t snapshot_seq;
    uint32_t trip_id;
    uint16_t trip_state;            /* trip_state_t */
    uint16_t motion_state;          /* trip_motion_state_t */
    uint16_t gps_quality;           /* trip_gps_quality_t */
    uint16_t flags;                 /* TRIP_FLAG_* */
    uint32_t dist_m;                /* ĐÃ ĐI (m) */
    uint32_t dist_from_start_m;     /* CÁCH ĐIỂM XUẤT PHÁT (m), 0xFFFFFFFF nếu không hợp lệ */
    uint32_t duration_s;            /* THỜI GIAN CHUYẾN (s) */
    uint32_t moving_s;              /* Thời gian thực sự di chuyển (s) */
    uint32_t gps_lost_s;            /* Tổng thời gian thiếu GPS trong chuyến (s) */
    int32_t  start_lat_1e7;         /* Vĩ độ điểm xuất phát (độ * 1e7) */
    int32_t  start_lon_1e7;         /* Kinh độ điểm xuất phát (độ * 1e7) */
    uint16_t sog_filt_kmh_x100;     /* SOG đã lọc (0.01 km/h), 0xFFFF nếu chưa sẵn/mất GPS */
    uint16_t sog_raw_kmh_x100;      /* SOG thô gần nhất (0.01 km/h) */
    /* Kết quả chuyến trước gần nhất (tách biệt với phiên hiện tại) */
    uint32_t last_trip_id;
    uint32_t last_dist_m;
    uint32_t last_duration_s;
    uint32_t last_moving_s;
    uint32_t last_gps_lost_s;
    uint16_t last_end_reason;       /* trip_end_reason_t */
    uint16_t last_flags;
} trip_snapshot_t;

/* Biến chẩn đoán trực tiếp để theo dõi trong Live Expressions (STM32CubeIDE) */
typedef struct {
    uint32_t trip_id;
    uint8_t  trip_state;
    uint8_t  motion_state;
    uint8_t  gps_quality;
    uint8_t  ign_state;
    uint16_t flags;
    uint16_t sog_raw_kmh_x100;
    uint16_t sog_filt_kmh_x100;
    uint32_t dist_m;
    uint32_t dist_from_start_m;
    uint32_t duration_s;
    uint32_t moving_s;
    uint32_t gps_lost_s;
    int32_t  start_lat_1e7;
    int32_t  start_lon_1e7;
    int32_t  last_valid_lat_1e7;
    int32_t  last_valid_lon_1e7;
    uint32_t last_trip_id;
    uint32_t last_trip_dist_m;
    uint32_t last_trip_duration_s;
    uint16_t last_trip_end_reason;
    uint32_t rmc_accepted_cnt;
    uint32_t rmc_dup_reject_cnt;
    uint32_t rmc_bad_reject_cnt;
    uint32_t pos_jump_reject_cnt;
    uint32_t gap_break_cnt;
    uint32_t checkpoint_ok_cnt;
    uint32_t checkpoint_err_cnt;
    uint32_t csv_ok_cnt;
    uint32_t csv_err_cnt;
    uint32_t trips_completed_cnt;
    uint32_t trips_interrupted_cnt;
} trip_live_debug_t;

extern trip_live_debug_t g_trip_live;

/* Khởi tạo cấu hình mặc định */
void TripManager_GetDefaultConfig(trip_config_t *cfg);

/* Khởi tạo module (storage_ops có thể NULL nếu chạy không lưu trữ) */
void TripManager_Init(const trip_config_t *cfg, const trip_storage_ops_t *storage_ops);

/* Tùy chọn nối lại chuyến sau reset chỉ khi hệ thống xác định chắc chắn cùng phiên khóa */
void TripManager_SetSameSessionHint(bool same_session);

/* Nạp 1 mẫu RMC mới (đã tách từ gps_rmc_pop_sample); mỗi mẫu chỉ xử lý 1 lần */
void TripManager_OnGpsSample(const gps_rmc_sample_t *sample, const trip_clock_t *clk);

/* Tác vụ định kỳ trong vòng lặp chính (độc lập với callback GPS):
 * kiểm tra quá hạn GPS, xác nhận khóa OFF, cập nhật thời gian chuyến, lên lịch checkpoint */
void TripManager_Task(uint32_t now_ms, trip_ign_state_t ign, const trip_clock_t *clk);

/* Phục vụ tối đa 1 thao tác đọc/ghi lưu trữ (gọi từ SDLogger_Task ngoài ngắt) */
void TripManager_ServiceStorage(uint32_t now_ms);

/* Lấy bản chụp nhất quán dùng chung cho Modbus FC04 / ứng dụng */
void TripManager_CaptureSnapshot(trip_snapshot_t *out);

/* Lấy bản ghi chuyến gần nhất (trả true nếu đã có ít nhất 1 chuyến hoàn tất/gián đoạn) */
bool TripManager_GetLastTripRecord(trip_persist_record_t *out);

/* Tiện ích thuần toán học (xuất ra để kiểm thử độc lập trên PC) */
void     TripManager_IntegrateTrapezoid(uint16_t v0_kmh_x100, uint16_t v1_kmh_x100,
                                        uint32_t dt_ms, uint64_t *dist_mm, uint32_t *rem_720);
double   TripManager_HaversineMeters(int32_t lat1_1e7, int32_t lon1_1e7,
                                     int32_t lat2_1e7, int32_t lon2_1e7);
uint32_t TripManager_CalcRecordCrc32(const trip_persist_record_t *rec);
bool     TripManager_ValidateRecord(const trip_persist_record_t *rec);

#ifdef __cplusplus
}
#endif

#endif /* TRIP_MANAGER_H */
