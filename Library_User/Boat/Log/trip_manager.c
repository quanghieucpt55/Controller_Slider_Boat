#include "trip_manager.h"
#include <string.h>
#include <stddef.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define EARTH_RADIUS_M  6371008.8

/* ====================== Trạng thái nội bộ ====================== */
typedef struct {
    trip_config_t      cfg;
    trip_storage_ops_t storage;
    uint8_t            has_storage_ops;
    uint8_t            boot_recovered;
    uint8_t            same_session_hint;
    uint8_t            active_slot;          /* 0 hoặc 1 (A/B luân phiên) */
    uint32_t           persist_seq;
    uint32_t           next_trip_id;
    uint32_t           snapshot_seq;

    /* Trạng thái hiện hành */
    trip_state_t        state;
    trip_motion_state_t motion;
    trip_gps_quality_t  gps_quality;
    trip_ign_state_t    ign_state;

    /* Khóa điện & xác nhận OFF */
    uint8_t  ign_off_pending;
    uint32_t ign_off_start_tick;
    uint8_t  ign_confirmed_off;

    /* Cờ theo dõi & thời gian hiện tại */
    uint32_t last_task_now_ms;
    uint8_t  have_task_now;
    uint32_t trip_id;
    uint8_t  has_start_point;
    int32_t  start_lat_1e7;
    int32_t  start_lon_1e7;
    uint8_t  start_dt[6];
    uint8_t  start_time_quality;
    uint32_t start_uptime_s;
    uint32_t trip_start_tick_ms;
    uint32_t duration_base_s;          /* Dùng khi nối lại chuyến cùng phiên */
    uint8_t  gps_gap_occurred;

    /* Tích phân quãng đường & thời gian di chuyển (đã xác nhận) */
    uint64_t dist_mm;
    uint32_t dist_rem_720;
    uint64_t moving_ms;
    uint64_t gps_lost_ms;
    uint8_t  gps_lost_seg_active;
    uint32_t gps_lost_seg_start_tick;

    /* Tạm giữ trong pha xác nhận bắt đầu / tiếp tục */
    uint8_t  confirm_active;
    uint32_t confirm_start_tick;
    uint8_t  confirm_samples;
    int32_t  prov_start_lat_1e7;
    int32_t  prov_start_lon_1e7;
    uint8_t  prov_start_dt[6];
    uint8_t  prov_start_time_quality;
    uint32_t prov_start_uptime_s;
    uint32_t prov_start_tick_ms;
    uint64_t pending_mm;
    uint32_t pending_rem_720;
    uint64_t pending_moving_ms;

    /* Pha xác nhận dừng */
    uint32_t stop_confirm_start_tick;
    uint8_t  stop_confirm_samples;

    /* Chuỗi mẫu tích phân liên tiếp */
    uint8_t  prev_int_valid;
    uint16_t prev_int_sog;
    uint32_t prev_int_tick;

    /* Bộ lọc trung vị 3 mẫu SOG mới liên tiếp */
    uint16_t sog_win[3];
    uint8_t  sog_win_cnt;
    uint16_t sog_raw_last;
    uint16_t sog_filt_last;
    uint8_t  sog_filt_valid;

    /* Lọc mẫu trùng / đảo thứ tự / quá hạn GPS */
    uint8_t  have_last_rmc_seq;
    uint32_t last_rmc_seq;
    uint8_t  have_last_utc_epoch;
    int64_t  last_utc_epoch_ms;
    uint8_t  have_last_utc_tod;
    uint32_t last_utc_tod_ms;
    uint8_t  have_last_rmc_rx_tick;
    uint32_t last_rmc_rx_tick_ms;

    uint8_t  gps_fresh;
    uint32_t last_valid_rmc_tick_ms;
    uint8_t  current_pos_valid;
    int32_t  last_valid_lat_1e7;
    int32_t  last_valid_lon_1e7;
    uint32_t last_valid_pos_tick_ms;
    uint8_t  last_pos_dt[6];
    uint8_t  last_pos_time_quality;
    uint32_t last_pos_uptime_s;
    uint8_t  has_last_valid_pos;

    /* Bản ghi chuyến trước (tách biệt với phiên hiện tại) */
    uint8_t               last_trip_valid;
    trip_persist_record_t last_trip;

    /* Hàng chờ lưu trữ không chặn (gọi từ SDLogger_Task) */
    uint32_t              last_checkpoint_tick_ms;
    uint32_t              last_storage_err_tick_ms;
    uint8_t               no_storage;
    uint8_t               storage_err;
    uint8_t               pending_final_slot;
    uint8_t               pending_final_csv;
    trip_persist_record_t pending_final_rec;
    uint8_t               pending_chk_valid;
    trip_persist_record_t pending_chk_rec;

    /* Đồng hồ tham chiếu gần nhất */
    trip_clock_t          last_clk;
} trip_mgr_t;

static trip_mgr_t s_tm;
trip_live_debug_t g_trip_live;

/* ====================== Tiện ích thuần toán học ====================== */

static uint16_t median3_u16(uint16_t a, uint16_t b, uint16_t c)
{
    if (a > b) { uint16_t t = a; a = b; b = t; }
    if (b > c) { uint16_t t = b; b = c; c = t; }
    if (a > b) { uint16_t t = a; a = b; b = t; }
    return b;
}

/* Đếm số ngày kể từ 1970-01-01 (lịch Gregory chuẩn, xử lý đúng năm nhuận & đổi ngày) */
static int64_t days_from_civil(int y, unsigned m, unsigned d)
{
    y -= (m <= 2u) ? 1 : 0;
    int era = (y >= 0 ? y : (y - 399)) / 400;
    unsigned yoe = (unsigned)(y - era * 400);
    unsigned m_adj = (m > 2u) ? (m - 3u) : (m + 9u);
    unsigned doy = (153u * m_adj + 2u) / 5u + d - 1u;
    unsigned doe = yoe * 365u + yoe / 4u - yoe / 100u + doy;
    return (int64_t)era * 146097LL + (int64_t)doe - 719468LL;
}

static int64_t sample_utc_epoch_ms(const gps_rmc_sample_t *smp)
{
    int64_t days = days_from_civil((int)smp->utc_year, smp->utc_month, smp->utc_day);
    int64_t sod_ms = ((int64_t)smp->utc_hour * 3600LL +
                      (int64_t)smp->utc_minute * 60LL +
                      (int64_t)smp->utc_second) * 1000LL +
                     (int64_t)smp->utc_ms;
    return days * 86400000LL + sod_ms;
}

void TripManager_IntegrateTrapezoid(uint16_t v0_kmh_x100, uint16_t v1_kmh_x100,
                                    uint32_t dt_ms, uint64_t *dist_mm, uint32_t *rem_720)
{
    if (!dist_mm || !rem_720 || (dt_ms == 0u)) {
        return;
    }
    uint64_t num = ((uint64_t)v0_kmh_x100 + (uint64_t)v1_kmh_x100) * (uint64_t)dt_ms +
                   (uint64_t)(*rem_720);
    *dist_mm += num / 720ULL;
    *rem_720  = (uint32_t)(num % 720ULL);
}

double TripManager_HaversineMeters(int32_t lat1_1e7, int32_t lon1_1e7,
                                   int32_t lat2_1e7, int32_t lon2_1e7)
{
    const double deg2rad = M_PI / 180.0;
    const double lat1 = ((double)lat1_1e7 * 1e-7) * deg2rad;
    const double lon1 = ((double)lon1_1e7 * 1e-7) * deg2rad;
    const double lat2 = ((double)lat2_1e7 * 1e-7) * deg2rad;
    const double lon2 = ((double)lon2_1e7 * 1e-7) * deg2rad;

    const double dlat = lat2 - lat1;
    const double dlon = lon2 - lon1;

    const double sin_dlat = sin(dlat * 0.5);
    const double sin_dlon = sin(dlon * 0.5);
    double a = (sin_dlat * sin_dlat) + (cos(lat1) * cos(lat2) * sin_dlon * sin_dlon);
    if (a < 0.0) a = 0.0;
    if (a > 1.0) a = 1.0;

    return EARTH_RADIUS_M * 2.0 * asin(sqrt(a));
}

uint32_t TripManager_CalcRecordCrc32(const trip_persist_record_t *rec)
{
    if (!rec) {
        return 0u;
    }
    const uint8_t *bytes = (const uint8_t *)rec;
    const size_t len = offsetof(trip_persist_record_t, crc32);
    uint32_t crc = 0xFFFFFFFFUL;
    for (size_t i = 0u; i < len; i++) {
        crc ^= (uint32_t)bytes[i];
        for (uint8_t b = 0u; b < 8u; b++) {
            if (crc & 1u) {
                crc = (crc >> 1) ^ 0xEDB88320UL;
            } else {
                crc >>= 1;
            }
        }
    }
    return ~crc;
}

bool TripManager_ValidateRecord(const trip_persist_record_t *rec)
{
    if (!rec) {
        return false;
    }
    if ((rec->magic != TRIP_PERSIST_MAGIC) || (rec->version != TRIP_PERSIST_VERSION)) {
        return false;
    }
    if ((rec->record_state != (uint16_t)TRIP_REC_STATE_ACTIVE) &&
        (rec->record_state != (uint16_t)TRIP_REC_STATE_FINAL) &&
        (rec->record_state != (uint16_t)TRIP_REC_STATE_INTERRUPTED)) {
        return false;
    }
    if (rec->trip_id == 0u) {
        return false;
    }
    return (rec->crc32 == TripManager_CalcRecordCrc32(rec));
}

/* ====================== Tiện ích nội bộ ====================== */

static bool ign_is_valid_on(trip_ign_state_t ign)
{
    return (ign == TRIP_IGN_ON_L1) || (ign == TRIP_IGN_ON_L2);
}

static bool trip_is_active(void)
{
    return (s_tm.state == TRIP_STATE_ACTIVE_MOVING) ||
           (s_tm.state == TRIP_STATE_ACTIVE_PAUSED);
}

static void reset_provisional_confirm(void)
{
    s_tm.confirm_active     = 0u;
    s_tm.confirm_start_tick = 0u;
    s_tm.confirm_samples    = 0u;
    s_tm.pending_mm         = 0ULL;
    s_tm.pending_rem_720    = 0u;
    s_tm.pending_moving_ms  = 0ULL;
    s_tm.prev_int_valid     = 0u;
}

static void reset_sog_filter(void)
{
    s_tm.sog_win_cnt    = 0u;
    s_tm.sog_filt_valid = 0u;
    s_tm.sog_filt_last  = TRIP_SOG_FILT_INVALID_U16;
}

static uint32_t current_dist_m(void)
{
    if (!trip_is_active()) {
        return 0u;
    }
    uint64_t m = (s_tm.dist_mm + 500ULL) / 1000ULL;
    return (m > 0xFFFFFFFFULL) ? 0xFFFFFFFFUL : (uint32_t)m;
}

static uint32_t current_moving_s(void)
{
    if (!trip_is_active()) {
        return 0u;
    }
    uint64_t sec = (s_tm.moving_ms + 500ULL) / 1000ULL;
    return (sec > 0xFFFFFFFFULL) ? 0xFFFFFFFFUL : (uint32_t)sec;
}

static uint32_t current_gps_lost_s(uint32_t now_ms)
{
    if (!trip_is_active()) {
        return 0u;
    }
    uint64_t total_ms = s_tm.gps_lost_ms;
    if (s_tm.gps_lost_seg_active) {
        total_ms += (uint64_t)(now_ms - s_tm.gps_lost_seg_start_tick);
    }
    uint64_t sec = (total_ms + 500ULL) / 1000ULL;
    return (sec > 0xFFFFFFFFULL) ? 0xFFFFFFFFUL : (uint32_t)sec;
}

static uint32_t current_duration_s(uint32_t now_ms)
{
    if (!trip_is_active()) {
        return 0u;
    }
    uint32_t elapsed_s = (now_ms - s_tm.trip_start_tick_ms) / 1000u;
    uint64_t total_s = (uint64_t)s_tm.duration_base_s + (uint64_t)elapsed_s;
    return (total_s > 0xFFFFFFFFULL) ? 0xFFFFFFFFUL : (uint32_t)total_s;
}

static void capture_clock_or_fallback(const trip_clock_t *clk, uint32_t now_ms,
                                      uint8_t dt_out[6], uint8_t *tq_out, uint32_t *up_out)
{
    if (clk != NULL) {
        memcpy(dt_out, clk->dt, 6u);
        *tq_out = clk->time_synced ? 1u : 0u;
        *up_out = clk->uptime_s;
    } else if (s_tm.last_clk.time_synced) {
        memcpy(dt_out, s_tm.last_clk.dt, 6u);
        *tq_out = 1u;
        *up_out = now_ms / 1000u;
    } else {
        memset(dt_out, 0, 6u);
        *tq_out = 0u;
        *up_out = now_ms / 1000u;
    }
}

static void capture_sample_clock(const gps_rmc_sample_t *smp, const trip_clock_t *clk,
                                 uint8_t dt_out[6], uint8_t *tq_out, uint32_t *up_out)
{
    /* Ưu tiên giờ UTC trực tiếp của mẫu RMC nếu đầy đủ ngày+giờ, nếu không dùng clock hệ thống */
    if ((smp != NULL) && smp->utc_date_valid && smp->utc_time_valid) {
        dt_out[0] = (uint8_t)(smp->utc_year % 100u);
        dt_out[1] = smp->utc_month;
        dt_out[2] = smp->utc_day;
        dt_out[3] = smp->utc_hour;
        dt_out[4] = smp->utc_minute;
        dt_out[5] = smp->utc_second;
        *tq_out   = 1u;
        *up_out   = (clk != NULL) ? clk->uptime_s : (smp->rx_tick_ms / 1000u);
        return;
    }
    capture_clock_or_fallback(clk, (smp != NULL) ? smp->rx_tick_ms : s_tm.last_task_now_ms,
                              dt_out, tq_out, up_out);
}

static uint16_t build_flags(void)
{
    uint16_t f = 0u;
    const bool active = trip_is_active();
    const bool dist_start_ok = active && s_tm.has_start_point &&
                               (s_tm.gps_fresh != 0u) && (s_tm.current_pos_valid != 0u);

    if (active && s_tm.has_start_point) {
        f |= TRIP_FLAG_HAS_START_POINT;
    }
    if (dist_start_ok) {
        f |= TRIP_FLAG_DIST_START_VALID;
    }
    if (s_tm.gps_fresh != 0u) {
        f |= TRIP_FLAG_GPS_FRESH;
    }
    if (active && (s_tm.gps_gap_occurred != 0u)) {
        f |= TRIP_FLAG_GPS_GAP_OCCURRED;
    }
    if (active && (s_tm.start_time_quality != 0u)) {
        f |= TRIP_FLAG_TIME_SYNCED;
    }
    if (s_tm.no_storage != 0u) {
        f |= TRIP_FLAG_NO_STORAGE;
    }
    if (s_tm.storage_err != 0u) {
        f |= TRIP_FLAG_STORAGE_ERR;
    }
    if ((s_tm.pending_final_slot != 0u) || (s_tm.pending_final_csv != 0u) || (s_tm.pending_chk_valid != 0u)) {
        f |= TRIP_FLAG_PENDING_SAVE;
    }
    if (s_tm.last_trip_valid != 0u) {
        f |= TRIP_FLAG_LAST_TRIP_VALID;
        if (s_tm.last_trip.end_reason == (uint16_t)TRIP_END_POWER_LOSS_INTERRUPTED) {
            f |= TRIP_FLAG_LAST_TRIP_INTERRUPTED;
        }
    }
    if (ign_is_valid_on(s_tm.ign_state)) {
        f |= TRIP_FLAG_IGN_VALID_ON;
    }
    if (s_tm.ign_confirmed_off != 0u) {
        f |= TRIP_FLAG_IGN_OFF_CONFIRMED;
    }
    return f;
}

static void build_persist_record(trip_persist_record_t *rec,
                                 trip_rec_state_t rec_state,
                                 trip_end_reason_t end_reason,
                                 uint32_t now_ms,
                                 const trip_clock_t *clk)
{
    memset(rec, 0, sizeof(*rec));
    rec->magic        = TRIP_PERSIST_MAGIC;
    rec->version      = TRIP_PERSIST_VERSION;
    rec->record_state = (uint16_t)rec_state;
    s_tm.persist_seq++;
    rec->seq          = s_tm.persist_seq;
    rec->trip_id      = s_tm.trip_id;
    rec->end_reason   = (uint16_t)end_reason;
    rec->flags        = build_flags();

    memcpy(rec->start_dt, s_tm.start_dt, 6u);
    rec->start_time_quality = s_tm.start_time_quality;
    rec->start_uptime_s     = s_tm.start_uptime_s;

    capture_clock_or_fallback(clk, now_ms, rec->end_dt, &rec->end_time_quality, &rec->end_uptime_s);

    rec->start_lat_1e7 = s_tm.start_lat_1e7;
    rec->start_lon_1e7 = s_tm.start_lon_1e7;

    if (s_tm.has_last_valid_pos) {
        rec->last_lat_1e7          = s_tm.last_valid_lat_1e7;
        rec->last_lon_1e7          = s_tm.last_valid_lon_1e7;
        rec->last_pos_uptime_s     = s_tm.last_pos_uptime_s;
        memcpy(rec->last_pos_dt, s_tm.last_pos_dt, 6u);
        rec->last_pos_valid        = 1u;
        rec->last_pos_time_quality = s_tm.last_pos_time_quality;
    } else {
        rec->last_lat_1e7   = s_tm.start_lat_1e7;
        rec->last_lon_1e7   = s_tm.start_lon_1e7;
        rec->last_pos_valid = 0u;
    }

    rec->dist_m     = current_dist_m();
    rec->duration_s = current_duration_s(now_ms);
    rec->moving_s   = current_moving_s();
    rec->gps_lost_s = current_gps_lost_s(now_ms);
    rec->crc32      = TripManager_CalcRecordCrc32(rec);
}

static void refresh_live_debug(uint32_t now_ms)
{
    const bool active = trip_is_active();
    const uint16_t flags = build_flags();

    g_trip_live.trip_id         = active ? s_tm.trip_id : 0u;
    g_trip_live.trip_state      = (uint8_t)s_tm.state;
    g_trip_live.motion_state    = (uint8_t)s_tm.motion;
    g_trip_live.gps_quality     = (uint8_t)s_tm.gps_quality;
    g_trip_live.ign_state       = (uint8_t)s_tm.ign_state;
    g_trip_live.flags           = flags;
    g_trip_live.sog_raw_kmh_x100  = s_tm.sog_raw_last;
    g_trip_live.sog_filt_kmh_x100 = s_tm.sog_filt_valid ? s_tm.sog_filt_last : TRIP_SOG_FILT_INVALID_U16;
    g_trip_live.dist_m          = current_dist_m();
    g_trip_live.duration_s      = current_duration_s(now_ms);
    g_trip_live.moving_s        = current_moving_s();
    g_trip_live.gps_lost_s      = current_gps_lost_s(now_ms);
    g_trip_live.start_lat_1e7   = (active && s_tm.has_start_point) ? s_tm.start_lat_1e7 : 0;
    g_trip_live.start_lon_1e7   = (active && s_tm.has_start_point) ? s_tm.start_lon_1e7 : 0;
    g_trip_live.last_valid_lat_1e7 = s_tm.has_last_valid_pos ? s_tm.last_valid_lat_1e7 : 0;
    g_trip_live.last_valid_lon_1e7 = s_tm.has_last_valid_pos ? s_tm.last_valid_lon_1e7 : 0;

    if ((flags & TRIP_FLAG_DIST_START_VALID) != 0u) {
        double d = TripManager_HaversineMeters(s_tm.start_lat_1e7, s_tm.start_lon_1e7,
                                               s_tm.last_valid_lat_1e7, s_tm.last_valid_lon_1e7);
        g_trip_live.dist_from_start_m = (d >= 4294967294.0) ? 0xFFFFFFFEUL : (uint32_t)(d + 0.5);
    } else {
        g_trip_live.dist_from_start_m = TRIP_DIST_START_INVALID_U32;
    }

    if (s_tm.last_trip_valid) {
        g_trip_live.last_trip_id         = s_tm.last_trip.trip_id;
        g_trip_live.last_trip_dist_m     = s_tm.last_trip.dist_m;
        g_trip_live.last_trip_duration_s = s_tm.last_trip.duration_s;
        g_trip_live.last_trip_end_reason = s_tm.last_trip.end_reason;
    } else {
        g_trip_live.last_trip_id         = 0u;
        g_trip_live.last_trip_dist_m     = 0u;
        g_trip_live.last_trip_duration_s = 0u;
        g_trip_live.last_trip_end_reason = (uint16_t)TRIP_END_NONE;
    }
}

static void enter_gps_gap(uint32_t now_ms, trip_gps_quality_t quality)
{
    s_tm.gps_quality       = quality;
    s_tm.gps_fresh         = 0u;
    s_tm.current_pos_valid = 0u;
    s_tm.prev_int_valid    = 0u;
    reset_sog_filter();

    if (s_tm.state == TRIP_STATE_CONFIRMING_START) {
        reset_provisional_confirm();
        s_tm.state  = TRIP_STATE_IDLE;
        s_tm.motion = TRIP_MOTION_GPS_LOST;
    } else if (trip_is_active()) {
        reset_provisional_confirm();
        s_tm.state            = TRIP_STATE_ACTIVE_PAUSED;
        s_tm.motion           = TRIP_MOTION_GPS_LOST;
        s_tm.gps_gap_occurred = 1u;
        if (!s_tm.gps_lost_seg_active) {
            s_tm.gps_lost_seg_active     = 1u;
            s_tm.gps_lost_seg_start_tick = now_ms;
        }
        g_trip_live.gap_break_cnt++;
    } else {
        s_tm.motion = TRIP_MOTION_GPS_LOST;
    }
}

static void finalize_active_trip(uint32_t now_ms, trip_end_reason_t reason, const trip_clock_t *clk)
{
    if (!trip_is_active()) {
        return;
    }

    if (s_tm.gps_lost_seg_active) {
        s_tm.gps_lost_ms        += (uint64_t)(now_ms - s_tm.gps_lost_seg_start_tick);
        s_tm.gps_lost_seg_active = 0u;
    }

    trip_persist_record_t rec;
    build_persist_record(&rec, TRIP_REC_STATE_FINAL, reason, now_ms, clk);

    s_tm.last_trip       = rec;
    s_tm.last_trip_valid = 1u;

    /* Đưa bản ghi kết thúc vào hàng chờ lưu (chỉ 1 lần cho chuyến này) */
    s_tm.pending_final_rec  = rec;
    s_tm.pending_final_slot = s_tm.has_storage_ops ? 1u : 0u;
    s_tm.pending_final_csv  = s_tm.has_storage_ops ? 1u : 0u;
    s_tm.pending_chk_valid  = 0u;

    g_trip_live.trips_completed_cnt++;

    /* Đưa phiên hiện tại về IDLE sạch sẽ (giữ nguyên last_trip & lịch sử) */
    reset_provisional_confirm();
    s_tm.state                 = TRIP_STATE_IDLE;
    s_tm.motion                = s_tm.gps_fresh ? TRIP_MOTION_STATIONARY : TRIP_MOTION_GPS_LOST;
    s_tm.trip_id               = 0u;
    s_tm.has_start_point       = 0u;
    s_tm.start_lat_1e7         = 0;
    s_tm.start_lon_1e7         = 0;
    s_tm.start_time_quality    = 0u;
    s_tm.start_uptime_s        = 0u;
    s_tm.trip_start_tick_ms    = 0u;
    s_tm.duration_base_s       = 0u;
    s_tm.gps_gap_occurred      = 0u;
    s_tm.dist_mm               = 0ULL;
    s_tm.dist_rem_720          = 0u;
    s_tm.moving_ms             = 0ULL;
    s_tm.gps_lost_ms           = 0ULL;
    s_tm.gps_lost_seg_active   = 0u;
    s_tm.stop_confirm_samples  = 0u;
}

static void perform_boot_recovery(uint32_t now_ms)
{
    s_tm.boot_recovered = 1u;
    if (!s_tm.has_storage_ops || (s_tm.storage.read_slot == NULL)) {
        return;
    }

    trip_persist_record_t slot_rec[2];
    bool valid[2] = { false, false };

    for (uint8_t i = 0u; i < 2u; i++) {
        memset(&slot_rec[i], 0, sizeof(slot_rec[i]));
        if (s_tm.storage.read_slot(s_tm.storage.ctx, i, &slot_rec[i])) {
            valid[i] = TripManager_ValidateRecord(&slot_rec[i]);
        }
    }

    int best_idx = -1;
    if (valid[0] && valid[1]) {
        /* So sánh seq có xử lý vòng quanh 32 bit */
        int32_t diff = (int32_t)(slot_rec[1].seq - slot_rec[0].seq);
        best_idx = (diff >= 0) ? 1 : 0;
    } else if (valid[0]) {
        best_idx = 0;
    } else if (valid[1]) {
        best_idx = 1;
    }

    if (best_idx < 0) {
        return;
    }

    const trip_persist_record_t *best = &slot_rec[best_idx];
    s_tm.active_slot = (uint8_t)(best_idx ^ 1); /* Ghi kế tiếp sang khe còn lại để bảo toàn bản tốt */
    if (best->seq > s_tm.persist_seq) {
        s_tm.persist_seq = best->seq;
    }
    if (best->trip_id >= s_tm.next_trip_id) {
        s_tm.next_trip_id = best->trip_id + 1u;
    }

    /* Nếu thẻ mới mount muộn khi VCU đã kịp khởi chạy chuyến mới trong RAM -> giữ chuyến hiện tại, chỉ bảo vệ trip_id */
    if (trip_is_active()) {
        if (s_tm.trip_id <= best->trip_id) {
            s_tm.trip_id = s_tm.next_trip_id;
            s_tm.next_trip_id++;
        }
        return;
    }

    if (best->record_state == (uint16_t)TRIP_REC_STATE_ACTIVE) {
        if (s_tm.same_session_hint) {
            /* Chỉ nối lại chuyến khi có bằng chứng cùng phiên khóa; không cộng thời gian mất điện */
            s_tm.state                   = TRIP_STATE_ACTIVE_PAUSED;
            s_tm.motion                  = TRIP_MOTION_GPS_LOST;
            s_tm.trip_id                 = best->trip_id;
            s_tm.has_start_point         = 1u;
            s_tm.start_lat_1e7           = best->start_lat_1e7;
            s_tm.start_lon_1e7           = best->start_lon_1e7;
            memcpy(s_tm.start_dt, best->start_dt, 6u);
            s_tm.start_time_quality      = best->start_time_quality;
            s_tm.start_uptime_s          = best->start_uptime_s;
            s_tm.trip_start_tick_ms      = now_ms;
            s_tm.duration_base_s         = best->duration_s; /* Không cộng thời gian mất điện */
            s_tm.dist_mm                 = (uint64_t)best->dist_m * 1000ULL;
            s_tm.dist_rem_720            = 0u;
            s_tm.moving_ms               = (uint64_t)best->moving_s * 1000ULL;
            s_tm.gps_lost_ms             = (uint64_t)best->gps_lost_s * 1000ULL;
            s_tm.gps_gap_occurred        = 1u;
            s_tm.last_checkpoint_tick_ms = now_ms;
        } else {
            /* Mặc định an toàn khi không biết thời gian mất nguồn: chốt trạng thái gián đoạn */
            trip_persist_record_t inter = *best;
            inter.record_state = (uint16_t)TRIP_REC_STATE_INTERRUPTED;
            inter.end_reason   = (uint16_t)TRIP_END_POWER_LOSS_INTERRUPTED;
            s_tm.persist_seq++;
            inter.seq          = s_tm.persist_seq;
            inter.flags       |= TRIP_FLAG_LAST_TRIP_INTERRUPTED;
            inter.crc32        = TripManager_CalcRecordCrc32(&inter);

            s_tm.last_trip          = inter;
            s_tm.last_trip_valid    = 1u;
            s_tm.pending_final_rec  = inter;
            s_tm.pending_final_slot = 1u;
            s_tm.pending_final_csv  = 1u;
            g_trip_live.trips_interrupted_cnt++;
        }
    } else {
        /* Bản lưu gần nhất đã hoàn tất hoặc đã gián đoạn -> giữ để tra cứu, không tạo chuyến mới */
        s_tm.last_trip       = *best;
        s_tm.last_trip_valid = 1u;
    }
}

/* ====================== API công khai ====================== */

void TripManager_GetDefaultConfig(trip_config_t *cfg)
{
    if (!cfg) {
        return;
    }
    cfg->start_sog_kmh_x100   = TRIP_CFG_START_SOG_KMH_X100;
    cfg->stop_sog_kmh_x100    = TRIP_CFG_STOP_SOG_KMH_X100;
    cfg->confirm_start_ms     = TRIP_CFG_CONFIRM_START_MS;
    cfg->confirm_stop_ms      = TRIP_CFG_CONFIRM_STOP_MS;
    cfg->rmc_timeout_ms       = TRIP_CFG_RMC_TIMEOUT_MS;
    cfg->max_sample_dt_ms     = TRIP_CFG_MAX_SAMPLE_DT_MS;
    cfg->min_sample_dt_ms     = TRIP_CFG_MIN_SAMPLE_DT_MS;
    cfg->max_utc_mono_skew_ms = TRIP_CFG_MAX_UTC_MONO_SKEW_MS;
    cfg->max_sog_kmh_x100     = TRIP_CFG_MAX_SOG_KMH_X100;
    cfg->max_pos_speed_kmh    = TRIP_CFG_MAX_POS_SPEED_KMH;
    cfg->pos_jump_margin_m    = TRIP_CFG_POS_JUMP_MARGIN_M;
    cfg->ign_off_confirm_ms   = TRIP_CFG_IGN_OFF_CONFIRM_MS;
    cfg->checkpoint_period_ms = TRIP_CFG_CHECKPOINT_PERIOD_MS;
    cfg->storage_retry_ms     = TRIP_CFG_STORAGE_RETRY_MS;
    cfg->min_confirm_samples  = TRIP_CFG_MIN_CONFIRM_SAMPLES;
}

void TripManager_Init(const trip_config_t *cfg, const trip_storage_ops_t *storage_ops)
{
    memset(&s_tm, 0, sizeof(s_tm));
    memset(&g_trip_live, 0, sizeof(g_trip_live));

    if (cfg != NULL) {
        s_tm.cfg = *cfg;
    } else {
        TripManager_GetDefaultConfig(&s_tm.cfg);
    }

    if (s_tm.cfg.min_confirm_samples < 2u) {
        s_tm.cfg.min_confirm_samples = 2u;
    }

    s_tm.next_trip_id   = 1u;
    s_tm.state          = TRIP_STATE_IDLE;
    s_tm.motion         = TRIP_MOTION_GPS_LOST;
    s_tm.gps_quality    = TRIP_GPS_NO_DATA;
    s_tm.ign_state      = TRIP_IGN_UNINIT;
    s_tm.sog_filt_last  = TRIP_SOG_FILT_INVALID_U16;

    if (storage_ops != NULL) {
        s_tm.storage         = *storage_ops;
        s_tm.has_storage_ops = 1u;
        bool card_ok = (s_tm.storage.is_card_present == NULL) ||
                       s_tm.storage.is_card_present(s_tm.storage.ctx);
        bool rdy_ok  = (s_tm.storage.is_ready == NULL) ||
                       s_tm.storage.is_ready(s_tm.storage.ctx);
        s_tm.no_storage = card_ok ? 0u : 1u;
        if (card_ok && rdy_ok) {
            perform_boot_recovery(0u);
        }
    } else {
        s_tm.has_storage_ops = 0u;
        s_tm.no_storage      = 1u;
    }

    refresh_live_debug(0u);
}

void TripManager_SetSameSessionHint(bool same_session)
{
    s_tm.same_session_hint = same_session ? 1u : 0u;
}

void TripManager_OnGpsSample(const gps_rmc_sample_t *smp, const trip_clock_t *clk)
{
    if (!smp) {
        return;
    }

    const uint32_t now_ms = smp->rx_tick_ms;
    if (clk != NULL) {
        s_tm.last_clk = *clk;
    }

    /* 1. Chặn mẫu bị đọc lặp lại cùng rmc_seq */
    if ((smp->rmc_seq != 0u) && s_tm.have_last_rmc_seq && (smp->rmc_seq == s_tm.last_rmc_seq)) {
        g_trip_live.rmc_dup_reject_cnt++;
        return;
    }

    /* 2. Kiểm tra UTC (ngày + giờ + ms) để loại mẫu trùng GPRMC/GNRMC hoặc đảo thứ tự */
    int64_t utc_dt_ms = -1;
    int64_t cur_epoch_ms = 0;
    uint8_t has_cur_epoch = 0u;
    uint32_t cur_tod_ms = 0u;
    uint8_t has_cur_tod = 0u;

    if (smp->utc_time_valid && smp->utc_date_valid) {
        has_cur_epoch = 1u;
        cur_epoch_ms = sample_utc_epoch_ms(smp);
        if (s_tm.have_last_utc_epoch) {
            if (cur_epoch_ms <= s_tm.last_utc_epoch_ms) {
                g_trip_live.rmc_dup_reject_cnt++;
                return;
            }
            utc_dt_ms = cur_epoch_ms - s_tm.last_utc_epoch_ms;
        }
    } else if (smp->utc_time_valid) {
        has_cur_tod = 1u;
        cur_tod_ms = ((uint32_t)smp->utc_hour * 3600u +
                      (uint32_t)smp->utc_minute * 60u +
                      (uint32_t)smp->utc_second) * 1000u +
                     (uint32_t)smp->utc_ms;
        if (s_tm.have_last_utc_tod) {
            if (cur_tod_ms == s_tm.last_utc_tod_ms) {
                g_trip_live.rmc_dup_reject_cnt++;
                return;
            }
            if (cur_tod_ms > s_tm.last_utc_tod_ms) {
                utc_dt_ms = (int64_t)(cur_tod_ms - s_tm.last_utc_tod_ms);
            } else {
                uint32_t wrap_dt = (86400000u - s_tm.last_utc_tod_ms) + cur_tod_ms;
                if (wrap_dt <= 60000u) {
                    utc_dt_ms = (int64_t)wrap_dt; /* Qua nửa đêm hợp lệ */
                } else {
                    g_trip_live.rmc_dup_reject_cnt++;
                    return; /* Đảo thứ tự thời gian */
                }
            }
        }
    }

    if (smp->rmc_seq != 0u) {
        s_tm.last_rmc_seq      = smp->rmc_seq;
        s_tm.have_last_rmc_seq = 1u;
    }

    /* 3. Kiểm tra gói bị dồn (burst quá sát < min_sample_dt_ms) */
    uint32_t mono_dt_ms = 0u;
    bool have_mono_dt = false;
    if (s_tm.have_last_rmc_rx_tick) {
        mono_dt_ms   = now_ms - s_tm.last_rmc_rx_tick_ms;
        have_mono_dt = true;
        if (mono_dt_ms < s_tm.cfg.min_sample_dt_ms) {
            /* Không coi thời gian xử lý dồn là thời gian di chuyển */
            if (has_cur_epoch) {
                s_tm.last_utc_epoch_ms   = cur_epoch_ms;
                s_tm.have_last_utc_epoch = 1u;
            } else if (has_cur_tod) {
                s_tm.last_utc_tod_ms   = cur_tod_ms;
                s_tm.have_last_utc_tod = 1u;
            }
            s_tm.prev_int_valid = 0u;
            g_trip_live.rmc_dup_reject_cnt++;
            refresh_live_debug(now_ms);
            return;
        }
    }

    /* Cập nhật mốc nhận mẫu mới (sau khi qua kiểm tra trùng & burst) */
    s_tm.last_rmc_rx_tick_ms   = now_ms;
    s_tm.have_last_rmc_rx_tick = 1u;
    if (has_cur_epoch) {
        s_tm.last_utc_epoch_ms   = cur_epoch_ms;
        s_tm.have_last_utc_epoch = 1u;
    } else if (has_cur_tod) {
        s_tm.last_utc_tod_ms   = cur_tod_ms;
        s_tm.have_last_utc_tod = 1u;
    }

    /* 4. Kiểm tra chất lượng trường RMC (trạng thái A, tọa độ, SOG hợp lệ, không vượt ngưỡng vật lý) */
    if (!smp->fix_valid || !smp->coord_valid) {
        g_trip_live.rmc_bad_reject_cnt++;
        enter_gps_gap(now_ms, TRIP_GPS_NO_FIX);
        refresh_live_debug(now_ms);
        return;
    }

    if (!smp->sog_valid || (smp->sog_kmh_x100 > s_tm.cfg.max_sog_kmh_x100)) {
        /* SOG trống/lỗi hoặc xung phi thực tế: TUYỆT ĐỐI không hiểu là thuyền đã dừng */
        g_trip_live.rmc_bad_reject_cnt++;
        enter_gps_gap(now_ms, TRIP_GPS_BAD_SAMPLE);
        refresh_live_debug(now_ms);
        return;
    }

    /* 5. Kiểm tra khoảng mẫu bị thiếu hoặc lệch UTC vs tick đơn điệu */
    bool gap_broken = false;
    if (have_mono_dt && (mono_dt_ms > s_tm.cfg.max_sample_dt_ms)) {
        gap_broken = true;
    }
    if (have_mono_dt && (utc_dt_ms >= 0)) {
        int64_t skew = utc_dt_ms - (int64_t)mono_dt_ms;
        if (skew < 0) skew = -skew;
        if (skew > (int64_t)s_tm.cfg.max_utc_mono_skew_ms) {
            gap_broken = true;
        }
    }

    if (gap_broken) {
        /* Không tích phân bắc qua khoảng thiếu mẫu hoặc nhảy giờ */
        s_tm.prev_int_valid = 0u;
        reset_sog_filter();
        if (s_tm.state == TRIP_STATE_CONFIRMING_START) {
            reset_provisional_confirm();
            s_tm.state = TRIP_STATE_IDLE;
        } else if (trip_is_active()) {
            reset_provisional_confirm();
            s_tm.state            = TRIP_STATE_ACTIVE_PAUSED;
            s_tm.gps_gap_occurred = 1u;
            g_trip_live.gap_break_cnt++;
        }
    }

    /* 6. Kiểm tra bước nhảy tọa độ phi thực tế (chỉ khi GPS không vừa phục hồi sau mất tín hiệu) */
    if (s_tm.has_last_valid_pos && s_tm.gps_fresh) {
        uint32_t pos_dt_ms = now_ms - s_tm.last_valid_pos_tick_ms;
        if ((pos_dt_ms > 0u) && (pos_dt_ms <= s_tm.cfg.max_sample_dt_ms)) {
            double jump_m = TripManager_HaversineMeters(s_tm.last_valid_lat_1e7, s_tm.last_valid_lon_1e7,
                                                        smp->lat_1e7, smp->lon_1e7);
            double max_m = ((double)s_tm.cfg.max_pos_speed_kmh / 3.6) * ((double)pos_dt_ms / 1000.0) +
                           (double)s_tm.cfg.pos_jump_margin_m;
            if (jump_m > max_m) {
                g_trip_live.pos_jump_reject_cnt++;
                enter_gps_gap(now_ms, TRIP_GPS_BAD_SAMPLE);
                refresh_live_debug(now_ms);
                return;
            }
        }
    }

    /* Mẫu hợp lệ hoàn chỉnh */
    g_trip_live.rmc_accepted_cnt++;
    if (s_tm.gps_lost_seg_active && trip_is_active()) {
        s_tm.gps_lost_ms        += (uint64_t)(now_ms - s_tm.gps_lost_seg_start_tick);
        s_tm.gps_lost_seg_active = 0u;
    }

    s_tm.gps_quality            = TRIP_GPS_FIX_OK;
    s_tm.gps_fresh              = 1u;
    s_tm.last_valid_rmc_tick_ms = now_ms;
    s_tm.current_pos_valid      = 1u;
    s_tm.has_last_valid_pos     = 1u;
    s_tm.last_valid_lat_1e7     = smp->lat_1e7;
    s_tm.last_valid_lon_1e7     = smp->lon_1e7;
    s_tm.last_valid_pos_tick_ms = now_ms;
    capture_sample_clock(smp, clk, s_tm.last_pos_dt, &s_tm.last_pos_time_quality, &s_tm.last_pos_uptime_s);
    s_tm.sog_raw_last           = smp->sog_kmh_x100;

    /* 7. Bộ lọc trung vị 3 mẫu SOG mới liên tiếp (chặn khởi động giả khi vừa khóa fix & lọc xung 1 mẫu) */
    if (s_tm.sog_win_cnt < 3u) {
        s_tm.sog_win[s_tm.sog_win_cnt++] = smp->sog_kmh_x100;
    } else {
        s_tm.sog_win[0] = s_tm.sog_win[1];
        s_tm.sog_win[1] = s_tm.sog_win[2];
        s_tm.sog_win[2] = smp->sog_kmh_x100;
    }

    if (s_tm.sog_win_cnt < 3u) {
        /* Chưa đủ 3 mẫu liên tiếp sau khởi động / sau mất GPS: chỉ khởi tạo mồi, không tích phân */
        s_tm.sog_filt_valid = 0u;
        s_tm.sog_filt_last  = TRIP_SOG_FILT_INVALID_U16;
        if (!trip_is_active()) {
            s_tm.motion = TRIP_MOTION_STATIONARY;
        } else if (s_tm.motion == TRIP_MOTION_GPS_LOST) {
            s_tm.motion = TRIP_MOTION_STATIONARY;
        }
        refresh_live_debug(now_ms);
        return;
    }

    const uint16_t sog_filt = median3_u16(s_tm.sog_win[0], s_tm.sog_win[1], s_tm.sog_win[2]);
    s_tm.sog_filt_valid = 1u;
    s_tm.sog_filt_last  = sog_filt;

    /* Không cộng mẫu hay bắt đầu chuyến khi khóa đang OFF hoặc chưa xác nhận ON hợp lệ */
    if ((s_tm.ign_state == TRIP_IGN_OFF) || s_tm.ign_confirmed_off) {
        if (s_tm.state == TRIP_STATE_CONFIRMING_START) {
            reset_provisional_confirm();
            s_tm.state = TRIP_STATE_IDLE;
        }
        s_tm.prev_int_valid = 0u;
        if (!trip_is_active()) {
            s_tm.motion = TRIP_MOTION_STATIONARY;
        }
        refresh_live_debug(now_ms);
        return;
    }

    /* 8. Máy trạng thái chuyến đi & chuyển động */
    switch (s_tm.state) {
    case TRIP_STATE_IDLE:
        if (ign_is_valid_on(s_tm.ign_state) && (sog_filt > s_tm.cfg.start_sog_kmh_x100)) {
            /* Bắt đầu đợt xác nhận khởi hành (giữ tạm điểm đầu, mốc giờ, quãng đường tạm) */
            s_tm.state                   = TRIP_STATE_CONFIRMING_START;
            s_tm.motion                  = TRIP_MOTION_CONFIRMING_MOVE;
            s_tm.confirm_active          = 1u;
            s_tm.confirm_start_tick      = now_ms;
            s_tm.confirm_samples         = 1u;
            s_tm.prov_start_lat_1e7      = smp->lat_1e7;
            s_tm.prov_start_lon_1e7      = smp->lon_1e7;
            s_tm.prov_start_tick_ms      = now_ms;
            capture_sample_clock(smp, clk, s_tm.prov_start_dt,
                                 &s_tm.prov_start_time_quality, &s_tm.prov_start_uptime_s);
            s_tm.pending_mm              = 0ULL;
            s_tm.pending_rem_720         = 0u;
            s_tm.pending_moving_ms       = 0ULL;
            s_tm.prev_int_valid          = 1u;
            s_tm.prev_int_sog            = sog_filt;
            s_tm.prev_int_tick           = now_ms;
        } else {
            s_tm.motion         = TRIP_MOTION_STATIONARY;
            s_tm.prev_int_valid = 0u;
        }
        break;

    case TRIP_STATE_CONFIRMING_START:
        if (!ign_is_valid_on(s_tm.ign_state) || (sog_filt <= s_tm.cfg.start_sog_kmh_x100)) {
            /* Hủy toàn bộ đợt xác nhận và bỏ phần tạm */
            reset_provisional_confirm();
            s_tm.state  = TRIP_STATE_IDLE;
            s_tm.motion = TRIP_MOTION_STATIONARY;
        } else {
            if (s_tm.prev_int_valid) {
                uint32_t dt_ms = now_ms - s_tm.prev_int_tick;
                if ((dt_ms >= s_tm.cfg.min_sample_dt_ms) && (dt_ms <= s_tm.cfg.max_sample_dt_ms)) {
                    TripManager_IntegrateTrapezoid(s_tm.prev_int_sog, sog_filt, dt_ms,
                                                   &s_tm.pending_mm, &s_tm.pending_rem_720);
                    s_tm.pending_moving_ms += (uint64_t)dt_ms;
                }
            }
            s_tm.prev_int_valid = 1u;
            s_tm.prev_int_sog   = sog_filt;
            s_tm.prev_int_tick  = now_ms;
            if (s_tm.confirm_samples < 255u) {
                s_tm.confirm_samples++;
            }

            uint32_t elapsed_ms = now_ms - s_tm.confirm_start_tick;
            if ((elapsed_ms >= s_tm.cfg.confirm_start_ms) &&
                (s_tm.confirm_samples >= s_tm.cfg.min_confirm_samples)) {
                /* XÁC NHẬN THÀNH CÔNG: chốt chuyến mới & cộng phần tạm ĐÚNG MỘT LẦN */
                s_tm.state                   = TRIP_STATE_ACTIVE_MOVING;
                s_tm.motion                  = TRIP_MOTION_MOVING;
                s_tm.trip_id                 = s_tm.next_trip_id++;
                s_tm.has_start_point         = 1u;
                s_tm.start_lat_1e7           = s_tm.prov_start_lat_1e7;
                s_tm.start_lon_1e7           = s_tm.prov_start_lon_1e7;
                memcpy(s_tm.start_dt, s_tm.prov_start_dt, 6u);
                s_tm.start_time_quality      = s_tm.prov_start_time_quality;
                s_tm.start_uptime_s          = s_tm.prov_start_uptime_s;
                s_tm.trip_start_tick_ms      = s_tm.prov_start_tick_ms;
                s_tm.duration_base_s         = 0u;
                s_tm.gps_gap_occurred        = 0u;
                s_tm.dist_mm                 = s_tm.pending_mm;
                s_tm.dist_rem_720            = s_tm.pending_rem_720;
                s_tm.moving_ms               = s_tm.pending_moving_ms;
                s_tm.gps_lost_ms             = 0ULL;
                s_tm.gps_lost_seg_active     = 0u;
                s_tm.last_checkpoint_tick_ms = now_ms;

                /* Xóa phần tạm ngay sau khi chốt để không bao giờ cộng lần hai */
                s_tm.confirm_active     = 0u;
                s_tm.pending_mm         = 0ULL;
                s_tm.pending_rem_720    = 0u;
                s_tm.pending_moving_ms  = 0ULL;

                /* Lên lịch ghi checkpoint đầu tiên ngay khi tạo chuyến */
                if (s_tm.has_storage_ops) {
                    build_persist_record(&s_tm.pending_chk_rec, TRIP_REC_STATE_ACTIVE,
                                         TRIP_END_NONE, now_ms, clk);
                    s_tm.pending_chk_valid = 1u;
                }
            }
        }
        break;

    case TRIP_STATE_ACTIVE_MOVING:
        if (s_tm.motion == TRIP_MOTION_CONFIRMING_STOP) {
            if (sog_filt < s_tm.cfg.stop_sog_kmh_x100) {
                if (s_tm.stop_confirm_samples < 255u) {
                    s_tm.stop_confirm_samples++;
                }
                uint32_t stop_elapsed = now_ms - s_tm.stop_confirm_start_tick;
                if ((stop_elapsed >= s_tm.cfg.confirm_stop_ms) &&
                    (s_tm.stop_confirm_samples >= s_tm.cfg.min_confirm_samples)) {
                    s_tm.state          = TRIP_STATE_ACTIVE_PAUSED;
                    s_tm.motion         = TRIP_MOTION_STATIONARY;
                    s_tm.prev_int_valid = 0u;
                }
            } else {
                /* Giảm tốc thoáng qua < 3s rồi lên lại >= 0.5 km/h: quay lại MOVING,
                 * chỉ khởi tạo mồi mới (không cộng bù đoạn < 0.5 km/h). */
                s_tm.motion         = TRIP_MOTION_MOVING;
                s_tm.prev_int_valid = 1u;
                s_tm.prev_int_sog   = sog_filt;
                s_tm.prev_int_tick  = now_ms;
            }
        } else {
            /* Đang MOVING (bao gồm vùng trễ 0.50..1.00 km/h duy trì trạng thái đang chạy) */
            if (sog_filt < s_tm.cfg.stop_sog_kmh_x100) {
                /* Nghi dừng -> ngừng cộng ngay từ mẫu này */
                s_tm.motion                  = TRIP_MOTION_CONFIRMING_STOP;
                s_tm.stop_confirm_start_tick = now_ms;
                s_tm.stop_confirm_samples    = 1u;
                s_tm.prev_int_valid          = 0u;
            } else {
                if (s_tm.prev_int_valid) {
                    uint32_t dt_ms = now_ms - s_tm.prev_int_tick;
                    if ((dt_ms >= s_tm.cfg.min_sample_dt_ms) && (dt_ms <= s_tm.cfg.max_sample_dt_ms)) {
                        TripManager_IntegrateTrapezoid(s_tm.prev_int_sog, sog_filt, dt_ms,
                                                       &s_tm.dist_mm, &s_tm.dist_rem_720);
                        s_tm.moving_ms += (uint64_t)dt_ms;
                    }
                }
                s_tm.prev_int_valid = 1u;
                s_tm.prev_int_sog   = sog_filt;
                s_tm.prev_int_tick  = now_ms;
            }
        }
        break;

    case TRIP_STATE_ACTIVE_PAUSED:
        if (!s_tm.confirm_active) {
            if (ign_is_valid_on(s_tm.ign_state) && (sog_filt > s_tm.cfg.start_sog_kmh_x100)) {
                /* Xác nhận tiếp tục di chuyển như lúc bắt đầu, giữ nguyên mã chuyến & điểm đầu */
                s_tm.motion             = TRIP_MOTION_CONFIRMING_MOVE;
                s_tm.confirm_active     = 1u;
                s_tm.confirm_start_tick = now_ms;
                s_tm.confirm_samples    = 1u;
                s_tm.pending_mm         = 0ULL;
                s_tm.pending_rem_720    = 0u;
                s_tm.pending_moving_ms  = 0ULL;
                s_tm.prev_int_valid     = 1u;
                s_tm.prev_int_sog       = sog_filt;
                s_tm.prev_int_tick      = now_ms;
            } else {
                s_tm.motion         = TRIP_MOTION_STATIONARY;
                s_tm.prev_int_valid = 0u;
            }
        } else {
            if (!ign_is_valid_on(s_tm.ign_state) || (sog_filt <= s_tm.cfg.start_sog_kmh_x100)) {
                reset_provisional_confirm();
                s_tm.motion = TRIP_MOTION_STATIONARY;
            } else {
                if (s_tm.prev_int_valid) {
                    uint32_t dt_ms = now_ms - s_tm.prev_int_tick;
                    if ((dt_ms >= s_tm.cfg.min_sample_dt_ms) && (dt_ms <= s_tm.cfg.max_sample_dt_ms)) {
                        TripManager_IntegrateTrapezoid(s_tm.prev_int_sog, sog_filt, dt_ms,
                                                       &s_tm.pending_mm, &s_tm.pending_rem_720);
                        s_tm.pending_moving_ms += (uint64_t)dt_ms;
                    }
                }
                s_tm.prev_int_valid = 1u;
                s_tm.prev_int_sog   = sog_filt;
                s_tm.prev_int_tick  = now_ms;
                if (s_tm.confirm_samples < 255u) {
                    s_tm.confirm_samples++;
                }

                uint32_t elapsed_ms = now_ms - s_tm.confirm_start_tick;
                if ((elapsed_ms >= s_tm.cfg.confirm_start_ms) &&
                    (s_tm.confirm_samples >= s_tm.cfg.min_confirm_samples)) {
                    /* Tiếp tục chuyến hiện tại & cộng đoạn xác nhận đúng 1 lần */
                    s_tm.state        = TRIP_STATE_ACTIVE_MOVING;
                    s_tm.motion       = TRIP_MOTION_MOVING;
                    s_tm.dist_mm     += s_tm.pending_mm;
                    s_tm.dist_rem_720 += s_tm.pending_rem_720;
                    if (s_tm.dist_rem_720 >= 720u) {
                        s_tm.dist_mm      += (uint64_t)(s_tm.dist_rem_720 / 720u);
                        s_tm.dist_rem_720 %= 720u;
                    }
                    s_tm.moving_ms += s_tm.pending_moving_ms;

                    s_tm.confirm_active    = 0u;
                    s_tm.pending_mm        = 0ULL;
                    s_tm.pending_rem_720   = 0u;
                    s_tm.pending_moving_ms = 0ULL;
                }
            }
        }
        break;
    }

    refresh_live_debug(now_ms);
}

void TripManager_Task(uint32_t now_ms, trip_ign_state_t ign, const trip_clock_t *clk)
{
    s_tm.last_task_now_ms = now_ms;
    s_tm.have_task_now    = 1u;
    s_tm.ign_state        = ign;
    if (clk != NULL) {
        s_tm.last_clk = *clk;
    }

    /* 1. Kiểm tra quá hạn RMC độc lập (hoạt động ngay cả khi UART GPS im hẳn) */
    if ((s_tm.gps_fresh != 0u) && ((now_ms - s_tm.last_valid_rmc_tick_ms) >= s_tm.cfg.rmc_timeout_ms)) {
        enter_gps_gap(now_ms, TRIP_GPS_NO_DATA);
    }

    /* 2. Xử lý khóa điện độc lập với callback GPS */
    if ((ign == TRIP_IGN_UNINIT) || (ign == TRIP_IGN_INVALID)) {
        /* Chưa khởi tạo hoặc xung INVALID khi chuyển nấc: không kết thúc chuyến */
        s_tm.ign_off_pending = 0u;
        if (s_tm.state == TRIP_STATE_CONFIRMING_START) {
            reset_provisional_confirm();
            s_tm.state = TRIP_STATE_IDLE;
        }
    } else if (ign_is_valid_on(ign)) {
        /* Nấc 1 hoặc Nấc 2 (kể cả chuyển 2 -> 1 -> 2): giữ nguyên chuyến */
        s_tm.ign_off_pending   = 0u;
        s_tm.ign_confirmed_off = 0u;
    } else if (ign == TRIP_IGN_OFF) {
        /* Đang ở mức OFF: hủy đợt xác nhận chưa chốt */
        if (s_tm.state == TRIP_STATE_CONFIRMING_START) {
            reset_provisional_confirm();
            s_tm.state = TRIP_STATE_IDLE;
        }
        if (!s_tm.ign_confirmed_off) {
            if (!s_tm.ign_off_pending) {
                s_tm.ign_off_pending    = 1u;
                s_tm.ign_off_start_tick = now_ms;
            } else if ((now_ms - s_tm.ign_off_start_tick) >= s_tm.cfg.ign_off_confirm_ms) {
                s_tm.ign_confirmed_off = 1u;
                s_tm.ign_off_pending   = 0u;
                if (trip_is_active()) {
                    finalize_active_trip(now_ms, TRIP_END_IGN_OFF, clk);
                }
            }
        }
    }

    /* 3. Lên lịch checkpoint định kỳ khi đang trong chuyến (không ghi trực tiếp tại đây) */
    if (trip_is_active() && s_tm.has_storage_ops &&
        ((now_ms - s_tm.last_checkpoint_tick_ms) >= s_tm.cfg.checkpoint_period_ms)) {
        s_tm.last_checkpoint_tick_ms = now_ms;
        build_persist_record(&s_tm.pending_chk_rec, TRIP_REC_STATE_ACTIVE,
                             TRIP_END_NONE, now_ms, clk);
        s_tm.pending_chk_valid = 1u;
    }

    /* 4. Cập nhật trạng thái hiện diện bộ nhớ (nếu chưa có thẻ) */
    if (s_tm.has_storage_ops && (s_tm.storage.is_card_present != NULL)) {
        s_tm.no_storage = s_tm.storage.is_card_present(s_tm.storage.ctx) ? 0u : 1u;
    }

    refresh_live_debug(now_ms);
}

void TripManager_ServiceStorage(uint32_t now_ms)
{
    if (!s_tm.has_storage_ops) {
        s_tm.no_storage = 1u;
        refresh_live_debug(now_ms);
        return;
    }

    bool card_present = (s_tm.storage.is_card_present == NULL) ||
                        s_tm.storage.is_card_present(s_tm.storage.ctx);
    s_tm.no_storage = card_present ? 0u : 1u;
    if (!card_present) {
        refresh_live_debug(now_ms);
        return;
    }

    bool ready = (s_tm.storage.is_ready == NULL) ||
                 s_tm.storage.is_ready(s_tm.storage.ctx);
    if (!ready) {
        refresh_live_debug(now_ms);
        return;
    }

    /* Phục hồi một lần sau boot ngay khi lưu trữ sẵn sàng */
    if (!s_tm.boot_recovered) {
        perform_boot_recovery(now_ms);
        refresh_live_debug(now_ms);
        return;
    }

    /* Tránh spam ghi liên tục khi thẻ đầy / lỗi FS */
    if ((s_tm.storage_err != 0u) &&
        ((now_ms - s_tm.last_storage_err_tick_ms) < s_tm.cfg.storage_retry_ms)) {
        refresh_live_debug(now_ms);
        return;
    }

    /* Mỗi lượt gọi thực hiện tối đa 1 thao tác file để giữ thời gian thực */
    if (s_tm.pending_final_slot && (s_tm.storage.write_slot != NULL)) {
        if (s_tm.storage.write_slot(s_tm.storage.ctx, s_tm.active_slot, &s_tm.pending_final_rec)) {
            s_tm.active_slot        ^= 1u;
            s_tm.pending_final_slot  = 0u;
            s_tm.storage_err         = 0u;
            g_trip_live.checkpoint_ok_cnt++;
        } else {
            s_tm.storage_err              = 1u;
            s_tm.last_storage_err_tick_ms = now_ms;
            g_trip_live.checkpoint_err_cnt++;
        }
        refresh_live_debug(now_ms);
        return;
    }

    if (s_tm.pending_final_csv && (s_tm.storage.append_trip_csv != NULL)) {
        if (s_tm.storage.append_trip_csv(s_tm.storage.ctx, &s_tm.pending_final_rec)) {
            s_tm.pending_final_csv = 0u;
            s_tm.storage_err       = 0u;
            g_trip_live.csv_ok_cnt++;
        } else {
            s_tm.storage_err              = 1u;
            s_tm.last_storage_err_tick_ms = now_ms;
            g_trip_live.csv_err_cnt++;
        }
        refresh_live_debug(now_ms);
        return;
    }

    if (s_tm.pending_chk_valid && (s_tm.storage.write_slot != NULL)) {
        if (s_tm.storage.write_slot(s_tm.storage.ctx, s_tm.active_slot, &s_tm.pending_chk_rec)) {
            s_tm.active_slot      ^= 1u;
            s_tm.pending_chk_valid = 0u;
            s_tm.storage_err       = 0u;
            g_trip_live.checkpoint_ok_cnt++;
        } else {
            s_tm.storage_err              = 1u;
            s_tm.last_storage_err_tick_ms = now_ms;
            g_trip_live.checkpoint_err_cnt++;
        }
        refresh_live_debug(now_ms);
        return;
    }
}

void TripManager_CaptureSnapshot(trip_snapshot_t *out)
{
    if (!out) {
        return;
    }

    const uint32_t now_ms = s_tm.have_task_now ? s_tm.last_task_now_ms : s_tm.last_valid_rmc_tick_ms;
    const bool active = trip_is_active();
    const uint16_t flags = build_flags();

    memset(out, 0, sizeof(*out));
    s_tm.snapshot_seq++;
    out->snapshot_seq      = s_tm.snapshot_seq;
    out->trip_id           = active ? s_tm.trip_id : 0u;
    out->trip_state        = (uint16_t)s_tm.state;
    out->motion_state      = (uint16_t)s_tm.motion;
    out->gps_quality       = (uint16_t)s_tm.gps_quality;
    out->flags             = flags;
    out->dist_m            = current_dist_m();
    out->duration_s        = current_duration_s(now_ms);
    out->moving_s          = current_moving_s();
    out->gps_lost_s        = current_gps_lost_s(now_ms);
    out->start_lat_1e7     = (active && s_tm.has_start_point) ? s_tm.start_lat_1e7 : 0;
    out->start_lon_1e7     = (active && s_tm.has_start_point) ? s_tm.start_lon_1e7 : 0;
    out->sog_filt_kmh_x100 = s_tm.sog_filt_valid ? s_tm.sog_filt_last : TRIP_SOG_FILT_INVALID_U16;
    out->sog_raw_kmh_x100  = s_tm.sog_raw_last;

    if ((flags & TRIP_FLAG_DIST_START_VALID) != 0u) {
        double d = TripManager_HaversineMeters(s_tm.start_lat_1e7, s_tm.start_lon_1e7,
                                               s_tm.last_valid_lat_1e7, s_tm.last_valid_lon_1e7);
        out->dist_from_start_m = (d >= 4294967294.0) ? 0xFFFFFFFEUL : (uint32_t)(d + 0.5);
    } else {
        out->dist_from_start_m = TRIP_DIST_START_INVALID_U32;
    }

    if (s_tm.last_trip_valid) {
        out->last_trip_id    = s_tm.last_trip.trip_id;
        out->last_dist_m     = s_tm.last_trip.dist_m;
        out->last_duration_s = s_tm.last_trip.duration_s;
        out->last_moving_s   = s_tm.last_trip.moving_s;
        out->last_gps_lost_s = s_tm.last_trip.gps_lost_s;
        out->last_end_reason = s_tm.last_trip.end_reason;
        out->last_flags      = s_tm.last_trip.flags;
    } else {
        out->last_end_reason = (uint16_t)TRIP_END_NONE;
    }
}

bool TripManager_GetLastTripRecord(trip_persist_record_t *out)
{
    if (!out || !s_tm.last_trip_valid) {
        return false;
    }
    *out = s_tm.last_trip;
    return true;
}
