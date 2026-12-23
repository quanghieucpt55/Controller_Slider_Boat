/* =========================================================================
 *  BỘ KIỂM THỬ ĐƠN VỊ TRÊN PC — QUẢN LÝ HÀNH TRÌNH & LỌC TRÔI GPS (01..09)
 *  Biên dịch trực tiếp mã firmware thật:
 *    gps_rmc.c, trip_manager.c, modbus_slave_base.c, modbus_msg_handle.c,
 *    Can_Slider.c, VCU_State.c
 *  LƯU Ý: Toàn bộ dữ liệu tọa độ/tốc độ trong file này là DỮ LIỆU MÔ PHỎNG
 *  (không có log thực tế trong repo). Không chạm phần cứng, không phát CAN TX.
 * ========================================================================= */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>

#include "stm32f4xx_hal.h"
#include "main.h"
#include "gps_types.h"
#include "gps_rmc.h"
#include "trip_manager.h"
#include "boat_log.h"
#include "Can_Slider.h"
#include "VCU_State.h"
#include "modbus_slave_base.h"
#include "modbus_slave_define.h"
#include "modbus_msg_handle.h"

/* ====================== Khung kiểm thử gọn nhẹ ====================== */
static int g_pass = 0;
static int g_fail = 0;
static const char *g_cur_test = "";

#define TEST(name) do { g_cur_test = (name); printf("\n[TEST] %s\n", (name)); } while (0)
#define CHECK(cond) do { \
    if (cond) { g_pass++; } \
    else { g_fail++; printf("  [FAIL] %s:%d: %s\n", g_cur_test, __LINE__, #cond); } \
} while (0)
#define CHECK_EQ(a, b) do { \
    long long _va = (long long)(a), _vb = (long long)(b); \
    if (_va == _vb) { g_pass++; } \
    else { g_fail++; printf("  [FAIL] %s:%d: %s (%lld) != %s (%lld)\n", \
                            g_cur_test, __LINE__, #a, _va, #b, _vb); } \
} while (0)

/* ====================== Lưu trữ giả lập (2 khe A/B + lịch sử CSV) ====================== */
typedef struct {
    bool card_present;
    bool ready;
    bool fail_slot_write;
    bool fail_csv_write;
    bool slot_written[2];
    trip_persist_record_t slots[2];
    uint32_t slot_write_cnt;
    uint32_t csv_cnt;
    trip_persist_record_t csv_rows[32];
} mock_storage_t;

static mock_storage_t g_store;

static bool ms_card_present(void *ctx) { return ((mock_storage_t *)ctx)->card_present; }
static bool ms_ready(void *ctx)        { return ((mock_storage_t *)ctx)->ready; }
static bool ms_read_slot(void *ctx, uint8_t idx, trip_persist_record_t *out)
{
    mock_storage_t *m = (mock_storage_t *)ctx;
    if (!m->card_present || !m->ready || idx >= 2u || !m->slot_written[idx]) return false;
    *out = m->slots[idx];
    return true;
}
static bool ms_write_slot(void *ctx, uint8_t idx, const trip_persist_record_t *rec)
{
    mock_storage_t *m = (mock_storage_t *)ctx;
    if (!m->card_present || !m->ready || idx >= 2u || m->fail_slot_write) return false;
    m->slots[idx] = *rec;
    m->slot_written[idx] = true;
    m->slot_write_cnt++;
    return true;
}
static bool ms_append_csv(void *ctx, const trip_persist_record_t *rec)
{
    mock_storage_t *m = (mock_storage_t *)ctx;
    if (!m->card_present || !m->ready || m->fail_csv_write) return false;
    if (m->csv_cnt < 32u) {
        m->csv_rows[m->csv_cnt] = *rec;
    }
    m->csv_cnt++;
    return true;
}

static const trip_storage_ops_t g_store_ops = {
    .is_card_present = ms_card_present,
    .is_ready        = ms_ready,
    .read_slot       = ms_read_slot,
    .write_slot      = ms_write_slot,
    .append_trip_csv = ms_append_csv,
    .ctx             = &g_store
};

static void reset_storage(bool present, bool ready)
{
    memset(&g_store, 0, sizeof(g_store));
    g_store.card_present = present;
    g_store.ready = ready;
}

/* ====================== Bộ tạo bản tin NMEA $GPRMC / $GNRMC chuẩn ====================== */
static uint8_t calc_nmea_cs(const char *body)
{
    uint8_t cs = 0u;
    while (*body) {
        cs ^= (uint8_t)(*body++);
    }
    return cs;
}

static void deg1e7_to_nmea_lat(int32_t lat_1e7, char *out, size_t sz, char *hemi)
{
    *hemi = (lat_1e7 < 0) ? 'S' : 'N';
    uint64_t a = (uint64_t)(lat_1e7 < 0 ? -(int64_t)lat_1e7 : (int64_t)lat_1e7);
    uint32_t deg = (uint32_t)(a / 10000000ULL);
    double rem_min = ((double)(a % 10000000ULL) / 1e7) * 60.0;
    (void)snprintf(out, sz, "%02u%08.5f", (unsigned)deg, rem_min);
}

static void deg1e7_to_nmea_lon(int32_t lon_1e7, char *out, size_t sz, char *hemi)
{
    *hemi = (lon_1e7 < 0) ? 'W' : 'E';
    uint64_t a = (uint64_t)(lon_1e7 < 0 ? -(int64_t)lon_1e7 : (int64_t)lon_1e7);
    uint32_t deg = (uint32_t)(a / 10000000ULL);
    double rem_min = ((double)(a % 10000000ULL) / 1e7) * 60.0;
    (void)snprintf(out, sz, "%03u%08.5f", (unsigned)deg, rem_min);
}

static void feed_nmea_raw(const char *line, uint32_t now_ms)
{
    mock_tick_ms = now_ms;
    for (const char *p = line; *p; p++) {
        (void)gps_rmc_feed_byte((uint8_t)*p);
    }
    (void)gps_rmc_feed_byte('\r');
    (void)gps_rmc_feed_byte('\n');
    (void)gps_rmc_process_at(now_ms);
}

static void drain_gps_to_trip(uint32_t now_ms, trip_ign_state_t ign)
{
    /* Mô phỏng đúng BoatGPS_Task + BoatTrip_MainTask trên firmware */
    gnss_diag_info_t diag;
    gps_rmc_get_nmea_diag(&diag, now_ms);
    gpsData.state = diag.legacy_state;
    if (diag.status == (uint16_t)GPS_STATUS_FIXED) {
        gpsData.latitude  = diag.lat_deg_1e7;
        gpsData.longitude = diag.lon_deg_1e7;
        gpsData.sog       = diag.speed_kmh_x100;
        gpsData.cog       = diag.course_deg_x100;
    } else {
        gpsData.latitude = 0; gpsData.longitude = 0; gpsData.sog = 0u; gpsData.cog = 0u;
    }

    trip_clock_t clk;
    memset(&clk, 0, sizeof(clk));
    clk.uptime_s = now_ms / 1000u;
    if (diag.utc_date_valid && diag.utc_time_valid) {
        clk.dt[0] = (uint8_t)(diag.utc_year % 100u);
        clk.dt[1] = (uint8_t)diag.utc_month;
        clk.dt[2] = (uint8_t)diag.utc_day;
        clk.dt[3] = (uint8_t)diag.utc_hour;
        clk.dt[4] = (uint8_t)diag.utc_minute;
        clk.dt[5] = (uint8_t)diag.utc_second;
        clk.time_synced = 1u;
    }

    gps_rmc_sample_t smp;
    while (gps_rmc_pop_sample(&smp)) {
        TripManager_OnGpsSample(&smp, &clk);
    }
    TripManager_Task(now_ms, ign, &clk);
    TripManager_ServiceStorage(now_ms);
}

static void send_rmc_ex(const char *talker, uint32_t now_ms,
                        uint8_t yy, uint8_t mo, uint8_t dd,
                        uint8_t hh, uint8_t mi, uint8_t ss, uint16_t ms,
                        char status, int32_t lat_1e7, int32_t lon_1e7,
                        double sog_kmh, bool omit_sog, char mode,
                        trip_ign_state_t ign)
{
    char lat_s[20], lon_s[20], sog_s[20], time_s[20], body[120], full[140];
    char ns = 'N', ew = 'E';
    deg1e7_to_nmea_lat(lat_1e7, lat_s, sizeof(lat_s), &ns);
    deg1e7_to_nmea_lon(lon_1e7, lon_s, sizeof(lon_s), &ew);

    if (ms > 0u) {
        (void)snprintf(time_s, sizeof(time_s), "%02u%02u%02u.%03u",
                       (unsigned)hh, (unsigned)mi, (unsigned)ss, (unsigned)ms);
    } else {
        (void)snprintf(time_s, sizeof(time_s), "%02u%02u%02u.000",
                       (unsigned)hh, (unsigned)mi, (unsigned)ss);
    }

    if (omit_sog) {
        sog_s[0] = '\0';
    } else {
        double knots = sog_kmh / 1.852;
        (void)snprintf(sog_s, sizeof(sog_s), "%.4f", knots);
    }

    (void)snprintf(body, sizeof(body),
                   "%s,%s,%c,%s,%c,%s,%c,%s,000.00,%02u%02u%02u,,,%c",
                   talker, time_s, status,
                   (status == 'A') ? lat_s : "", (status == 'A') ? ns : ' ',
                   (status == 'A') ? lon_s : "", (status == 'A') ? ew : ' ',
                   sog_s, (unsigned)dd, (unsigned)mo, (unsigned)yy, mode);
    /* Nếu status == 'V', bỏ trống hoàn toàn trường tọa độ và bán cầu theo chuẩn NMEA */
    if (status != 'A') {
        (void)snprintf(body, sizeof(body),
                       "%s,%s,V,,,,,%s,,%02u%02u%02u,,,N",
                       talker, time_s, sog_s, (unsigned)dd, (unsigned)mo, (unsigned)yy);
    }

    uint8_t cs = calc_nmea_cs(body);
    (void)snprintf(full, sizeof(full), "$%s*%02X", body, (unsigned)cs);
    feed_nmea_raw(full, now_ms);
    drain_gps_to_trip(now_ms, ign);
}

static void send_rmc_sec(uint32_t sec_idx, uint32_t base_tick_ms,
                         int32_t lat_1e7, int32_t lon_1e7, double sog_kmh,
                         trip_ign_state_t ign)
{
    uint32_t total_s = 36000u + sec_idx; /* bắt đầu 10:00:00 UTC ngày 22/12/2026 */
    uint8_t hh = (uint8_t)((total_s / 3600u) % 24u);
    uint8_t mi = (uint8_t)((total_s / 60u) % 60u);
    uint8_t ss = (uint8_t)(total_s % 60u);
    uint8_t dd = (uint8_t)(22u + (total_s / 86400u));
    send_rmc_ex("GPRMC", base_tick_ms + sec_idx * 1000u,
                26u, 12u, dd, hh, mi, ss, 0u,
                'A', lat_1e7, lon_1e7, sog_kmh, false, 'A', ign);
}

/* ====================== Hỗ trợ đọc Modbus FC04 theo byte ====================== */
static uint8_t  g_mb_req[16];
static uint8_t  g_mb_resp[512];
static uint16_t g_mb_vals[128];

static bool mb_fc04_read(uint16_t start, uint16_t qty)
{
    Packet_Modbus_Slaver pkt;
    memset(&pkt, 0, sizeof(pkt));
    g_mb_req[0] = SLAVER_ADDRESS;
    g_mb_req[1] = READ_INPUT_REGISTERS;
    g_mb_req[2] = (uint8_t)(start >> 8);
    g_mb_req[3] = (uint8_t)(start & 0xFFu);
    g_mb_req[4] = (uint8_t)(qty >> 8);
    g_mb_req[5] = (uint8_t)(qty & 0xFFu);
    uint16_t crc = ModbusSlaver_CalculateCRC(g_mb_req, 8u);
    g_mb_req[6] = (uint8_t)(crc >> 8);
    g_mb_req[7] = (uint8_t)(crc & 0xFFu);

    pkt.id_slaver           = SLAVER_ADDRESS;
    pkt.buf_recv            = g_mb_req;
    pkt.len_buf_recv        = 8u;
    pkt.size_buf_recv       = sizeof(g_mb_req);
    pkt.buf_resp            = g_mb_resp;
    pkt.size_buf_resp       = sizeof(g_mb_resp);
    pkt.OnMessageRecvHandle = SlaverSerial_MessageHandle;
    pkt.systemInforRefresh  = SlaverSerial_Update;

    if (ModbusSlaver_DecodeMsg(&pkt) != SUCCESSFUL) return false;
    Slaver_Do(&pkt);
    Slaver_PrepareRespond(&pkt);

    if (pkt.len_buf_resp != (uint16_t)(5u + qty * 2u)) return false;
    if (g_mb_resp[0] != SLAVER_ADDRESS || g_mb_resp[1] != READ_INPUT_REGISTERS) return false;
    if (g_mb_resp[2] != (uint8_t)(qty * 2u)) return false;
    if (!ModbusSlaver_CheckCRC(g_mb_resp, (uint8_t)pkt.len_buf_resp)) return false;

    for (uint16_t i = 0u; i < qty; i++) {
        g_mb_vals[i] = (uint16_t)(((uint16_t)g_mb_resp[3u + i * 2u] << 8) |
                                   (uint16_t)g_mb_resp[4u + i * 2u]);
    }
    return true;
}

static uint32_t mb_u32(uint16_t idx_hi)
{
    return ((uint32_t)g_mb_vals[idx_hi] << 16) | (uint32_t)g_mb_vals[idx_hi + 1u];
}

/* ====================== NHÓM TEST 01 ====================== */
static void test_01_stationary_30min_drift(void)
{
    TEST("01. Dung yen 30 phut (1800 s), troi toa do tho >= 65 m + xung nhieu ngan -> 0 m, 0 chuyen");
    gps_rmc_init();
    reset_storage(true, true);
    TripManager_Init(NULL, &g_store_ops);

    const int32_t base_lat = 107768900;  /* 10.7768900 N (mo phong) */
    const int32_t base_lon = 1067009800; /* 106.7009800 E (mo phong) */
    int32_t prev_lat = base_lat, prev_lon = base_lon;
    double raw_coord_sum_m = 0.0;

    for (uint32_t s = 0u; s < 1800u; s++) {
        /* Mo phong GPS troi quanh vi tri co dinh +-3.5 m (giong ban thu trong nha / ven nha) */
        int32_t dlat = (int32_t)(sin((double)s * 0.37) * 280.0 + cos((double)s * 1.13) * 140.0);
        int32_t dlon = (int32_t)(cos((double)s * 0.41) * 280.0 + sin((double)s * 0.97) * 140.0);
        int32_t lat = base_lat + dlat;
        int32_t lon = base_lon + dlon;
        if (s > 0u) {
            double step_m = TripManager_HaversineMeters(prev_lat, prev_lon, lat, lon);
            if (step_m >= 1.5) raw_coord_sum_m += step_m; /* Dung nguong 1.5 m nhu YPC cu */
        }
        prev_lat = lat; prev_lon = lon;

        /* SOG thap 0.0..0.45 km/h + cac xung nhieu ngan 1..2 s (khong du 3 s) */
        double sog = 0.15 + 0.25 * fabs(sin((double)s * 0.5));
        if ((s % 120u) == 30u) sog = 3.2;                         /* xung 1 s */
        if ((s % 250u) == 100u || (s % 250u) == 101u) sog = 2.4;  /* xung 2 s */

        send_rmc_sec(s, 1000u, lat, lon, sog, TRIP_IGN_ON_L2);
    }

    trip_snapshot_t snap;
    TripManager_CaptureSnapshot(&snap);
    printf("  [SIM] raw_coord_sum (>=1.5m)=%.1f m | VCU dist_m=%lu, trip_id=%lu, state=%u\n",
           raw_coord_sum_m, (unsigned long)snap.dist_m, (unsigned long)snap.trip_id, (unsigned)snap.trip_state);

    CHECK(raw_coord_sum_m >= 65.0);
    CHECK_EQ(snap.dist_m, 0u);
    CHECK_EQ(snap.trip_id, 0u);
    CHECK_EQ(snap.trip_state, TRIP_STATE_IDLE);
    CHECK_EQ(snap.duration_s, 0u);
    CHECK_EQ(snap.moving_s, 0u);
    CHECK_EQ(snap.dist_from_start_m, TRIP_DIST_START_INVALID_U32);
    CHECK((snap.flags & TRIP_FLAG_HAS_START_POINT) == 0u);
    CHECK((snap.flags & TRIP_FLAG_DIST_START_VALID) == 0u);

    /* Tat khoa dien -> KHONG sinh ban ghi rong */
    TripManager_Task(1000u + 1800000u, TRIP_IGN_OFF, NULL);
    TripManager_Task(1000u + 1800200u, TRIP_IGN_OFF, NULL);
    TripManager_ServiceStorage(1000u + 1800200u);
    TripManager_ServiceStorage(1000u + 1800300u);
    TripManager_CaptureSnapshot(&snap);
    CHECK_EQ(g_store.csv_cnt, 0u);
    CHECK_EQ(g_store.slot_write_cnt, 0u);
    CHECK_EQ(snap.last_trip_id, 0u);
    CHECK((snap.flags & TRIP_FLAG_LAST_TRIP_VALID) == 0u);
}

/* ====================== NHÓM TEST 02 ====================== */
static void test_02_run_then_stationary_15min(void)
{
    TEST("02. Chay xong dung yen 15 phut (900 s), toa do tiep tuc troi -> DA DI dong bang, duration tang");
    gps_rmc_init();
    reset_storage(true, true);
    TripManager_Init(NULL, &g_store_ops);

    int32_t lat = 107768900, lon = 1067009800;
    uint32_t s = 0u;
    /* Moi dung yen 3 s */
    for (; s < 3u; s++) send_rmc_sec(s, 1000u, lat, lon, 0.0, TRIP_IGN_ON_L2);
    /* Chay Bac 12 km/h trong 20 s */
    for (; s < 23u; s++) {
        lat += 300; /* ~3.33 m/s */
        send_rmc_sec(s, 1000u, lat, lon, 12.0, TRIP_IGN_ON_L2);
    }
    /* Dung lai: 6 s de chac chan vao ACTIVE_PAUSED (1 s tre loc + 3 s xac nhan dung) */
    for (; s < 29u; s++) send_rmc_sec(s, 1000u, lat, lon, 0.1, TRIP_IGN_ON_L2);

    trip_snapshot_t snap_before;
    TripManager_CaptureSnapshot(&snap_before);
    CHECK_EQ(snap_before.trip_state, TRIP_STATE_ACTIVE_PAUSED);
    CHECK_EQ(snap_before.trip_id, 1u);
    CHECK(snap_before.dist_m >= 50u);

    /* Dung yen 15 phut (900 s) voi toa do tiep tuc troi manh */
    double drift_raw = 0.0;
    int32_t prev_lat = lat, prev_lon = lon;
    for (uint32_t k = 0u; k < 900u; k++, s++) {
        int32_t nlat = lat + (int32_t)(sin((double)k * 0.45) * 320.0);
        int32_t nlon = lon + (int32_t)(cos((double)k * 0.51) * 320.0);
        drift_raw += TripManager_HaversineMeters(prev_lat, prev_lon, nlat, nlon);
        prev_lat = nlat; prev_lon = nlon;
        send_rmc_sec(s, 1000u, nlat, nlon, 0.20, TRIP_IGN_ON_L2);
    }

    trip_snapshot_t snap_after;
    TripManager_CaptureSnapshot(&snap_after);
    printf("  [SIM] drift_raw_15m=%.1f m | before: dist=%lu mov=%lu dur=%lu | after: dist=%lu mov=%lu dur=%lu\n",
           drift_raw,
           (unsigned long)snap_before.dist_m, (unsigned long)snap_before.moving_s, (unsigned long)snap_before.duration_s,
           (unsigned long)snap_after.dist_m, (unsigned long)snap_after.moving_s, (unsigned long)snap_after.duration_s);

    CHECK(drift_raw >= 100.0);
    CHECK_EQ(snap_after.trip_id, snap_before.trip_id);
    CHECK_EQ(snap_after.trip_state, TRIP_STATE_ACTIVE_PAUSED);
    CHECK_EQ(snap_after.dist_m, snap_before.dist_m);
    CHECK_EQ(snap_after.moving_s, snap_before.moving_s);
    CHECK_EQ(snap_after.duration_s, snap_before.duration_s + 900u);
    CHECK_EQ(g_store.csv_cnt, 0u); /* Chua ket thuc chuyen */
}

/* ====================== NHÓM TEST 03 ====================== */
static void test_03_thresholds_hysteresis_repeat_sample(void)
{
    TEST("03. Bien 1.0 & 0.5 km/h, truoc/dung/sau 3s, dao dong neo, tang toc <3s, lap 1 mau 1000 lan");
    gps_rmc_init();
    reset_storage(true, true);
    TripManager_Init(NULL, &g_store_ops);

    int32_t lat = 107768900, lon = 1067009800;
    uint32_t s = 0u;
    /* 3A. Bien chinh xac 1.00 km/h (KHONG > 1.00) trong 10 s -> khong tao chuyen */
    for (; s < 10u; s++) send_rmc_sec(s, 1000u, lat, lon, 1.00, TRIP_IGN_ON_L2);
    trip_snapshot_t snap;
    TripManager_CaptureSnapshot(&snap);
    CHECK_EQ(snap.trip_id, 0u);
    CHECK_EQ(snap.trip_state, TRIP_STATE_IDLE);

    /* 3B. Dot tang toc ngan < 3 s (3 mau 5.0 km/h roi ha ve 0.2 km/h) -> bi huy, bo phan tam */
    gps_rmc_init();
    reset_storage(true, true);
    TripManager_Init(NULL, &g_store_ops);
    s = 0u;
    for (; s < 3u; s++) send_rmc_sec(s, 1000u, lat, lon, 0.0, TRIP_IGN_ON_L2);
    send_rmc_sec(s++, 1000u, lat, lon, 5.0, TRIP_IGN_ON_L2); /* w=[0,0,5] -> med=0 */
    send_rmc_sec(s++, 1000u, lat, lon, 5.0, TRIP_IGN_ON_L2); /* w=[0,5,5] -> med=5 (t0) */
    send_rmc_sec(s++, 1000u, lat, lon, 5.0, TRIP_IGN_ON_L2); /* elapsed=1s */
    TripManager_CaptureSnapshot(&snap);
    CHECK_EQ(snap.trip_state, TRIP_STATE_CONFIRMING_START);
    CHECK_EQ(snap.trip_id, 0u);
    CHECK_EQ(snap.dist_m, 0u);
    send_rmc_sec(s++, 1000u, lat, lon, 0.2, TRIP_IGN_ON_L2); /* w=[5,5,0.2] -> med=5, elapsed=2s (<3s) */
    send_rmc_sec(s++, 1000u, lat, lon, 0.2, TRIP_IGN_ON_L2); /* w=[5,0.2,0.2] -> med=0.2 -> HUY! */
    TripManager_CaptureSnapshot(&snap);
    CHECK_EQ(snap.trip_state, TRIP_STATE_IDLE);
    CHECK_EQ(snap.trip_id, 0u);
    CHECK_EQ(snap.dist_m, 0u);

    /* 3C. Dao dong quanh nguong 1.0 km/h khi neo (0.8, 1.3, 0.8, 1.3 trong 60 s) -> 0 chuyen */
    for (uint32_t k = 0u; k < 60u; k++, s++) {
        send_rmc_sec(s, 1000u, lat, lon, (k % 2u == 0u) ? 0.8 : 1.3, TRIP_IGN_ON_L2);
    }
    TripManager_CaptureSnapshot(&snap);
    CHECK_EQ(snap.trip_id, 0u);
    CHECK_EQ(snap.dist_m, 0u);

    /* 3D. 1 mau bi dung lai 1.000 lan voi SOG = 15 km/h -> KHONG du 3 s, KHONG tao chuyen */
    gps_rmc_init();
    TripManager_Init(NULL, &g_store_ops);
    gps_rmc_sample_t fixed_smp;
    memset(&fixed_smp, 0, sizeof(fixed_smp));
    fixed_smp.rmc_seq        = 1u;
    fixed_smp.rx_tick_ms     = 5000u;
    fixed_smp.status_a       = 1u;
    fixed_smp.fix_valid      = 1u;
    fixed_smp.coord_valid    = 1u;
    fixed_smp.sog_valid      = 1u;
    fixed_smp.utc_time_valid = 1u;
    fixed_smp.utc_date_valid = 1u;
    fixed_smp.lat_1e7        = lat;
    fixed_smp.lon_1e7        = lon;
    fixed_smp.sog_kmh_x100   = 1500u; /* 15.00 km/h */
    fixed_smp.utc_year       = 2026u;
    fixed_smp.utc_month      = 12u;
    fixed_smp.utc_day        = 22u;
    fixed_smp.utc_hour       = 10u;
    fixed_smp.utc_minute     = 0u;
    fixed_smp.utc_second     = 5u;

    TripManager_Task(5000u, TRIP_IGN_ON_L2, NULL);
    for (int i = 0; i < 1000; i++) {
        /* Du co tang rx_tick_ms hay khong, rmc_seq & UTC van la 1 mau cu */
        gps_rmc_sample_t dup = fixed_smp;
        dup.rx_tick_ms = 5000u + (uint32_t)i * 1000u;
        TripManager_OnGpsSample(&dup, NULL);
    }
    TripManager_CaptureSnapshot(&snap);
    CHECK_EQ(snap.trip_id, 0u);
    CHECK_EQ(snap.dist_m, 0u);
    CHECK(g_trip_live.rmc_dup_reject_cnt >= 999u);

    /* 3E. Kiem tra chinh xac truoc / dung / sau moc 3000 ms va vung tre 0.50..1.00 km/h */
    gps_rmc_init();
    reset_storage(true, true);
    TripManager_Init(NULL, &g_store_ops);
    /* Moi 3 mau 0.0 km/h tai t = 1000, 2000, 3000 ms */
    send_rmc_ex("GPRMC", 1000u, 26, 12, 22, 10, 0, 1, 0, 'A', lat, lon, 0.0, false, 'A', TRIP_IGN_ON_L2);
    send_rmc_ex("GPRMC", 2000u, 26, 12, 22, 10, 0, 2, 0, 'A', lat, lon, 0.0, false, 'A', TRIP_IGN_ON_L2);
    send_rmc_ex("GPRMC", 3000u, 26, 12, 22, 10, 0, 3, 0, 'A', lat, lon, 0.0, false, 'A', TRIP_IGN_ON_L2);
    /* Bat dau vuot 1.00 km/h (1.05 km/h):
     * t=4000: w=[0,0,105] -> med=0
     * t=5000: w=[0,105,105] -> med=105 -> vao CONFIRMING_START (t0=5000) */
    send_rmc_ex("GPRMC", 4000u, 26, 12, 22, 10, 0, 4, 0, 'A', lat, lon, 1.05, false, 'A', TRIP_IGN_ON_L2);
    send_rmc_ex("GPRMC", 5000u, 26, 12, 22, 10, 0, 5, 0, 'A', lat, lon, 1.05, false, 'A', TRIP_IGN_ON_L2);
    TripManager_CaptureSnapshot(&snap);
    CHECK_EQ(snap.trip_state, TRIP_STATE_CONFIRMING_START);
    /* t=7000 (elapsed = 2000 ms, mau tai 0, 1, 2 s -> moi 2 s, chua du 3 s) */
    send_rmc_ex("GPRMC", 6000u, 26, 12, 22, 10, 0, 6, 0, 'A', lat, lon, 1.05, false, 'A', TRIP_IGN_ON_L2);
    send_rmc_ex("GPRMC", 7000u, 26, 12, 22, 10, 0, 7, 0, 'A', lat, lon, 1.05, false, 'A', TRIP_IGN_ON_L2);
    TripManager_CaptureSnapshot(&snap);
    CHECK_EQ(snap.trip_state, TRIP_STATE_CONFIRMING_START);
    CHECK_EQ(snap.trip_id, 0u);
    /* t=7999 (elapsed = 2999 ms -> van chua du 3000 ms) */
    send_rmc_ex("GPRMC", 7999u, 26, 12, 22, 10, 0, 7, 999, 'A', lat, lon, 1.05, false, 'A', TRIP_IGN_ON_L2);
    TripManager_CaptureSnapshot(&snap);
    CHECK_EQ(snap.trip_state, TRIP_STATE_CONFIRMING_START);
    /* t=8500 (elapsed = 3500 ms >= 3000 ms -> XAC NHAN!) */
    send_rmc_ex("GPRMC", 8500u, 26, 12, 22, 10, 0, 8, 500, 'A', lat, lon, 1.05, false, 'A', TRIP_IGN_ON_L2);
    TripManager_CaptureSnapshot(&snap);
    CHECK_EQ(snap.trip_state, TRIP_STATE_ACTIVE_MOVING);
    CHECK_EQ(snap.trip_id, 1u);

    /* Vung tre 0.50..1.00 km/h (dung 0.50 km/h va 0.75 km/h) -> van giu ACTIVE_MOVING */
    send_rmc_ex("GPRMC", 9500u,  26, 12, 22, 10, 0, 9,  500, 'A', lat, lon, 0.75, false, 'A', TRIP_IGN_ON_L2);
    send_rmc_ex("GPRMC", 10500u, 26, 12, 22, 10, 0, 10, 500, 'A', lat, lon, 0.50, false, 'A', TRIP_IGN_ON_L2);
    send_rmc_ex("GPRMC", 11500u, 26, 12, 22, 10, 0, 11, 500, 'A', lat, lon, 0.50, false, 'A', TRIP_IGN_ON_L2);
    send_rmc_ex("GPRMC", 12500u, 26, 12, 22, 10, 0, 12, 500, 'A', lat, lon, 0.50, false, 'A', TRIP_IGN_ON_L2);
    send_rmc_ex("GPRMC", 13500u, 26, 12, 22, 10, 0, 13, 500, 'A', lat, lon, 0.50, false, 'A', TRIP_IGN_ON_L2);
    TripManager_CaptureSnapshot(&snap);
    CHECK_EQ(snap.trip_state, TRIP_STATE_ACTIVE_MOVING);
    CHECK_EQ(snap.motion_state, TRIP_MOTION_MOVING);

    /* Ha xuong < 0.50 km/h (0.45 km/h): dung cong ngay, sau 3000 ms chuyen ACTIVE_PAUSED */
    send_rmc_ex("GPRMC", 14500u, 26, 12, 22, 10, 0, 14, 500, 'A', lat, lon, 0.45, false, 'A', TRIP_IGN_ON_L2);
    send_rmc_ex("GPRMC", 15500u, 26, 12, 22, 10, 0, 15, 500, 'A', lat, lon, 0.45, false, 'A', TRIP_IGN_ON_L2);
    TripManager_CaptureSnapshot(&snap);
    uint32_t dist_at_stop_suspect = snap.dist_m;
    CHECK_EQ(snap.motion_state, TRIP_MOTION_CONFIRMING_STOP);
    /* Thu dao dong 0.45 / 0.60 / 0.45 / 0.60 khi nghi dung -> khong cong them met */
    send_rmc_ex("GPRMC", 16500u, 26, 12, 22, 10, 0, 16, 500, 'A', lat, lon, 0.45, false, 'A', TRIP_IGN_ON_L2);
    send_rmc_ex("GPRMC", 17500u, 26, 12, 22, 10, 0, 17, 500, 'A', lat, lon, 0.45, false, 'A', TRIP_IGN_ON_L2);
    send_rmc_ex("GPRMC", 18500u, 26, 12, 22, 10, 0, 18, 500, 'A', lat, lon, 0.45, false, 'A', TRIP_IGN_ON_L2);
    TripManager_CaptureSnapshot(&snap);
    CHECK_EQ(snap.trip_state, TRIP_STATE_ACTIVE_PAUSED);
    CHECK_EQ(snap.dist_m, dist_at_stop_suspect); /* 0 m ao trong luc xac nhan dung */
}

/* ====================== NHÓM TEST 04 ====================== */
static void test_04_integration_600s_12kmh_and_rmc_flow(void)
{
    TEST("04. Tich phan 600 s @ 12 km/h == 2000 m (deu + khong deu) & luong RMC day du");

    /* 4A. Tich phan thuan chu ky deu 1 Hz (600 x 1000 ms) */
    uint64_t dist_mm = 0ULL;
    uint32_t rem_720 = 0u;
    for (uint32_t i = 0u; i < 600u; i++) {
        TripManager_IntegrateTrapezoid(1200u, 1200u, 1000u, &dist_mm, &rem_720);
    }
    CHECK_EQ(dist_mm, 2000000ULL);
    CHECK_EQ(rem_720, 0u);
    CHECK_EQ((dist_mm + 500ULL) / 1000ULL, 2000ULL);

    /* 4B. Tich phan thuan chu ky KHONG DEU (tong dung 600.000 ms) */
    static const uint32_t dt_pat[6] = { 700u, 1300u, 850u, 1150u, 500u, 1500u }; /* tong 6000 ms / 6 mau */
    dist_mm = 0ULL;
    rem_720 = 0u;
    for (uint32_t cycle = 0u; cycle < 100u; cycle++) {
        for (int j = 0; j < 6; j++) {
            TripManager_IntegrateTrapezoid(1200u, 1200u, dt_pat[j], &dist_mm, &rem_720);
        }
    }
    CHECK_EQ(dist_mm, 2000000ULL);
    CHECK_EQ(rem_720, 0u);
    CHECK_EQ((dist_mm + 500ULL) / 1000ULL, 2000ULL);

    /* 4C. Luong day du tu RMC -> so met: kiem tra do tre bo loc & cong doan xac nhan DUNG 1 LAN */
    gps_rmc_init();
    reset_storage(true, true);
    TripManager_Init(NULL, &g_store_ops);
    int32_t lat = 107768900, lon = 1067009800;

    /* Moi 3 s dung yen truoc khi khoi hanh */
    for (uint32_t s = 0u; s < 3u; s++) {
        send_rmc_sec(s, 1000u, lat, lon, 0.0, TRIP_IGN_ON_L2);
    }
    /* Chay 12.00 km/h lien tuc tu s=3..603 (601 mau = 600 s sau khi chay):
     * - s=3: w=[0,0,1200] -> med=0 (do tre bo loc trung vi 3 mau = 1 mau = 1 s)
     * - s=4: w=[0,1200,1200] -> med=1200 -> CONFIRMING_START (t0=s4)
     * - s=5,6: tich luy vao pending (2 s = 6.67 m), trip_id van = 0
     * - s=7: du 3000 ms -> CHOT chuyen, cong pending = 10.000 m DUNG 1 LAN! */
    trip_snapshot_t snap;
    for (uint32_t s = 3u; s <= 604u; s++) {
        lat += 300;
        send_rmc_sec(s, 1000u, lat, lon, 12.0, TRIP_IGN_ON_L2);
        if (s == 6u) {
            TripManager_CaptureSnapshot(&snap);
            CHECK_EQ(snap.trip_state, TRIP_STATE_CONFIRMING_START);
            CHECK_EQ(snap.dist_m, 0u);
        } else if (s == 7u) {
            TripManager_CaptureSnapshot(&snap);
            CHECK_EQ(snap.trip_state, TRIP_STATE_ACTIVE_MOVING);
            CHECK_EQ(snap.dist_m, 10u); /* 3 s @ 12 km/h = 10 m, KHONG bi cong doi thanh 20 m */
            CHECK_EQ(snap.moving_s, 3u);
        } else if (s == 8u) {
            TripManager_CaptureSnapshot(&snap);
            CHECK_EQ(snap.dist_m, 13u); /* 4 s @ 12 km/h = 13.33 m -> 13 m */
        }
    }
    /* Tu s=4 (t0) den s=604: dung 600 s @ 12.00 km/h -> dung 2000 m! */
    TripManager_CaptureSnapshot(&snap);
    printf("  [SIM] RMC full-flow (600 s sau 1 s tre loc median-3): dist_m=%lu, moving_s=%lu, dur_s=%lu\n",
           (unsigned long)snap.dist_m, (unsigned long)snap.moving_s, (unsigned long)snap.duration_s);
    CHECK_EQ(snap.dist_m, 2000u);
    CHECK_EQ(snap.moving_s, 600u);
    CHECK_EQ(snap.duration_s, 600u);
}

/* ====================== NHÓM TEST 05 ====================== */
static void test_05_out_100m_pause_return_100m(void)
{
    TEST("05. Di 100 m, dung, quay ve 100 m ve dung toa do dau -> 1 chuyen, DA DI ~200 m, CACH DAU ~0 m");
    gps_rmc_init();
    reset_storage(true, true);
    TripManager_Init(NULL, &g_store_ops);

    /* Quy uoc du lieu mo phong:
     * Tai vi do ~10.777 N: 1 deg lat ~ 110615 m -> 3.3333 m/s (12 km/h) = 301.35 * 1e-7 deg/s.
     * Di 30 s @ 12 km/h = 100.0 m (dlat = 30 * 301 = 9030 * 1e-7 deg ~ 99.9 m). */
    const int32_t lat0 = 107768900;
    const int32_t lon0 = 1067009800;
    const int32_t step_lat = 301; /* ~3.33 m/s */
    int32_t lat = lat0;
    uint32_t s = 0u;

    /* Moi 3 s dung yen tai (lat0, lon0) */
    for (; s < 3u; s++) send_rmc_sec(s, 1000u, lat0, lon0, 0.0, TRIP_IGN_ON_L2);

    /* Luot di Bac: 31 s @ 12.00 km/h (1 s tre loc + 30 s tich phan = 100 m) */
    for (uint32_t k = 0u; k < 31u; k++, s++) {
        if (k >= 1u) lat += step_lat; /* Bat dau dich toa do dung tu luc loc median-3 mo khoa */
        send_rmc_sec(s, 1000u, lat, lon0, 12.0, TRIP_IGN_ON_L2);
    }
    trip_snapshot_t snap_mid;
    TripManager_CaptureSnapshot(&snap_mid);

    /* Dung giua duong 10 s */
    for (uint32_t k = 0u; k < 10u; k++, s++) {
        send_rmc_sec(s, 1000u, lat, lon0, 0.0, TRIP_IGN_ON_L2);
    }
    trip_snapshot_t snap_pause;
    TripManager_CaptureSnapshot(&snap_pause);
    CHECK_EQ(snap_pause.trip_id, 1u);
    CHECK_EQ(snap_pause.trip_state, TRIP_STATE_ACTIVE_PAUSED);

    /* Luot ve Nam: 31 s @ 12.00 km/h quay ve dung toa do (lat0, lon0) */
    for (uint32_t k = 0u; k < 31u; k++, s++) {
        if (k >= 1u) lat -= step_lat;
        send_rmc_sec(s, 1000u, lat, lon0, 12.0, TRIP_IGN_ON_L2);
    }
    /* Dung lai tai (lat0, lon0) */
    for (uint32_t k = 0u; k < 5u; k++, s++) {
        send_rmc_sec(s, 1000u, lat0, lon0, 0.0, TRIP_IGN_ON_L2);
    }

    trip_snapshot_t snap_end;
    TripManager_CaptureSnapshot(&snap_end);
    printf("  [SIM] mid: dist=%lu dist_start=%lu | end: trip_id=%lu dist=%lu dist_start=%lu mov_s=%lu dur_s=%lu\n",
           (unsigned long)snap_mid.dist_m, (unsigned long)snap_mid.dist_from_start_m,
           (unsigned long)snap_end.trip_id, (unsigned long)snap_end.dist_m,
           (unsigned long)snap_end.dist_from_start_m,
           (unsigned long)snap_end.moving_s, (unsigned long)snap_end.duration_s);

    CHECK_EQ(snap_end.trip_id, 1u);
    CHECK(snap_mid.dist_from_start_m >= 95u && snap_mid.dist_from_start_m <= 105u);
    CHECK(snap_end.dist_m >= 195u && snap_end.dist_m <= 205u);
    CHECK(snap_end.dist_from_start_m <= 4u); /* Gan 0 m (sai so <= 1 buoc mau 3.3 m do do tre loc) */
    CHECK((snap_end.flags & TRIP_FLAG_DIST_START_VALID) != 0u);
}

/* ====================== NHÓM TEST 06 ====================== */
static void test_06_gps_faults_60s_silence_midnight_tickwrap(void)
{
    TEST("06. Mat fix, RMC V, SOG trong, CS sai, trung GPRMC+GNRMC, mat UART 60s, GPS xa, doi ngay, tran tick");
    gps_rmc_init();
    reset_storage(true, true);
    TripManager_Init(NULL, &g_store_ops);

    int32_t lat = 107768900, lon = 1067009800;
    uint32_t s = 0u;
    for (; s < 3u; s++) send_rmc_sec(s, 1000u, lat, lon, 0.0, TRIP_IGN_ON_L2);
    for (; s < 15u; s++) {
        lat += 300;
        send_rmc_sec(s, 1000u, lat, lon, 12.0, TRIP_IGN_ON_L2);
    }

    trip_snapshot_t snap1;
    TripManager_CaptureSnapshot(&snap1);
    CHECK_EQ(snap1.trip_id, 1u);
    CHECK(snap1.dist_m >= 30u);

    /* 6A. Checksum sai -> bi bo qua */
    feed_nmea_raw("$GPRMC,100016.000,A,1046.61340,N,10642.05880,E,50.000,000.00,221226,,,A*FF", 16000u);
    drain_gps_to_trip(16000u, TRIP_IGN_ON_L2);
    gnss_diag_info_t diag;
    gps_rmc_get_nmea_diag(&diag, 16000u);
    CHECK(diag.checksum_err >= 1u);

    /* 6B. Trung GPRMC + GNRMC cung moc UTC -> chi xu ly 1 lan */
    uint32_t dup_before = g_trip_live.rmc_dup_reject_cnt;
    send_rmc_ex("GPRMC", 17000u, 26, 12, 22, 10, 0, 17, 0, 'A', lat + 300, lon, 12.0, false, 'A', TRIP_IGN_ON_L2);
    send_rmc_ex("GNRMC", 17010u, 26, 12, 22, 10, 0, 17, 0, 'A', lat + 300, lon, 12.0, false, 'A', TRIP_IGN_ON_L2);
    CHECK(g_trip_live.rmc_dup_reject_cnt > dup_before);

    /* 6C. Truong SOG trong trên cau 'A' -> BAD_SAMPLE, KHONG hieu la dung */
    send_rmc_ex("GPRMC", 18000u, 26, 12, 22, 10, 0, 18, 0, 'A', lat + 600, lon, 0.0, true, 'A', TRIP_IGN_ON_L2);
    trip_snapshot_t snap_bad;
    TripManager_CaptureSnapshot(&snap_bad);
    CHECK_EQ(snap_bad.gps_quality, TRIP_GPS_BAD_SAMPLE);
    CHECK((snap_bad.flags & TRIP_FLAG_DIST_START_VALID) == 0u);
    CHECK_EQ(snap_bad.dist_from_start_m, TRIP_DIST_START_INVALID_U32);
    CHECK((snap_bad.flags & TRIP_FLAG_GPS_GAP_OCCURRED) != 0u);

    /* 6D. RMC trang thai 'V' -> NO_FIX */
    send_rmc_ex("GPRMC", 19000u, 26, 12, 22, 10, 0, 19, 0, 'V', 0, 0, 0.0, true, 'N', TRIP_IGN_ON_L2);
    TripManager_CaptureSnapshot(&snap_bad);
    CHECK_EQ(snap_bad.gps_quality, TRIP_GPS_NO_FIX);

    /* 6E. Mat UART hoan toan 60 giay (khong goi feed_byte, chi chay Task dinh ky) */
    uint32_t dist_before_silence = snap_bad.dist_m;
    for (uint32_t t = 20000u; t <= 80000u; t += 500u) {
        mock_tick_ms = t;
        gps_rmc_process_at(t);
        TripManager_Task(t, TRIP_IGN_ON_L2, NULL);
    }
    trip_snapshot_t snap_lost;
    TripManager_CaptureSnapshot(&snap_lost);
    CHECK_EQ(snap_lost.trip_id, 1u);
    CHECK_EQ(snap_lost.dist_m, dist_before_silence); /* Khong cong bu doan mat */
    CHECK(snap_lost.gps_lost_s >= 60u);

    /* 6F. GPS tro lai o toa do xa (~500 m) -> chap nhan vi tri moi, KHONG noi 500 m vao DA DI, KHONG tao chuyen 2 */
    int32_t far_lat = lat + 45000; /* ~500 m phia Bac */
    for (uint32_t k = 0u; k < 8u; k++) {
        uint32_t tick = 81000u + k * 1000u;
        uint8_t sec_v = (uint8_t)(21u + k);
        send_rmc_ex("GPRMC", tick, 26, 12, 22, 10, 1, sec_v, 0, 'A',
                    far_lat + (int32_t)(k * 300u), lon, 12.0, false, 'A', TRIP_IGN_ON_L2);
    }
    trip_snapshot_t snap_rec;
    TripManager_CaptureSnapshot(&snap_rec);
    printf("  [SIM] after 60s silence + far jump (~500m): trip_id=%lu dist=%lu (before=%lu) dist_start=%lu gps_lost_s=%lu\n",
           (unsigned long)snap_rec.trip_id, (unsigned long)snap_rec.dist_m,
           (unsigned long)dist_before_silence, (unsigned long)snap_rec.dist_from_start_m,
           (unsigned long)snap_rec.gps_lost_s);
    CHECK_EQ(snap_rec.trip_id, 1u); /* Khong tao chuyen thu 2 */
    CHECK(snap_rec.dist_m < dist_before_silence + 30u); /* Chi cong may giay sau khi xac nhan lai, TUYET DOI khong cong 500 m */
    CHECK(snap_rec.dist_from_start_m >= 480u); /* Cach diem xuat phat cap nhat dung toa do xa */

    /* 6G. UTC doi ngay qua nua dem (23:59:58 31/12/2026 -> 00:00:05 01/01/2027) + TRAN TICK uint32 */
    gps_rmc_init();
    reset_storage(true, true);
    TripManager_Init(NULL, &g_store_ops);
    const uint32_t base_wrap = 0xFFFFE000UL; /* 8.192 s truoc khi tran 0xFFFFFFFF -> 0x00000000 */
    /* Moi 3 s truoc nua dem + chay xuyen qua nua dem & qua moc tran tick */
    static const uint8_t d_y[12]  = {26,26,26,26,26,26,27,27,27,27,27,27};
    static const uint8_t d_mo[12] = {12,12,12,12,12,12, 1, 1, 1, 1, 1, 1};
    static const uint8_t d_dd[12] = {31,31,31,31,31,31, 1, 1, 1, 1, 1, 1};
    static const uint8_t d_hh[12] = {23,23,23,23,23,23, 0, 0, 0, 0, 0, 0};
    static const uint8_t d_mi[12] = {59,59,59,59,59,59, 0, 0, 0, 0, 0, 0};
    static const uint8_t d_ss[12] = {54,55,56,57,58,59, 0, 1, 2, 3, 4, 5};
    for (uint32_t i = 0u; i < 12u; i++) {
        uint32_t tick = base_wrap + i * 1000u; /* Tran qua 0 tai i=9! */
        double spd = (i < 3u) ? 0.0 : 12.0;
        send_rmc_ex("GPRMC", tick, d_y[i], d_mo[i], d_dd[i], d_hh[i], d_mi[i], d_ss[i], 0,
                    'A', lat + (int32_t)(i * 300u), lon, spd, false, 'A', TRIP_IGN_ON_L2);
    }
    trip_snapshot_t snap_wrap;
    TripManager_CaptureSnapshot(&snap_wrap);
    printf("  [SIM] midnight + uint32 wrap: trip_id=%lu dist=%lu dur=%lu mov=%lu\n",
           (unsigned long)snap_wrap.trip_id, (unsigned long)snap_wrap.dist_m,
           (unsigned long)snap_wrap.duration_s, (unsigned long)snap_wrap.moving_s);
    CHECK_EQ(snap_wrap.trip_id, 1u);
    CHECK_EQ(snap_wrap.trip_state, TRIP_STATE_ACTIVE_MOVING);
    CHECK(snap_wrap.dist_m >= 20u && snap_wrap.dist_m <= 30u);
    CHECK(snap_wrap.duration_s >= 6u && snap_wrap.duration_s <= 9u);
}

/* ====================== NHÓM TEST 07 ====================== */
static void test_07_ignition_transitions_off_gps_lost_ypc_restart(void)
{
    TEST("07. Khoa 2->1->2, INVALID, doi khoa, OFF that, OFF lau, OFF khi mat GPS, bat lai, YPC restart");
    gps_rmc_init();
    reset_storage(true, true);
    TripManager_Init(NULL, &g_store_ops);

    int32_t lat = 107768900, lon = 1067009800;
    uint32_t s = 0u;
    for (; s < 3u; s++) send_rmc_sec(s, 1000u, lat, lon, 0.0, TRIP_IGN_ON_L2);
    for (; s < 12u; s++) { lat += 300; send_rmc_sec(s, 1000u, lat, lon, 12.0, TRIP_IGN_ON_L2); }

    trip_snapshot_t snap;
    TripManager_CaptureSnapshot(&snap);
    CHECK_EQ(snap.trip_id, 1u);

    /* Chuyen khoa 2 -> 1 -> 2 -> giu nguyen chuyen */
    send_rmc_sec(s++, 1000u, lat + 300, lon, 12.0, TRIP_IGN_ON_L1);
    send_rmc_sec(s++, 1000u, lat + 600, lon, 12.0, TRIP_IGN_ON_L1);
    send_rmc_sec(s++, 1000u, lat + 900, lon, 12.0, TRIP_IGN_ON_L2);
    TripManager_CaptureSnapshot(&snap);
    CHECK_EQ(snap.trip_id, 1u);
    CHECK_EQ(g_store.csv_cnt, 0u);

    /* Xung INVALID 500 ms -> KHONG ket thuc chuyen */
    uint32_t t_now = 1000u + s * 1000u;
    TripManager_Task(t_now + 100u, TRIP_IGN_INVALID, NULL);
    TripManager_Task(t_now + 600u, TRIP_IGN_INVALID, NULL);
    TripManager_Task(t_now + 700u, TRIP_IGN_ON_L2, NULL);
    TripManager_CaptureSnapshot(&snap);
    CHECK_EQ(snap.trip_id, 1u);

    /* Doi khoa OFF 60 ms (< 100 ms xac nhan) roi len lai -> KHONG ket thuc chuyen */
    TripManager_Task(t_now + 800u, TRIP_IGN_OFF, NULL);
    TripManager_Task(t_now + 860u, TRIP_IGN_OFF, NULL);
    TripManager_Task(t_now + 870u, TRIP_IGN_ON_L2, NULL);
    TripManager_CaptureSnapshot(&snap);
    CHECK_EQ(snap.trip_id, 1u);

    /* YPC khoi dong lai (mat/co HMI Modbus) -> KHONG anh huong chuyen */
    mock_hmi_online = false;
    TripManager_Task(t_now + 900u, TRIP_IGN_ON_L2, NULL);
    mock_hmi_online = true;
    CHECK(mb_fc04_read(ADR_INPUT_TRIP_FIRST, 28u));
    CHECK_EQ(mb_u32(2u), 1u); /* trip_id van = 1 */

    /* OFF that (>= 100 ms) -> chot chuyen 1 DUNG 1 LAN */
    uint32_t dist_t1 = snap.dist_m;
    TripManager_Task(t_now + 1000u, TRIP_IGN_OFF, NULL);
    TripManager_Task(t_now + 1150u, TRIP_IGN_OFF, NULL);
    TripManager_ServiceStorage(t_now + 1160u); /* ghi slot */
    TripManager_ServiceStorage(t_now + 1170u); /* ghi CSV */
    TripManager_CaptureSnapshot(&snap);
    CHECK_EQ(snap.trip_state, TRIP_STATE_IDLE);
    CHECK_EQ(snap.trip_id, 0u);
    CHECK_EQ(snap.dist_m, 0u);
    CHECK_EQ(snap.duration_s, 0u);
    CHECK_EQ(snap.last_trip_id, 1u);
    CHECK_EQ(snap.last_dist_m, dist_t1);
    CHECK_EQ(snap.last_end_reason, TRIP_END_IGN_OFF);
    CHECK_EQ(g_store.csv_cnt, 1u);

    /* Giu OFF lau 60 s + co mau GPS gui den -> KHONG ghi them ban ghi, KHONG tao chuyen */
    for (uint32_t k = 0u; k < 60u; k++) {
        uint32_t tk = t_now + 2000u + k * 1000u;
        send_rmc_ex("GPRMC", tk, 26, 12, 22, 10, 5, (uint8_t)(k % 60u), 0, 'A',
                    lat, lon, 15.0, false, 'A', TRIP_IGN_OFF);
    }
    CHECK_EQ(g_store.csv_cnt, 1u);
    CHECK_EQ(g_trip_live.trips_completed_cnt, 1u);

    /* Bat khoa lai -> van giu last_trip=1, cho di chuyen moi -> chuyen 2 */
    uint32_t t2 = t_now + 70000u;
    TripManager_Task(t2, TRIP_IGN_ON_L2, NULL);
    TripManager_CaptureSnapshot(&snap);
    CHECK_EQ(snap.trip_id, 0u);
    CHECK_EQ(snap.last_trip_id, 1u);

    for (uint32_t k = 0u; k < 12u; k++) {
        send_rmc_ex("GPRMC", t2 + 1000u + k * 1000u, 26, 12, 22, 10, 10, (uint8_t)k, 0,
                    'A', lat + (int32_t)(k * 300u), lon, (k < 3u) ? 0.0 : 12.0, false, 'A', TRIP_IGN_ON_L2);
    }
    TripManager_CaptureSnapshot(&snap);
    CHECK_EQ(snap.trip_id, 2u);

    /* Mat GPS hoan toan (> 5 s), sau do tat khoa OFF -> van chot chuyen 2 DUNG 1 LAN ma khong cho RMC */
    uint32_t t_off2 = t2 + 20000u;
    TripManager_Task(t_off2, TRIP_IGN_ON_L2, NULL); /* qua han GPS -> GPS_LOST */
    TripManager_CaptureSnapshot(&snap);
    CHECK_EQ(snap.gps_quality, TRIP_GPS_NO_DATA);

    TripManager_Task(t_off2 + 100u, TRIP_IGN_OFF, NULL);
    TripManager_Task(t_off2 + 250u, TRIP_IGN_OFF, NULL);
    TripManager_ServiceStorage(t_off2 + 260u);
    TripManager_ServiceStorage(t_off2 + 270u);
    TripManager_CaptureSnapshot(&snap);
    CHECK_EQ(snap.trip_state, TRIP_STATE_IDLE);
    CHECK_EQ(snap.last_trip_id, 2u);
    CHECK_EQ(snap.last_end_reason, TRIP_END_IGN_OFF);
    CHECK_EQ(g_store.csv_cnt, 2u);
    CHECK_EQ(g_trip_live.trips_completed_cnt, 2u);
}

/* ====================== NHÓM TEST 08 ====================== */
static void test_08_power_loss_corrupt_storage_no_card_disk_full(void)
{
    TEST("08. Mat nguon luc ghi, ban luu hong, khoi dong giua chuyen, the day / vang the");
    gps_rmc_init();
    reset_storage(true, true);
    TripManager_Init(NULL, &g_store_ops);

    /* 8A. Chay chuyen 1 va luu checkpoint dinh ky (30 s) vao khe A va B */
    int32_t lat = 107768900, lon = 1067009800;
    for (uint32_t s = 0u; s < 45u; s++) {
        send_rmc_sec(s, 1000u, lat + (int32_t)(s * 300u), lon, (s < 3u) ? 0.0 : 12.0, TRIP_IGN_ON_L2);
    }
    CHECK(g_store.slot_written[0] && g_store.slot_written[1]);
    uint32_t good_dist = g_store.slots[0].dist_m;
    uint32_t good_dur  = g_store.slots[0].duration_s;

    /* Gia lap mat nguon giua luc ghi khe B -> khe B hong CRC (khe A van tot) */
    g_store.slots[1].crc32 ^= 0x12345678UL;
    CHECK(!TripManager_ValidateRecord(&g_store.slots[1]));
    CHECK(TripManager_ValidateRecord(&g_store.slots[0]));

    /* Khoi dong lai VCU (mac dinh an toan: khong biet thoi gian mat dien -> chot INTERRUPTED, KHONG cong gio mat dien) */
    TripManager_Init(NULL, &g_store_ops);
    TripManager_ServiceStorage(500u);
    TripManager_ServiceStorage(600u);
    trip_snapshot_t snap;
    TripManager_CaptureSnapshot(&snap);
    CHECK_EQ(snap.trip_state, TRIP_STATE_IDLE);
    CHECK_EQ(snap.last_trip_id, 1u);
    CHECK_EQ(snap.last_dist_m, good_dist);
    CHECK_EQ(snap.last_duration_s, good_dur); /* Khong cong thoi gian mat dien */
    CHECK_EQ(snap.last_end_reason, TRIP_END_POWER_LOSS_INTERRUPTED);
    CHECK((snap.flags & TRIP_FLAG_LAST_TRIP_INTERRUPTED) != 0u);
    CHECK_EQ(g_store.csv_cnt, 1u); /* Luu lich su giu nguyen */

    /* 8B. Khoi dong lai giua chuyen voi same_session_hint=true -> noi lai chuyen khong nhan doi ID, khong cong thoi gian mat dien */
    trip_persist_record_t active_rec = g_store.slots[0];
    reset_storage(true, true);
    g_store.slots[0] = active_rec;
    g_store.slot_written[0] = true;
    TripManager_Init(NULL, NULL); /* reset truoc */
    /* Defer mount -> dat same_session_hint -> mount */
    g_store.ready = false;
    TripManager_Init(NULL, &g_store_ops);
    TripManager_SetSameSessionHint(true);
    g_store.ready = true;
    TripManager_ServiceStorage(1000u);
    TripManager_Task(1000u, TRIP_IGN_ON_L2, NULL);
    TripManager_CaptureSnapshot(&snap);
    CHECK_EQ(snap.trip_state, TRIP_STATE_ACTIVE_PAUSED);
    CHECK_EQ(snap.trip_id, 1u);
    CHECK_EQ(snap.dist_m, good_dist);
    CHECK_EQ(snap.duration_s, good_dur); /* Khong cong thoi gian mat dien */

    /* 8C. Ca 2 khe cung hong CRC -> bo qua an toan, khong dung ban ghi hong */
    reset_storage(true, true);
    g_store.slot_written[0] = true;
    g_store.slot_written[1] = true;
    memset(&g_store.slots[0], 0xAA, sizeof(g_store.slots[0]));
    memset(&g_store.slots[1], 0x55, sizeof(g_store.slots[1]));
    TripManager_Init(NULL, &g_store_ops);
    TripManager_CaptureSnapshot(&snap);
    CHECK_EQ(snap.trip_state, TRIP_STATE_IDLE);
    CHECK_EQ(snap.last_trip_id, 0u);

    /* 8D. Vang the SD -> bao co NO_STORAGE, khong treo, van tinh hanh trinh binh thuong */
    gps_rmc_init();
    reset_storage(false, false);
    TripManager_Init(NULL, &g_store_ops);
    for (uint32_t s = 0u; s < 12u; s++) {
        send_rmc_sec(s, 1000u, lat + (int32_t)(s * 300u), lon, (s < 3u) ? 0.0 : 12.0, TRIP_IGN_ON_L2);
    }
    TripManager_CaptureSnapshot(&snap);
    CHECK((snap.flags & TRIP_FLAG_NO_STORAGE) != 0u);
    CHECK_EQ(snap.trip_id, 1u);
    CHECK(snap.dist_m >= 20u);

    /* 8E. The day / loi ghi -> bao co STORAGE_ERR + PENDING_SAVE, khong treo; khi co cho ghi lai thanh cong */
    gps_rmc_init();
    reset_storage(true, true);
    g_store.fail_slot_write = true;
    g_store.fail_csv_write  = true;
    TripManager_Init(NULL, &g_store_ops);
    for (uint32_t s = 0u; s < 12u; s++) {
        send_rmc_sec(s, 1000u, lat + (int32_t)(s * 300u), lon, (s < 3u) ? 0.0 : 12.0, TRIP_IGN_ON_L2);
    }
    TripManager_Task(20000u, TRIP_IGN_OFF, NULL);
    TripManager_Task(20200u, TRIP_IGN_OFF, NULL);
    TripManager_ServiceStorage(26000u);
    TripManager_CaptureSnapshot(&snap);
    CHECK((snap.flags & TRIP_FLAG_STORAGE_ERR) != 0u);
    CHECK((snap.flags & TRIP_FLAG_PENDING_SAVE) != 0u);

    /* The het loi -> flush thanh cong sau thoi gian retry */
    g_store.fail_slot_write = false;
    g_store.fail_csv_write  = false;
    TripManager_ServiceStorage(32000u);
    TripManager_ServiceStorage(32100u);
    TripManager_CaptureSnapshot(&snap);
    CHECK((snap.flags & TRIP_FLAG_STORAGE_ERR) == 0u);
    CHECK((snap.flags & TRIP_FLAG_PENDING_SAVE) == 0u);
    CHECK_EQ(g_store.csv_cnt, 1u);
}

/* ====================== NHÓM TEST 09 ====================== */
static void test_09_speed_vectors_fc04_u32_overflow_legacy_and_no_can_tx(void)
{
    TEST("09. Vector doi knot->km/h, doc FC04 theo byte, vuot 65535 m, vung cu giu nguyen, CAN TX=0");

    /* 9A. Kiem chung 5 vector bat buoc + phat hien loi/tran truoc ep kieu */
    uint16_t v = 0xFFFFu;
    CHECK(gps_rmc_knots_to_kmh_x100("0.000",  &v) && v == 0u);
    CHECK(gps_rmc_knots_to_kmh_x100("0.100",  &v) && v == 19u);
    CHECK(gps_rmc_knots_to_kmh_x100("1.000",  &v) && v == 185u);
    CHECK(gps_rmc_knots_to_kmh_x100("5.000",  &v) && v == 926u);
    CHECK(gps_rmc_knots_to_kmh_x100("10.000", &v) && v == 1852u);
    CHECK(!gps_rmc_knots_to_kmh_x100("",       &v));
    CHECK(!gps_rmc_knots_to_kmh_x100("-1.0",   &v));
    CHECK(!gps_rmc_knots_to_kmh_x100("12.3a",  &v));
    CHECK(!gps_rmc_knots_to_kmh_x100("3539.0", &v)); /* tran u16 truoc ep kieu */
    CHECK(!gps_rmc_knots_to_kmh_x100("99999",  &v));

    /* 9B. Chay vuot bien 65.535 m (2000 s @ 126 km/h? Khong, dung 36 km/h = 10 m/s trong 7000 s = 70.000 m!) */
    gps_rmc_init();
    reset_storage(true, true);
    TripManager_Init(NULL, &g_store_ops);
    memset(inputReg, 0, sizeof(uint16_t) * SIZE_INPUT_REG);

    /* Nap mau gia tri tren vung cu (0..159) va Dot 1 (160..183) */
    can_slider.slider_2.battery_voltage = 75.7f;
    can_slider.slider_1.motor_rpm = 1234u;
    can_slider.motor_direc = 1u;
    vcu_ctx.outputs.disable_motor = false;

    int32_t lat = 107768900, lon = 1067009800;
    uint32_t s = 0u;
    for (; s < 3u; s++) send_rmc_sec(s, 1000u, lat, lon, 0.0, TRIP_IGN_ON_L2);
    /* 7002 mau @ 36.00 km/h (10.00 m/s): 1 s tre loc median-3 + 7000 s tich phan -> dung 70.000 m (> 65.535 m!) */
    for (uint32_t k = 0u; k < 7002u; k++, s++) {
        /* 10 m/s = 904 * 1e-7 deg/s (duoi nguong 140 km/h) */
        lat += 904;
        send_rmc_sec(s, 1000u, lat, lon, 36.0, TRIP_IGN_ON_L2);
    }

    /* Kiem tra GPS cu cho YPC/Web (gpsData) van hoat dong binh thuong
     * (sai so <= 2 * 1e-7 deg ~ 2 cm do dinh dang NMEA 5 chu so le phut ddmm.mmmmm) */
    CHECK_EQ(gpsData.state, 3u);
    CHECK_EQ(gpsData.sog, 3600u);
    CHECK(abs(gpsData.latitude - lat) <= 2);

    /* Doc FC04 theo byte: khoi moi 200..227 (28 thanh ghi = 1 khung duy nhat) */
    CHECK(mb_fc04_read(ADR_INPUT_TRIP_FIRST, 28u));
    uint32_t fc_trip_id = mb_u32(2u);
    uint32_t fc_dist_m  = mb_u32(8u);
    uint32_t fc_dist_st = mb_u32(10u);
    uint32_t fc_dur_s   = mb_u32(12u);
    uint32_t fc_mov_s   = mb_u32(14u);
    int32_t  fc_slat    = (int32_t)mb_u32(16u);
    int32_t  fc_slon    = (int32_t)mb_u32(18u);
    uint16_t fc_sog_f   = g_mb_vals[20u];
    printf("  [SIM] FC04 200..227: id=%lu dist_m=%lu (>65535!) dist_start=%lu dur=%lu mov=%lu sog_filt=%u\n",
           (unsigned long)fc_trip_id, (unsigned long)fc_dist_m, (unsigned long)fc_dist_st,
           (unsigned long)fc_dur_s, (unsigned long)fc_mov_s, (unsigned)fc_sog_f);

    CHECK_EQ(fc_trip_id, 1u);
    CHECK(fc_dist_m > 65535u);
    CHECK_EQ(fc_dist_m, 70000u);
    CHECK(fc_dist_st > 65535u);
    CHECK_EQ(fc_dur_s, 7000u);
    CHECK_EQ(fc_mov_s, 7000u);
    CHECK_EQ(fc_slon, lon);
    CHECK(fc_slat >= 107768900);
    CHECK_EQ(fc_sog_f, 3600u);

    /* Kiem tra vung cu 102..108 & 130..136 van giu dung */
    CHECK(mb_fc04_read(102u, 7u));
    CHECK_EQ(g_mb_vals[0], 757u);   /* 102: driver volt */
    CHECK_EQ(g_mb_vals[2], 1u);     /* 104: gear */
    CHECK_EQ(g_mb_vals[3], 1234u);  /* 105: motor RPM */
    CHECK_EQ(g_mb_vals[6], 360u);   /* 108: velocity 0.1 km/h = 36.0 km/h */

    CHECK(mb_fc04_read(130u, 7u));
    CHECK_EQ(g_mb_vals[0], 3u);     /* 130: GPS state */
    CHECK_EQ(g_mb_vals[5], 3600u);  /* 135: GPS SOG 0.01 km/h */

    /* Vung du phong 184..199 = 0, khong bi ghi de */
    CHECK(mb_fc04_read(184u, 16u));
    for (uint16_t i = 0u; i < 16u; i++) {
        CHECK_EQ(g_mb_vals[i], 0u);
    }

    /* Khong phat khung CAN TX nao */
    CHECK_EQ(mock_can_tx_count, 0u);
}

int main(void)
{
    printf("=== KIEM THU HANH TRINH GPS VCU (MA FIRMWARE THAT + DU LIEU MO PHONG) ===\n");
    test_01_stationary_30min_drift();
    test_02_run_then_stationary_15min();
    test_03_thresholds_hysteresis_repeat_sample();
    test_04_integration_600s_12kmh_and_rmc_flow();
    test_05_out_100m_pause_return_100m();
    test_06_gps_faults_60s_silence_midnight_tickwrap();
    test_07_ignition_transitions_off_gps_lost_ypc_restart();
    test_08_power_loss_corrupt_storage_no_card_disk_full();
    test_09_speed_vectors_fc04_u32_overflow_legacy_and_no_can_tx();

    printf("\n=== TONG KET: PASS=%d, FAIL=%d, CAN_TX=%lu ===\n",
           g_pass, g_fail, (unsigned long)mock_can_tx_count);
    return (g_fail == 0) ? 0 : 1;
}
