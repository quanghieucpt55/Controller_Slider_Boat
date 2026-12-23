#include "sd_logger.h"
#include "sdcard_spi.h"
#include "ff.h"
#include "jikong_can.h"
#include "Can_Slider.h"
#include "VCU_State.h"
#include "imd.h"
#include "gnss_uart_dma.h"
#include "sim.h"
#include <stdio.h>
#include <string.h>

/*
 * Module ghi Log thẻ nhớ MicroSD (FAT16 / FAT32):
 *   1. File thông số định kỳ 5 giây:
 *      - Khi đã có ngày thực (từ RTC DS1302 hoặc GPS L70 UTC+7): tự tách file theo ngày "DYYMMDD.CSV"
 *        (ví dụ: D261214.CSV), cắm máy tính mở trực tiếp bằng Excel / Notepad.
 *      - Khi mới bật nguồn trong nhà chưa có ngày thực: ghi vào "DATA_LOG.CSV".
 *   2. File sự kiện & lỗi tức thời ("EVENTS.CSV"):
 *      - Ghi ngay lập tức mọi thay đổi trạng thái Contactor, Lỗi BMS, Lỗi Driver, Sang số,
 *        Tăng tốc đột ngột, Phanh/Enable Motor, GPS, VCU kèm mã thập phân & Hex.
 *   3. Hàng đợi nhị phân lưu bù sự kiện Offline ("EVT_Q.BIN"):
 *      - Khi mất sóng 4G / chưa kết nối MQTT, các bản tin sự kiện được lưu an toàn trên thẻ SD
 *        (giữ nguyên qua cả lần mất điện MCU).
 *      - Ngay khi kết nối lại MQTT (IsSimConnectedServer()), tự động đọc bù từng nhóm sự kiện
 *        đẩy vào hàng đợi gửi lên Server và thu gọn file khi đã gửi hết.
 */

#define EVT_CSV_RING_SIZE        32u
#define EVT_OFFLINE_RING_SIZE    32u
#define EVT_Q_MAGIC              0x45565451UL  /* 'EVTQ' */
#define EVT_Q_XOR_SALT           0xA5A55A5AUL
#define EVT_Q_MAX_RECORDS        4096UL        /* Tối đa 4096 sự kiện offline (~45 KB) */
#define EVT_Q_REPLAY_POLL_MS     500u

typedef struct {
    realtime_t    ts;
    uint32_t      uptime_s;
    uint32_t      event_data;
    e_event_log_t event;
    uint8_t       has_real_date;
} sd_csv_evt_item_t;

typedef struct {
    uint32_t magic;
    uint32_t write_idx;
    uint32_t read_idx;
    uint32_t checksum;
} sd_evt_q_hdr_t;

static FATFS              s_fatfs;
static uint8_t            s_mount_state = SD_LOG_STATE_UNMOUNTED;
static uint32_t           s_mounted_gen = 0u;
static uint32_t           s_last_telem_tick = 0u;
static uint32_t           s_last_replay_tick = 0u;
static uint32_t           s_mount_retry_tick = 0u;

static uint16_t           s_csv_write_cnt = 0u;
static uint16_t           s_evt_write_cnt = 0u;
static sd_evt_q_hdr_t     s_q_hdr = {0};
static uint8_t            s_q_hdr_loaded = 0u;
static uint8_t            s_trip_io_done = 0u;

/* Ring buffer RAM cho EVENTS.CSV */
static sd_csv_evt_item_t  s_csv_evt_ring[EVT_CSV_RING_SIZE];
static volatile uint8_t   s_csv_evt_head = 0u;
static volatile uint8_t   s_csv_evt_tail = 0u;

/* Ring buffer RAM đệm trước khi flush vào EVT_Q.BIN */
static boat_event_log_t   s_off_evt_ring[EVT_OFFLINE_RING_SIZE];
static volatile uint8_t   s_off_evt_head = 0u;
static volatile uint8_t   s_off_evt_tail = 0u;

static const char * const k_telem_csv_header =
    "DateTime,Uptime_s,VCU_State,BMS_V,BMS_A,SOC_pct,CellMax_mV,CellMin_mV,TempBMS_C,"
    "Drv_V,Drv_A,RPM,Gear,TempDrv_C,TempMot_C,ErrBMS_Hex,ErrDrv_Hex,"
    "RisoPos_kOhm,RisoNeg_kOhm,GPS_Stat,Sats,Lat,Lon,Speed_kmh,SIM_Stat,Signal_pct,MQTT_OK\r\n";

static const char * const k_event_csv_header =
    "DateTime,Uptime_s,Event_Code,Event_Name,Value_Dec,Value_Hex\r\n";

static const char * const k_trip_csv_header =
    "TripID,EndReason,StartTime,StartTimeQ,EndTime,EndTimeQ,"
    "StartLat,StartLon,LastLat,LastLon,LastPosUptime_s,"
    "Dist_m,Duration_s,Moving_s,GpsLost_s,Flags_Hex\r\n";

static const char *sd_event_name(e_event_log_t ev)
{
    switch (ev) {
    case Pow_Status_Driver:   return "POW_DRIVER";
    case Error_BMS:           return "ERROR_BMS";
    case Error_Driver:        return "ERROR_DRIVER";
    case ChDirection_Motor:   return "MOTOR_DIR";
    case Sudden_Acceleration: return "SUDDEN_ACCEL";
    case Motor_Status:        return "MOTOR_ENABLE";
    case ChStatus_GPS:        return "GPS_STATE";
    case ChState_VCU:         return "VCU_STATE";
    case Evt_Can180_Lost:        return "CAN180_LOST";
    case Evt_Can180_Recovered:   return "CAN180_RECOVERED";
    case Evt_Can280_Lost:        return "CAN280_LOST";
    case Evt_Can280_Recovered:   return "CAN280_RECOVERED";
    case Evt_Driver_DirConflict: return "DRV_DIR_CONFLICT";
    case Evt_Driver_RawErrUnknown: return "DRV_ERR_UNKNOWN";
    case Evt_Driver_BrakeFb:     return "DRV_BRAKE_FB";
    case Evt_Driver_DirInvalid:  return "DRV_DIR_INVALID";
    case Evt_Driver_RawErrChg:   return "DRV_ERR_CHG";
    case Evt_Vcu_RelayCmd:       return "VCU_RELAY_CMD";
    default:                  return "UNKNOWN_EVT";
    }
}

static const char *sd_vcu_state_name(vcu_state_t st)
{
    switch (st) {
    case VCU_STATE_INIT:     return "INIT";
    case VCU_STATE_CAN:      return "RUN_CAN";
    case VCU_STATE_PHYSICAL: return "RUN_PHYS";
    case VCU_STATE_CHARGE:   return "CHARGE";
    case VCU_STATE_ERROR:    return "ERROR";
    default:                 return "OTHER";
    }
}

static void sd_format_datetime(char *out, size_t out_sz, const realtime_t *ts,
                               bool has_real_date, uint32_t uptime_s)
{
    if (has_real_date) {
        (void)snprintf(out, out_sz, "20%02u-%02u-%02u %02u:%02u:%02u",
                       (unsigned)(ts->year % 100u),
                       (unsigned)ts->month,
                       (unsigned)ts->day,
                       (unsigned)ts->hour,
                       (unsigned)ts->minute,
                       (unsigned)ts->sec);
    } else {
        (void)snprintf(out, out_sz, "UPTIME_%06lus", (unsigned long)uptime_s);
    }
}

static void sd_format_signed_tenths(char *out, size_t out_sz, float val)
{
    int32_t scaled = (int32_t)(val * 10.0f + ((val >= 0.0f) ? 0.5f : -0.5f));
    bool neg = (scaled < 0);
    uint32_t abs_v = (uint32_t)(neg ? -scaled : scaled);
    (void)snprintf(out, out_sz, "%s%lu.%lu",
                   neg ? "-" : "",
                   (unsigned long)(abs_v / 10u),
                   (unsigned long)(abs_v % 10u));
}

static void sd_format_coord_1e6(char *out, size_t out_sz, int32_t deg_1e6)
{
    bool neg = (deg_1e6 < 0);
    uint32_t abs_v = (uint32_t)(neg ? -deg_1e6 : deg_1e6);
    (void)snprintf(out, out_sz, "%s%lu.%06lu",
                   neg ? "-" : "",
                   (unsigned long)(abs_v / 1000000UL),
                   (unsigned long)(abs_v % 1000000UL));
}

static uint32_t sd_q_calc_checksum(const sd_evt_q_hdr_t *h)
{
    return h->magic ^ h->write_idx ^ h->read_idx ^ EVT_Q_XOR_SALT;
}

static bool sd_append_line_to_file(const char *filename, const char *header, const char *line)
{
    FIL fil;
    UINT bw = 0u;
    FRESULT fr = f_open(&fil, filename, FA_OPEN_ALWAYS | FA_WRITE);
    if (fr != FR_OK) {
        return false;
    }

    FSIZE_t fsz = f_size(&fil);
    if (fsz > 0u) {
        fr = f_lseek(&fil, fsz);
        if (fr != FR_OK) {
            (void)f_close(&fil);
            return false;
        }
    } else if (header != NULL) {
        size_t hlen = strlen(header);
        fr = f_write(&fil, header, (UINT)hlen, &bw);
        if ((fr != FR_OK) || (bw != (UINT)hlen)) {
            (void)f_close(&fil);
            return false;
        }
    }

    size_t llen = strlen(line);
    fr = f_write(&fil, line, (UINT)llen, &bw);
    if ((fr != FR_OK) || (bw != (UINT)llen)) {
        (void)f_close(&fil);
        return false;
    }

    fr = f_close(&fil);
    if (fr != FR_OK) {
        return false;
    }

    SDCard_NotifyFsWriteOk();
    return true;
}

static void sd_load_or_init_offline_queue_hdr(void)
{
    FIL fil;
    UINT br = 0u;

    s_q_hdr.magic     = EVT_Q_MAGIC;
    s_q_hdr.write_idx = 0u;
    s_q_hdr.read_idx  = 0u;
    s_q_hdr.checksum  = sd_q_calc_checksum(&s_q_hdr);
    s_q_hdr_loaded    = 1u;

    if (f_open(&fil, "EVT_Q.BIN", FA_READ) != FR_OK) {
        return;
    }

    sd_evt_q_hdr_t tmp;
    if ((f_read(&fil, &tmp, sizeof(tmp), &br) == FR_OK) && (br == sizeof(tmp))) {
        if ((tmp.magic == EVT_Q_MAGIC) &&
            (tmp.checksum == sd_q_calc_checksum(&tmp)) &&
            (tmp.read_idx <= tmp.write_idx) &&
            (tmp.write_idx <= EVT_Q_MAX_RECORDS)) {
            s_q_hdr = tmp;
        }
    }
    (void)f_close(&fil);
}

static bool sd_write_offline_event_to_file(const boat_event_log_t *ev)
{
    if (!s_q_hdr_loaded) {
        sd_load_or_init_offline_queue_hdr();
    }

    /* Nếu đã sạch hàng đợi cũ thì reset con trỏ về đầu file */
    if (s_q_hdr.read_idx >= s_q_hdr.write_idx) {
        s_q_hdr.read_idx  = 0u;
        s_q_hdr.write_idx = 0u;
    }

    if (s_q_hdr.write_idx >= EVT_Q_MAX_RECORDS) {
        /* Đầy giới hạn an toàn: quay vòng ghi đè từ đầu để bảo vệ dung lượng thẻ */
        s_q_hdr.read_idx  = 0u;
        s_q_hdr.write_idx = 0u;
    }

    FIL fil;
    UINT bw = 0u;
    if (f_open(&fil, "EVT_Q.BIN", FA_OPEN_ALWAYS | FA_WRITE | FA_READ) != FR_OK) {
        return false;
    }

    DWORD rec_offset = (DWORD)(sizeof(sd_evt_q_hdr_t) + (s_q_hdr.write_idx * sizeof(boat_event_log_t)));
    if (f_lseek(&fil, rec_offset) != FR_OK) {
        (void)f_close(&fil);
        return false;
    }

    if ((f_write(&fil, ev, sizeof(*ev), &bw) != FR_OK) || (bw != sizeof(*ev))) {
        (void)f_close(&fil);
        return false;
    }

    s_q_hdr.magic = EVT_Q_MAGIC;
    s_q_hdr.write_idx++;
    s_q_hdr.checksum = sd_q_calc_checksum(&s_q_hdr);

    if ((f_lseek(&fil, 0u) != FR_OK) ||
        (f_write(&fil, &s_q_hdr, sizeof(s_q_hdr), &bw) != FR_OK) ||
        (bw != sizeof(s_q_hdr))) {
        (void)f_close(&fil);
        return false;
    }

    if (f_close(&fil) != FR_OK) {
        return false;
    }

    SDCard_NotifyFsWriteOk();
    return true;
}

static void sd_replay_offline_events_step(void)
{
    if (!s_q_hdr_loaded || (s_q_hdr.read_idx >= s_q_hdr.write_idx)) {
        return;
    }
    if (!IsSimConnectedServer() || IsHaveMsgQueueBoatEventLog()) {
        return;
    }

    FIL fil;
    UINT br = 0u, bw = 0u;
    if (f_open(&fil, "EVT_Q.BIN", FA_READ | FA_WRITE) != FR_OK) {
        return;
    }

    /* Mỗi lần nạp bù tối đa 4 sự kiện vào queue RAM để MQTT gửi tuần tự có PUBACK */
    uint8_t pushed = 0u;
    while ((s_q_hdr.read_idx < s_q_hdr.write_idx) && (pushed < 4u)) {
        DWORD rec_offset = (DWORD)(sizeof(sd_evt_q_hdr_t) + (s_q_hdr.read_idx * sizeof(boat_event_log_t)));
        boat_event_log_t ev;
        if ((f_lseek(&fil, rec_offset) != FR_OK) ||
            (f_read(&fil, &ev, sizeof(ev), &br) != FR_OK) ||
            (br != sizeof(ev))) {
            /* Bản ghi lỗi -> bỏ qua để không kẹt hàng đợi */
            s_q_hdr.read_idx = s_q_hdr.write_idx;
            break;
        }

        if (!BoatEventLog_PushFromOffline(&ev)) {
            break;
        }
        s_q_hdr.read_idx++;
        pushed++;
    }

    if (s_q_hdr.read_idx >= s_q_hdr.write_idx) {
        s_q_hdr.read_idx  = 0u;
        s_q_hdr.write_idx = 0u;
    }
    s_q_hdr.magic    = EVT_Q_MAGIC;
    s_q_hdr.checksum = sd_q_calc_checksum(&s_q_hdr);

    if (f_lseek(&fil, 0u) == FR_OK) {
        (void)f_write(&fil, &s_q_hdr, sizeof(s_q_hdr), &bw);
        if (s_q_hdr.write_idx == 0u) {
            /* Thu gọn file về đúng 16 byte header khi đã đẩy bù hết sự kiện lên Server */
            (void)f_lseek(&fil, sizeof(s_q_hdr));
            (void)f_truncate(&fil);
        }
    }
    (void)f_close(&fil);
}

static bool sd_write_periodic_telemetry_row(void)
{
    realtime_t ts;
    bool has_real_date = Boat_GetEffectiveTime(&ts);
    uint32_t uptime_s  = HAL_GetTick() / 1000u;

    char filename[16];
    if (has_real_date) {
        (void)snprintf(filename, sizeof(filename), "D%02u%02u%02u.CSV",
                       (unsigned)(ts.year % 100u),
                       (unsigned)ts.month,
                       (unsigned)ts.day);
    } else {
        (void)snprintf(filename, sizeof(filename), "DATA_LOG.CSV");
    }

    char dt_str[24];
    char bms_v_str[12], bms_a_str[12], drv_v_str[12], drv_a_str[12];
    char lat_str[16], lon_str[16], spd_str[12];

    sd_format_datetime(dt_str, sizeof(dt_str), &ts, has_real_date, uptime_s);
    sd_format_signed_tenths(bms_v_str, sizeof(bms_v_str), bms.batt1.voltage_V);
    sd_format_signed_tenths(bms_a_str, sizeof(bms_a_str), bms.batt1.current_A);
    sd_format_signed_tenths(drv_v_str, sizeof(drv_v_str), can_slider.slider_2.battery_voltage);
    sd_format_signed_tenths(drv_a_str, sizeof(drv_a_str), can_slider.slider_2.dc_current);

    gnss_diag_info_t gps_d;
    GNSS_GetDiagInfo(&gps_d);
    if (gps_d.status == (uint16_t)GPS_STATUS_FIXED) {
        sd_format_coord_1e6(lat_str, sizeof(lat_str), gps_d.lat_deg_1e6);
        sd_format_coord_1e6(lon_str, sizeof(lon_str), gps_d.lon_deg_1e6);
        (void)snprintf(spd_str, sizeof(spd_str), "%u.%u",
                       (unsigned)(gps_d.speed_kmh_x10 / 10u),
                       (unsigned)(gps_d.speed_kmh_x10 % 10u));
    } else {
        strcpy(lat_str, "0.000000");
        strcpy(lon_str, "0.000000");
        strcpy(spd_str, "0.0");
    }

    uint32_t riso_p_k = (IMD_GetRisoPosOhm() + 500u) / 1000u;
    uint32_t riso_n_k = (IMD_GetRisoNegOhm() + 500u) / 1000u;
    if (riso_p_k > 65535u) riso_p_k = 65535u;
    if (riso_n_k > 65535u) riso_n_k = 65535u;

    const char *gear_str = "N";
    if (can_slider.slider_1.vehicle_mode.forward && can_slider.slider_1.vehicle_mode.reverse) {
        gear_str = "ERR";
    } else if (can_slider.slider_1.vehicle_mode.forward) {
        gear_str = "D";
    } else if (can_slider.slider_1.vehicle_mode.reverse) {
        gear_str = "R";
    }

    char line[256];
    (void)snprintf(line, sizeof(line),
        "%s,%lu,%s,%s,%s,%u,%u,%u,%d,"
        "%s,%s,%u,%s,%d,%d,0x%06lX,0x%04lX,"
        "%lu,%lu,%u,%u,%s,%s,%s,%u,%u,%u\r\n",
        dt_str,
        (unsigned long)uptime_s,
        sd_vcu_state_name(VCU_StateGet()),
        bms_v_str,
        bms_a_str,
        (unsigned)bms.batt1.soc_percent,
        (unsigned)bms.cellVolt.max_cell_mV,
        (unsigned)bms.cellVolt.min_cell_mV,
        (int)bms.cellTemp.avg_temp_C,
        drv_v_str,
        drv_a_str,
        (unsigned)can_slider.slider_1.motor_rpm,
        gear_str,
        (int)can_slider.slider_1.controller_temp,
        (int)can_slider.slider_1.motor_temp,
        (unsigned long)bms.bmsErrInfo.raw,
        (unsigned long)can_slider.effective_error_code,
        (unsigned long)riso_p_k,
        (unsigned long)riso_n_k,
        (unsigned)gps_d.status,
        (unsigned)gps_d.satellites,
        lat_str,
        lon_str,
        spd_str,
        (unsigned)simCount,
        (unsigned)Sim_SignalQuanlityPercent(),
        IsSimConnectedServer() ? 1u : 0u);

    return sd_append_line_to_file(filename, k_telem_csv_header, line);
}

void SDLogger_Init(void)
{
    s_mount_state      = SD_LOG_STATE_UNMOUNTED;
    s_mounted_gen      = 0u;
    s_last_telem_tick  = HAL_GetTick();
    s_last_replay_tick = HAL_GetTick();
    s_mount_retry_tick = 0u;
    s_csv_write_cnt    = 0u;
    s_evt_write_cnt    = 0u;
    s_q_hdr_loaded     = 0u;
    s_csv_evt_head     = 0u;
    s_csv_evt_tail     = 0u;
    s_off_evt_head     = 0u;
    s_off_evt_tail     = 0u;
    memset(&s_q_hdr, 0, sizeof(s_q_hdr));
}

void SDLogger_EnqueueCsvEvent(e_event_log_t event, uint32_t event_data,
                              const realtime_t *ts, bool has_real_date)
{
    uint8_t next = (uint8_t)((s_csv_evt_head + 1u) % EVT_CSV_RING_SIZE);
    if (next == s_csv_evt_tail) {
        /* Đầy tạm khi chưa mount xong: bỏ bản ghi cũ nhất để ưu tiên sự kiện mới nhất */
        s_csv_evt_tail = (uint8_t)((s_csv_evt_tail + 1u) % EVT_CSV_RING_SIZE);
    }

    s_csv_evt_ring[s_csv_evt_head].event         = event;
    s_csv_evt_ring[s_csv_evt_head].event_data    = event_data;
    s_csv_evt_ring[s_csv_evt_head].uptime_s      = HAL_GetTick() / 1000u;
    s_csv_evt_ring[s_csv_evt_head].has_real_date = has_real_date ? 1u : 0u;
    if (ts != NULL) {
        s_csv_evt_ring[s_csv_evt_head].ts = *ts;
    } else {
        memset(&s_csv_evt_ring[s_csv_evt_head].ts, 0, sizeof(realtime_t));
    }
    s_csv_evt_head = next;
}

bool SDLogger_EnqueueOfflineMqttEvent(const boat_event_log_t *ev)
{
    if (ev == NULL) {
        return false;
    }
    uint8_t next = (uint8_t)((s_off_evt_head + 1u) % EVT_OFFLINE_RING_SIZE);
    if (next == s_off_evt_tail) {
        s_off_evt_tail = (uint8_t)((s_off_evt_tail + 1u) % EVT_OFFLINE_RING_SIZE);
    }
    s_off_evt_ring[s_off_evt_head] = *ev;
    s_off_evt_head = next;
    return true;
}

void SDLogger_GetDiag(sd_logger_diag_t *out)
{
    if (out == NULL) {
        return;
    }

    uint32_t file_pending = 0u;
    if (s_q_hdr_loaded && (s_q_hdr.write_idx > s_q_hdr.read_idx)) {
        file_pending = s_q_hdr.write_idx - s_q_hdr.read_idx;
    }
    uint8_t ram_pending = (uint8_t)((s_off_evt_head + EVT_OFFLINE_RING_SIZE - s_off_evt_tail) % EVT_OFFLINE_RING_SIZE);
    uint32_t total_pending = file_pending + ram_pending;
    if (total_pending > 0xFFFFu) {
        total_pending = 0xFFFFu;
    }

    out->mount_state     = s_mount_state;
    out->csv_write_count = s_csv_write_cnt;
    out->evt_write_count = s_evt_write_cnt;
    out->offline_pending = (uint16_t)total_pending;
}

/* ====================== Lưu trữ bền vững cho TripManager ====================== */

static const char *sd_trip_end_reason_name(uint16_t reason)
{
    switch (reason) {
    case TRIP_END_IGN_OFF:                return "IGN_OFF";
    case TRIP_END_POWER_LOSS_INTERRUPTED: return "POWER_LOSS_INTERRUPTED";
    default:                              return "NONE";
    }
}

static void sd_format_dt6(char *out, size_t out_sz, const uint8_t dt[6], uint8_t synced, uint32_t up_s)
{
    if (synced != 0u) {
        (void)snprintf(out, out_sz, "20%02u-%02u-%02u %02u:%02u:%02u",
                       (unsigned)(dt[0] % 100u),
                       (unsigned)dt[1],
                       (unsigned)dt[2],
                       (unsigned)dt[3],
                       (unsigned)dt[4],
                       (unsigned)dt[5]);
    } else {
        (void)snprintf(out, out_sz, "UPTIME_%06lus", (unsigned long)up_s);
    }
}

static void sd_format_coord_1e7(char *out, size_t out_sz, int32_t deg_1e7)
{
    bool neg = (deg_1e7 < 0);
    uint32_t abs_v = (uint32_t)(neg ? -(int64_t)deg_1e7 : (int64_t)deg_1e7);
    (void)snprintf(out, out_sz, "%s%lu.%07lu",
                   neg ? "-" : "",
                   (unsigned long)(abs_v / 10000000UL),
                   (unsigned long)(abs_v % 10000000UL));
}

static bool sd_trip_is_card_present(void *ctx)
{
    (void)ctx;
    return SDCard_IsReadyForFs() || SDCard_IsBusy();
}

static bool sd_trip_is_ready(void *ctx)
{
    (void)ctx;
    return (s_mount_state == SD_LOG_STATE_MOUNTED_OK);
}

static bool sd_trip_read_slot(void *ctx, uint8_t slot_idx, trip_persist_record_t *out)
{
    (void)ctx;
    if ((out == NULL) || (slot_idx >= 2u) || (s_mount_state != SD_LOG_STATE_MOUNTED_OK)) {
        return false;
    }

    s_trip_io_done = 1u;
    FIL fil;
    UINT br = 0u;
    if (f_open(&fil, "TRIP_CHK.BIN", FA_READ) != FR_OK) {
        return false;
    }

    DWORD offset = (DWORD)slot_idx * (DWORD)sizeof(trip_persist_record_t);
    bool ok = false;
    if ((f_lseek(&fil, offset) == FR_OK) &&
        (f_read(&fil, out, (UINT)sizeof(*out), &br) == FR_OK) &&
        (br == (UINT)sizeof(*out))) {
        ok = true;
    }
    (void)f_close(&fil);
    return ok;
}

static bool sd_trip_write_slot(void *ctx, uint8_t slot_idx, const trip_persist_record_t *rec)
{
    (void)ctx;
    if ((rec == NULL) || (slot_idx >= 2u) || (s_mount_state != SD_LOG_STATE_MOUNTED_OK)) {
        return false;
    }

    s_trip_io_done = 1u;
    FIL fil;
    UINT bw = 0u;
    if (f_open(&fil, "TRIP_CHK.BIN", FA_OPEN_ALWAYS | FA_WRITE | FA_READ) != FR_OK) {
        return false;
    }

    DWORD offset = (DWORD)slot_idx * (DWORD)sizeof(trip_persist_record_t);
    if ((f_lseek(&fil, offset) != FR_OK) ||
        (f_write(&fil, rec, (UINT)sizeof(*rec), &bw) != FR_OK) ||
        (bw != (UINT)sizeof(*rec))) {
        (void)f_close(&fil);
        return false;
    }

    if (f_close(&fil) != FR_OK) {
        return false;
    }

    SDCard_NotifyFsWriteOk();
    return true;
}

static bool sd_trip_append_csv(void *ctx, const trip_persist_record_t *rec)
{
    (void)ctx;
    if ((rec == NULL) || (s_mount_state != SD_LOG_STATE_MOUNTED_OK)) {
        return false;
    }

    s_trip_io_done = 1u;
    char st_str[24], en_str[24];
    char slat[18], slon[18], llat[18], llon[18];
    sd_format_dt6(st_str, sizeof(st_str), rec->start_dt, rec->start_time_quality, rec->start_uptime_s);
    sd_format_dt6(en_str, sizeof(en_str), rec->end_dt, rec->end_time_quality, rec->end_uptime_s);
    sd_format_coord_1e7(slat, sizeof(slat), rec->start_lat_1e7);
    sd_format_coord_1e7(slon, sizeof(slon), rec->start_lon_1e7);
    sd_format_coord_1e7(llat, sizeof(llat), rec->last_lat_1e7);
    sd_format_coord_1e7(llon, sizeof(llon), rec->last_lon_1e7);

    char line[256];
    (void)snprintf(line, sizeof(line),
                   "%lu,%s,%s,%u,%s,%u,%s,%s,%s,%s,%lu,%lu,%lu,%lu,%lu,0x%04X\r\n",
                   (unsigned long)rec->trip_id,
                   sd_trip_end_reason_name(rec->end_reason),
                   st_str,
                   (unsigned)rec->start_time_quality,
                   en_str,
                   (unsigned)rec->end_time_quality,
                   slat, slon, llat, llon,
                   (unsigned long)rec->last_pos_uptime_s,
                   (unsigned long)rec->dist_m,
                   (unsigned long)rec->duration_s,
                   (unsigned long)rec->moving_s,
                   (unsigned long)rec->gps_lost_s,
                   (unsigned)rec->flags);

    return sd_append_line_to_file("TRIPS.CSV", k_trip_csv_header, line);
}

static const trip_storage_ops_t s_sd_trip_storage_ops = {
    .is_card_present = sd_trip_is_card_present,
    .is_ready        = sd_trip_is_ready,
    .read_slot       = sd_trip_read_slot,
    .write_slot      = sd_trip_write_slot,
    .append_trip_csv = sd_trip_append_csv,
    .ctx             = NULL
};

const trip_storage_ops_t *SDLogger_GetTripStorageOps(void)
{
    return &s_sd_trip_storage_ops;
}

void SDLogger_Task(void)
{
    const uint32_t now = HAL_GetTick();

    /* Nếu thẻ đang bận chạy lệnh test hoặc chưa cắm thẻ -> ngắt trạng thái mount an toàn */
    if (!SDCard_IsReadyForFs()) {
        if (s_mount_state == SD_LOG_STATE_MOUNTED_OK) {
            (void)f_mount(NULL, "", 0);
        }
        s_mount_state  = SD_LOG_STATE_UNMOUNTED;
        s_q_hdr_loaded = 0u;
        return;
    }

    /* Nếu thẻ vừa mới khởi tạo hoặc vừa cắm lại (generation mới) -> mount lại FatFs */
    uint32_t cur_gen = SDCard_GetInitGeneration();
    if ((s_mount_state != SD_LOG_STATE_MOUNTED_OK) || (cur_gen != s_mounted_gen)) {
        if ((s_mount_state == SD_LOG_STATE_FS_ERROR) && (cur_gen == s_mounted_gen) &&
            ((now - s_mount_retry_tick) < 5000u)) {
            return;
        }
        s_mount_retry_tick = now;

        if (f_mount(&s_fatfs, "", 1) == FR_OK) {
            s_mount_state     = SD_LOG_STATE_MOUNTED_OK;
            s_mounted_gen     = cur_gen;
            s_last_telem_tick = now - SD_LOGGER_TELEMETRY_PERIOD_MS; /* Ghi dòng đầu ngay sau khi mount */
            sd_load_or_init_offline_queue_hdr();
            SDCard_NotifyFsWriteOk();
        } else {
            s_mount_state = SD_LOG_STATE_FS_ERROR;
            s_mounted_gen = cur_gen;
            return;
        }
    }

    /* Ưu tiên 1: Ghi tức thời 1 sự kiện/lỗi đang chờ trong RAM ra EVENTS.CSV */
    if (s_csv_evt_tail != s_csv_evt_head) {
        sd_csv_evt_item_t item = s_csv_evt_ring[s_csv_evt_tail];
        char dt_str[24];
        char line[128];
        sd_format_datetime(dt_str, sizeof(dt_str), &item.ts,
                           item.has_real_date != 0u, item.uptime_s);
        (void)snprintf(line, sizeof(line),
                       "%s,%lu,%u,%s,%lu,0x%08lX\r\n",
                       dt_str,
                       (unsigned long)item.uptime_s,
                       (unsigned)item.event,
                       sd_event_name(item.event),
                       (unsigned long)item.event_data,
                       (unsigned long)item.event_data);

        if (sd_append_line_to_file("EVENTS.CSV", k_event_csv_header, line)) {
            s_csv_evt_tail = (uint8_t)((s_csv_evt_tail + 1u) % EVT_CSV_RING_SIZE);
            if (s_evt_write_cnt < 0xFFFFu) {
                s_evt_write_cnt++;
            }
        } else {
            s_mount_state      = SD_LOG_STATE_FS_ERROR;
            s_mount_retry_tick = now;
        }
        return; /* Mỗi nhịp vòng lặp chỉ thực hiện 1 thao tác file để giữ thời gian thực */
    }

    /* Ưu tiên 2: Lưu đệm 1 sự kiện offline vào EVT_Q.BIN nếu có */
    if (s_off_evt_tail != s_off_evt_head) {
        boat_event_log_t ev = s_off_evt_ring[s_off_evt_tail];
        /* Nếu vừa có mạng lại ngay trước khi kịp ghi xuống thẻ và queue RAM còn chỗ -> đẩy thẳng luôn */
        if (IsSimConnectedServer() && BoatEventLog_PushFromOffline(&ev)) {
            s_off_evt_tail = (uint8_t)((s_off_evt_tail + 1u) % EVT_OFFLINE_RING_SIZE);
            return;
        }
        if (sd_write_offline_event_to_file(&ev)) {
            s_off_evt_tail = (uint8_t)((s_off_evt_tail + 1u) % EVT_OFFLINE_RING_SIZE);
        } else {
            s_mount_state      = SD_LOG_STATE_FS_ERROR;
            s_mount_retry_tick = now;
        }
        return;
    }

    /* Ưu tiên 2.5: Phục hồi / lưu checkpoint / lưu lịch sử chuyến đi (tối đa 1 thao tác file/nhịp) */
    s_trip_io_done = 0u;
    TripManager_ServiceStorage(now);
    if (s_trip_io_done != 0u) {
        return;
    }

    /* Ưu tiên 3: Ghi định kỳ mỗi 5 giây toàn bộ thông số vận hành vào DYYMMDD.CSV */
    if ((now - s_last_telem_tick) >= SD_LOGGER_TELEMETRY_PERIOD_MS) {
        s_last_telem_tick = now;
        if (sd_write_periodic_telemetry_row()) {
            if (s_csv_write_cnt < 0xFFFFu) {
                s_csv_write_cnt++;
            }
        } else {
            s_mount_state      = SD_LOG_STATE_FS_ERROR;
            s_mount_retry_tick = now;
        }
        return;
    }

    /* Ưu tiên 4: Khi đã kết nối 4G MQTT ổn định, đẩy bù các sự kiện lưu trong EVT_Q.BIN lên Server */
    if ((now - s_last_replay_tick) >= EVT_Q_REPLAY_POLL_MS) {
        s_last_replay_tick = now;
        sd_replay_offline_events_step();
    }
}
