#include "sd_logger.h"
#include "sdcard_spi.h"
#include "ff.h"
#include "jikong_can.h"
#include "Can_Slider.h"
#include "VCU_State.h"
#include "imd.h"
#include "gnss_uart_dma.h"
#include "sim.h"
#include "boat_frame.h"
#include "mppt_master.h"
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

#define EVT_CSV_RING_SIZE        48u
#define EVT_Q_DATA_OFFSET        ((DWORD)(EVT_SYNC_HDR_SLOTS * sizeof(event_sync_hdr_t)))
#define TEL_Q_DATA_OFFSET        ((DWORD)(EVT_SYNC_HDR_SLOTS * sizeof(telem_backfill_hdr_t)))

typedef struct {
    realtime_t    ts;
    uint32_t      uptime_s;
    uint32_t      event_data;
    uint32_t      prev_data;
    uint32_t      boot_id;
    uint32_t      event_seq;
    e_event_log_t event;
    uint8_t       source;
    uint8_t       has_real_date;
} sd_csv_evt_item_t;

static FATFS              s_fatfs;
static uint8_t            s_mount_state = SD_LOG_STATE_UNMOUNTED;
static uint32_t           s_mounted_gen = 0u;
static uint32_t           s_last_telem_tick = 0u;
static uint32_t           s_mount_retry_tick = 0u;

static uint16_t           s_csv_write_cnt = 0u;
static uint16_t           s_evt_write_cnt = 0u;
static uint16_t           s_csv_evt_drop_cnt = 0u;
static uint8_t            s_boot_csv_logged = 0u;
static uint8_t            s_trip_io_done = 0u;

/* Ring buffer RAM độc lập cho EVENTS.CSV (KHÔNG ảnh hưởng hàng đợi đồng bộ MQTT) */
static sd_csv_evt_item_t  s_csv_evt_ring[EVT_CSV_RING_SIZE];
static volatile uint8_t   s_csv_evt_head = 0u;
static volatile uint8_t   s_csv_evt_tail = 0u;

static const char * const k_telem_csv_header =
    "DateTime,Uptime_s,VCU_State,BMS_V,BMS_A,SOC_pct,CellMax_mV,CellMin_mV,TempBMS_C,"
    "Drv_V,Drv_A,RPM,Gear,TempDrv_C,TempMot_C,ErrBMS_Hex,ErrDrv_Hex,"
    "RisoPos_kOhm,RisoNeg_kOhm,GPS_Stat,Sats,Lat,Lon,Speed_kmh,SIM_Stat,Signal_pct,MQTT_OK,"
    "TimeQ,BootID,ThrRaw,DirState,BrakeFb,CanQF_Hex,TripID,TripDist_m,EvtPending,"
    "MpptOnline,PV_V,MpptChg_V,MpptChg_A,MpptPwr_W,MpptTemp_C,MpptWh,MpptStat_Hex\r\n";

static const char * const k_event_csv_header =
    "DateTime,Uptime_s,BootID,EventSeq,TimeQ,Source,Event_Code,Event_Name,Prev_Hex,Value_Dec,Value_Hex\r\n";

static const char * const k_trip_csv_header =
    "TripID,EndReason,StartTime,StartTimeQ,EndTime,EndTimeQ,"
    "StartLat,StartLon,LastLat,LastLon,LastPosUptime_s,"
    "Dist_m,Duration_s,Moving_s,GpsLost_s,Flags_Hex\r\n";

static const char *sd_event_source_name(uint8_t src)
{
    switch ((event_sync_source_t)src) {
    case EVT_SRC_VCU:      return "VCU";
    case EVT_SRC_BMS:      return "BMS";
    case EVT_SRC_DRIVER:   return "DRIVER";
    case EVT_SRC_GPS:      return "GPS";
    case EVT_SRC_IMD:      return "IMD";
    case EVT_SRC_SYSTEM:   return "SYS";
    case EVT_SRC_CAN_DIAG: return "CAN_D1";
    case EVT_SRC_NET:      return "NET";
    case EVT_SRC_MPPT:     return "MPPT";
    default:               return "OTHER";
    }
}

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
    case Error_MPPT:          return "ERROR_MPPT";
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
    case Evt_System_Boot:        return "SYS_BOOT";
    case Evt_Net_LinkChg:        return "NET_LINK";
    case Evt_Queue_Full:         return "QUEUE_FULL";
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

/* ====================== Lưu trữ bền vững EVT_Q.BIN cho EventSync ====================== */

static bool sd_evt_is_ready(void *ctx)
{
    (void)ctx;
    return (s_mount_state == SD_LOG_STATE_MOUNTED_OK);
}

static bool sd_evt_read_hdr_slot(void *ctx, uint8_t slot_idx, event_sync_hdr_t *out)
{
    (void)ctx;
    if ((out == NULL) || (slot_idx >= EVT_SYNC_HDR_SLOTS) ||
        (s_mount_state != SD_LOG_STATE_MOUNTED_OK)) {
        return false;
    }

    FIL fil;
    UINT br = 0u;
    if (f_open(&fil, "EVT_Q.BIN", FA_READ) != FR_OK) {
        return false;
    }

    DWORD offset = (DWORD)slot_idx * (DWORD)sizeof(event_sync_hdr_t);
    bool ok = false;
    if ((f_lseek(&fil, offset) == FR_OK) &&
        (f_read(&fil, out, (UINT)sizeof(*out), &br) == FR_OK) &&
        (br == (UINT)sizeof(*out))) {
        ok = true;
    }
    (void)f_close(&fil);
    return ok;
}

static bool sd_evt_write_hdr_slot(void *ctx, uint8_t slot_idx, const event_sync_hdr_t *hdr)
{
    (void)ctx;
    if ((hdr == NULL) || (slot_idx >= EVT_SYNC_HDR_SLOTS) ||
        (s_mount_state != SD_LOG_STATE_MOUNTED_OK)) {
        return false;
    }

    FIL fil;
    UINT bw = 0u;
    if (f_open(&fil, "EVT_Q.BIN", FA_OPEN_ALWAYS | FA_WRITE | FA_READ) != FR_OK) {
        return false;
    }

    DWORD offset = (DWORD)slot_idx * (DWORD)sizeof(event_sync_hdr_t);
    if ((f_lseek(&fil, offset) != FR_OK) ||
        (f_write(&fil, hdr, (UINT)sizeof(*hdr), &bw) != FR_OK) ||
        (bw != (UINT)sizeof(*hdr))) {
        (void)f_close(&fil);
        return false;
    }

    if (f_close(&fil) != FR_OK) {
        return false;
    }

    SDCard_NotifyFsWriteOk();
    return true;
}

static bool sd_evt_read_record(void *ctx, uint32_t slot_idx, event_sync_record_t *out)
{
    (void)ctx;
    if ((out == NULL) || (s_mount_state != SD_LOG_STATE_MOUNTED_OK)) {
        return false;
    }

    FIL fil;
    UINT br = 0u;
    if (f_open(&fil, "EVT_Q.BIN", FA_READ) != FR_OK) {
        return false;
    }

    DWORD offset = EVT_Q_DATA_OFFSET + (DWORD)(slot_idx * (uint32_t)sizeof(event_sync_record_t));
    bool ok = false;
    if ((f_lseek(&fil, offset) == FR_OK) &&
        (f_read(&fil, out, (UINT)sizeof(*out), &br) == FR_OK) &&
        (br == (UINT)sizeof(*out))) {
        ok = true;
    }
    (void)f_close(&fil);
    return ok;
}

static bool sd_evt_write_record(void *ctx, uint32_t slot_idx, const event_sync_record_t *rec)
{
    (void)ctx;
    if ((rec == NULL) || (s_mount_state != SD_LOG_STATE_MOUNTED_OK)) {
        return false;
    }

    FIL fil;
    UINT bw = 0u;
    if (f_open(&fil, "EVT_Q.BIN", FA_OPEN_ALWAYS | FA_WRITE | FA_READ) != FR_OK) {
        return false;
    }

    DWORD offset = EVT_Q_DATA_OFFSET + (DWORD)(slot_idx * (uint32_t)sizeof(event_sync_record_t));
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

static bool sd_evt_compact_queue(void *ctx)
{
    (void)ctx;
    if (s_mount_state != SD_LOG_STATE_MOUNTED_OK) {
        return false;
    }

    FIL fil;
    if (f_open(&fil, "EVT_Q.BIN", FA_WRITE | FA_READ) != FR_OK) {
        return false;
    }

    bool ok = false;
    if ((f_lseek(&fil, EVT_Q_DATA_OFFSET) == FR_OK) && (f_truncate(&fil) == FR_OK)) {
        ok = true;
    }
    if (f_close(&fil) != FR_OK) {
        return false;
    }
    if (ok) {
        SDCard_NotifyFsWriteOk();
    }
    return ok;
}

static const event_sync_storage_ops_t s_sd_evt_storage_ops = {
    .is_ready       = sd_evt_is_ready,
    .read_hdr_slot  = sd_evt_read_hdr_slot,
    .write_hdr_slot = sd_evt_write_hdr_slot,
    .read_record    = sd_evt_read_record,
    .write_record   = sd_evt_write_record,
    .compact_queue  = sd_evt_compact_queue,
    .ctx            = NULL
};

const event_sync_storage_ops_t *SDLogger_GetEventStorageOps(void)
{
    return &s_sd_evt_storage_ops;
}

/* ====================== Lưu trữ bền vững TEL_Q.BIN (30s/điểm khi mất 4G) ====================== */

static bool sd_tel_read_hdr_slot(void *ctx, uint8_t slot_idx, telem_backfill_hdr_t *out)
{
    (void)ctx;
    if ((out == NULL) || (slot_idx >= EVT_SYNC_HDR_SLOTS) ||
        (s_mount_state != SD_LOG_STATE_MOUNTED_OK)) {
        return false;
    }

    FIL fil;
    UINT br = 0u;
    if (f_open(&fil, "TEL_Q.BIN", FA_READ) != FR_OK) {
        return false;
    }

    DWORD offset = (DWORD)slot_idx * (DWORD)sizeof(telem_backfill_hdr_t);
    bool ok = false;
    if ((f_lseek(&fil, offset) == FR_OK) &&
        (f_read(&fil, out, (UINT)sizeof(*out), &br) == FR_OK) &&
        (br == (UINT)sizeof(*out))) {
        ok = true;
    }
    (void)f_close(&fil);
    return ok;
}

static bool sd_tel_write_hdr_slot(void *ctx, uint8_t slot_idx, const telem_backfill_hdr_t *hdr)
{
    (void)ctx;
    if ((hdr == NULL) || (slot_idx >= EVT_SYNC_HDR_SLOTS) ||
        (s_mount_state != SD_LOG_STATE_MOUNTED_OK)) {
        return false;
    }

    FIL fil;
    UINT bw = 0u;
    if (f_open(&fil, "TEL_Q.BIN", FA_OPEN_ALWAYS | FA_WRITE | FA_READ) != FR_OK) {
        return false;
    }

    DWORD offset = (DWORD)slot_idx * (DWORD)sizeof(telem_backfill_hdr_t);
    if ((f_lseek(&fil, offset) != FR_OK) ||
        (f_write(&fil, hdr, (UINT)sizeof(*hdr), &bw) != FR_OK) ||
        (bw != (UINT)sizeof(*hdr))) {
        (void)f_close(&fil);
        return false;
    }

    if (f_close(&fil) != FR_OK) {
        return false;
    }
    SDCard_NotifyFsWriteOk();
    return true;
}

static bool sd_tel_read_record(void *ctx, uint32_t slot_idx, telem_backfill_record_t *out)
{
    (void)ctx;
    if ((out == NULL) || (s_mount_state != SD_LOG_STATE_MOUNTED_OK)) {
        return false;
    }

    FIL fil;
    UINT br = 0u;
    if (f_open(&fil, "TEL_Q.BIN", FA_READ) != FR_OK) {
        return false;
    }

    DWORD offset = TEL_Q_DATA_OFFSET + (DWORD)(slot_idx * (uint32_t)sizeof(telem_backfill_record_t));
    bool ok = false;
    if ((f_lseek(&fil, offset) == FR_OK) &&
        (f_read(&fil, out, (UINT)sizeof(*out), &br) == FR_OK) &&
        (br == (UINT)sizeof(*out))) {
        ok = true;
    }
    (void)f_close(&fil);
    return ok;
}

static bool sd_tel_write_record(void *ctx, uint32_t slot_idx, const telem_backfill_record_t *rec)
{
    (void)ctx;
    if ((rec == NULL) || (s_mount_state != SD_LOG_STATE_MOUNTED_OK)) {
        return false;
    }

    FIL fil;
    UINT bw = 0u;
    if (f_open(&fil, "TEL_Q.BIN", FA_OPEN_ALWAYS | FA_WRITE | FA_READ) != FR_OK) {
        return false;
    }

    DWORD offset = TEL_Q_DATA_OFFSET + (DWORD)(slot_idx * (uint32_t)sizeof(telem_backfill_record_t));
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

static bool sd_tel_compact_queue(void *ctx)
{
    (void)ctx;
    if (s_mount_state != SD_LOG_STATE_MOUNTED_OK) {
        return false;
    }

    FIL fil;
    if (f_open(&fil, "TEL_Q.BIN", FA_WRITE | FA_READ) != FR_OK) {
        return false;
    }

    bool ok = false;
    if ((f_lseek(&fil, TEL_Q_DATA_OFFSET) == FR_OK) && (f_truncate(&fil) == FR_OK)) {
        ok = true;
    }
    if (f_close(&fil) != FR_OK) {
        return false;
    }
    if (ok) {
        SDCard_NotifyFsWriteOk();
    }
    return ok;
}

static const telem_backfill_storage_ops_t s_sd_tel_storage_ops = {
    .is_ready       = sd_evt_is_ready,
    .read_hdr_slot  = sd_tel_read_hdr_slot,
    .write_hdr_slot = sd_tel_write_hdr_slot,
    .read_record    = sd_tel_read_record,
    .write_record   = sd_tel_write_record,
    .compact_queue  = sd_tel_compact_queue,
    .ctx            = NULL
};

const telem_backfill_storage_ops_t *SDLogger_GetTelemBackfillStorageOps(void)
{
    return &s_sd_tel_storage_ops;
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

    Can_Slider_Snapshot_t d1_snap;
    trip_snapshot_t trip_snap;
    mppt_snapshot_t mppt_snap;
    Can_Slider_CaptureSnapshot(&d1_snap);
    TripManager_CaptureSnapshot(&trip_snap);
    MpptMaster_CaptureSnapshot(&mppt_snap);

    char pv_v_str[12], mppt_v_str[12], mppt_a_str[12];
    (void)snprintf(pv_v_str, sizeof(pv_v_str), "%u.%u",
                   (unsigned)(mppt_snap.pv_volt_dV / 10u), (unsigned)(mppt_snap.pv_volt_dV % 10u));
    (void)snprintf(mppt_v_str, sizeof(mppt_v_str), "%u.%u",
                   (unsigned)(mppt_snap.chg_volt_dV / 10u), (unsigned)(mppt_snap.chg_volt_dV % 10u));
    (void)snprintf(mppt_a_str, sizeof(mppt_a_str), "%u.%u",
                   (unsigned)(mppt_snap.chg_curr_dA / 10u), (unsigned)(mppt_snap.chg_curr_dA % 10u));

    char line[384];
    (void)snprintf(line, sizeof(line),
        "%s,%lu,%s,%s,%s,%u,%u,%u,%d,"
        "%s,%s,%u,%s,%d,%d,0x%06lX,0x%04lX,"
        "%lu,%lu,%u,%u,%s,%s,%s,%u,%u,%u,"
        "%u,%lu,%u,%u,%u,0x%04X,%lu,%lu,%lu,"
        "%u,%s,%s,%s,%lu,%d,%lu,0x%04X\r\n",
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
        IsSimConnectedServer() ? 1u : 0u,
        has_real_date ? 1u : 0u,
        (unsigned long)EventSync_GetBootSessionId(),
        (unsigned)d1_snap.thr_raw_report,
        (unsigned)d1_snap.dir_state,
        (unsigned)d1_snap.brake_state,
        (unsigned)d1_snap.quality_flags,
        (unsigned long)trip_snap.trip_id,
        (unsigned long)trip_snap.dist_m,
        (unsigned long)EventSync_GetPendingCount(),
        mppt_snap.online ? 1u : 0u,
        pv_v_str,
        mppt_v_str,
        mppt_a_str,
        (unsigned long)mppt_snap.power_W,
        (int)mppt_snap.module_temp_C,
        (unsigned long)mppt_snap.total_energy_Wh,
        (unsigned)mppt_snap.status_flags);

    return sd_append_line_to_file(filename, k_telem_csv_header, line);
}

void SDLogger_Init(void)
{
    s_mount_state      = SD_LOG_STATE_UNMOUNTED;
    s_mounted_gen      = 0u;
    s_last_telem_tick  = HAL_GetTick();
    s_mount_retry_tick = 0u;
    s_csv_write_cnt    = 0u;
    s_evt_write_cnt    = 0u;
    s_csv_evt_drop_cnt = 0u;
    s_boot_csv_logged  = 0u;
    s_csv_evt_head     = 0u;
    s_csv_evt_tail     = 0u;
}

void SDLogger_EnqueueCsvEventEx(e_event_log_t event, uint32_t event_data, uint32_t prev_data,
                                uint8_t source, uint32_t boot_id, uint32_t event_seq,
                                const realtime_t *ts, bool has_real_date)
{
    uint8_t next = (uint8_t)((s_csv_evt_head + 1u) % EVT_CSV_RING_SIZE);
    if (next == s_csv_evt_tail) {
        /* KHÔNG ghi đè im lặng sự kiện chưa kịp ghi CSV — giữ nguyên bản ghi cũ & tăng bộ đếm mất */
        if (s_csv_evt_drop_cnt < 0xFFFFu) {
            s_csv_evt_drop_cnt++;
        }
        return;
    }

    s_csv_evt_ring[s_csv_evt_head].event         = event;
    s_csv_evt_ring[s_csv_evt_head].event_data    = event_data;
    s_csv_evt_ring[s_csv_evt_head].prev_data     = prev_data;
    s_csv_evt_ring[s_csv_evt_head].source        = source;
    s_csv_evt_ring[s_csv_evt_head].boot_id       = boot_id;
    s_csv_evt_ring[s_csv_evt_head].event_seq     = event_seq;
    s_csv_evt_ring[s_csv_evt_head].uptime_s      = HAL_GetTick() / 1000u;
    s_csv_evt_ring[s_csv_evt_head].has_real_date = has_real_date ? 1u : 0u;
    if (ts != NULL) {
        s_csv_evt_ring[s_csv_evt_head].ts = *ts;
    } else {
        memset(&s_csv_evt_ring[s_csv_evt_head].ts, 0, sizeof(realtime_t));
    }
    s_csv_evt_head = next;
}

void SDLogger_EnqueueCsvEvent(e_event_log_t event, uint32_t event_data,
                              const realtime_t *ts, bool has_real_date)
{
    SDLogger_EnqueueCsvEventEx(event, event_data, 0u, (uint8_t)EVT_SRC_CAN_DIAG,
                               EventSync_GetBootSessionId(), 0u, ts, has_real_date);
}

bool SDLogger_EnqueueOfflineMqttEvent(const boat_event_log_t *ev)
{
    if (ev == NULL) {
        return false;
    }
    realtime_t ts;
    ts.sec    = ev->date_time[0];
    ts.minute = ev->date_time[1];
    ts.hour   = ev->date_time[2];
    ts.day    = ev->date_time[3];
    ts.month  = ev->date_time[4];
    ts.year   = ev->date_time[5];
    return EventSync_Enqueue((uint8_t)ev->event, ev->event_data, 0u, EVT_SRC_VCU,
                             &ts, ValidTime(&ts) != 0u, HAL_GetTick() / 1000u,
                             false, NULL);
}

void SDLogger_GetDiag(sd_logger_diag_t *out)
{
    if (out == NULL) {
        return;
    }

    uint32_t total_pending = EventSync_GetPendingCount();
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

    /* Khi đang mất kết nối 4G MQTT: lấy mẫu 1 khung 350B mỗi 30 giây vào bộ đệm TEL_Q.BIN */
    if (!IsSimConnectedServer() && TelemBackfill_ShouldSampleOffline(now)) {
        uint8_t frame350[TEL_SYNC_FRAME_SIZE];
        realtime_t rts;
        bool has_real_time = Boat_GetEffectiveTime(&rts);
        if (Boat_Frame_Ping_Complete(frame350, sizeof(frame350)) == TEL_SYNC_FRAME_SIZE) {
            (void)TelemBackfill_EnqueueFrame(frame350, TEL_SYNC_FRAME_SIZE,
                                             has_real_time, (gpsData.state == 3u), now);
        }
    }

    /* Nếu thẻ đang bận chạy lệnh test hoặc chưa cắm thẻ -> ngắt trạng thái mount an toàn */
    if (!SDCard_IsReadyForFs()) {
        if (s_mount_state == SD_LOG_STATE_MOUNTED_OK) {
            (void)f_mount(NULL, "", 0);
            EventSync_OnStorageUnmounted();
            TelemBackfill_OnStorageUnmounted();
        }
        s_mount_state = SD_LOG_STATE_UNMOUNTED;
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
            EventSync_OnStorageMounted(now);
            TelemBackfill_OnStorageMounted(now);
            if (!s_boot_csv_logged) {
                realtime_t bts;
                bool has_date = Boat_GetEffectiveTime(&bts);
                s_boot_csv_logged = 1u;
                SDLogger_EnqueueCsvEventEx(Evt_System_Boot,
                                           (uint32_t)EventSync_GetResetReason(),
                                           0u,
                                           (uint8_t)EVT_SRC_SYSTEM,
                                           EventSync_GetBootSessionId(),
                                           0u,
                                           &bts,
                                           has_date);
            }
            SDCard_NotifyFsWriteOk();
        } else {
            s_mount_state = SD_LOG_STATE_FS_ERROR;
            s_mounted_gen = cur_gen;
            EventSync_OnStorageUnmounted();
            TelemBackfill_OnStorageUnmounted();
            return;
        }
    }

    /* Ưu tiên 1: Hàng đợi sự kiện bền vững EVT_Q.BIN (commit A/B header / flush sự kiện mới / prefetch head) */
    if (EventSync_ServiceStorage(now)) {
        return; /* Mỗi nhịp vòng lặp tối đa 1 thao tác SD để không chặn CAN/Modbus/WDT */
    }

    /* Ưu tiên 2: Ghi tức thời 1 sự kiện/lỗi đang chờ trong RAM ra EVENTS.CSV (lịch sử hậu kiểm độc lập) */
    if (s_csv_evt_tail != s_csv_evt_head) {
        sd_csv_evt_item_t item = s_csv_evt_ring[s_csv_evt_tail];
        char dt_str[24];
        char line[192];
        sd_format_datetime(dt_str, sizeof(dt_str), &item.ts,
                           item.has_real_date != 0u, item.uptime_s);
        (void)snprintf(line, sizeof(line),
                       "%s,%lu,%lu,%lu,%u,%s,%u,%s,0x%08lX,%lu,0x%08lX\r\n",
                       dt_str,
                       (unsigned long)item.uptime_s,
                       (unsigned long)item.boot_id,
                       (unsigned long)item.event_seq,
                       item.has_real_date ? 1u : 0u,
                       sd_event_source_name(item.source),
                       (unsigned)item.event,
                       sd_event_name(item.event),
                       (unsigned long)item.prev_data,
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
            EventSync_OnStorageUnmounted();
            TelemBackfill_OnStorageUnmounted();
        }
        return;
    }

    /* Ưu tiên 3: Phục hồi / lưu checkpoint / lưu lịch sử chuyến đi (tối đa 1 thao tác file/nhịp) */
    s_trip_io_done = 0u;
    TripManager_ServiceStorage(now);
    if (s_trip_io_done != 0u) {
        return;
    }

    /* Ưu tiên 3.5: Hàng đợi quỹ đạo bù 30s TEL_Q.BIN (luôn đứng sau EVT_Q.BIN & EVENTS.CSV) */
    if (TelemBackfill_ServiceStorage(now)) {
        return;
    }

    /* Ưu tiên 4: Ghi định kỳ mỗi 5 giây toàn bộ thông số vận hành vào DYYMMDD.CSV */
    if ((now - s_last_telem_tick) >= SD_LOGGER_TELEMETRY_PERIOD_MS) {
        s_last_telem_tick = now;
        if (sd_write_periodic_telemetry_row()) {
            if (s_csv_write_cnt < 0xFFFFu) {
                s_csv_write_cnt++;
            }
        } else {
            s_mount_state      = SD_LOG_STATE_FS_ERROR;
            s_mount_retry_tick = now;
            EventSync_OnStorageUnmounted();
            TelemBackfill_OnStorageUnmounted();
        }
        return;
    }
}
