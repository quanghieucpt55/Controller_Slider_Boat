#include "boat_log.h"
#include "extern_rom.h"
#include "24Cxx.h"
#include "realtime.h"
#include "global.h"
#include "string.h"
#include "queue.h"
#include "stdlib.h"
#include "Can_Slider.h"
#include "jikong_can.h"
#include "VCU_State.h"
#include "main.h"
#include "modbus_slave_base.h"
#include "modbus_slave_define.h"
#include "gnss_uart_dma.h"
#include "gps_rmc.h"
#include "sd_logger.h"
#include "event_sync.h"
#include "sdcard_spi.h"
#include "sim.h"
#include "trip_manager.h"
#include "mppt_master.h"

gps_data_t gpsData = {0};
static uint8_t s_eeprom_present = 0u;
static uint8_t s_gps_rtc_synced = 0u;

#define SIZE_PACKED_EVENT_LOG (sizeof(boat_package_event_log_t)+2)
#define MAX_ADR_EVENT_LOG (SIZE_PACKED_EVENT_LOG*TOTAL_EVENT_BOAT_LOG+ADR_EXROM_EVENT_LOG)
#define ADR_EVENT_LOG_BASE ADR_EXROM_EVENT_LOG
uint32_t id_rom_event_log=0; // id lớn nhất hiện tại của ex rom
uint16_t adrCurrentRom_EventLog=ADR_EXROM_EVENT_LOG; // địa chỉ adr rom hiện tại (để ghi)
#define SIZE_QUEUE 10
Queue_t queueEventLog;
Queue_t queueRomAddress; // Queue lưu địa chỉ ROM tương ứng với mỗi item trong queueEventLog
current_event_data_t current_event_data = {0};
uint16_t countRomEventLog = 0; // Số lượng item còn lại trong ROM

static uint8_t boat_days_in_month(uint16_t year_full, uint8_t month)
{
    static const uint8_t k_days[12] = {31u, 28u, 31u, 30u, 31u, 30u, 31u, 31u, 30u, 31u, 30u, 31u};
    if ((month < 1u) || (month > 12u)) {
        return 30u;
    }
    if (month == 2u) {
        bool leap = ((year_full % 4u) == 0u) && (((year_full % 100u) != 0u) || ((year_full % 400u) == 0u));
        return leap ? 29u : 28u;
    }
    return k_days[month - 1u];
}

static bool boat_try_get_gps_vn_time(realtime_t *out)
{
    gnss_diag_info_t diag;
    GNSS_GetDiagInfo(&diag);

    if (!diag.utc_date_valid || !diag.utc_time_valid ||
        (diag.utc_year < 2024u) || (diag.utc_year > 2099u) ||
        (diag.utc_month < 1u) || (diag.utc_month > 12u) ||
        (diag.utc_day < 1u) || (diag.utc_day > 31u) ||
        (diag.utc_hour >= 24u) || (diag.utc_minute >= 60u) || (diag.utc_second >= 60u)) {
        return false;
    }

    uint16_t y = diag.utc_year;
    uint8_t  m = (uint8_t)diag.utc_month;
    uint8_t  d = (uint8_t)diag.utc_day;
    uint8_t  h = (uint8_t)(diag.utc_hour + 7u); /* Giờ Việt Nam = UTC + 7 */

    if (h >= 24u) {
        h = (uint8_t)(h - 24u);
        d++;
        if (d > boat_days_in_month(y, m)) {
            d = 1u;
            m++;
            if (m > 12u) {
                m = 1u;
                y++;
            }
        }
    }

    out->year   = (uint8_t)(y % 100u);
    out->month  = m;
    out->day    = d;
    out->hour   = h;
    out->minute = (uint8_t)diag.utc_minute;
    out->sec    = (uint8_t)diag.utc_second;
    return (ValidTime(out) != 0u);
}

bool Boat_GetEffectiveTime(realtime_t *out)
{
    if (out == NULL) {
        return false;
    }

    if (ValidTime(&currentTime)) {
        *out = currentTime;
        return true;
    }

    realtime_t gps_vn;
    if (boat_try_get_gps_vn_time(&gps_vn)) {
        currentTime = gps_vn;
        if (!s_gps_rtc_synced) {
            s_gps_rtc_synced = 1u;
            Realtime_Update(&gps_vn);
        }
        *out = gps_vn;
        return true;
    }

    uint32_t up_sec = HAL_GetTick() / 1000u;
    out->year   = 26u;
    out->month  = 1u;
    out->day    = (uint8_t)(1u + ((up_sec / 86400u) % 28u));
    out->hour   = (uint8_t)((up_sec / 3600u) % 24u);
    out->minute = (uint8_t)((up_sec / 60u) % 60u);
    out->sec    = (uint8_t)(up_sec % 60u);
    return false;
}

void BoatEventLog_Init(void)
{
    q_init(&queueEventLog,sizeof(boat_event_log_t),SIZE_QUEUE,FIFO,1);
    q_init(&queueRomAddress,sizeof(uint16_t),SIZE_QUEUE,FIFO,1);

    s_eeprom_present = EEPROM24C_Polling();
    if (!s_eeprom_present) {
        return;
    }

    // tìm địa chỉ rom hiện tại
    uint16_t currentAdr=ADR_EVENT_LOG_BASE;
    for(uint8_t i=0;i<TOTAL_EVENT_BOAT_LOG;i++)
    {
        boat_package_event_log_t item;
        if(ExRom_ReadParam_WithCRC16(currentAdr,(uint8_t *)&item,sizeof(item)))
        {
            if(item.id>id_rom_event_log)// id lớn hơn hiện tại
            {
                id_rom_event_log=item.id;
                adrCurrentRom_EventLog=currentAdr;
            }
        }
        currentAdr+=SIZE_PACKED_EVENT_LOG;// cộng 2 do cuối mỗi dữ liệu có thêm byte cs
    }
}

uint32_t BoatEventLog_GetCurrentPos(void)
{
    return (adrCurrentRom_EventLog-ADR_EVENT_LOG_BASE)/SIZE_PACKED_EVENT_LOG;
}

bool BoatEventLog_PushFromOffline(const boat_event_log_t *ev)
{
    if ((ev == NULL) || q_isFull(&queueEventLog)) {
        return false;
    }
    boat_event_log_t copy = *ev;
    return (q_push(&queueEventLog, &copy) != 0u);
}

static event_sync_source_t boat_event_source(e_event_log_t ev)
{
    switch (ev) {
    case Error_BMS:           return EVT_SRC_BMS;
    case Error_MPPT:          return EVT_SRC_MPPT;
    case Error_Driver:
    case ChDirection_Motor:
    case Sudden_Acceleration: return EVT_SRC_DRIVER;
    case ChStatus_GPS:        return EVT_SRC_GPS;
    case Pow_Status_Driver:
    case Motor_Status:
    case ChState_VCU:         return EVT_SRC_VCU;
    case Evt_System_Boot:
    case Evt_Queue_Full:      return EVT_SRC_SYSTEM;
    case Evt_Net_LinkChg:     return EVT_SRC_NET;
    default:                  return EVT_SRC_CAN_DIAG;
    }
}

static bool boat_event_is_critical(e_event_log_t ev, uint32_t val)
{
    if ((ev == Error_BMS) || (ev == Error_Driver) || (ev == Error_MPPT)) {
        return (val != 0u);
    }
    return (ev == Pow_Status_Driver) || (ev == ChState_VCU);
}

void BoatEventLog_WriteEx(e_event_log_t event, uint32_t event_data, uint32_t prev_data)
{
    realtime_t ts;
    bool has_real_date = Boat_GetEffectiveTime(&ts);
    uint32_t uptime_s  = HAL_GetTick() / 1000u;
    event_sync_source_t src = boat_event_source(event);
    bool critical = boat_event_is_critical(event, event_data);

    id_rom_event_log++;
    boat_package_event_log_t item;
    item.id = id_rom_event_log;
    memcpy(item.log.date_time, &ts, 6u);
    item.log.event      = event;
    item.log.event_data = event_data;

    /* 1. Đưa vào hàng đợi đồng bộ bền vững Đợt 3 (SD EVT_Q.BIN A/B + CRC32, Peek/Commit theo PUBACK).
     *    KHÔNG bypass thẳng sang RAM dễ mất khi đang online — luôn lưu bền vững trước khi gửi khi có SD! */
    event_sync_record_t sync_rec;
    memset(&sync_rec, 0, sizeof(sync_rec));
    bool queued_ok = EventSync_Enqueue((uint8_t)event, event_data, prev_data, src,
                                       &ts, has_real_date, uptime_s, critical, &sync_rec);

    /* 2. Luôn ghi dòng sự kiện đầy đủ (kèm BootID, EventSeq, TimeQ, Source, Prev) vào EVENTS.CSV độc lập */
    SDLogger_EnqueueCsvEventEx(event, event_data, prev_data, (uint8_t)src,
                               sync_rec.boot_session_id, sync_rec.event_seq,
                               &ts, has_real_date);

    /* Nếu hàng đợi đầy (không ghi đè im lặng), ghi cảnh báo rõ vào EVENTS.CSV để hậu kiểm */
    if (!queued_ok) {
        SDLogger_EnqueueCsvEventEx(Evt_Queue_Full, EventSync_GetPendingCount(), (uint32_t)event,
                                   (uint8_t)EVT_SRC_SYSTEM, EventSync_GetBootSessionId(), 0u,
                                   &ts, has_real_date);
    }

    /* 3. Dự phòng EEPROM khi không cắm thẻ SD */
    if (!SDCard_IsReadyForFs() && !SDCard_IsBusy() && s_eeprom_present) {
        adrCurrentRom_EventLog += SIZE_PACKED_EVENT_LOG;
        if (adrCurrentRom_EventLog >= MAX_ADR_EVENT_LOG) {
            adrCurrentRom_EventLog = ADR_EVENT_LOG_BASE;
        }
        ExRom_SaveParam_WithCRC16(adrCurrentRom_EventLog, (uint8_t *)&item, sizeof(item));
    }
}

void BoatEventLog_Write(e_event_log_t event,uint32_t event_data)
{
    BoatEventLog_WriteEx(event, event_data, 0u);
}

static void boat_fill_trip_clock(trip_clock_t *clk)
{
    realtime_t ts;
    bool synced = Boat_GetEffectiveTime(&ts);
    clk->dt[0]       = ts.year;
    clk->dt[1]       = ts.month;
    clk->dt[2]       = ts.day;
    clk->dt[3]       = ts.hour;
    clk->dt[4]       = ts.minute;
    clk->dt[5]       = ts.sec;
    clk->time_synced = synced ? 1u : 0u;
    clk->uptime_s    = HAL_GetTick() / 1000u;
}

void BoatGPS_Task(void)
{
    gnss_diag_info_t diag;
    GNSS_GetDiagInfo(&diag);

    gpsData.state = diag.legacy_state;
    if (diag.status == (uint16_t)GPS_STATUS_FIXED) {
        gpsData.latitude  = diag.lat_deg_1e7;
        gpsData.longitude = diag.lon_deg_1e7;
        gpsData.sog       = diag.speed_kmh_x100;
        gpsData.cog       = diag.course_deg_x100;
    } else {
        /* Mất định vị hoặc quá 5s mất truyền thông: xóa ngay tọa độ và vận tốc cũ */
        gpsData.latitude  = 0;
        gpsData.longitude = 0;
        gpsData.sog       = 0u;
        gpsData.cog       = 0u;
    }

    /* Rút trực tiếp từng mẫu $GPRMC/$GNRMC mới vào TripManager (chỉ 1 nơi rút hàng đợi) */
    gps_rmc_sample_t rmc_smp;
    while (gps_rmc_pop_sample(&rmc_smp)) {
        trip_clock_t clk;
        boat_fill_trip_clock(&clk);
        TripManager_OnGpsSample(&rmc_smp, &clk);
    }

    gps_rmc_clear_new();
}

void BoatTrip_MainTask(void)
{
    static uint8_t  s_boot_init = 0u;
    static uint32_t s_boot_tick = 0u;
    const uint32_t now = HAL_GetTick();

    if (!s_boot_init) {
        s_boot_init = 1u;
        s_boot_tick = now;
    }

    trip_ign_state_t ign = TRIP_IGN_UNINIT;
    /* Chờ 30 ms sau boot để bộ chống dội khóa 20 ms của VCU_StateTask ổn định */
    if ((now - s_boot_tick) >= 30u) {
#ifdef VCU_MULTI_LEVEL_IGNITION
        switch (vcu_ctx.inputs.ignition_level) {
        case IGNITION_LEVEL_0:       ign = TRIP_IGN_OFF;     break;
        case IGNITION_LEVEL_1:       ign = TRIP_IGN_ON_L1;   break;
        case IGNITION_LEVEL_2:       ign = TRIP_IGN_ON_L2;   break;
        case IGNITION_LEVEL_INVALID:
        default:                     ign = TRIP_IGN_INVALID; break;
        }
#else
        ign = vcu_ctx.inputs.KSI ? TRIP_IGN_ON_L2 : TRIP_IGN_OFF;
#endif
    }

    trip_clock_t clk;
    boat_fill_trip_clock(&clk);
    TripManager_Task(now, ign, &clk);
}

// kiểm tra dữ liệu bộ nhớ queue (ưu tiên hàng đợi bền vững Đợt 3 EventSync)
uint8_t IsHaveMsgQueueBoatEventLog(void)
{
    return (EventSync_HasPendingToSend() || (q_getCount(&queueEventLog) > 0u)) ? true : false;
}

// kiểm tra xem ROM còn item nào không
uint8_t IsHaveMsgInRomBoatEventLog(void)
{
    return countRomEventLog > 0 ? true : false;
}

// Hàm xóa item trong ROM (chỉ cần ghi id = 0x00000000 để đánh dấu đã xóa)
static void BoatEventLog_DeleteFromRom(uint16_t adr)
{
    // Kiểm tra xem item này có hợp lệ không trước khi xóa
    boat_package_event_log_t item;
    uint8_t had_valid_item = 0;
    if(ExRom_ReadParam_WithCRC16(adr, (uint8_t *)&item, sizeof(item)))
    {
        if(item.id > 0)
        {
            had_valid_item = 1; // Item này hợp lệ
        }
    }
    // Chỉ cần ghi id = 0x00000000 (4 byte đầu) để đánh dấu đã xóa
    // id hợp lệ phải > 0
    uint32_t deleted_id = 0x00000000;
    uint32_t error = 0;
    EEPRom24C_WriteBytes(adr, (uint8_t *)&deleted_id, sizeof(uint32_t), &error);
    // Giảm count nếu đã xóa item hợp lệ
    if(had_valid_item && countRomEventLog > 0)
    {
        countRomEventLog--;
    }
}

// đọc dữ liệu từ queue và xóa khỏi ROM sau khi lấy ra từ queue thành công
uint8_t BoatEventLog_Dequeue(uint8_t * buf)
{
    // check queue not empty
    if(q_getCount(&queueEventLog)>0)
    {
        q_pop(&queueEventLog,buf);
        if(q_getCount(&queueRomAddress)>0)
        {
            uint16_t adr = 0;
            q_pop(&queueRomAddress,&adr);
            BoatEventLog_DeleteFromRom(adr);
        }
        return sizeof(boat_event_log_t);
    }
    return 0;
}

// Load dữ liệu từ ROM vào queue khi queue rỗng
void BoatEventLog_LoadFromRomToQueue(void)
{
    // Scan toàn bộ ROM để tìm các item còn lại (chưa bị xóa)
    uint16_t currentAdr = ADR_EVENT_LOG_BASE;
    uint16_t loaded_count = 0; // Đếm số item đã load vào queue
    for(uint8_t i = 0; i < TOTAL_EVENT_BOAT_LOG && !q_isFull(&queueEventLog); i++)
    {
        boat_package_event_log_t item;
        if(ExRom_ReadParam_WithCRC16(currentAdr, (uint8_t *)&item, sizeof(item)))
        {
            // Item hợp lệ phải có id > 0 (id = 0 là đánh dấu đã xóa)
            if(item.id > 0)
            {
                // Tìm thấy item hợp lệ, load vào queue và lưu địa chỉ ROM
                if(q_push(&queueEventLog, &item.log))
                {
                    // Lưu địa chỉ ROM tương ứng vào queue song song
                    q_push(&queueRomAddress, &currentAdr);
                    loaded_count++;
                }
                else
                {
                    // Queue đã đầy, dừng lại
                    break;
                }
            }
        }
        currentAdr += SIZE_PACKED_EVENT_LOG;
    }
    // Giảm count sau khi load vào queue
    if(loaded_count > 0 && countRomEventLog >= loaded_count)
    {
        countRomEventLog -= loaded_count;
    }
    else if(loaded_count > 0)
    {
        // Trường hợp count không khớp, reset về 0
        countRomEventLog = 0;
    }
}


cystatus BoatEventLog_ReadPacket(boat_package_event_log_t * buf,uint8_t pos)
{
    uint16_t adr_start=pos*SIZE_PACKED_EVENT_LOG+ADR_EVENT_LOG_BASE;
    if(ExRom_ReadParam_WithCRC16(adr_start,(uint8_t *)buf,sizeof(boat_package_event_log_t)))
    {
        return CYRET_SUCCESS;
    }
    return CYRET_EMPTY;
}


void BoatEventLog_Read(uint8_t * buf,uint32_t buf_size,
                        uint8_t pack_start,uint8_t pack_end)
{
    uint8_t totalEvent=0;
    uint8_t * ptr_start=buf+1;// byte đầu dùng lưu tổng số sự kiện
    uint8_t * ptr_end=buf+buf_size;
    uint8_t noOfPacked=pack_end-pack_start;
    uint16_t adr_start=pack_start*SIZE_PACKED_EVENT_LOG+ADR_EVENT_LOG_BASE;
    for(uint8_t i=0;i<noOfPacked;i++)
    {
        boat_package_event_log_t item;
        if(ExRom_ReadParam_WithCRC16(adr_start,(uint8_t *)&item,sizeof(item)))
        {
            WriteBuffer(&ptr_start,item.log.date_time,sizeof(item.log.date_time),ptr_end);
            WriteChar_Buffer(&ptr_start,item.log.event,ptr_end);
            WriteInt32_Buffer(&ptr_start,item.log.event_data,ptr_end);
            totalEvent++;
        }
        adr_start+=SIZE_PACKED_EVENT_LOG;
    }
    buf[0]=totalEvent;
}

/* ĐỢT 1: chạy tác vụ chẩn đoán CAN Slider (chỉ quan sát) và đẩy sự kiện sang EVENTS.CSV.
 * KHÔNG gọi BoatEventLog_Write => không ghi EEPROM, không đổi khung MQTT 8 byte. */
#define DOT1_CSV_DRAIN_PER_CALL 4u
static uint32_t s_dot1_evt_cursor = 0u;

static bool dot1_map_csv_event(const Can_Slider_DiagEvent_t *e, e_event_log_t *code, uint32_t *value)
{
    switch ((Can_Slider_EvtType_t)e->type) {
    case SLIDER_EVT_CH180_LOST:      *code = Evt_Can180_Lost;      *value = e->new_val; return true;
    case SLIDER_EVT_CH180_RECOVERED: *code = Evt_Can180_Recovered; *value = e->new_val; return true;
    case SLIDER_EVT_CH280_LOST:      *code = Evt_Can280_Lost;      *value = e->new_val; return true;
    case SLIDER_EVT_CH280_RECOVERED: *code = Evt_Can280_Recovered; *value = e->new_val; return true;
    case SLIDER_EVT_DRV_DIR_CONFLICT:   *code = Evt_Driver_DirConflict; *value = e->new_val; return true;
    case SLIDER_EVT_DRV_DIR_DOMAIN_ERR: *code = Evt_Driver_DirInvalid;  *value = e->new_val; return true;
    case SLIDER_EVT_DRV_BRAKE_CHG:      *code = Evt_Driver_BrakeFb;     *value = e->new_val; return true;
    case SLIDER_EVT_DRV_DIR_CHG:        *code = ChDirection_Motor;      *value = e->new_val; return true;
    case SLIDER_EVT_DRV_RAW_ERR_CHG:
        *code = (Can_Slider_IsKnownErrorCode((uint8_t)e->new_val) || (e->new_val == 0u))
                ? Evt_Driver_RawErrChg : Evt_Driver_RawErrUnknown;
        *value = e->new_val;
        return true;
    case SLIDER_EVT_VCU_RELAY_CMD:   *code = Evt_Vcu_RelayCmd;     *value = e->new_val; return true;
    default:
        return false; /* VCU_STATE_CHG đã có ChState_VCU */
    }
}

static void Dot1_CanSliderObserveTask(void)
{
    Can_Slider_VcuObsInput_t obs;
    realtime_t ts;
    VCU_FillObsInput(&obs);
    obs.time_synced = Boat_GetEffectiveTime(&ts);
    memcpy(obs.date_time, &ts, sizeof(obs.date_time));
    Can_Slider_DiagnosticTask(&obs);

    const uint32_t last = Can_Slider_EvtLog_GetLastSeq();
    if ((last - s_dot1_evt_cursor) > CAN_SLIDER_EVT_LOG_CAPACITY) {
        s_dot1_evt_cursor = last - CAN_SLIDER_EVT_LOG_CAPACITY; /* đã bị ghi đè trong RAM */
    }
    uint8_t budget = DOT1_CSV_DRAIN_PER_CALL;
    while ((s_dot1_evt_cursor < last) && (budget > 0u) && SDCard_IsReadyForFs()) {
        Can_Slider_DiagEvent_t e;
        e_event_log_t code;
        uint32_t value;
        s_dot1_evt_cursor++;
        budget--;
        if (Can_Slider_EvtLog_Get(s_dot1_evt_cursor, &e) && dot1_map_csv_event(&e, &code, &value)) {
            realtime_t ets;
            memcpy(&ets, e.date_time, sizeof(ets));
            SDLogger_EnqueueCsvEvent(code, value, &ets, e.time_quality != 0u);
        }
    }
}

void BoatEventUpdate(void) 
{
    Dot1_CanSliderObserveTask();

    if (current_event_data.pow_status != vcu_ctx.outputs.contactor_on) {
        uint32_t prev = current_event_data.pow_status;
        current_event_data.pow_status = vcu_ctx.outputs.contactor_on;
        BoatEventLog_WriteEx(Pow_Status_Driver, current_event_data.pow_status, prev);
        inputReg[ADR_INPUT_EVENT_POWER_STATUS] = current_event_data.pow_status;
    }
    if (current_event_data.err_bms != bms.bmsErrInfo.raw) {
        uint32_t prev = current_event_data.err_bms;
        current_event_data.err_bms = bms.bmsErrInfo.raw;
        BoatEventLog_WriteEx(Error_BMS, current_event_data.err_bms, prev);
    }
    if (current_event_data.err_driver != can_slider.effective_error_code) {
        uint32_t prev = current_event_data.err_driver;
        current_event_data.err_driver = can_slider.effective_error_code;
        BoatEventLog_WriteEx(Error_Driver, current_event_data.err_driver, prev);
    }
    if (current_event_data.motor_direc != can_slider.motor_direc) {
        uint32_t prev = current_event_data.motor_direc;
        current_event_data.motor_direc = can_slider.motor_direc;
        BoatEventLog_WriteEx(ChDirection_Motor, current_event_data.motor_direc, prev);
        inputReg[ADR_INPUT_EVENT_GEAR_STATUS] = current_event_data.motor_direc;
    } 
    if (can_slider.rpm_accel > 500 && current_event_data.rpm_accel != can_slider.rpm_accel) {
        uint32_t prev = current_event_data.rpm_accel;
        current_event_data.rpm_accel = can_slider.rpm_accel;
        BoatEventLog_WriteEx(Sudden_Acceleration, current_event_data.rpm_accel, prev);
        inputReg[ADR_INPUT_EVENT_SUDDEN_ACCELERATION] = current_event_data.rpm_accel;
    }
    if (current_event_data.motor_status != vcu_ctx.outputs.disable_motor) {
        uint32_t prev = !current_event_data.motor_status;
        current_event_data.motor_status = vcu_ctx.outputs.disable_motor;
        BoatEventLog_WriteEx(Motor_Status, !current_event_data.motor_status, prev);
        inputReg[ADR_INPUT_EVENT_MOTOR_STATUS] = !current_event_data.motor_status;
    }
    if (current_event_data.gps_status != gpsData.state) {
        uint32_t prev = current_event_data.gps_status;
        current_event_data.gps_status = gpsData.state;
        BoatEventLog_WriteEx(ChStatus_GPS, current_event_data.gps_status, prev);
        inputReg[ADR_INPUT_EVENT_GPS_STATUS] = current_event_data.gps_status;
    }
    const uint32_t vcu_state_u32 = (uint32_t)VCU_StateGet();
    if (current_event_data.vcu_state != vcu_state_u32) {
        uint32_t prev = current_event_data.vcu_state;
        current_event_data.vcu_state = vcu_state_u32;
        BoatEventLog_WriteEx(ChState_VCU, current_event_data.vcu_state, prev);
        inputReg[ADR_INPUT_EVENT_VCU_STATUS] = current_event_data.vcu_state;
    }

    /* Theo dõi lỗi bảo vệ & đứt/hồi phục truyền thông RS485 MPPT (Header A2/B2):
     * bit 0..5 = cờ lỗi phần cứng MPPT (MPPT_ALARM_FAULT_MASK), bit 6 (0x40) = mất kết nối sau khi đã online */
    {
        mppt_snapshot_t mppt_ev;
        MpptMaster_CaptureSnapshot(&mppt_ev);
        uint32_t mppt_err = (uint32_t)mppt_ev.fault_flags;
        if (mppt_ev.ever_seen && !mppt_ev.online) {
            mppt_err |= 0x0040UL;
        }
        if (current_event_data.err_mppt != mppt_err) {
            uint32_t prev = current_event_data.err_mppt;
            current_event_data.err_mppt = mppt_err;
            BoatEventLog_WriteEx(Error_MPPT, mppt_err, prev);
        }
    }
}

