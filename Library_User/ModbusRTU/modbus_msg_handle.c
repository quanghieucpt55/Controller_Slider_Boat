#include <stdint.h>
#include <string.h>
#include "modbus_slave_base.h"
#include "modbus_slave_define.h"
#include "sim.h"
#include "Can_Slider.h"
#include "driver_fault_config.h"
#include "jikong_can.h"
#include "VCU_State.h"
#include "boat_log.h"
#include "imd.h"
#include "network.h"
#include "gnss_uart_dma.h"
#include "sdcard_spi.h"
#include "sd_logger.h"
#include "event_sync.h"
#include "trip_manager.h"
#include "mppt_master.h"

static inline uint16_t u16_clamp_u32(uint32_t v)
{
    return (v > 0xFFFFu) ? 0xFFFFu : (uint16_t)v;
}

static inline uint16_t u16_from_float_scale(float v, float scale)
{
    float x = v * scale;
    if (x < 0.0f) x = 0.0f;
    if (x > 65535.0f) x = 65535.0f;
    return (uint16_t)(x + 0.5f);
}

static inline uint16_t u16_from_s16(int16_t v)
{
    return (uint16_t)v;
}

static inline uint16_t u16_from_float_s16_scale(float v, float scale)
{
    float x = v * scale;
    if (x > 32767.0f) x = 32767.0f;
    if (x < -32768.0f) x = -32768.0f;
    return u16_from_s16((int16_t)(x + (x >= 0 ? 0.5f : -0.5f)));
}

static driver_fault_thresholds_t s_driver_thr_pending;
static uint16_t s_driver_thr_status = DRIVER_THR_STATUS_OK;
static uint32_t s_driver_thr_status_tick = 0u;
static uint8_t s_driver_thr_pending_init = 0;
static void Modbus_InitDriverThresholdPending(void)
{
    if (s_driver_thr_pending_init) {
        return;
    }

    s_driver_thr_pending = *DriverFaultConfig_Get();
    s_driver_thr_pending_init = 1;
}

static void Modbus_MapHoldingRegs(void)
{
    Modbus_InitDriverThresholdPending();

    holdingReg[ADR_HOLD_DRIVER_TEMP_HIGH_C] = s_driver_thr_pending.controller_temp_high_C;
    holdingReg[ADR_HOLD_MOTOR_TEMP_HIGH_C] = s_driver_thr_pending.motor_temp_high_C;
    holdingReg[ADR_HOLD_DRIVER_UNDER_VOLT_V] = s_driver_thr_pending.under_voltage_V;
    holdingReg[ADR_HOLD_DRIVER_OVER_VOLT_V] = s_driver_thr_pending.over_voltage_V;
    holdingReg[ADR_HOLD_DRIVER_ALM_TEMP_HIGH_C] = s_driver_thr_pending.controller_temp_warn_C;
    holdingReg[ADR_HOLD_DRIVER_ALM_MOTOR_TEMP_C] = s_driver_thr_pending.motor_temp_warn_C;
    holdingReg[ADR_HOLD_DRIVER_ALM_UNDER_VOLT_V] = s_driver_thr_pending.under_voltage_warn_V;
    holdingReg[ADR_HOLD_DRIVER_ALM_OVER_VOLT_V] = s_driver_thr_pending.over_voltage_warn_V;
    holdingReg[ADR_HOLD_DRIVER_THR_SAVE] = 0;
    holdingReg[ADR_HOLD_IMD_MODE_CMD] = IMD_GetModeActive();
    holdingReg[ADR_HOLD_IMD_VPACK_DV] = IMD_GetVpackCmd();
}

static void Modbus_RefreshDriverThresholdStatus(void)
{
    if (((s_driver_thr_status == DRIVER_THR_STATUS_SAVE_OK) ||
         (s_driver_thr_status == DRIVER_THR_STATUS_SAVE_FAILED)) &&
        ((HAL_GetTick() - s_driver_thr_status_tick) >= 10000u)) {
        s_driver_thr_status = DRIVER_THR_STATUS_OK;
        s_driver_thr_status_tick = 0u;
    }

    inputReg[ADR_INPUT_DRIVER_THR_STATUS] = s_driver_thr_status;
}

static void Modbus_HandleDriverThresholdHoldingWrite(uint16_t start, uint16_t qty)
{
    uint8_t save_requested = 0;
    uint16_t status_code = DRIVER_THR_STATUS_OK;
    uint8_t touched_driver_thr = 0;

    Modbus_InitDriverThresholdPending();

    for (uint16_t i = 0; i < qty; i++) {
        const uint16_t adr = (uint16_t)(start + i);

        switch (adr) {
        case ADR_HOLD_DRIVER_TEMP_HIGH_C:
            s_driver_thr_pending.controller_temp_high_C = holdingReg[adr];
            touched_driver_thr = 1u;
            break;
        case ADR_HOLD_MOTOR_TEMP_HIGH_C:
            s_driver_thr_pending.motor_temp_high_C = holdingReg[adr];
            touched_driver_thr = 1u;
            break;
        case ADR_HOLD_DRIVER_UNDER_VOLT_V:
            s_driver_thr_pending.under_voltage_V = holdingReg[adr];
            touched_driver_thr = 1u;
            break;
        case ADR_HOLD_DRIVER_OVER_VOLT_V:
            s_driver_thr_pending.over_voltage_V = holdingReg[adr];
            touched_driver_thr = 1u;
            break;
        case ADR_HOLD_DRIVER_ALM_TEMP_HIGH_C:
            s_driver_thr_pending.controller_temp_warn_C = holdingReg[adr];
            touched_driver_thr = 1u;
            break;
        case ADR_HOLD_DRIVER_ALM_MOTOR_TEMP_C:
            s_driver_thr_pending.motor_temp_warn_C = holdingReg[adr];
            touched_driver_thr = 1u;
            break;
        case ADR_HOLD_DRIVER_ALM_UNDER_VOLT_V:
            s_driver_thr_pending.under_voltage_warn_V = holdingReg[adr];
            touched_driver_thr = 1u;
            break;
        case ADR_HOLD_DRIVER_ALM_OVER_VOLT_V:
            s_driver_thr_pending.over_voltage_warn_V = holdingReg[adr];
            touched_driver_thr = 1u;
            break;
        case ADR_HOLD_DRIVER_THR_SAVE:
            save_requested = (holdingReg[adr] != 0u) ? 1u : 0u;
            touched_driver_thr = 1u;
            break;
        case ADR_HOLD_IMD_MODE_CMD:
            IMD_SetModeCmd(holdingReg[adr]);
            break;
        case ADR_HOLD_IMD_EN_ACTIVE_HIGH:
            IMD_SetEnActiveHigh(holdingReg[adr]);
            break;
        case ADR_HOLD_IMD_VPACK_DV:
            IMD_SetVpackCmd(holdingReg[adr]);
            break;
        default:
            break;
        }
    }

    if (!touched_driver_thr) {
        return;
    }

    if (!DriverFaultConfig_Validate(&s_driver_thr_pending, &status_code)) {
        s_driver_thr_status = status_code;
        s_driver_thr_status_tick = 0u;
        holdingReg[ADR_HOLD_DRIVER_THR_SAVE] = 0;
        return;
    }

    s_driver_thr_status = DRIVER_THR_STATUS_OK;
    s_driver_thr_status_tick = 0u;

    if (save_requested) {
        if (!DriverFaultConfig_Set(&s_driver_thr_pending)) {
            s_driver_thr_status = DRIVER_THR_STATUS_INVALID_RANGE;
            s_driver_thr_status_tick = 0u;
        } else if (DriverFaultConfig_Save()) {
            s_driver_thr_status = DRIVER_THR_STATUS_SAVE_OK;
            s_driver_thr_status_tick = HAL_GetTick();
        } else {
            s_driver_thr_status = DRIVER_THR_STATUS_SAVE_FAILED;
            s_driver_thr_status_tick = HAL_GetTick();
        }
        holdingReg[ADR_HOLD_DRIVER_THR_SAVE] = 0;
    }
}

/* ĐỢT 1: ánh xạ bản chụp -> FC04 160..183 (chỉ đọc). 0xFFFF = mất / không xác định. */
static uint16_t d1_sat32(uint32_t v)
{
    return (v > 0xFFFFu) ? 0xFFFFu : (uint16_t)v;
}

static void Modbus_MapDot1Regs(const Can_Slider_Snapshot_t *s)
{
    const bool fresh180 = (s->quality_flags & SLIDER_QF_CH180_FRESH) != 0u;

    inputReg[ADR_INPUT_D1_SNAP_SEQ_HI]     = (uint16_t)(s->snapshot_seq >> 16);
    inputReg[ADR_INPUT_D1_SNAP_SEQ_LO]     = (uint16_t)(s->snapshot_seq & 0xFFFFu);
    inputReg[ADR_INPUT_D1_CH180_STATE]     = s->ch180_state;
    inputReg[ADR_INPUT_D1_CH180_AGE_MS]    = s->age_180_ms;
    inputReg[ADR_INPUT_D1_CH280_STATE]     = s->ch280_state;
    inputReg[ADR_INPUT_D1_CH280_AGE_MS]    = s->age_280_ms;
    inputReg[ADR_INPUT_D1_QUALITY_FLAGS]   = s->quality_flags;
    inputReg[ADR_INPUT_D1_THR_RAW]         = s->thr_raw_report;
    inputReg[ADR_INPUT_D1_THR_LAST_GOOD]   = s->thr_last_good;
    inputReg[ADR_INPUT_D1_DIR_STATE]       = s->dir_state;
    inputReg[ADR_INPUT_D1_RAW_FWD_REV]     = fresh180
                                             ? (uint16_t)(((uint16_t)s->raw_forward << 8) | s->raw_reverse)
                                             : 0xFFFFu;
    inputReg[ADR_INPUT_D1_BRAKE_FB_STATE]  = s->brake_state;
    inputReg[ADR_INPUT_D1_VCU_CMD_STATUS]  = s->vcu_cmd_status_word;
    inputReg[ADR_INPUT_D1_DRV_RAW_ERR]     = fresh180 ? (uint16_t)s->raw_err_code : 0xFFFFu;
    inputReg[ADR_INPUT_D1_DRV_ERR_CLASS]   = s->drv_err_class;
    inputReg[ADR_INPUT_D1_PAIR_SKEW_MS]    = s->pair_skew_ms;
    inputReg[ADR_INPUT_D1_CH180_VALID_CNT] = d1_sat32(s->ch180_valid_cnt);
    inputReg[ADR_INPUT_D1_CH280_VALID_CNT] = d1_sat32(s->ch280_valid_cnt);
    inputReg[ADR_INPUT_D1_RX_REJECT_CNT]   = d1_sat32(s->rx_rejected_total);
    inputReg[ADR_INPUT_D1_CONTENT_ERR_CNT] = d1_sat32(s->content_err_total);
    inputReg[ADR_INPUT_D1_CH180_PERIOD_MS] = d1_sat32(s->ch180_period_ms);
    inputReg[ADR_INPUT_D1_CH280_PERIOD_MS] = d1_sat32(s->ch280_period_ms);
    inputReg[ADR_INPUT_D1_EVT_SEQ_LO]      = (uint16_t)(s->evt_seq & 0xFFFFu);
    inputReg[ADR_INPUT_D1_TRACE_COUNT]     = (uint16_t)((s->trace_count & 0x7FFFu) |
                                                       (s->trace_frozen ? 0x8000u : 0u));
}

static void Modbus_MapTripRegs(const trip_snapshot_t *t)
{
    inputReg[ADR_INPUT_TRIP_SNAP_SEQ_HI]     = (uint16_t)(t->snapshot_seq >> 16);
    inputReg[ADR_INPUT_TRIP_SNAP_SEQ_LO]     = (uint16_t)(t->snapshot_seq & 0xFFFFu);
    inputReg[ADR_INPUT_TRIP_ID_HI]           = (uint16_t)(t->trip_id >> 16);
    inputReg[ADR_INPUT_TRIP_ID_LO]           = (uint16_t)(t->trip_id & 0xFFFFu);
    inputReg[ADR_INPUT_TRIP_STATE]           = t->trip_state;
    inputReg[ADR_INPUT_TRIP_MOTION_STATE]    = t->motion_state;
    inputReg[ADR_INPUT_TRIP_GPS_QUALITY]     = t->gps_quality;
    inputReg[ADR_INPUT_TRIP_FLAGS]           = t->flags;
    inputReg[ADR_INPUT_TRIP_DIST_M_HI]       = (uint16_t)(t->dist_m >> 16);
    inputReg[ADR_INPUT_TRIP_DIST_M_LO]       = (uint16_t)(t->dist_m & 0xFFFFu);
    inputReg[ADR_INPUT_TRIP_DIST_START_M_HI] = (uint16_t)(t->dist_from_start_m >> 16);
    inputReg[ADR_INPUT_TRIP_DIST_START_M_LO] = (uint16_t)(t->dist_from_start_m & 0xFFFFu);
    inputReg[ADR_INPUT_TRIP_DURATION_S_HI]   = (uint16_t)(t->duration_s >> 16);
    inputReg[ADR_INPUT_TRIP_DURATION_S_LO]   = (uint16_t)(t->duration_s & 0xFFFFu);
    inputReg[ADR_INPUT_TRIP_MOVING_S_HI]     = (uint16_t)(t->moving_s >> 16);
    inputReg[ADR_INPUT_TRIP_MOVING_S_LO]     = (uint16_t)(t->moving_s & 0xFFFFu);
    inputReg[ADR_INPUT_TRIP_START_LAT_HI]    = (uint16_t)((uint32_t)t->start_lat_1e7 >> 16);
    inputReg[ADR_INPUT_TRIP_START_LAT_LO]    = (uint16_t)((uint32_t)t->start_lat_1e7 & 0xFFFFu);
    inputReg[ADR_INPUT_TRIP_START_LON_HI]    = (uint16_t)((uint32_t)t->start_lon_1e7 >> 16);
    inputReg[ADR_INPUT_TRIP_START_LON_LO]    = (uint16_t)((uint32_t)t->start_lon_1e7 & 0xFFFFu);
    inputReg[ADR_INPUT_TRIP_SOG_FILT]        = t->sog_filt_kmh_x100;
    inputReg[ADR_INPUT_TRIP_LAST_ID_HI]      = (uint16_t)(t->last_trip_id >> 16);
    inputReg[ADR_INPUT_TRIP_LAST_ID_LO]      = (uint16_t)(t->last_trip_id & 0xFFFFu);
    inputReg[ADR_INPUT_TRIP_LAST_DIST_M_HI]  = (uint16_t)(t->last_dist_m >> 16);
    inputReg[ADR_INPUT_TRIP_LAST_DIST_M_LO]  = (uint16_t)(t->last_dist_m & 0xFFFFu);
    inputReg[ADR_INPUT_TRIP_LAST_DUR_S_HI]   = (uint16_t)(t->last_duration_s >> 16);
    inputReg[ADR_INPUT_TRIP_LAST_DUR_S_LO]   = (uint16_t)(t->last_duration_s & 0xFFFFu);
    inputReg[ADR_INPUT_TRIP_LAST_END_REASON] = t->last_end_reason;
}

static void Modbus_MapDot3Regs(const event_sync_snapshot_t *d3, uint16_t csv_evt_cnt)
{
    inputReg[ADR_INPUT_D3_BOOT_ID_LO]    = (uint16_t)(d3->boot_session_id & 0xFFFFu);
    inputReg[ADR_INPUT_D3_RESET_REASON]  = d3->reset_reason;
    inputReg[ADR_INPUT_D3_SYNC_STATE]    = d3->sync_state;
    inputReg[ADR_INPUT_D3_FLAGS]         = d3->flags;
    inputReg[ADR_INPUT_D3_EVT_GENERATED] = d1_sat32(d3->events_generated);
    inputReg[ADR_INPUT_D3_EVT_PERSISTED] = d1_sat32(d3->events_persisted);
    inputReg[ADR_INPUT_D3_EVT_ACKED]     = d1_sat32(d3->events_acked);
    inputReg[ADR_INPUT_D3_EVT_PENDING]   = d1_sat32(d3->events_pending);
    inputReg[ADR_INPUT_D3_EVT_DROPPED]   = d1_sat32(d3->events_dropped);
    inputReg[ADR_INPUT_D3_RETRY_CNT]     = d1_sat32(d3->retry_cnt);
    inputReg[ADR_INPUT_D3_BAD_ACK_CNT]   = d1_sat32(d3->bad_ack_cnt);
    inputReg[ADR_INPUT_D3_SD_ERR_CNT]    = d1_sat32(d3->sd_err_cnt);
    inputReg[ADR_INPUT_D3_CSV_EVT_CNT]   = csv_evt_cnt;
    inputReg[ADR_INPUT_D3_TEL_PENDING]   = d1_sat32(d3->tel_pending);
    inputReg[ADR_INPUT_D3_TEL_ACKED]     = d1_sat32(d3->tel_acked);
    inputReg[ADR_INPUT_D3_DROP_CYCLES]   = d1_sat32(d3->link_drop_cycles);
}

static void Modbus_MapInputRegs(void)
{
    const uint32_t driver_error_mask = can_slider.effective_error_code;
    const uint32_t driver_warning_mask = can_slider.effective_warning_code;
    const uint32_t mask_controller_temp_high = 0x0002u;
    const uint32_t mask_under_voltage_batt = 0x0010u;
    const uint32_t mask_over_voltage_batt = 0x0020u;
    const uint32_t mask_motor_temp_high = 0x0040u;

    Modbus_RefreshDriverThresholdStatus();

    inputReg[ADR_INPUT_SIGNAL_QUALITY] = (uint16_t)Sim_SignalQuanlityPercent();

    uint16_t bms_status = 0;
    if (bms.almInfo.raw != 0 || (bms.bmsErrInfo.raw != 0 && !vcu_ctx.bms_critical_error)) bms_status = 1;
    if (vcu_ctx.bms_critical_error && bms.bmsErrInfo.raw != 0) bms_status = 2;
    inputReg[ADR_INPUT_BMS_STATUS] = bms_status;

    /* Ánh xạ trọn bộ thông số bộ sạc MPPT Solar (RS485 Cổng 2 — Header A2/B2, FC04 10..28) */
    {
        mppt_snapshot_t mppt;
        MpptMaster_CaptureSnapshot(&mppt);

        uint16_t solar_fault = 0u;
        if (mppt.online && (mppt.fault_flags != 0u)) {
            solar_fault = 2u; /* Lỗi bảo vệ phần cứng MPPT */
        } else if (mppt.comm_lost) {
            solar_fault = 1u; /* Mất kết nối RS485 A2/B2 */
        }
        inputReg[ADR_INPUT_SOLAR_FAULT]          = solar_fault;
        inputReg[ADR_INPUT_MPPT_LINK_STATE]      = mppt.online ? 1u : (mppt.comm_lost ? 2u : 0u);
        inputReg[ADR_INPUT_MPPT_STATUS_FLAGS]    = mppt.status_flags;
        inputReg[ADR_INPUT_MPPT_PV_VOLT]         = mppt.pv_volt_dV;
        inputReg[ADR_INPUT_MPPT_CHG_VOLT]        = mppt.chg_volt_dV;
        inputReg[ADR_INPUT_MPPT_CHG_CURR]        = mppt.chg_curr_dA;
        inputReg[ADR_INPUT_MPPT_POWER_W]         = u16_clamp_u32(mppt.power_W);
        inputReg[ADR_INPUT_MPPT_BATT_VOLT]       = mppt.batt_volt_dV;
        inputReg[ADR_INPUT_MPPT_LOAD_CURR]       = mppt.dc_load_curr_dA;
        inputReg[ADR_INPUT_MPPT_MODULE_TEMP]     = u16_from_s16(mppt.module_temp_C);
        inputReg[ADR_INPUT_MPPT_ENERGY_WH_HI]    = (uint16_t)(mppt.total_energy_Wh >> 16);
        inputReg[ADR_INPUT_MPPT_ENERGY_WH_LO]    = (uint16_t)(mppt.total_energy_Wh & 0xFFFFu);
        inputReg[ADR_INPUT_MPPT_BATT_TYPE]       = (uint16_t)mppt.battery_type;
        inputReg[ADR_INPUT_MPPT_SET_EQ_VOLT]     = mppt.eq_volt_dV;
        inputReg[ADR_INPUT_MPPT_SET_FLOAT_VOLT]  = mppt.float_volt_dV;
        inputReg[ADR_INPUT_MPPT_SET_DISCHG_VOLT] = mppt.dischg_lim_dV;
        inputReg[ADR_INPUT_MPPT_SET_CURR_LIM]    = mppt.chg_curr_lim_dA;
        inputReg[ADR_INPUT_MPPT_SLAVE_DC_INFO]   = (uint16_t)(((uint16_t)mppt.slave_id << 8) |
                                                              (uint16_t)(mppt.dc_output_state & 0xFFu));
        inputReg[ADR_INPUT_MPPT_AGE_MS]          = mppt.age_ms;
    }

    inputReg[ADR_INPUT_PACK_TEMP_MASK]      = (uint16_t)bms.allTemp.mask;
    for (uint8_t ti = 0; ti < 5u; ti++) {
        const uint8_t present = ((bms.allTemp.mask >> ti) & 0x01u) && (bms.allTemp.temp[ti] != (int8_t)0xFF);
        inputReg[ADR_INPUT_PACK_TEMP_1 + ti] = present ? u16_from_s16((int16_t)bms.allTemp.temp[ti]) : 0x7FFFu;
    }
    inputReg[ADR_INPUT_PACK_CYCLE_COUNT]    = bms.batt2.cycle_count;

    inputReg[ADR_INPUT_PACK_CAP_REMAIN_DAH] = u16_from_float_scale(bms.batt2.cap_remain_Ah, 10.0f);
    inputReg[ADR_INPUT_PACK_CAP_FULL_DAH]   = u16_from_float_scale(bms.batt2.cap_full_Ah, 10.0f);
    inputReg[ADR_INPUT_PACK_SOH]            = (uint16_t)bms.info.soh_percent;

    inputReg[ADR_INPUT_PACK_VOLTAGE] = u16_from_float_scale(bms.batt1.voltage_V, 10.0f);
    inputReg[ADR_INPUT_PACK_CURRENT] = u16_from_float_s16_scale(bms.batt1.current_A, 10.0f);
    inputReg[ADR_INPUT_PACK_CAPACITY] = (uint16_t)bms.batt1.soc_percent;
    inputReg[ADR_INPUT_CELL_TEMP] = (uint16_t)(int16_t)bms.cellTemp.avg_temp_C;

    int8_t mos_temp = bms.allTemp.temp[4];
    if (mos_temp == (int8_t)0xFF) {
        mos_temp = bms.cellTemp.max_temp_C;
    }
    inputReg[ADR_INPUT_MOS_TEMP] = (uint16_t)(int16_t)mos_temp;

    inputReg[ADR_INPUT_RUNTIME] = u16_clamp_u32(bms.info.runtime_s / 3600u);

    uint32_t ave_sum = 0;
    uint8_t valid_cells = 0;
    for (uint8_t n = 1; n <= 30; n++)
    {
        uint16_t mv = 0;
        if (n <= bms.cellArray.cell_count)
        {
            mv = bms.cellArray.cell_mV[n - 1];
            ave_sum += mv;
            valid_cells++;
        }
        inputReg[ADR_INPUT_CELL_VOLT(n)] = mv;
    }

    // cell max/min
    inputReg[ADR_INPUT_CELL_MAX_INDEX] = (uint16_t)bms.cellVolt.max_cell_no;
    inputReg[ADR_INPUT_CELL_MIN_INDEX] = (uint16_t)bms.cellVolt.min_cell_no;
    inputReg[ADR_INPUT_CELL_MAX_VALUE] = bms.cellVolt.max_cell_mV;
    inputReg[ADR_INPUT_CELL_MIN_VALUE] = bms.cellVolt.min_cell_mV;
    // cell trung bình
    inputReg[ADR_INPUT_CELL_AVE_VALUE] = (valid_cells > 0u) ? (uint16_t)(ave_sum / valid_cells) : 0u;
    
    // Cảnh báo BMS - Từng trường riêng lẻ
    inputReg[ADR_INPUT_BMS_ALM_CELL_OVERVOLT] = (uint16_t)bms.almInfo.cell_overvolt;   // Cảnh báo Cell quá áp
    inputReg[ADR_INPUT_BMS_ALM_CELL_UNDERVOLT] = (uint16_t)bms.almInfo.cell_undervolt; // Cảnh báo Cell thấp áp
    inputReg[ADR_INPUT_BMS_ALM_DELTA_OVER] = (uint16_t)bms.almInfo.delta_over;         // Cảnh báo ΔV quá lớn
    inputReg[ADR_INPUT_BMS_ALM_DCHG_OC] = (uint16_t)bms.almInfo.dchg_oc;               // Cảnh báo quá dòng xả
    inputReg[ADR_INPUT_BMS_ALM_CHG_OC] = (uint16_t)bms.almInfo.chg_oc;                // Cảnh báo quá dòng sạc
    inputReg[ADR_INPUT_BMS_ALM_TEMP_HIGH] = (uint16_t)bms.almInfo.temp_high;          // Cảnh báo nhiệt độ cao
    inputReg[ADR_INPUT_BMS_ALM_TEMP_LOW] = (uint16_t)bms.almInfo.temp_low;            // Cảnh báo nhiệt độ thấp
    inputReg[ADR_INPUT_BMS_ALM_SOC_LOW] = (uint16_t)bms.almInfo.soc_low;              // Cảnh báo SOC thấp
    inputReg[ADR_INPUT_BMS_ALM_COMM_FAULT] = (uint16_t)bms.almInfo.comm_fault;         // Cảnh báo truyền thông thất bại
    
    inputReg[ADR_INPUT_GPS_ACTIVE] = (gpsData.state == 3u) ? 1u : 0u;
    inputReg[ADR_INPUT_GPS_STATE]  = gpsData.state;
    inputReg[ADR_INPUT_GPS_LAT_HI] = (uint16_t)((uint32_t)gpsData.latitude >> 16);
    inputReg[ADR_INPUT_GPS_LAT_LO] = (uint16_t)((uint32_t)gpsData.latitude & 0xFFFFu);
    inputReg[ADR_INPUT_GPS_LON_HI] = (uint16_t)((uint32_t)gpsData.longitude >> 16);
    inputReg[ADR_INPUT_GPS_LON_LO] = (uint16_t)((uint32_t)gpsData.longitude & 0xFFFFu);
    inputReg[ADR_INPUT_GPS_SOG]    = gpsData.sog;
    inputReg[ADR_INPUT_GPS_COG]    = gpsData.cog;

    /* Trạng thái tóm tắt hệ thống truyền thông & lưu trữ (FC04: 140..144) */
    {
        gnss_diag_info_t gps_diag;
        sd_logger_diag_t log_diag;
        GNSS_GetDiagInfo(&gps_diag);
        SDLogger_GetDiag(&log_diag);

        uint16_t sd_state = 0u;
        if (log_diag.mount_state == SD_LOG_STATE_MOUNTED_OK) {
            sd_state = 1u;
        } else if ((SDCard_GetStatus() == SD_STATUS_ERROR) ||
                   (log_diag.mount_state == SD_LOG_STATE_FS_ERROR)) {
            sd_state = 2u;
        }

        inputReg[ADR_INPUT_SYS_MQTT_OK]        = IsSimConnectedServer() ? 1u : 0u;
        inputReg[ADR_INPUT_SYS_GPS_STATUS]     = gps_diag.status;
        inputReg[ADR_INPUT_SYS_SD_STATUS]      = sd_state;
        inputReg[ADR_INPUT_SYS_SD_CSV_COUNT]   = log_diag.csv_write_count;
        inputReg[ADR_INPUT_SYS_SD_OFFLINE_CNT] = log_diag.offline_pending;
    }
    const uint32_t imd_pos_ohm = IMD_GetRisoPosOhm();
    const uint32_t imd_neg_ohm = IMD_GetRisoNegOhm();
    inputReg[ADR_INPUT_IMD_POS_RISO_KOHM] = u16_clamp_u32((imd_pos_ohm + 500u) / 1000u);
    inputReg[ADR_INPUT_IMD_NEG_RISO_KOHM] = u16_clamp_u32((imd_neg_ohm + 500u) / 1000u);
    inputReg[ADR_INPUT_IMD_POLE_POS_DV]   = IMD_GetPolePosDv();
    inputReg[ADR_INPUT_IMD_POLE_NEG_DV]   = IMD_GetPoleNegDv();
    inputReg[ADR_INPUT_IMD_VPACK_DV]      = IMD_GetVpackUsedDv();
    inputReg[ADR_INPUT_IMD_MV_POS]        = IMD_GetIsoPosMv();
    inputReg[ADR_INPUT_IMD_MV_NEG]        = IMD_GetIsoNegMv();
    inputReg[ADR_INPUT_IMD_MV_BASE_POS]   = IMD_GetBasePosMv();
    inputReg[ADR_INPUT_IMD_MV_BASE_NEG]   = IMD_GetBaseNegMv();
    inputReg[ADR_INPUT_IMD_POS_KOHM] = u16_clamp_u32((imd_pos_ohm + 500u) / 1000u);
    inputReg[ADR_INPUT_IMD_NEG_KOHM] = u16_clamp_u32((imd_neg_ohm + 500u) / 1000u);
    inputReg[ADR_INPUT_IMD_EN_GPIO] = IMD_GetEnGpioRaw();
    inputReg[ADR_INPUT_IMD_MODE_ACTIVE] = IMD_GetModeActive();

    inputReg[ADR_INPUT_DRIVER_ALM_TEMP_HIGH] = ((driver_warning_mask & mask_controller_temp_high) != 0u) ? 1u : 0u;
    inputReg[ADR_INPUT_DRIVER_ALM_MOTOR_TEMP] = ((driver_warning_mask & mask_motor_temp_high) != 0u) ? 1u : 0u;
    inputReg[ADR_INPUT_DRIVER_ALM_UNDER_VOLT] = ((driver_warning_mask & mask_under_voltage_batt) != 0u) ? 1u : 0u;
    inputReg[ADR_INPUT_DRIVER_ALM_OVER_VOLT] = ((driver_warning_mask & mask_over_voltage_batt) != 0u) ? 1u : 0u;
    inputReg[ADR_INPUT_IMD_MEASURE_WARN] = IMD_IsMeasureFault() ? 1u : 0u;

    /* Bù sai số dương +3.0 V của mạch chia áp ADC nội bộ trên Driver SDJ-15KW (đo VOM B+/B- = 80V, CAN báo 83V) */
    float drv_volt_cal = (can_slider.slider_2.battery_voltage > 10.0f)
                             ? (can_slider.slider_2.battery_voltage - 3.0f)
                             : can_slider.slider_2.battery_voltage;
    inputReg[ADR_INPUT_DRIVER_VOLT]    = u16_from_float_scale(drv_volt_cal, 10.0f);
    inputReg[ADR_INPUT_DRIVER_CURRENT] = u16_from_float_s16_scale(can_slider.slider_2.dc_current, 10.0f);
    inputReg[ADR_INPUT_BALANCE]        = (uint16_t)can_slider.motor_direc;
    inputReg[ADR_INPUT_SPEED]          = (uint16_t)can_slider.slider_1.motor_rpm;
    inputReg[ADR_INPUT_MOTOR_TEMP]     = (uint16_t)can_slider.slider_1.motor_temp;
    inputReg[ADR_INPUT_DRIVER_TEMP]    = (uint16_t)can_slider.slider_1.controller_temp;
    inputReg[ADR_INPUT_VELOCITY] = (!vcu_ctx.outputs.disable_motor && (gpsData.state == 3u))
                                   ? (uint16_t)((gpsData.sog + 5u) / 10u)
                                   : 0u;
    if (vcu_ctx.accel_safety_interlock_active && (can_slider.effective_raw_err_code == ACCELERATOR_FAULT)) {
        inputReg[ADR_INPUT_DRIVER_FAULT] = 0u;
    }
    if (!vcu_ctx.accel_safety_interlock_active) {
        if (vcu_ctx.inputs.driver_can_lost)
            inputReg[ADR_INPUT_DRIVER_FAULT] = 2u;
        else if (driver_error_mask != 0u)
            inputReg[ADR_INPUT_DRIVER_FAULT] = 2u;
        else if (driver_warning_mask != 0u)
            inputReg[ADR_INPUT_DRIVER_FAULT] = 1u;
        else
            inputReg[ADR_INPUT_DRIVER_FAULT] = 0u;
    }

    /* ĐỢT 1: khối chỉ đọc 160..183 — đọc MỘT bản chụp duy nhất để không xé giữa các thanh ghi */
    {
        Can_Slider_VcuObsInput_t vcu_obs;
        Can_Slider_Snapshot_t snap;
        VCU_FillObsInput(&vcu_obs);
        Can_Slider_UpdateVcuObsContext(&vcu_obs);
        Can_Slider_CaptureSnapshot(&snap);
        Modbus_MapDot1Regs(&snap);
    }

    /* ĐỢT 3: Hộp đen SD & đồng bộ 4G/MQTT (FC04 184..199) */
    {
        event_sync_snapshot_t d3_snap;
        sd_logger_diag_t sd_d3;
        EventSync_CaptureSnapshot(&d3_snap);
        SDLogger_GetDiag(&sd_d3);
        Modbus_MapDot3Regs(&d3_snap, sd_d3.evt_write_count);
    }

    /* Hành trình GPS: khối chỉ đọc FC04 200..227 — đọc từ MỘT bản chụp nhất quán */
    {
        trip_snapshot_t trip_snap;
        TripManager_CaptureSnapshot(&trip_snap);
        Modbus_MapTripRegs(&trip_snap);
    }
}

static void Modbus_MapCoils(void)
{
    const uint32_t driver_error_mask = can_slider.effective_error_code;
    const uint32_t mask_controller_temp_high = 0x0002u;
    const uint32_t mask_under_voltage_batt = 0x0010u;
    const uint32_t mask_over_voltage_batt = 0x0020u;
    const uint32_t mask_motor_temp_high = 0x0040u;

    {
        mppt_snapshot_t mppt_c;
        MpptMaster_CaptureSnapshot(&mppt_c);
        const bool solar_charging = mppt_c.online &&
                                    ((mppt_c.power_W >= 15u) ||
                                     ((mppt_c.status_flags & MPPT_ACTIVE_CHARGE_MASK) != 0u));
        coils[ADR_COIL_LOGO_SOLAR] = solar_charging ? 0x01 : 0x00;
    }
    coils[ADR_COIL_LOGO_BATTERY]  = (bms.batt1.voltage_V > 1.0f) ? 0x01 : 0x00;
    coils[ADR_COIL_LOGO_CHARGE]   = (bms.swSta.chgPlug) ? 0x01 : 0x00;
    coils[ADR_COIL_LOGO_MOTOR]    = (can_slider.slider_2.battery_voltage > 1.0f) ? 0x01 : 0x00;
    coils[ADR_COIL_MOS_CHARGE]    = (bms.swSta.chgMOS) ? 0x01 : 0x00;
    coils[ADR_COIL_MOS_DISCHARGE] = (bms.swSta.dchgMOS) ? 0x01 : 0x00;
    coils[ADR_COIL_MOS_BALANCE]   = (bms.swSta.balance) ? 0x01 : 0x00;
    coils[ADR_COIL_MOTOR_STATE] = (vcu_ctx.outputs.disable_motor) ? 0x00 : 0x01;
    
    // Lỗi BMS - Từng trường riêng lẻ (coil, mỗi giá trị 1 bit: 0=OK, 1=Lỗi)
    coils[ADR_COIL_BMS_ERR_LINE_RES_HIGH] = bms.bmsErrInfo.line_res_high ? 0x01 : 0x00;      // Điện trở dây cao
    coils[ADR_COIL_BMS_ERR_MOS_OVERTEMP] = bms.bmsErrInfo.mos_overtemp ? 0x01 : 0x00;       // MOS quá nhiệt
    coils[ADR_COIL_BMS_ERR_CELL_COUNT_MISMATCH] = bms.bmsErrInfo.cell_count_mismatch ? 0x01 : 0x00; // Số lượng cell không khớp
    coils[ADR_COIL_BMS_ERR_CUR_SENSOR_FAULT] = bms.bmsErrInfo.cur_sensor_fault ? 0x01 : 0x00; // Lỗi cảm biến dòng
    coils[ADR_COIL_BMS_ERR_CELL_OVERVOLT] = bms.bmsErrInfo.cell_overvolt ? 0x01 : 0x00;      // Cell quá áp
    coils[ADR_COIL_BMS_ERR_PACK_OVERVOLT] = bms.bmsErrInfo.pack_overvolt ? 0x01 : 0x00;      // Tổng áp pack cao
    coils[ADR_COIL_BMS_ERR_CHG_OVERCURRENT] = bms.bmsErrInfo.chg_overcurrent ? 0x01 : 0x00;   // Dòng sạc quá mức
    coils[ADR_COIL_BMS_ERR_CHG_SHORT] = bms.bmsErrInfo.chg_short ? 0x01 : 0x00;             // Ngắn mạch khi sạc
    coils[ADR_COIL_BMS_ERR_CHG_TEMP_HIGH] = bms.bmsErrInfo.chg_temp_high ? 0x01 : 0x00;      // Nhiệt sạc cao
    coils[ADR_COIL_BMS_ERR_CHG_TEMP_LOW] = bms.bmsErrInfo.chg_temp_low ? 0x01 : 0x00;       // Nhiệt sạc thấp
    coils[ADR_COIL_BMS_ERR_COMM_INNER_FAULT] = bms.bmsErrInfo.comm_inner_fault ? 0x01 : 0x00; // Lỗi truyền thông nội bộ
    coils[ADR_COIL_BMS_ERR_CELL_UNDERVOLT] = bms.bmsErrInfo.cell_undervolt ? 0x01 : 0x00;    // Cell thấp áp
    coils[ADR_COIL_BMS_ERR_PACK_UNDERVOLT] = bms.bmsErrInfo.pack_undervolt ? 0x01 : 0x00;    // Pack thấp áp
    coils[ADR_COIL_BMS_ERR_DCHG_OVERCURRENT] = bms.bmsErrInfo.dchg_overcurrent ? 0x01 : 0x00; // Dòng xả quá mức
    coils[ADR_COIL_BMS_ERR_DCHG_SHORT] = bms.bmsErrInfo.dchg_short ? 0x01 : 0x00;            // Ngắn mạch khi xả
    coils[ADR_COIL_BMS_ERR_DCHG_TEMP_HIGH] = bms.bmsErrInfo.dchg_temp_high ? 0x01 : 0x00;    // Nhiệt xả cao
    coils[ADR_COIL_BMS_ERR_CHG_MOS_FAULT] = bms.bmsErrInfo.chg_mos_fault ? 0x01 : 0x00;      // Lỗi MOS sạc
    coils[ADR_COIL_BMS_ERR_DCHG_MOS_FAULT] = bms.bmsErrInfo.dchg_mos_fault ? 0x01 : 0x00;    // Lỗi MOS xả

    // Lỗi Driver - Từng trường riêng lẻ (coil, mỗi giá trị 1 bit: 0=OK, 1=Lỗi)
    // effective_raw_err_code là mã lỗi hiệu dụng ưu tiên cao nhất; effective_error_code giữ đủ bit lỗi.
    coils[ADR_COIL_DRIVER_OVER_CURRENT]      = (can_slider.effective_raw_err_code == OVER_CURRENT) ? 0x01 : 0x00;       // Quá dòng
    coils[ADR_COIL_DRIVER_TEMP_HIGH]         = ((driver_error_mask & mask_controller_temp_high) != 0u) ? 0x01 : 0x00;  // Nhiệt độ bộ điều khiển cao
    coils[ADR_COIL_DRIVER_ENCODER_ERROR]     = (can_slider.effective_raw_err_code == MOTOR_ENCODER_ERROR) ? 0x01 : 0x00; // Lỗi bộ mã hóa động cơ
    coils[ADR_COIL_DRIVER_CAN_COMM_ERROR]    = (vcu_ctx.inputs.driver_can_lost ||
                                                (can_slider.effective_raw_err_code == COMMUNICATION_ERROR)) ? 0x01 : 0x00; // Lỗi truyền thông CAN
    coils[ADR_COIL_DRIVER_UNDER_VOLT]        = ((driver_error_mask & mask_under_voltage_batt) != 0u) ? 0x01 : 0x00;    // Điện áp quá thấp
    coils[ADR_COIL_DRIVER_OVER_VOLT]         = ((driver_error_mask & mask_over_voltage_batt) != 0u) ? 0x01 : 0x00;     // Điện áp quá cao
    coils[ADR_COIL_DRIVER_MOTOR_TEMP_HIGH]   = ((driver_error_mask & mask_motor_temp_high) != 0u) ? 0x01 : 0x00;       // Nhiệt độ động cơ cao
    coils[ADR_COIL_DRIVER_MOTOR_TEMP_SENSOR] = (can_slider.effective_raw_err_code == MOTOR_TEMP_SENSOR_ERROR) ? 0x01 : 0x00; // Lỗi cảm biến nhiệt độ động cơ
    coils[ADR_COIL_DRIVER_ACCEL_FAULT]       = ((can_slider.effective_raw_err_code == ACCELERATOR_FAULT) 
    && !vcu_ctx.accel_safety_interlock_active) ? 0x01 : 0x00; // Lỗi chân ga
    /* Interlock nhả ga */
    /* Interlock ga/cần số khi khởi động: báo ngay khi đang ở Nấc 2 (không phụ thuộc init_completed,
     * vì init_completed chỉ lên true SAU khi interlock đã được gỡ). */
#ifdef VCU_MULTI_LEVEL_IGNITION
    coils[ADR_COIL_DRIVER_ACCEL_SAFETY_INTERLOCK] =
        ((vcu_ctx.inputs.ignition_level == IGNITION_LEVEL_2) && vcu_ctx.accel_safety_interlock_active) ? 0x01 : 0x00;
#else
    coils[ADR_COIL_DRIVER_ACCEL_SAFETY_INTERLOCK] =
        (vcu_ctx.inputs.KSI && vcu_ctx.accel_safety_interlock_active) ? 0x01 : 0x00;
#endif
    coils[ADR_COIL_DRIVER_ACCELERATE_CHARGE] = vcu_ctx.accel_charge ? 0x01 : 0x00;
    coils[ADR_COIL_DRIVER_ACCELERATE_ERROR] = vcu_ctx.accel_error ? 0x01 : 0x00;
    coils[ADR_COIL_DRIVER_ACCELERATE_INIT] = vcu_ctx.accel_init ? 0x01 : 0x00;

    /*IMD*/
    coils[ADR_COIL_IMD_FAULT_BOTH] = IMD_IsBothFault() ? 1u : 0u;
    coils[ADR_COIL_IMD_FAULT_ANY] = (IMD_IsPosFault() || IMD_IsNegFault()) ? 1u : 0u;
    
}


static void SlaverSerial_MessageReadHoldingHandle(Packet_Modbus_Slaver * msg)
{
    (void)msg;
}

static void SlaverSerial_MessageReadInputHandle(Packet_Modbus_Slaver * msg)
{
    (void)msg;
}

static void SlaverSerial_MessagePresetMutilHandle(Packet_Modbus_Slaver * msg)
{
    (void)msg;
}

void SlaverSerial_MessageHandle(Packet_Modbus_Slaver * msg)
{
    switch(msg->funtion)
    {
        case PRESET_SINGLE_REGISTER:
        {
            Modbus_HandleDriverThresholdHoldingWrite(msg->address, 1);
        }
        break;
        case FORCE_SINGLE_COIL:
        {
            // Master ghi coil -> cập nhật vào hệ thống
            if (msg->address == ADR_COIL_MOTOR_STATE)
            {
                const bool disable = (coils[ADR_COIL_MOTOR_STATE] != 0);
                if (!VCU_IsManualMotorControlAllowed()) return;
                VCU_StateSetMotorStatus(disable ? ENABLE_MOTOR : DISABLE_MOTOR);
            }
        }
        break;
        case FORCE_MULTIPLE_COILS:
        {
            // Với function 15: address=start, data=quantity of coils
            const uint16_t start = msg->address;
            const uint16_t qty = msg->data;
            if ((start <= ADR_COIL_MOTOR_STATE) &&
                ((uint32_t)start + (uint32_t)qty > (uint32_t)ADR_COIL_MOTOR_STATE))
            {
                const bool disable = (coils[ADR_COIL_MOTOR_STATE] != 0);
                if (!VCU_IsManualMotorControlAllowed()) return;
                VCU_StateSetMotorStatus(disable ? ENABLE_MOTOR : DISABLE_MOTOR);
            }
        }
        break;
        case READ_HOLDING_REGISTERS:
        {
            SlaverSerial_MessageReadHoldingHandle(msg);
        }
        break;
        case READ_INPUT_REGISTERS:
        {
            SlaverSerial_MessageReadInputHandle(msg);
        }
        break;
        case PRESET_MULTIPLE_REGISTERS:
        {
            Modbus_HandleDriverThresholdHoldingWrite(msg->address, msg->data);
            SlaverSerial_MessagePresetMutilHandle(msg);
        }
        break;
        default:
            break;
    }
}

void SlaverSerial_Update(Packet_Modbus_Slaver * msg)
{
    switch(msg->funtion)
    {
        case READ_COIL_STATUS:
        {
            Modbus_MapCoils();
        }
        break;
        case READ_INPUT_REGISTERS:
        {
            Modbus_MapInputRegs();
        }
        break;
        case READ_HOLDING_REGISTERS:
        {
            Modbus_MapHoldingRegs();
        }
        break;
        default:
            break;
    }
}
