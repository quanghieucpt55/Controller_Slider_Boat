/*
 * Can_Slider.c
 *
 *  Created on: Nov 12, 2025
 *      Author: quang
 *
 *  Driver SDJ-15KW-9655 trên CAN1 (PD0/PD1), FIFO0, filter bank 0.
 *  Phần "LEGACY" (Can_Slider_1/2_Process, Can_Slider_IsAlive, can_slider.*) được GIỮ
 *  NGUYÊN vì VCU_State.c đang dùng cho điều khiển.
 *  Phần "ĐỢT 1" (can_slider_diag, snapshot, evt log, trace) chỉ QUAN SÁT.
 */

#include "Can_Slider.h"
#include <string.h>

/*
 * LƯU Ý QUAN TRỌNG VỀ BYTE ORDER:
 * Dù tên macro là GET_U16_LE, công thức ((p)[1] | ((p)[0] << 8)) thực chất là
 * BIG-ENDIAN (byte đầu là byte cao). Đã kiểm chứng trên phần cứng thật: với macro
 * này driver báo 75.7..75.9 V (inputReg[102]=757). Nếu đổi sang little-endian thật
 * thì 75.7 V sẽ thành ~6272 V và kích hoạt lỗi quá áp giả => KHÔNG ĐỔI.
 * Bản tham khảo trong prompt mô tả little-endian (B8 0B -> 3000 rpm); firmware thực
 * giải mã B8 0B thành 0xB80B. Cần tài liệu CAN đúng model / log thực để chốt.
 */
#define GET_U16_LE(p)  ((uint16_t)((p)[1] | ((p)[0] << 8)))

Can_Slider_t can_slider;

Can_Slider_VCU_t can_slider_vcu;

Can_Slider_Diag_t can_slider_diag;
Can_Slider_DiagEventLog_t can_slider_evt_log;
Can_Slider_TraceBuffer_t can_slider_trace;

static Can_Slider_VcuObsInput_t s_vcu_obs;

/* Trạng thái nhận diện cạnh của tác vụ chẩn đoán (chỉ main loop truy cập) */
static struct {
	bool     init;
	bool     prev_ksi;
	bool     prev_fresh_180;
	bool     prev_fresh_280;
	uint16_t prev_dir;
	uint16_t prev_brake;
	uint8_t  prev_err;
	uint16_t prev_vcu_cmd3;
	uint8_t  prev_vcu_state;
} s_dt;

/* ------------------------------------------------------------------------- */
/*  Tiện ích                                                                 */
/* ------------------------------------------------------------------------- */
static uint32_t sat_add_u32(uint32_t a, uint32_t b)
{
	const uint32_t s = a + b;
	return (s < a) ? 0xFFFFFFFFu : s;
}

static uint16_t clamp_u16(uint32_t v)
{
	return (v > 0xFFFFu) ? 0xFFFFu : (uint16_t)v;
}

bool Can_Slider_IsKnownErrorCode(uint8_t raw_code)
{
	switch (raw_code) {
	case OVER_CURRENT:
	case CONTROLLER_TEMP_HIGH:
	case MOTOR_ENCODER_ERROR:
	case COMMUNICATION_ERROR:
	case UNDER_VOLTAGE_BATTERY:
	case OVER_VOLTAGE_BATTERY:
	case MOTOR_TEMP_HIGH:
	case MOTOR_TEMP_SENSOR_ERROR:
	case ACCELERATOR_FAULT:
		return true;
	default:
		return false;
	}
}

/* Tuổi tích lũy bão hòa: dùng hiệu unsigned nên đúng qua tràn tick; một khi đã
 * quá hạn thì bị chốt (expired_latched), tuổi chỉ tăng — không "sống lại" sau 2^32 ms. */
static void track_advance(Can_Slider_ChannelTrack_t *ch, uint32_t now)
{
	const uint32_t delta = (uint32_t)(now - ch->last_age_eval_tick);
	ch->last_age_eval_tick = now;
	if (!ch->ever_received) {
		return;
	}
	ch->sticky_frame_age_ms = sat_add_u32(ch->sticky_frame_age_ms, delta);
	if (ch->ever_good) {
		ch->sticky_good_age_ms = sat_add_u32(ch->sticky_good_age_ms, delta);
	}
	if (!ch->expired_latched && (ch->sticky_frame_age_ms > ch->timeout_ms)) {
		ch->expired_latched = true;
		ch->state = (uint8_t)SLIDER_CH_EXPIRED;
		ch->loss_count++;
	}
}

static void track_on_frame(Can_Slider_ChannelTrack_t *ch, uint32_t now)
{
	if (ch->ever_received) {
		track_advance(ch, now);
		const uint32_t period = (uint32_t)(now - ch->last_frame_tick);
		ch->last_period_ms = period;
		if (period < ch->min_period_ms) {
			ch->min_period_ms = period;
		}
		if (period > ch->max_period_ms) {
			ch->max_period_ms = period;
		}
	}
	ch->ever_received = true;
	ch->expired_latched = false;
	ch->last_frame_tick = now;
	ch->last_age_eval_tick = now;
	ch->sticky_frame_age_ms = 0u;
	ch->valid_frame_count++;
}

/* ------------------------------------------------------------------------- */
/*  Khởi tạo / reset lớp chẩn đoán                                           */
/* ------------------------------------------------------------------------- */
void Can_Slider_DiagReset(void)
{
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	memset(&can_slider_diag, 0, sizeof(can_slider_diag));
	can_slider_diag.ch_180.timeout_ms = CAN_SLIDER_180_MON_TIMEOUT_DEFAULT_MS;
	can_slider_diag.ch_280.timeout_ms = CAN_SLIDER_280_MON_TIMEOUT_DEFAULT_MS;
	can_slider_diag.ch_180.min_period_ms = 0xFFFFFFFFu;
	can_slider_diag.ch_280.min_period_ms = 0xFFFFFFFFu;
	can_slider_diag.ch_180.sticky_good_age_ms = 0xFFFFFFFFu;
	can_slider_diag.ch_280.sticky_good_age_ms = 0xFFFFFFFFu;
	can_slider_diag.ch_180.last_age_eval_tick = HAL_GetTick();
	can_slider_diag.ch_280.last_age_eval_tick = HAL_GetTick();
	memset(&s_vcu_obs, 0, sizeof(s_vcu_obs));
	if (primask == 0u) {
		__enable_irq();
	}

	memset(&can_slider_evt_log, 0, sizeof(can_slider_evt_log));
	can_slider_evt_log.next_seq = 1u;
	memset(&can_slider_trace, 0, sizeof(can_slider_trace));
	can_slider_trace.feedback_avail_mask = (uint16_t)SLIDER_FB_AVAIL_MASK;
	memset(&s_dt, 0, sizeof(s_dt));
	s_dt.prev_dir = SLIDER_DIR_LOST;
	s_dt.prev_brake = SLIDER_BRAKE_LOST;
}

void Can_Slider_SetMonitorTimeouts(uint32_t timeout_180_ms, uint32_t timeout_280_ms)
{
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	can_slider_diag.ch_180.timeout_ms = (timeout_180_ms == 0u) ? 1u : timeout_180_ms;
	can_slider_diag.ch_280.timeout_ms = (timeout_280_ms == 0u) ? 1u : timeout_280_ms;
	if (primask == 0u) {
		__enable_irq();
	}
}

void Can_Slider_GetMonitorTimeouts(uint32_t *timeout_180_ms, uint32_t *timeout_280_ms)
{
	if (timeout_180_ms != NULL) {
		*timeout_180_ms = can_slider_diag.ch_180.timeout_ms;
	}
	if (timeout_280_ms != NULL) {
		*timeout_280_ms = can_slider_diag.ch_280.timeout_ms;
	}
}

void Can_Slider_Init(CAN_HandleTypeDef *hcan) {
	CAN_FilterTypeDef FilterCan;
	/* CAN1 dùng filter bank < SlaveStartFilterBank (14) */
	FilterCan.FilterBank = 0;
    FilterCan.FilterMode = CAN_FILTERMODE_IDLIST;
    FilterCan.FilterScale = CAN_FILTERSCALE_32BIT;
    FilterCan.FilterIdHigh = (CAN_SLIDER_1_ID << 5);
    FilterCan.FilterIdLow = 0x0000;
    FilterCan.FilterMaskIdHigh = (CAN_SLIDER_2_ID << 5);
    FilterCan.FilterMaskIdLow = 0x0000;
    FilterCan.FilterFIFOAssignment = CAN_RX_FIFO0;
    FilterCan.FilterActivation = ENABLE;
    FilterCan.SlaveStartFilterBank = 14;
    HAL_CAN_ConfigFilter(hcan, &FilterCan);

	HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING);

	memset(&can_slider, 0, sizeof(can_slider));
	can_slider.last_time_accel = HAL_GetTick();
	Can_Slider_DiagReset();
}

/* ------------------------------------------------------------------------- */
/*  Nhận khung (ISR) — chỉ việc ngắn, không flash/printf/delay/malloc        */
/* ------------------------------------------------------------------------- */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {
	/* Driver trên CAN1 (PD0/PD1) */
	if ((hcan == NULL) || (hcan->Instance != CAN1)) {
		can_slider_diag.rx_err_wrong_bus++;
		can_slider_diag.rx_rejected_total++;
		return;
	}
	if (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0) {
		CAN_RxHeaderTypeDef hdr;
		uint8_t d[8] = {0};
		if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &hdr, d) == HAL_OK) {
			Can_Slider_Process(&can_slider, &hdr, d);
		} else {
			can_slider_diag.rx_err_hal++;
			can_slider_diag.rx_rejected_total++;
		}
	}
}

static void diag_reject(uint32_t *specific)
{
	(*specific)++;
	can_slider_diag.rx_rejected_total++;
}

/* Parser cũ — GIỮ NGUYÊN hành vi (dùng bởi VCU_State.c) */
static void legacy_dispatch(Can_Slider_t *cs, CAN_RxHeaderTypeDef *hdr_ptr, uint8_t *d)
{
	switch (hdr_ptr->StdId) {
		case CAN_SLIDER_1_ID:
			(void)Can_Slider_1_Process(&cs->slider_1, hdr_ptr, d);
			break;
		case CAN_SLIDER_2_ID:
			Can_Slider_2_Process(&cs->slider_2, hdr_ptr, d);
			break;
		default:
			break;
	}
}

static void diag_update_180(uint32_t now, const uint8_t *d)
{
	Can_Slider_ChannelTrack_t *ch = &can_slider_diag.ch_180;
	Can_Slider_Data180_t *l = &can_slider_diag.last_180;

	track_on_frame(ch, now);

	l->forward = d[0];
	l->reverse = d[1];
	l->brake = d[2];
	l->motor_rpm = GET_U16_LE(&d[3]);
	l->motor_temp_C = (int16_t)((int16_t)d[5] - 40);
	l->controller_temp_C = (int16_t)((int16_t)d[6] - 40);
	l->raw_err_code = d[7];

	if ((d[0] > 1u) || (d[1] > 1u) || (d[2] > 1u)) {
		/* Trường ngoài miền {0,1}: giữ raw, không làm mới mẫu tốt */
		ch->state = (uint8_t)SLIDER_CH_CONTENT_INVALID;
		ch->content_err_count++;
		can_slider_diag.content_err_total++;
	} else if ((d[0] == 1u) && (d[1] == 1u)) {
		/* (1,1) = xung đột, KHÔNG phải trung tính */
		ch->state = (uint8_t)SLIDER_CH_CONFLICT;
		ch->conflict_count++;
		can_slider_diag.content_err_total++;
	} else {
		ch->state = (uint8_t)SLIDER_CH_FRESH_VALID;
		ch->ever_good = true;
		ch->last_good_tick = now;
		ch->sticky_good_age_ms = 0u;
		can_slider_diag.good_180 = *l;
		if ((d[7] != 0u) && !Can_Slider_IsKnownErrorCode(d[7])) {
			/* Mã lỗi lạ: vẫn ghi nhận, KHÔNG báo "không lỗi" */
			can_slider_diag.content_err_total++;
		}
	}
}

static void diag_update_280(uint32_t now, const uint8_t *d)
{
	Can_Slider_ChannelTrack_t *ch = &can_slider_diag.ch_280;
	Can_Slider_Data280_t *l = &can_slider_diag.last_280;

	track_on_frame(ch, now);

	l->dc_volt_dV = GET_U16_LE(&d[0]);
	l->dc_curr_raw = GET_U16_LE(&d[2]);
	l->control_mode = d[4];
	l->thr_raw = d[5];

	if (d[4] > 1u) {
		ch->state = (uint8_t)SLIDER_CH_CONTENT_INVALID;
		ch->content_err_count++;
		can_slider_diag.content_err_total++;
	} else {
		ch->state = (uint8_t)SLIDER_CH_FRESH_VALID;
		ch->ever_good = true;
		ch->last_good_tick = now;
		ch->sticky_good_age_ms = 0u;
		can_slider_diag.good_280 = *l;
	}
}

void Can_Slider_Process(Can_Slider_t *cs, CAN_RxHeaderTypeDef *hdr_ptr, uint8_t *d) {
	if ((cs == NULL) || (hdr_ptr == NULL) || (d == NULL)) {
		diag_reject(&can_slider_diag.rx_err_hal);
		return;
	}

	const uint32_t now = HAL_GetTick();
	bool ok = true;

	if (hdr_ptr->IDE != CAN_ID_STD) {
		diag_reject(&can_slider_diag.rx_err_ide);
		ok = false;
	} else if (hdr_ptr->RTR != CAN_RTR_DATA) {
		diag_reject(&can_slider_diag.rx_err_rtr);
		ok = false;
	} else if (hdr_ptr->StdId == CAN_SLIDER_1_ID) {
		if (hdr_ptr->DLC != CAN_SLIDER_1_REQUIRED_DLC) {
			can_slider_diag.ch_180.bad_dlc_count++;
			diag_reject(&can_slider_diag.rx_err_dlc);
			ok = false;
		}
	} else if (hdr_ptr->StdId == CAN_SLIDER_2_ID) {
		if ((hdr_ptr->DLC < CAN_SLIDER_2_MIN_DLC) || (hdr_ptr->DLC > CAN_SLIDER_MAX_DLC)) {
			can_slider_diag.ch_280.bad_dlc_count++;
			diag_reject(&can_slider_diag.rx_err_dlc);
			ok = false;
		}
	} else {
		diag_reject(&can_slider_diag.rx_err_unknown_id);
		ok = false;
	}

#if (CAN_SLIDER_LEGACY_STRICT_VALIDATION == 0)
	/* Hành vi cũ: mọi khung nuôi last_rx_tick, parser cũ chạy trước switch ID */
	cs->last_rx_tick = now;
	legacy_dispatch(cs, hdr_ptr, d);
#endif

	if (!ok) {
		return;
	}

#if (CAN_SLIDER_LEGACY_STRICT_VALIDATION != 0)
	cs->last_rx_tick = now;
	legacy_dispatch(cs, hdr_ptr, d);
#endif

	if (hdr_ptr->StdId == CAN_SLIDER_1_ID) {
		diag_update_180(now, d);
	} else {
		diag_update_280(now, d);
	}
	can_slider_diag.isr_update_seq++;
}

Can_Slider_Error_Code_t Can_Slider_1_Process(Can_Slider_1_t *slider_1, CAN_RxHeaderTypeDef *hdr, uint8_t *d) {
	slider_1->vehicle_mode.forward = d[0];
	slider_1->vehicle_mode.reverse = d[1];
	if (d[0] && !d[1]) {
		can_slider.motor_direc = 1;
	} else if (!d[0] && d[1]) {
		can_slider.motor_direc = 2;
	} else {
		can_slider.motor_direc = 0;
	}
	slider_1->vehicle_mode.brake = d[2];
	slider_1->motor_rpm = GET_U16_LE(&d[3]);
	if (HAL_GetTick() - can_slider.last_time_accel > 1000) 
{		if (slider_1->motor_rpm > can_slider.last_motor_rpm) {
			can_slider.last_time_accel = HAL_GetTick();
			can_slider.rpm_accel = slider_1->motor_rpm - can_slider.last_motor_rpm;
			can_slider.last_motor_rpm = slider_1->motor_rpm;
		} else {
			can_slider.rpm_accel = 0;
			can_slider.last_time_accel = HAL_GetTick();
			can_slider.last_motor_rpm = slider_1->motor_rpm;
		}
	}
	slider_1->motor_temp = d[5]-40;
	slider_1->controller_temp = d[6]-40;
	can_slider.raw_err_code = d[7];
	switch (can_slider.raw_err_code)
	{
	case OVER_CURRENT:
		slider_1->error_code = 0x0001;
		break;
	case CONTROLLER_TEMP_HIGH:
		slider_1->error_code = 0x0002;
		break;
	case MOTOR_ENCODER_ERROR:
		slider_1->error_code = 0x0004;
		break;
	case COMMUNICATION_ERROR:
		slider_1->error_code = 0x0008;
		break;
	 case UNDER_VOLTAGE_BATTERY:
	 	slider_1->error_code = 0x0010;
	 	break;
	case OVER_VOLTAGE_BATTERY:
		slider_1->error_code = 0x0020;
		break;
	case MOTOR_TEMP_HIGH:
		slider_1->error_code = 0x0040;
		break;
	case MOTOR_TEMP_SENSOR_ERROR:
		slider_1->error_code = 0x0080;
		break;
	case ACCELERATOR_FAULT:
		slider_1->error_code = 0x0100;
		break;
	default:
		slider_1->error_code = 0x0000;
		break;
	}
	return slider_1->error_code;
}

void Can_Slider_2_Process(Can_Slider_2_t *slider_2, CAN_RxHeaderTypeDef *hdr, uint8_t *d) {
	slider_2->battery_voltage = (float)GET_U16_LE(&d[0])*0.1;
	slider_2->dc_current = (float)GET_U16_LE(&d[2])*0.1;
	slider_2->control_mode = d[4];
	slider_2->thr_Val = d[5];
}

void Can_Vcu_Send_Slider(CAN_HandleTypeDef *hcan) {
	CAN_TxHeaderTypeDef hdr;
	uint32_t txMailbox;
	hdr.StdId = CAN_SLIDER_VCU_ID;
	hdr.IDE = CAN_ID_STD;
	hdr.RTR = CAN_RTR_DATA;
	hdr.DLC = 3;
	(void)HAL_CAN_AddTxMessage(hcan, &hdr, (uint8_t*)&can_slider_vcu, &txMailbox);
}

bool Can_Slider_IsAlive(uint32_t timeout_ms) {
	if (can_slider.last_rx_tick == 0u) {
		return false;
	}

	return ((HAL_GetTick() - can_slider.last_rx_tick) <= timeout_ms);
}

/* ------------------------------------------------------------------------- */
/*  Bản chụp nhất quán                                                       */
/* ------------------------------------------------------------------------- */
void Can_Slider_UpdateVcuObsContext(const Can_Slider_VcuObsInput_t *vcu_in)
{
	if (vcu_in == NULL) {
		return;
	}
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	s_vcu_obs = *vcu_in;
	if (primask == 0u) {
		__enable_irq();
	}
}

static uint8_t power_context_of(const Can_Slider_VcuObsInput_t *o, uint32_t now)
{
	if (!o->ksi_active) {
		return (uint8_t)SLIDER_PWR_KEY_OFF;
	}
	if (!o->cmd_contactor_on) {
		return (uint8_t)SLIDER_PWR_CONTACTOR_OFF;
	}
	if ((uint32_t)(now - o->contactor_on_tick) < o->startup_grace_ms) {
		return (uint8_t)SLIDER_PWR_STARTUP_GRACE;
	}
	return (uint8_t)SLIDER_PWR_ACTIVE_EXPECTED;
}

static void snapshot_build(Can_Slider_Snapshot_t *out, bool bump_seq)
{
	Can_Slider_ChannelTrack_t c180, c280;
	Can_Slider_Data180_t l180, g180;
	Can_Slider_Data280_t l280, g280;
	Can_Slider_VcuObsInput_t obs;
	uint32_t rejected, content, isr_seq, snap_seq, now;

	/* Vùng găng ngắn (vài chục chu kỳ lệnh, < 2 us @168 MHz): chỉ sao chép + cộng tuổi */
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	now = HAL_GetTick();
	track_advance(&can_slider_diag.ch_180, now);
	track_advance(&can_slider_diag.ch_280, now);
	if (bump_seq) {
		can_slider_diag.snapshot_seq++;
	}
	c180 = can_slider_diag.ch_180;
	c280 = can_slider_diag.ch_280;
	l180 = can_slider_diag.last_180;
	g180 = can_slider_diag.good_180;
	l280 = can_slider_diag.last_280;
	g280 = can_slider_diag.good_280;
	obs = s_vcu_obs;
	rejected = can_slider_diag.rx_rejected_total;
	content = can_slider_diag.content_err_total;
	isr_seq = can_slider_diag.isr_update_seq;
	snap_seq = can_slider_diag.snapshot_seq;
	if (primask == 0u) {
		__enable_irq();
	}

	memset(out, 0, sizeof(*out));
	out->snapshot_seq = snap_seq;
	out->isr_update_seq = isr_seq;
	out->capture_tick = now;
	out->rx_rejected_total = rejected;
	out->content_err_total = content;
	out->tick_180 = c180.last_frame_tick;
	out->tick_280 = c280.last_frame_tick;
	out->ch180_valid_cnt = c180.valid_frame_count;
	out->ch280_valid_cnt = c280.valid_frame_count;
	out->ch180_period_ms = (c180.valid_frame_count >= 2u) ? c180.last_period_ms : 0xFFFFFFFFu;
	out->ch280_period_ms = (c280.valid_frame_count >= 2u) ? c280.last_period_ms : 0xFFFFFFFFu;

	const bool fresh180 = c180.ever_received && !c180.expired_latched;
	const bool fresh280 = c280.ever_received && !c280.expired_latched;
	out->ch180_state = !c180.ever_received ? (uint8_t)SLIDER_CH_NEVER_RX :
			(c180.expired_latched ? (uint8_t)SLIDER_CH_EXPIRED : c180.state);
	out->ch280_state = !c280.ever_received ? (uint8_t)SLIDER_CH_NEVER_RX :
			(c280.expired_latched ? (uint8_t)SLIDER_CH_EXPIRED : c280.state);
	out->age_180_ms = c180.ever_received ? clamp_u16(c180.sticky_frame_age_ms) : CAN_SLIDER_U16_INVALID;
	out->age_280_ms = c280.ever_received ? clamp_u16(c280.sticky_frame_age_ms) : CAN_SLIDER_U16_INVALID;
	out->good_age_180_ms = c180.ever_good ? clamp_u16(c180.sticky_good_age_ms) : CAN_SLIDER_U16_INVALID;
	out->good_age_280_ms = c280.ever_good ? clamp_u16(c280.sticky_good_age_ms) : CAN_SLIDER_U16_INVALID;

	const bool ok180 = fresh180 && (c180.state == (uint8_t)SLIDER_CH_FRESH_VALID);
	const bool ok280 = fresh280 && (c280.state == (uint8_t)SLIDER_CH_FRESH_VALID);

	/* Skew giữa hai nguồn — chỉ có nghĩa khi cả hai còn hạn */
	if (fresh180 && fresh280) {
		const int32_t diff = (int32_t)(c180.last_frame_tick - c280.last_frame_tick);
		out->pair_skew_ms = clamp_u16((uint32_t)((diff < 0) ? -diff : diff));
	} else {
		out->pair_skew_ms = CAN_SLIDER_U16_INVALID;
	}

	uint16_t q = 0u;
	if (c180.ever_received) q |= SLIDER_QF_CH180_EVER_RX;
	if (fresh180)           q |= SLIDER_QF_CH180_FRESH;
	if (ok180)              q |= SLIDER_QF_CH180_CONTENT_OK;
	if (c280.ever_received) q |= SLIDER_QF_CH280_EVER_RX;
	if (fresh280)           q |= SLIDER_QF_CH280_FRESH;
	if (ok280)              q |= SLIDER_QF_CH280_CONTENT_OK;
	if (ok180 && ok280 && (out->pair_skew_ms <= CAN_SLIDER_MAX_PAIR_SKEW_MS)) q |= SLIDER_QF_PAIR_COINCIDENT_OK;

	/* Chiều driver báo */
	if (!fresh180) {
		out->dir_state = SLIDER_DIR_LOST;
		out->brake_state = SLIDER_BRAKE_LOST;
		out->drv_err_class = SLIDER_DRV_ERR_LOST;
	} else {
		if ((l180.forward > 1u) || (l180.reverse > 1u)) {
			out->dir_state = SLIDER_DIR_OUT_OF_DOMAIN;
			q |= SLIDER_QF_DIR_OUT_OF_DOMAIN;
		} else if ((l180.forward == 1u) && (l180.reverse == 1u)) {
			out->dir_state = SLIDER_DIR_CONFLICT;
			q |= SLIDER_QF_DIR_CONFLICT;
		} else if (l180.forward == 1u) {
			out->dir_state = SLIDER_DIR_FORWARD;
			q |= SLIDER_QF_DIR_VALID;
		} else if (l180.reverse == 1u) {
			out->dir_state = SLIDER_DIR_REVERSE;
			q |= SLIDER_QF_DIR_VALID;
		} else {
			out->dir_state = SLIDER_DIR_NEUTRAL;
			q |= SLIDER_QF_DIR_VALID;
		}

		if (l180.brake > 1u) {
			out->brake_state = SLIDER_BRAKE_OUT_OF_DOMAIN;
		} else {
			out->brake_state = (l180.brake == 1u) ? SLIDER_BRAKE_LOCK_REQ : SLIDER_BRAKE_INACTIVE;
			q |= SLIDER_QF_BRAKE_FB_VALID;
		}

		q |= SLIDER_QF_DRV_ERR_VALID;
		if (l180.raw_err_code == 0u) {
			out->drv_err_class = SLIDER_DRV_ERR_NONE;
		} else if (Can_Slider_IsKnownErrorCode(l180.raw_err_code)) {
			out->drv_err_class = SLIDER_DRV_ERR_KNOWN;
		} else {
			out->drv_err_class = SLIDER_DRV_ERR_UNKNOWN_CODE;
			q |= SLIDER_QF_DRV_ERR_UNKNOWN;
		}

		out->raw_forward = l180.forward;
		out->raw_reverse = l180.reverse;
		out->raw_brake = l180.brake;
		out->raw_err_code = l180.raw_err_code;
		out->motor_rpm = l180.motor_rpm;
		out->motor_temp_C = l180.motor_temp_C;
		out->controller_temp_C = l180.controller_temp_C;
	}

	/* Ga raw: mất 0x280 => 0xFFFF, KHÔNG suy ra 0 */
	if (ok280) {
		out->thr_raw_report = l280.thr_raw;
		q |= SLIDER_QF_THR_VALID;
	} else {
		out->thr_raw_report = CAN_SLIDER_U16_INVALID;
	}
	out->thr_last_good = c280.ever_good ? g280.thr_raw : CAN_SLIDER_U16_INVALID;
	if (fresh280) {
		out->raw_control_mode = l280.control_mode;
		out->dc_volt_dV = l280.dc_volt_dV;
		out->dc_curr_raw = l280.dc_curr_raw;
	} else {
		out->dc_volt_dV = CAN_SLIDER_U16_INVALID;
		out->dc_curr_raw = CAN_SLIDER_U16_INVALID;
	}
	(void)g180;

	/* Lệnh VCU (LỆNH, không phải phản hồi) + ngữ cảnh nguồn */
	out->power_context = power_context_of(&obs, now);
	uint16_t w = 0u;
	if (obs.cmd_ypc_on)             w |= SLIDER_VCU_W_YPC_CMD;
	if (obs.cmd_contactor_on)       w |= SLIDER_VCU_W_CONTACTOR_CMD;
	if (obs.cmd_disable_motor)      w |= SLIDER_VCU_W_DISABLE_MOTOR_CMD;
	if (obs.ksi_active)             w |= SLIDER_VCU_W_KSI;
	if (obs.ign_level1_active)      w |= SLIDER_VCU_W_LEVEL1;
	if (obs.ign_level2_active)      w |= SLIDER_VCU_W_LEVEL2;
	if (obs.accel_safety_interlock) w |= SLIDER_VCU_W_ACCEL_INTERLOCK;
	w |= (uint16_t)((obs.vcu_state & 0x7u) << 8);
	w |= (uint16_t)((out->power_context & 0x3u) << 12);
	out->vcu_cmd_status_word = w;

	if ((out->power_context == (uint8_t)SLIDER_PWR_ACTIVE_EXPECTED) && (!fresh180 || !fresh280)) {
		q |= SLIDER_QF_UNEXPECTED_LOSS;
	}
	out->quality_flags = q;
	out->evt_seq = can_slider_evt_log.next_seq - 1u;
	out->trace_count = can_slider_trace.count;
	out->trace_frozen = can_slider_trace.frozen;
}

void Can_Slider_CaptureSnapshot(Can_Slider_Snapshot_t *out)
{
	if (out == NULL) {
		return;
	}
	snapshot_build(out, true);
	can_slider_diag.last_snapshot = *out;
}

/* ------------------------------------------------------------------------- */
/*  Nhật ký sự kiện RAM                                                      */
/* ------------------------------------------------------------------------- */
uint32_t Can_Slider_EvtLog_GetLastSeq(void)
{
	return can_slider_evt_log.next_seq - 1u;
}

bool Can_Slider_EvtLog_Get(uint32_t seq, Can_Slider_DiagEvent_t *out)
{
	const uint32_t last = Can_Slider_EvtLog_GetLastSeq();
	if ((out == NULL) || (seq == 0u) || (seq > last) ||
		((last - seq) >= CAN_SLIDER_EVT_LOG_CAPACITY)) {
		return false;
	}
	*out = can_slider_evt_log.events[(seq - 1u) % CAN_SLIDER_EVT_LOG_CAPACITY];
	return true;
}

static void evt_push(uint8_t src, uint8_t type, uint32_t prev_val, uint32_t new_val,
					 const Can_Slider_Snapshot_t *s, const Can_Slider_VcuObsInput_t *o)
{
	const uint32_t seq = can_slider_evt_log.next_seq;
	Can_Slider_DiagEvent_t *e = &can_slider_evt_log.events[(seq - 1u) % CAN_SLIDER_EVT_LOG_CAPACITY];
	e->seq = seq;
	e->tick_ms = s->capture_tick;
	memcpy(e->date_time, o->date_time, sizeof(e->date_time));
	e->time_quality = o->time_synced ? 1u : 0u;
	e->source = src;
	e->type = type;
	e->power_ctx = s->power_context;
	e->quality = s->quality_flags;
	e->prev_val = prev_val;
	e->new_val = new_val;
	can_slider_evt_log.next_seq = seq + 1u;
	can_slider_evt_log.total_emitted++;
}

/* ------------------------------------------------------------------------- */
/*  Bộ đệm vòng truy vết                                                     */
/* ------------------------------------------------------------------------- */
void Can_Slider_TraceRearm(void)
{
	can_slider_trace.head = 0u;
	can_slider_trace.count = 0u;
	can_slider_trace.frozen = 0u;
	can_slider_trace.trigger_reason = (uint8_t)SLIDER_TRACE_TRIG_NONE;
	can_slider_trace.post_remaining = 0u;
	can_slider_trace.stall_active = 0u;
	can_slider_trace.last_sample_tick = 0u;
	can_slider_trace.rearm_request = 0u;
}

static void trace_push(const Can_Slider_Snapshot_t *s)
{
	Can_Slider_TraceSample_t *t = &can_slider_trace.samples[can_slider_trace.head];
	t->tick_ms = s->capture_tick;
	t->thr_raw = s->thr_raw_report;
	t->rpm = (s->dir_state == SLIDER_DIR_LOST) ? CAN_SLIDER_U16_INVALID : s->motor_rpm;
	t->dc_volt_dV = s->dc_volt_dV;
	t->dc_curr_raw = s->dc_curr_raw;
	t->motor_temp_C = s->motor_temp_C;
	t->controller_temp_C = s->controller_temp_C;
	t->age_180_ms = s->age_180_ms;
	t->age_280_ms = s->age_280_ms;
	t->quality_flags = s->quality_flags;
	t->dir_state = (s->dir_state == SLIDER_DIR_LOST) ? 0xFFu : (uint8_t)s->dir_state;
	t->brake_state = (s->brake_state == SLIDER_BRAKE_LOST) ? 0xFFu : (uint8_t)s->brake_state;
	t->raw_err_code = s->raw_err_code;
	t->vcu_state = (uint8_t)((s->vcu_cmd_status_word >> 8) & 0x7u);
	t->vcu_cmd_bits = (uint8_t)(s->vcu_cmd_status_word & 0x7u);
	t->ch_states = (uint8_t)((s->ch180_state & 0x0Fu) | ((s->ch280_state & 0x0Fu) << 4));
	can_slider_trace.head = (uint16_t)((can_slider_trace.head + 1u) % CAN_SLIDER_TRACE_CAPACITY);
	if (can_slider_trace.count < CAN_SLIDER_TRACE_CAPACITY) {
		can_slider_trace.count++;
	}
	can_slider_trace.sample_seq++;
	can_slider_trace.last_sample_tick = s->capture_tick;
}

static void trace_trigger(uint8_t reason, const Can_Slider_Snapshot_t *s)
{
	if (can_slider_trace.frozen || (can_slider_trace.trigger_reason != (uint8_t)SLIDER_TRACE_TRIG_NONE)) {
		return;
	}
	trace_push(s); /* mẫu ngay tại thời điểm kích hoạt */
	can_slider_trace.trigger_reason = reason;
	can_slider_trace.trigger_tick = s->capture_tick;
	can_slider_trace.post_remaining = (uint8_t)CAN_SLIDER_TRACE_POST_SAMPLES;
	can_slider_trace.trigger_count++;
}

void Can_Slider_DiagnosticTask(const Can_Slider_VcuObsInput_t *vcu_in)
{
	if (vcu_in != NULL) {
		Can_Slider_UpdateVcuObsContext(vcu_in);
	}

	Can_Slider_Snapshot_t s;
	snapshot_build(&s, false);
	const uint32_t now = s.capture_tick;
	Can_Slider_VcuObsInput_t o;
	{
		uint32_t primask = __get_PRIMASK();
		__disable_irq();
		o = s_vcu_obs;
		if (primask == 0u) {
			__enable_irq();
		}
	}

	const bool fresh180 = (s.quality_flags & SLIDER_QF_CH180_FRESH) != 0u;
	const bool fresh280 = (s.quality_flags & SLIDER_QF_CH280_FRESH) != 0u;
	uint8_t trig = (uint8_t)SLIDER_TRACE_TRIG_NONE;

	if (can_slider_trace.rearm_request != 0u) {
		Can_Slider_TraceRearm();
	}
	if (!s_dt.prev_ksi && o.ksi_active && can_slider_trace.frozen) {
		Can_Slider_TraceRearm(); /* phiên mới */
	}

	/* --- Lệnh VCU --- */
	const uint16_t cmd3 = (uint16_t)(s.vcu_cmd_status_word & 0x7u);
	if (cmd3 != s_dt.prev_vcu_cmd3) {
		evt_push((uint8_t)SLIDER_EVT_SRC_VCU_CMD, (uint8_t)SLIDER_EVT_VCU_RELAY_CMD, s_dt.prev_vcu_cmd3, cmd3, &s, &o);
		s_dt.prev_vcu_cmd3 = cmd3;
	}
	if (o.vcu_state != s_dt.prev_vcu_state) {
		evt_push((uint8_t)SLIDER_EVT_SRC_VCU_CMD, (uint8_t)SLIDER_EVT_VCU_STATE_CHG, s_dt.prev_vcu_state, o.vcu_state, &s, &o);
		s_dt.prev_vcu_state = o.vcu_state;
	}

	const bool active = (s.power_context == (uint8_t)SLIDER_PWR_ACTIVE_EXPECTED);

	/* --- Mất / phục hồi từng ID: 1 sự kiện mỗi lần chuyển --- */
	if (fresh180 != s_dt.prev_fresh_180) {
		if (fresh180) {
			evt_push((uint8_t)SLIDER_EVT_SRC_CAN_180, (uint8_t)SLIDER_EVT_CH180_RECOVERED, 0u, s.age_180_ms, &s, &o);
		} else {
			evt_push((uint8_t)SLIDER_EVT_SRC_CAN_180, (uint8_t)SLIDER_EVT_CH180_LOST, 1u, s.age_180_ms, &s, &o);
			if (active) trig = (uint8_t)SLIDER_TRACE_TRIG_CH180_LOST;
		}
		s_dt.prev_fresh_180 = fresh180;
	}
	if (fresh280 != s_dt.prev_fresh_280) {
		if (fresh280) {
			evt_push((uint8_t)SLIDER_EVT_SRC_CAN_280, (uint8_t)SLIDER_EVT_CH280_RECOVERED, 0u, s.age_280_ms, &s, &o);
		} else {
			evt_push((uint8_t)SLIDER_EVT_SRC_CAN_280, (uint8_t)SLIDER_EVT_CH280_LOST, 1u, s.age_280_ms, &s, &o);
			if (active && (trig == (uint8_t)SLIDER_TRACE_TRIG_NONE)) trig = (uint8_t)SLIDER_TRACE_TRIG_CH280_LOST;
		}
		s_dt.prev_fresh_280 = fresh280;
	}

	/* --- Chiều / xung đột / ngoài miền --- */
	if (s.dir_state != s_dt.prev_dir) {
		const uint16_t pd = s_dt.prev_dir;
		const uint16_t nd = s.dir_state;
		const bool pd_ok = (pd <= SLIDER_DIR_REVERSE);
		const bool nd_ok = (nd <= SLIDER_DIR_REVERSE);
		if (nd == SLIDER_DIR_CONFLICT) {
			evt_push((uint8_t)SLIDER_EVT_SRC_CAN_180, (uint8_t)SLIDER_EVT_DRV_DIR_CONFLICT, 0u, 1u, &s, &o);
			if (trig == (uint8_t)SLIDER_TRACE_TRIG_NONE) trig = (uint8_t)SLIDER_TRACE_TRIG_DIR_CONFLICT;
		} else if (pd == SLIDER_DIR_CONFLICT && nd != SLIDER_DIR_LOST) {
			/* thoát xung đột: chỉ 1 sự kiện (không thêm DIR_CHG vì prev không hợp lệ) */
			evt_push((uint8_t)SLIDER_EVT_SRC_CAN_180, (uint8_t)SLIDER_EVT_DRV_DIR_CONFLICT, 1u, 0u, &s, &o);
		}
		if (nd == SLIDER_DIR_OUT_OF_DOMAIN) {
			evt_push((uint8_t)SLIDER_EVT_SRC_CAN_180, (uint8_t)SLIDER_EVT_DRV_DIR_DOMAIN_ERR, 0u, 1u, &s, &o);
		} else if (pd == SLIDER_DIR_OUT_OF_DOMAIN && nd != SLIDER_DIR_LOST) {
			evt_push((uint8_t)SLIDER_EVT_SRC_CAN_180, (uint8_t)SLIDER_EVT_DRV_DIR_DOMAIN_ERR, 1u, 0u, &s, &o);
		}
		if (pd_ok && nd_ok) {
			evt_push((uint8_t)SLIDER_EVT_SRC_CAN_180, (uint8_t)SLIDER_EVT_DRV_DIR_CHG, pd, nd, &s, &o);
		}
		s_dt.prev_dir = nd;
	}

	/* --- Phản hồi Brake driver báo (J2.24) --- */
	if (s.brake_state != s_dt.prev_brake) {
		if ((s.brake_state <= SLIDER_BRAKE_LOCK_REQ) && (s_dt.prev_brake <= SLIDER_BRAKE_LOCK_REQ)) {
			evt_push((uint8_t)SLIDER_EVT_SRC_CAN_180, (uint8_t)SLIDER_EVT_DRV_BRAKE_CHG, s_dt.prev_brake, s.brake_state, &s, &o);
		}
		s_dt.prev_brake = s.brake_state;
	}

	/* --- Mã lỗi thô của driver (kể cả mã lạ) --- */
	if (fresh180 && (s.raw_err_code != s_dt.prev_err)) {
		evt_push((uint8_t)SLIDER_EVT_SRC_CAN_180, (uint8_t)SLIDER_EVT_DRV_RAW_ERR_CHG, s_dt.prev_err, s.raw_err_code, &s, &o);
		if ((s.raw_err_code != 0u) && (trig == (uint8_t)SLIDER_TRACE_TRIG_NONE)) {
			trig = (uint8_t)SLIDER_TRACE_TRIG_DRV_ERR;
		}
		s_dt.prev_err = s.raw_err_code;
	}

	/* --- Bộ đệm vòng truy vết (chỉ ghi khi khóa đang bật) --- */
	if (!o.ksi_active) {
		if (can_slider_trace.trigger_reason != (uint8_t)SLIDER_TRACE_TRIG_NONE) {
			can_slider_trace.frozen = 1u; /* giữ lại mẫu dở dang khi tắt khóa */
		}
		can_slider_trace.stall_active = 0u;
	} else if (!can_slider_trace.frozen) {
		/* Ga tăng nhưng RPM=0 và driver KHÔNG báo lỗi, giữ >= 1 s */
		const bool stall_cond =
				((s.quality_flags & SLIDER_QF_CH180_CONTENT_OK) != 0u) &&
				((s.quality_flags & SLIDER_QF_THR_VALID) != 0u) &&
				(s.thr_raw_report != CAN_SLIDER_U16_INVALID) && (s.thr_raw_report >= 1u) &&
				((s.dir_state == SLIDER_DIR_FORWARD) || (s.dir_state == SLIDER_DIR_REVERSE)) &&
				(s.motor_rpm == 0u) && (s.raw_err_code == 0u);
		if (stall_cond) {
			if (!can_slider_trace.stall_active) {
				can_slider_trace.stall_active = 1u;
				can_slider_trace.stall_start_tick = now;
			} else if ((uint32_t)(now - can_slider_trace.stall_start_tick) >= CAN_SLIDER_STALL_TRACE_HOLD_MS) {
				if (trig == (uint8_t)SLIDER_TRACE_TRIG_NONE) trig = (uint8_t)SLIDER_TRACE_TRIG_THR_NO_RPM_NO_ERR;
			}
		} else {
			can_slider_trace.stall_active = 0u;
		}

		if (trig != (uint8_t)SLIDER_TRACE_TRIG_NONE) {
			trace_trigger(trig, &s);
		}

		if ((can_slider_trace.count == 0u) ||
			((uint32_t)(now - can_slider_trace.last_sample_tick) >= CAN_SLIDER_TRACE_SAMPLE_PERIOD_MS)) {
			trace_push(&s);
			if (can_slider_trace.trigger_reason != (uint8_t)SLIDER_TRACE_TRIG_NONE) {
				if (can_slider_trace.post_remaining > 0u) {
					can_slider_trace.post_remaining--;
				}
				if (can_slider_trace.post_remaining == 0u) {
					can_slider_trace.frozen = 1u;
				}
			}
		}
	}

	/* Làm mới bản chụp "sống" để Live Expressions luôn thấy dữ liệu mới nhất,
	 * kể cả khi không có Modbus master truy vấn khối 160..183 */
	s.evt_seq = can_slider_evt_log.next_seq - 1u;
	s.trace_count = can_slider_trace.count;
	s.trace_frozen = can_slider_trace.frozen;
	can_slider_diag.last_snapshot = s;

	s_dt.prev_ksi = o.ksi_active;
	s_dt.init = true;
}
