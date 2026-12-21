/*
 * imd.c — IMD + ADS1115 non-blocking (không block Modbus)
 *
 * Mỗi chu kỳ auto:
 *   1) EN OFF  → đo nền AIN0, AIN1 (bù offset ADS/Vref)
 *   2) EN_POS  → đo AIN0  → V1 = điện áp POS so với GND_ANL
 *   3) EN_NEG  → đo AIN1  → V2 = |điện áp NEG| so với GND_ANL
 *   4) Rpos = Rm*(Vpack-V1-V2)/V2 ; Rneg = Rm*(Vpack-V1-V2)/V1
 */

#include <math.h>
#include "imd.h"
#include "ads1115.h"
#include "main.h"
#include "jikong_can.h"
#include "dwt_delay.h"
#include <string.h>

#define IMD_ADS1115_ADDR_7BIT           (0x4Bu)
#define IMD_MEASURE_INTERVAL_MS         (200u)
#define IMD_RELAY_SETTLE_MS             (300u)
#define IMD_RELAY_SWITCH_PAUSE_MS       (50u)
/* 32 SPS: mỗi lần chuyển đổi ~31 ms (>1 chu kỳ 50 Hz); 4 lần/bước ≈ 125 ms */
#define IMD_ADS_DATA_RATE               ADS1115_DATA_RATE_32
#define IMD_ADS_PGA                     ADS1115_PGA_ONE
#define IMD_CONV_PER_STEP               (4u)
#define IMD_ADC_CONV_TIMEOUT_MS         (100u)
#define IMD_ADC_POLL_MIN_MS             (5u)
#define IMD_I2C_ERROR_BACKOFF_MS        (200u)
#define IMD_REINIT_INTERVAL_MS          (3000u) /* chu kỳ tự dò lại ADS1115 khi mất kết nối I2C */
#define IMD_AVG_WINDOW                  (4u)
#define IMD_RISO_FAULT_OHM              (48000u)

#define IMD_FEEDBACK_OHM                (5110.0f)
#define IMD_INPUT_OHM                   (10000.0f)
#define IMD_MEASURE_RES_CHAIN_OHM       (1200000.0f)
#define IMD_RM_OHM                      (IMD_MEASURE_RES_CHAIN_OHM + IMD_INPUT_OHM)
#define IMD_GAIN_K                      (IMD_RM_OHM / IMD_FEEDBACK_OHM)
#define IMD_MIN_VPACK_V                 (10.0f)
#define IMD_MIN_POLE_V                  (0.3f)
#define IMD_RISO_OPEN_OHM               (65535000u) /* 65535 kΩ = hở / rất lớn */
#define IMD_BMS_FRESH_MS                (5000u)
#define IMD_MEASURE_FAIL_THRESHOLD      (10u)
/* =1 nếu mạch nối kênh EN_POS/AIN0 vào cực NEG (đã xác nhận mạch mới: KHÔNG đảo) */
#ifndef IMD_SWAP_POLES
#define IMD_SWAP_POLES                  0
#endif

typedef enum {
	STEP_BASE_POS = 0, /* EN OFF, AIN0 */
	STEP_BASE_NEG,     /* EN OFF, AIN1 */
	STEP_POS,          /* EN_POS, AIN0 */
	STEP_NEG,          /* EN_NEG, AIN1 */
	STEP_COUNT
} imd_step_t;

typedef enum {
	PH_IDLE = 0,
	PH_PAUSE,
	PH_SETTLE,
	PH_ADC_START,
	PH_ADC_WAIT
} imd_phase_t;

typedef struct {
	float samples[IMD_AVG_WINDOW];
	uint8_t count;
	uint8_t index;
	float last_mv;
	bool valid;
} imd_avg_t;

typedef struct {
	bool init_ok;
	I2C_HandleTypeDef *hi2c;
	uint32_t reinit_tick;
	uint32_t cycle_tick;
	uint32_t phase_tick;
	uint32_t adc_poll_tick;
	uint32_t i2c_backoff_until;
	imd_phase_t phase;
	imd_step_t step;
	uint8_t conv_count;
	float conv_sum_mv;
	bool step_ok[STEP_COUNT];
	uint8_t consecutive_fail_cycles;
	bool measure_fault;
	uint16_t mode_cmd;    /* 0 auto, 1 POS, 2 NEG, 3 OFF (chỉ đo nền) */
	uint16_t mode_active;
	uint8_t en_active_high;
	uint16_t vpack_cmd_dv; /* Vpack nhập tay (0.1V), 0 = lấy BMS */
	imd_avg_t ch[STEP_COUNT];
	float v_ch0;           /* điện áp cực đo qua EN_POS/AIN0 (chưa swap) */
	float v_ch1;           /* điện áp cực đo qua EN_NEG/AIN1 (chưa swap) */
	float v_pos_pole;      /* cực POS vật lý */
	float v_neg_pole;      /* |cực NEG| vật lý */
	float vpack_used;
	bool vpack_ok;
	bool riso_valid;
	uint32_t riso_pos_ohm;
	uint32_t riso_neg_ohm;
} imd_state_t;

static imd_state_t imd;

static const struct {
	bool pos_on;
	bool neg_on;
	uint16_t mux;
} k_step_cfg[STEP_COUNT] = {
	[STEP_BASE_POS] = { false, false, ADS1115_MUX_AIN0 },
	[STEP_BASE_NEG] = { false, false, ADS1115_MUX_AIN1 },
	[STEP_POS]      = { true,  false, ADS1115_MUX_AIN0 },
	[STEP_NEG]      = { false, true,  ADS1115_MUX_AIN1 },
};

static bool IMD_I2cAllowed(uint32_t now)
{
	return ((int32_t)(now - imd.i2c_backoff_until) >= 0);
}

static void IMD_NoteI2cError(uint32_t now)
{
	imd.i2c_backoff_until = now + IMD_I2C_ERROR_BACKOFF_MS;
}

/* Địa chỉ 7-bit có thể có của ADS1115 (ADDR nối VDD/GND/SCL/SDA), ưu tiên 0x4B theo mạch hiện tại */
static const uint8_t k_ads1115_addrs[4] = { IMD_ADS1115_ADDR_7BIT, 0x48u, 0x49u, 0x4Au };

/*
 * Giải phóng bus I2C1 (PB8=SCL, PB9=SDA) khi ADS1115 giữ SDA ở mức thấp
 * (ví dụ MCU reset mềm giữa chừng một khung truyền): 9 xung SCL + STOP + SWRST.
 * Tổng thời gian ~0.25 ms, không chặn các tác vụ khác.
 */
static void IMD_RecoverI2cBus(I2C_HandleTypeDef *hi2c)
{
	GPIO_InitTypeDef gpio = {0};

	if (hi2c == NULL || hi2c->Instance != I2C1) {
		return;
	}

	(void)HAL_I2C_DeInit(hi2c);

	__HAL_RCC_GPIOB_CLK_ENABLE();
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_PIN_SET);
	gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9;
	gpio.Mode = GPIO_MODE_OUTPUT_OD;
	gpio.Pull = GPIO_PULLUP;
	gpio.Speed = GPIO_SPEED_FREQ_HIGH;
	HAL_GPIO_Init(GPIOB, &gpio);
	CyDelayUs(10u);

	/* 9 xung SCL, SDA nhả HIGH để slave nhả bit đang giữ */
	for (uint8_t i = 0u; i < 9u; i++) {
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
		CyDelayUs(10u);
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
		CyDelayUs(10u);
	}

	/* Điều kiện STOP: SDA lên HIGH khi SCL đang HIGH */
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
	CyDelayUs(10u);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
	CyDelayUs(10u);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
	CyDelayUs(10u);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
	CyDelayUs(10u);

	/* Reset mềm ngoại vi I2C1 rồi khởi tạo lại (MspInit trả PB8/PB9 về AF4) */
	__HAL_RCC_I2C1_CLK_ENABLE();
	I2C1->CR1 |= I2C_CR1_SWRST;
	CyDelayUs(10u);
	I2C1->CR1 &= ~I2C_CR1_SWRST;

	hi2c->ErrorCode = HAL_I2C_ERROR_NONE;
	hi2c->State = HAL_I2C_STATE_RESET;
	(void)HAL_I2C_Init(hi2c);
}

/* Dò ADS1115 ở các địa chỉ 0x4B/0x48/0x49/0x4A; thành công thì bật lại đo */
static bool IMD_TryProbeAds1115(I2C_HandleTypeDef *hi2c)
{
	for (uint8_t i = 0u; i < sizeof(k_ads1115_addrs); i++) {
		ADS1115_SetAddress(k_ads1115_addrs[i]);
		if (ADS1115_Init(hi2c, IMD_ADS_DATA_RATE, IMD_ADS_PGA) == HAL_OK) {
			imd.init_ok = true;
			imd.measure_fault = false;
			imd.consecutive_fail_cycles = 0u;
			imd.phase = PH_IDLE;
			imd.cycle_tick = HAL_GetTick();
			return true;
		}
	}
	return false;
}

static void IMD_SetRelayOutputs(bool pos_on, bool neg_on)
{
#if IMD_DRIVE_EN_RELAYS
	GPIO_PinState pos_lvl;
	GPIO_PinState neg_lvl;
	if (imd.mode_cmd == 3u) {
		pos_on = false;
		neg_on = false;
	}
	if (imd.en_active_high != 0u) {
		pos_lvl = pos_on ? GPIO_PIN_SET : GPIO_PIN_RESET;
		neg_lvl = neg_on ? GPIO_PIN_SET : GPIO_PIN_RESET;
	} else {
		pos_lvl = pos_on ? GPIO_PIN_RESET : GPIO_PIN_SET;
		neg_lvl = neg_on ? GPIO_PIN_RESET : GPIO_PIN_SET;
	}
	HAL_GPIO_WritePin(RELAY_POS_GPIO_Port, RELAY_POS_Pin, pos_lvl);
	HAL_GPIO_WritePin(RELAY_NEG_GPIO_Port, RELAY_NEG_Pin, neg_lvl);
#else
	(void)pos_on;
	(void)neg_on;
#endif
}

static void IMD_AvgPush(imd_avg_t *a, float mv)
{
	a->last_mv = mv;
	a->samples[a->index] = mv;
	a->index = (uint8_t)((a->index + 1u) % IMD_AVG_WINDOW);
	if (a->count < IMD_AVG_WINDOW) {
		a->count++;
	}
	a->valid = true;
}

static float IMD_AvgGet(const imd_avg_t *a)
{
	float sum = 0.0f;
	if (a->count == 0u) {
		return 0.0f;
	}
	for (uint8_t i = 0u; i < a->count; i++) {
		sum += a->samples[i];
	}
	return sum / (float)a->count;
}

static void IMD_AvgReset(imd_avg_t *a)
{
	memset(a, 0, sizeof(*a));
}

static uint32_t IMD_ClampOhm(float r)
{
	if (r <= 0.0f) {
		return 0u;
	}
	if (r >= (float)IMD_RISO_OPEN_OHM) {
		return IMD_RISO_OPEN_OHM;
	}
	return (uint32_t)(r + 0.5f);
}

static bool IMD_GetVpack(float *vpack)
{
	if (imd.vpack_cmd_dv != 0u) {
		*vpack = (float)imd.vpack_cmd_dv * 0.1f;
		return (*vpack >= IMD_MIN_VPACK_V);
	}
	if ((HAL_GetTick() - bms_jikong_last_rx_tick) <= IMD_BMS_FRESH_MS &&
	    bms.batt1.voltage_V >= IMD_MIN_VPACK_V) {
		*vpack = bms.batt1.voltage_V;
		return true;
	}
	return false;
}

static void IMD_ComputeRiso(void)
{
	const imd_avg_t *bp = &imd.ch[STEP_BASE_POS];
	const imd_avg_t *bn = &imd.ch[STEP_BASE_NEG];
	const imd_avg_t *mp = &imd.ch[STEP_POS];
	const imd_avg_t *mn = &imd.ch[STEP_NEG];

	if (!bp->valid || !bn->valid || !mp->valid || !mn->valid) {
		imd.riso_valid = false;
		return;
	}

	/* mV → V, nhân hệ số khuếch đại ngược của mạch đo */
	const float k = IMD_GAIN_K;
	float c0 = (IMD_AvgGet(bp) - IMD_AvgGet(mp)) * 0.001f * k;
	float c1 = (IMD_AvgGet(mn) - IMD_AvgGet(bn)) * 0.001f * k;
	if (c0 < 0.0f) c0 = 0.0f;
	if (c1 < 0.0f) c1 = 0.0f;
	imd.v_ch0 = c0;
	imd.v_ch1 = c1;
#if IMD_SWAP_POLES
	const float v1 = c1;
	const float v2 = c0;
#else
	const float v1 = c0;
	const float v2 = c1;
#endif
	imd.v_pos_pole = v1;
	imd.v_neg_pole = v2;

	float vpack = 0.0f;
	imd.vpack_ok = IMD_GetVpack(&vpack);
	imd.vpack_used = imd.vpack_ok ? vpack : 0.0f;
	if (!imd.vpack_ok) {
		imd.riso_valid = false;
		imd.riso_pos_ohm = 0u;
		imd.riso_neg_ohm = 0u;
		return;
	}

	float num = vpack - v1 - v2;
	if (num < 0.0f) {
		num = 0.0f;
	}

	imd.riso_pos_ohm = (v2 < IMD_MIN_POLE_V) ? IMD_RISO_OPEN_OHM
	                                         : IMD_ClampOhm(IMD_RM_OHM * num / v2);
	imd.riso_neg_ohm = (v1 < IMD_MIN_POLE_V) ? IMD_RISO_OPEN_OHM
	                                         : IMD_ClampOhm(IMD_RM_OHM * num / v1);
	imd.riso_valid = true;
}

static void IMD_UpdateMeasureFaultByCycle(bool cycle_ok)
{
	if (cycle_ok) {
		imd.consecutive_fail_cycles = 0u;
		imd.measure_fault = false;
		return;
	}
	if (imd.consecutive_fail_cycles < 0xFFu) {
		imd.consecutive_fail_cycles++;
	}
	imd.measure_fault = (imd.consecutive_fail_cycles >= IMD_MEASURE_FAIL_THRESHOLD);
}

/* Bước đầu / bước kế tiếp theo mode */
static imd_step_t IMD_FirstStep(void)
{
	switch (imd.mode_cmd) {
	case 1u: return STEP_POS;
	case 2u: return STEP_NEG;
	default: return STEP_BASE_POS;
	}
}

static bool IMD_NextStep(imd_step_t cur, imd_step_t *next)
{
	switch (imd.mode_cmd) {
	case 1u:
	case 2u:
		return false; /* force: 1 bước mỗi chu kỳ */
	case 3u:
		if (cur == STEP_BASE_POS) { *next = STEP_BASE_NEG; return true; }
		return false;
	default:
		if (cur + 1 < STEP_COUNT) { *next = (imd_step_t)(cur + 1); return true; }
		return false;
	}
}

static void IMD_EnterStep(imd_step_t s, uint32_t now)
{
	imd.step = s;
	IMD_SetRelayOutputs(false, false);
	imd.phase = PH_PAUSE;
	imd.phase_tick = now;
}

static void IMD_EndCycle(uint32_t now)
{
	IMD_SetRelayOutputs(false, false);
	if (imd.mode_cmd == 0u) {
		const bool ok = imd.step_ok[STEP_BASE_POS] && imd.step_ok[STEP_BASE_NEG] &&
		                imd.step_ok[STEP_POS] && imd.step_ok[STEP_NEG];
		IMD_ComputeRiso();
		IMD_UpdateMeasureFaultByCycle(ok);
		/* Nhiều chu kỳ đo liên tiếp lỗi -> giải phóng bus I2C và dò lại ADS1115 */
		if (!ok && imd.hi2c != NULL &&
		    (imd.consecutive_fail_cycles == 3u ||
		     (imd.measure_fault && (now - imd.reinit_tick) >= IMD_REINIT_INTERVAL_MS))) {
			imd.reinit_tick = now;
			IMD_RecoverI2cBus(imd.hi2c);
			(void)IMD_TryProbeAds1115(imd.hi2c);
		}
	}
	imd.phase = PH_IDLE;
	imd.cycle_tick = now;
}

void IMD_SetModeCmd(uint16_t mode)
{
	if (mode > 3u) {
		mode = 0u;
	}
	if (mode != imd.mode_cmd) {
		imd.mode_cmd = mode;
		IMD_SetRelayOutputs(false, false);
		imd.phase = PH_IDLE;
		imd.cycle_tick = HAL_GetTick();
		imd.mode_active = mode;
		/* đổi mode → bỏ trung bình cũ của các bước đo có EN */
		IMD_AvgReset(&imd.ch[STEP_POS]);
		IMD_AvgReset(&imd.ch[STEP_NEG]);
		imd.riso_valid = false;
	}
}

void IMD_SetEnActiveHigh(uint16_t active_high)
{
	imd.en_active_high = (active_high != 0u) ? 1u : 0u;
	IMD_SetRelayOutputs(false, false);
	imd.phase = PH_IDLE;
}

void IMD_SetVpackCmd(uint16_t vpack_dv)
{
	imd.vpack_cmd_dv = vpack_dv;
}

uint16_t IMD_GetVpackCmd(void)
{
	return imd.vpack_cmd_dv;
}

uint16_t IMD_GetModeActive(void)
{
	return imd.mode_active;
}

uint16_t IMD_GetEnGpioRaw(void)
{
	uint16_t v = 0u;
	if (HAL_GPIO_ReadPin(RELAY_POS_GPIO_Port, RELAY_POS_Pin) == GPIO_PIN_SET) {
		v |= 1u;
	}
	if (HAL_GPIO_ReadPin(RELAY_NEG_GPIO_Port, RELAY_NEG_Pin) == GPIO_PIN_SET) {
		v |= 2u;
	}
	return v;
}

void IMD_Init(I2C_HandleTypeDef *hi2c)
{
	memset(&imd, 0, sizeof(imd));
#if IMD_EN_ACTIVE_LOW
	imd.en_active_high = 0u;
#else
	imd.en_active_high = 1u;
#endif
	imd.mode_cmd = 0u;
	imd.mode_active = 0u;
	IMD_SetRelayOutputs(false, false);
	imd.phase = PH_IDLE;

	imd.hi2c = hi2c;
	imd.reinit_tick = HAL_GetTick();

	if (hi2c != NULL && __HAL_I2C_GET_FLAG(hi2c, I2C_FLAG_BUSY)) {
		IMD_RecoverI2cBus(hi2c);
	}
	if (!IMD_TryProbeAds1115(hi2c)) {
		IMD_RecoverI2cBus(hi2c);
		if (!IMD_TryProbeAds1115(hi2c)) {
			imd.measure_fault = true;
			imd.reinit_tick = HAL_GetTick();
		}
	}
}

void IMD_Task(void)
{
	const uint32_t now = HAL_GetTick();
	HAL_StatusTypeDef st;
	float mv = 0.0f;

	if (!imd.init_ok) {
		/* Chưa thấy ADS1115: tự dò lại mỗi 3 giây (không chặn) */
		if (imd.hi2c != NULL && (now - imd.reinit_tick) >= IMD_REINIT_INTERVAL_MS) {
			imd.reinit_tick = now;
			IMD_RecoverI2cBus(imd.hi2c);
			(void)IMD_TryProbeAds1115(imd.hi2c);
		}
		return;
	}

	switch (imd.phase) {
	case PH_IDLE:
		if ((now - imd.cycle_tick) >= IMD_MEASURE_INTERVAL_MS) {
			memset(imd.step_ok, 0, sizeof(imd.step_ok));
			IMD_EnterStep(IMD_FirstStep(), now);
		}
		break;

	case PH_PAUSE:
		if ((now - imd.phase_tick) >= IMD_RELAY_SWITCH_PAUSE_MS) {
			IMD_SetRelayOutputs(k_step_cfg[imd.step].pos_on, k_step_cfg[imd.step].neg_on);
			imd.phase = PH_SETTLE;
			imd.phase_tick = now;
		}
		break;

	case PH_SETTLE:
		if ((now - imd.phase_tick) >= IMD_RELAY_SETTLE_MS) {
			imd.conv_count = 0u;
			imd.conv_sum_mv = 0.0f;
			imd.phase = PH_ADC_START;
		}
		break;

	case PH_ADC_START:
		if (!IMD_I2cAllowed(now)) {
			break;
		}
		if (ADS1115_StartSingleEnded(k_step_cfg[imd.step].mux) != HAL_OK) {
			IMD_NoteI2cError(now);
			IMD_EndCycle(now);
			break;
		}
		imd.phase = PH_ADC_WAIT;
		imd.phase_tick = now;
		imd.adc_poll_tick = now;
		break;

	case PH_ADC_WAIT:
		if ((now - imd.adc_poll_tick) < IMD_ADC_POLL_MIN_MS) {
			break;
		}
		imd.adc_poll_tick = now;
		st = ADS1115_ReadConversionReady(&mv);
		if (st == HAL_BUSY) {
			if ((now - imd.phase_tick) >= IMD_ADC_CONV_TIMEOUT_MS) {
				IMD_EndCycle(now);
			}
			break;
		}
		if (st != HAL_OK) {
			IMD_NoteI2cError(now);
			IMD_EndCycle(now);
			break;
		}
		imd.conv_sum_mv += mv;
		if (++imd.conv_count < IMD_CONV_PER_STEP) {
			imd.phase = PH_ADC_START;
			break;
		}
		IMD_AvgPush(&imd.ch[imd.step], imd.conv_sum_mv / (float)imd.conv_count);
		imd.step_ok[imd.step] = true;
		{
			imd_step_t next;
			if (IMD_NextStep(imd.step, &next)) {
				IMD_EnterStep(next, now);
			} else {
				IMD_EndCycle(now);
			}
		}
		break;

	default:
		IMD_SetRelayOutputs(false, false);
		imd.phase = PH_IDLE;
		imd.cycle_tick = now;
		break;
	}
}

uint32_t IMD_GetRisoPosOhm(void)
{
	return imd.riso_valid ? imd.riso_pos_ohm : 0u;
}

uint32_t IMD_GetRisoNegOhm(void)
{
	return imd.riso_valid ? imd.riso_neg_ohm : 0u;
}

static uint16_t IMD_MvToU16(float mv)
{
	if (mv < 0.0f) return 0u;
	if (mv > 65535.0f) return 0xFFFFu;
	return (uint16_t)(mv + 0.5f);
}

uint16_t IMD_GetIsoPosMv(void)
{
	return IMD_MvToU16(imd.ch[STEP_POS].last_mv);
}

uint16_t IMD_GetIsoNegMv(void)
{
	return IMD_MvToU16(imd.ch[STEP_NEG].last_mv);
}

uint16_t IMD_GetBasePosMv(void)
{
	return IMD_MvToU16(imd.ch[STEP_BASE_POS].last_mv);
}

uint16_t IMD_GetBaseNegMv(void)
{
	return IMD_MvToU16(imd.ch[STEP_BASE_NEG].last_mv);
}

static uint16_t IMD_VoltToDv(float v)
{
	float x = v * 10.0f;
	if (x < 0.0f) return 0u;
	if (x > 65535.0f) return 0xFFFFu;
	return (uint16_t)(x + 0.5f);
}

uint16_t IMD_GetPolePosDv(void)
{
	return IMD_VoltToDv(imd.v_pos_pole);
}

uint16_t IMD_GetPoleNegDv(void)
{
	return IMD_VoltToDv(imd.v_neg_pole);
}

uint16_t IMD_GetVpackUsedDv(void)
{
	return IMD_VoltToDv(imd.vpack_used);
}

uint16_t IMD_GetDiagFlags(void)
{
	uint16_t f = 0u;
	if (imd.init_ok) f |= (1u << 0);
	if (imd.ch[STEP_POS].valid) f |= (1u << 1);
	if (imd.ch[STEP_NEG].valid) f |= (1u << 2);
	if (IMD_IsMeasureFault()) f |= (1u << 3);
	if (!imd.vpack_ok) f |= (1u << 4);
	if (imd.riso_valid) f |= (1u << 5);
	return f;
}

bool IMD_IsPosFault(void)
{
	return imd.riso_valid && (imd.riso_pos_ohm < IMD_RISO_FAULT_OHM);
}

bool IMD_IsNegFault(void)
{
	return imd.riso_valid && (imd.riso_neg_ohm < IMD_RISO_FAULT_OHM);
}

bool IMD_IsBothFault(void)
{
	return IMD_IsPosFault() && IMD_IsNegFault();
}

bool IMD_IsMeasureFault(void)
{
	return (!imd.init_ok) || imd.measure_fault;
}

void IMD_GetStatus(imd_status_t *status)
{
	if (status == NULL) {
		return;
	}
	status->pos_low_riso = IMD_IsPosFault();
	status->neg_low_riso = IMD_IsNegFault();
	status->measure_fault = IMD_IsMeasureFault();
	status->pos_riso_ohm = IMD_GetRisoPosOhm();
	status->neg_riso_ohm = IMD_GetRisoNegOhm();
}
