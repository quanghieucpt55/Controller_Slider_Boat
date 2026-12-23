/*
 * Can_Slider.h
 *
 *  Created on: Nov 12, 2025
 *      Author: quang
 */

#ifndef CONTROLLER_SLIDER_CAN_SLIDER_H_
#define CONTROLLER_SLIDER_CAN_SLIDER_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdbool.h>

// Node ID của Controller Slider
#define CAN_SLIDER_ID 0x00

// Frame ID VCU -> Controller Slider
#define CAN_SLIDER_VCU_ID (0x200u + CAN_SLIDER_ID)
// Frmae ID Controller Slider -> VCU
#define CAN_SLIDER_1_ID (0x180u + CAN_SLIDER_ID)
#define CAN_SLIDER_2_ID (0x280u + CAN_SLIDER_ID)

/* Các trạng thái yêu cầu từ VCU */
typedef union {
    uint8_t raw;
    struct {
        uint8_t forward : 1;  // Bit0
        uint8_t reverse : 1;  // Bit1
        uint8_t brake   : 1;  // Bit2
        uint8_t enable  : 1;  // Bit3
        uint8_t reserved: 4;  // Bit4-7
    };
} Can_Vehicle_Mode_VCU_t;

/* Gói tin VCU gửi tới Controller Slider */
typedef struct {
	Can_Vehicle_Mode_VCU_t vehicle_mode;
	uint8_t speed_high;
	uint8_t speed_low;
} Can_Slider_VCU_t;
extern Can_Slider_VCU_t can_slider_vcu;

/* Các trạng thái hiện tại nhận được từ Controller Slider */
typedef struct {
	uint8_t forward;
	uint8_t reverse;
	uint8_t brake;
} Can_Vehicle_Mode_Slider_t;

/* Gói tin Can Slider 1 */
typedef struct {
	Can_Vehicle_Mode_Slider_t vehicle_mode;
	uint16_t motor_rpm;
	uint8_t motor_temp;
	uint8_t controller_temp;
	uint32_t error_code;
} Can_Slider_1_t;

/* Gói tin Can Slider 2 */
typedef struct {
	float battery_voltage;
	float dc_current;
	uint8_t control_mode; // 0: Accelerator, 1: Can protocol
	uint8_t thr_Val;
} Can_Slider_2_t;

/* Gói tin Can Slider */
typedef struct {
	Can_Slider_1_t slider_1;
	Can_Slider_2_t slider_2;
	uint8_t motor_direc; // 0: Neutral, 1: Forward, 2: Reverse
	uint32_t last_motor_rpm;
	uint32_t rpm_accel;
	uint32_t last_time_accel;
	uint32_t last_rx_tick;         // thời điểm nhận frame CAN driver gần nhất
	uint8_t raw_err_code;           // mã lỗi thô đang nhận trực tiếp từ controller
	uint32_t effective_error_code;  // bit lỗi hiệu dụng sau khi VCU gộp lỗi trung tâm
	uint32_t effective_warning_code; // bit cảnh báo hiệu dụng do VCU tính từ ngưỡng cảnh báo
	uint8_t effective_raw_err_code; // mã lỗi hiệu dụng ưu tiên cao nhất cho HMI/Display
} Can_Slider_t;
extern Can_Slider_t can_slider;

/* Error Code */
typedef enum {
	/*Nếu báo động vẫn còn sau khi động cơ đã được tháo ra, hãy trả lại nhà máy để sửa chữa. 
	Nếu không, hãy thay thế động cơ.*/
	OVER_CURRENT = 3, //Quá dòng
	/*Vui lòng kiểm tra xem quạt có hoạt động bình thường không và thông gió có thông suốt không.*/
	CONTROLLER_TEMP_HIGH = 4,  //Nhiệt độ bộ điều khiển cao
	/*Bộ mã hóa động cơ đã kích hoạt báo động.
	Động cơ hoặc mạch mã hóa của bộ điều khiển bị hở, hoặc bộ mã hóa động cơ bị hỏng.*/
	MOTOR_ENCODER_ERROR = 7, //Lỗi bộ mã hóa động cơ
	/*Đường truyền thông CAN bất thường.
	Vui lòng kiểm tra xem kết nối của đường truyền thông CAN có chính xác không và
	các tin nhắn điều khiển do VCU gửi đi có chính xác không.*/
	COMMUNICATION_ERROR = 8, //Lỗi truyền thông CAN
	/*Pin yếu, cần sạc ngay*/
	UNDER_VOLTAGE_BATTERY = 9, //Điện áp quá thấp
	/*1. Vui lòng kiểm tra xem bộ pin có bình thường không;
	2. Vui lòng cố gắng giảm chức năng
	phanh tái tạo càng nhiều càng tốt.*/
	OVER_VOLTAGE_BATTERY = 10, //Điện áp quá cao
	/*Đóng động cơ để nguội hoặc
	Tăng chế độ làm mát động cơ.*/
	MOTOR_TEMP_HIGH = 11, //Nhiệt độ động cơ cao
	/*Báo lỗi nhiệt độ động cơ (mạch dây cảm biến nhiệt độ động cơ bị đứt hoặc bị chạm chập).*/
	MOTOR_TEMP_SENSOR_ERROR = 12, //Lỗi cảm biến nhiệt độ động cơ
	/*Vui lòng kiểm tra xem kết nối chân ga có chính xác không; nếu bị hỏng, cần phải mang đi sửa chữa.*/
	ACCELERATOR_FAULT = 13 //Lỗi chân ga
} Can_Slider_Error_Code_t;

/* API Functions */
void Can_Slider_Init(CAN_HandleTypeDef *hcan);
void Can_Slider_Process(Can_Slider_t *can_slider, CAN_RxHeaderTypeDef *hdr, uint8_t *d);
Can_Slider_Error_Code_t Can_Slider_1_Process(Can_Slider_1_t *slider_1, CAN_RxHeaderTypeDef *hdr, uint8_t *d);
void Can_Slider_2_Process(Can_Slider_2_t *slider_2, CAN_RxHeaderTypeDef *hdr, uint8_t *d);
void Can_Vcu_Send_Slider(CAN_HandleTypeDef *hcan);
bool Can_Slider_IsAlive(uint32_t timeout_ms);

/* ========================================================================
 *  ĐỢT 1 — LỚP QUAN SÁT / CHẨN ĐOÁN (chỉ đọc, KHÔNG tham gia điều khiển)
 *  - Theo dõi riêng từng ID 0x180+ID và 0x280+ID
 *  - Kiểm tra HAL_OK / bus / IDE / RTR / ID / DLC trước khi nuôi mốc "còn sống"
 *  - Bản chụp nhất quán (snapshot) giữa ngắt CAN và vòng lặp chính
 *  - Nhật ký sự kiện RAM + bộ đệm vòng truy vết sự cố
 *  Toàn bộ trạng thái nằm ngoài `can_slider` nên memset(&can_slider) khi tắt
 *  khóa KHÔNG xóa bộ đếm / log / trace.
 * ======================================================================== */

/* 1: kiểm tra chặt DLC/IDE/RTR trước khi chạy parser cũ + nuôi last_rx_tick.
 * 0: giữ hành vi cũ (mọi khung đúng StdId đều nuôi last_rx_tick, parser cũ chạy). */
#ifndef CAN_SLIDER_LEGACY_STRICT_VALIDATION
#define CAN_SLIDER_LEGACY_STRICT_VALIDATION 1
#endif

#define CAN_SLIDER_1_REQUIRED_DLC            (8u)   /* 0x180+ID đọc tới d[7] */
#define CAN_SLIDER_2_MIN_DLC                 (6u)   /* 0x280+ID đọc tới d[5] */
#define CAN_SLIDER_MAX_DLC                   (8u)
/* Timeout GIÁM SÁT tạm (chưa đo chu kỳ thực) — tách khỏi DRIVER_CAN_LOST_TIMEOUT_MS (bảo vệ) */
#define CAN_SLIDER_180_MON_TIMEOUT_DEFAULT_MS (500u)
#define CAN_SLIDER_280_MON_TIMEOUT_DEFAULT_MS (500u)
#define CAN_SLIDER_MAX_PAIR_SKEW_MS          (250u)
#define CAN_SLIDER_EVT_LOG_CAPACITY          (64u)
#define CAN_SLIDER_TRACE_CAPACITY            (64u)
#define CAN_SLIDER_TRACE_POST_SAMPLES        (16u)
#define CAN_SLIDER_TRACE_SAMPLE_PERIOD_MS    (100u)
#define CAN_SLIDER_STALL_TRACE_HOLD_MS       (1000u)
#define CAN_SLIDER_U16_INVALID               (0xFFFFu)

/* Trạng thái từng kênh (từng ID) */
typedef enum {
	SLIDER_CH_NEVER_RX = 0,        /* chưa từng nhận khung hợp lệ */
	SLIDER_CH_FRESH_VALID = 1,     /* còn hạn, nội dung hợp lệ */
	SLIDER_CH_EXPIRED = 2,         /* quá hạn (mất liên lạc) */
	SLIDER_CH_CONFLICT = 3,        /* còn hạn nhưng (forward,reverse)=(1,1) */
	SLIDER_CH_CONTENT_INVALID = 4  /* còn hạn nhưng trường ngoài miền */
} Can_Slider_ChState_t;

/* Chiều driver BÁO (không phải chiều trục) */
typedef enum {
	SLIDER_DIR_NEUTRAL = 0,
	SLIDER_DIR_FORWARD = 1,
	SLIDER_DIR_REVERSE = 2,
	SLIDER_DIR_CONFLICT = 3,       /* (1,1) — KHÔNG phải N */
	SLIDER_DIR_OUT_OF_DOMAIN = 4,  /* giá trị ngoài {0,1} */
	SLIDER_DIR_LOST = 0xFFFF       /* 0x180 chưa nhận / quá hạn — KHÔNG suy ra N */
} Can_Slider_DirState_t;

/* d[2] của 0x180: phản hồi Brake driver báo (J2.24). 0 chỉ nghĩa hết yêu cầu khóa,
 * KHÔNG suy ra động cơ được phép chạy. Khác lệnh rơ-le PE4 của VCU. */
typedef enum {
	SLIDER_BRAKE_INACTIVE = 0,
	SLIDER_BRAKE_LOCK_REQ = 1,
	SLIDER_BRAKE_OUT_OF_DOMAIN = 2,
	SLIDER_BRAKE_LOST = 0xFFFF
} Can_Slider_BrakeState_t;

typedef enum {
	SLIDER_DRV_ERR_NONE = 0,         /* d[7]==0 */
	SLIDER_DRV_ERR_KNOWN = 1,        /* d[7] thuộc Can_Slider_Error_Code_t */
	SLIDER_DRV_ERR_UNKNOWN_CODE = 2, /* d[7]!=0 nhưng không có trong bảng — KHÔNG phải "không lỗi" */
	SLIDER_DRV_ERR_LOST = 0xFFFF
} Can_Slider_DrvErrClass_t;

typedef enum {
	SLIDER_PWR_KEY_OFF = 0,
	SLIDER_PWR_CONTACTOR_OFF = 1,
	SLIDER_PWR_STARTUP_GRACE = 2,
	SLIDER_PWR_ACTIVE_EXPECTED = 3
} Can_Slider_PowerContext_t;

/* Cờ chất lượng (quality_flags) */
#define SLIDER_QF_CH180_EVER_RX        (1u << 0)
#define SLIDER_QF_CH180_FRESH          (1u << 1)
#define SLIDER_QF_CH180_CONTENT_OK     (1u << 2)
#define SLIDER_QF_CH280_EVER_RX        (1u << 3)
#define SLIDER_QF_CH280_FRESH          (1u << 4)
#define SLIDER_QF_CH280_CONTENT_OK     (1u << 5)
#define SLIDER_QF_PAIR_COINCIDENT_OK   (1u << 6)
#define SLIDER_QF_DIR_VALID            (1u << 7)
#define SLIDER_QF_DIR_CONFLICT         (1u << 8)
#define SLIDER_QF_DIR_OUT_OF_DOMAIN    (1u << 9)
#define SLIDER_QF_THR_VALID            (1u << 10)
#define SLIDER_QF_THR_PCT_VERIFIED     (1u << 11) /* luôn 0: chưa có ánh xạ % được xác nhận */
#define SLIDER_QF_BRAKE_FB_VALID       (1u << 12)
#define SLIDER_QF_DRV_ERR_VALID        (1u << 13)
#define SLIDER_QF_DRV_ERR_UNKNOWN      (1u << 14)
#define SLIDER_QF_UNEXPECTED_LOSS      (1u << 15)

/* Kênh phản hồi THẬT hiện có (bit 3..5 = 0: chưa có phản hồi tiếp điểm contactor,
 * điện áp chân PE4, hay trạng thái motor-enable riêng) */
#define SLIDER_FB_AVAIL_CAN180_BRAKE   (1u << 0)
#define SLIDER_FB_AVAIL_CAN180_DIR     (1u << 1)
#define SLIDER_FB_AVAIL_CAN280_THR     (1u << 2)
#define SLIDER_FB_AVAIL_MASK           (SLIDER_FB_AVAIL_CAN180_BRAKE | SLIDER_FB_AVAIL_CAN180_DIR | SLIDER_FB_AVAIL_CAN280_THR)

/* Từ trạng thái lệnh VCU (vcu_cmd_status_word) */
#define SLIDER_VCU_W_YPC_CMD           (1u << 0)
#define SLIDER_VCU_W_CONTACTOR_CMD     (1u << 1)
#define SLIDER_VCU_W_DISABLE_MOTOR_CMD (1u << 2)
#define SLIDER_VCU_W_KSI               (1u << 3)
#define SLIDER_VCU_W_LEVEL1            (1u << 4)
#define SLIDER_VCU_W_LEVEL2            (1u << 5)
#define SLIDER_VCU_W_ACCEL_INTERLOCK   (1u << 6)
/* bit 8..10 = vcu_state, bit 12..13 = power_context */

typedef enum {
	SLIDER_EVT_SRC_VCU_CMD = 1,
	SLIDER_EVT_SRC_CAN_180 = 2,
	SLIDER_EVT_SRC_CAN_280 = 3,
	SLIDER_EVT_SRC_MONITOR = 4
} Can_Slider_EvtSource_t;

typedef enum {
	SLIDER_EVT_VCU_RELAY_CMD = 1,
	SLIDER_EVT_VCU_STATE_CHG = 2,
	SLIDER_EVT_CH180_LOST = 3,
	SLIDER_EVT_CH180_RECOVERED = 4,
	SLIDER_EVT_CH280_LOST = 5,
	SLIDER_EVT_CH280_RECOVERED = 6,
	SLIDER_EVT_DRV_DIR_CHG = 7,
	SLIDER_EVT_DRV_DIR_CONFLICT = 8,
	SLIDER_EVT_DRV_DIR_DOMAIN_ERR = 9,
	SLIDER_EVT_DRV_BRAKE_CHG = 10,
	SLIDER_EVT_DRV_RAW_ERR_CHG = 11
} Can_Slider_EvtType_t;

typedef enum {
	SLIDER_TRACE_TRIG_NONE = 0,
	SLIDER_TRACE_TRIG_THR_NO_RPM_NO_ERR = 1, /* ga>=1, đã chọn số, RPM=0, driver KHÔNG báo lỗi >=1s */
	SLIDER_TRACE_TRIG_CH180_LOST = 2,
	SLIDER_TRACE_TRIG_CH280_LOST = 3,
	SLIDER_TRACE_TRIG_DIR_CONFLICT = 4,
	SLIDER_TRACE_TRIG_DRV_ERR = 5
} Can_Slider_TraceTrigger_t;

/* Theo dõi riêng từng ID */
typedef struct {
	bool     ever_received;        /* đã từng nhận khung hợp lệ về khung (không dùng tick==0) */
	bool     ever_good;            /* đã từng nhận mẫu có nội dung tốt */
	bool     expired_latched;      /* đã quá hạn, chốt cho tới khi có khung mới hợp lệ */
	uint8_t  state;                /* Can_Slider_ChState_t */
	uint32_t last_frame_tick;
	uint32_t last_good_tick;
	uint32_t last_age_eval_tick;
	uint32_t sticky_frame_age_ms;  /* tuổi tích lũy bão hòa — không tự "sống lại" khi tick tràn */
	uint32_t sticky_good_age_ms;   /* tuổi của mẫu tốt gần nhất (0xFFFFFFFF = chưa có) */
	uint32_t timeout_ms;           /* timeout giám sát, cấu hình được */
	uint32_t last_period_ms;
	uint32_t min_period_ms;
	uint32_t max_period_ms;
	uint32_t valid_frame_count;
	uint32_t bad_dlc_count;
	uint32_t content_err_count;
	uint32_t conflict_count;
	uint32_t loss_count;
} Can_Slider_ChannelTrack_t;

/* Dữ liệu thô giải mã từ 0x180 */
typedef struct {
	uint8_t  forward;
	uint8_t  reverse;
	uint8_t  brake;
	uint8_t  raw_err_code;
	uint16_t motor_rpm;
	int16_t  motor_temp_C;
	int16_t  controller_temp_C;
} Can_Slider_Data180_t;

/* Dữ liệu thô giải mã từ 0x280 (dc_curr_raw giữ nguyên U16, chưa xác minh dấu/offset) */
typedef struct {
	uint16_t dc_volt_dV;
	uint16_t dc_curr_raw;
	uint8_t  control_mode;
	uint8_t  thr_raw;              /* 0..255 raw, KHÔNG phải % */
} Can_Slider_Data280_t;

/* Đầu vào quan sát từ VCU (tách khỏi VCU_State.h) */
typedef struct {
	bool     ksi_active;
	bool     ign_level1_active;
	bool     ign_level2_active;
	bool     cmd_ypc_on;           /* lệnh rơ-le PE3 */
	bool     cmd_contactor_on;     /* lệnh rơ-le PE2 */
	bool     cmd_disable_motor;    /* lệnh rơ-le PE4 */
	bool     accel_safety_interlock;
	uint8_t  vcu_state;
	uint32_t contactor_on_tick;
	uint32_t startup_grace_ms;
	uint8_t  date_time[6];
	bool     time_synced;
} Can_Slider_VcuObsInput_t;

/* Bản chụp nhất quán */
typedef struct {
	uint32_t snapshot_seq;
	uint32_t isr_update_seq;
	uint32_t capture_tick;
	uint8_t  ch180_state;
	uint8_t  ch280_state;
	uint16_t age_180_ms;           /* 0xFFFF = chưa nhận / >65535 */
	uint16_t age_280_ms;
	uint16_t good_age_180_ms;
	uint16_t good_age_280_ms;
	uint32_t tick_180;
	uint32_t tick_280;
	uint16_t pair_skew_ms;         /* 0xFFFF nếu không đủ cả hai kênh còn hạn */
	uint16_t quality_flags;
	uint16_t dir_state;
	uint16_t brake_state;
	uint16_t drv_err_class;
	uint8_t  raw_forward;
	uint8_t  raw_reverse;
	uint8_t  raw_brake;
	uint8_t  raw_err_code;
	uint8_t  raw_control_mode;
	uint16_t thr_raw_report;       /* 0..255 khi 0x280 còn hạn+hợp lệ, 0xFFFF nếu mất/không xác định */
	uint16_t thr_last_good;        /* mẫu ga tốt gần nhất, 0xFFFF nếu chưa có */
	uint16_t motor_rpm;
	int16_t  motor_temp_C;
	int16_t  controller_temp_C;
	uint16_t dc_volt_dV;
	uint16_t dc_curr_raw;
	uint16_t vcu_cmd_status_word;
	uint8_t  power_context;
	uint32_t ch180_valid_cnt;
	uint32_t ch280_valid_cnt;
	uint32_t rx_rejected_total;
	uint32_t content_err_total;
	uint32_t ch180_period_ms;      /* 0xFFFFFFFF nếu <2 khung */
	uint32_t ch280_period_ms;
	uint32_t evt_seq;
	uint16_t trace_count;
	uint8_t  trace_frozen;
} Can_Slider_Snapshot_t;

typedef struct {
	Can_Slider_ChannelTrack_t ch_180;
	Can_Slider_ChannelTrack_t ch_280;
	Can_Slider_Data180_t      last_180;   /* khung gần nhất (kể cả nội dung hỏng) */
	Can_Slider_Data180_t      good_180;   /* mẫu tốt gần nhất */
	Can_Slider_Data280_t      last_280;
	Can_Slider_Data280_t      good_280;
	uint32_t rx_err_wrong_bus;
	uint32_t rx_err_hal;
	uint32_t rx_err_ide;
	uint32_t rx_err_rtr;
	uint32_t rx_err_unknown_id;
	uint32_t rx_err_dlc;
	uint32_t rx_rejected_total;
	uint32_t content_err_total;
	uint32_t isr_update_seq;
	uint32_t snapshot_seq;
	Can_Slider_Snapshot_t last_snapshot;
} Can_Slider_Diag_t;
extern Can_Slider_Diag_t can_slider_diag;

/* Nhật ký sự kiện RAM (tick tương đối + UTC/RTC nếu đã đồng bộ) */
typedef struct {
	uint32_t seq;
	uint32_t tick_ms;
	uint8_t  date_time[6];   /* realtime_t: sec,min,hour,day,month,year */
	uint8_t  time_quality;   /* 1 = date_time hợp lệ (RTC/GPS), 0 = chỉ có tick_ms */
	uint8_t  source;         /* Can_Slider_EvtSource_t */
	uint8_t  type;           /* Can_Slider_EvtType_t */
	uint8_t  power_ctx;      /* Can_Slider_PowerContext_t tại thời điểm xảy ra */
	uint16_t quality;        /* quality_flags tại thời điểm xảy ra */
	uint32_t prev_val;
	uint32_t new_val;
} Can_Slider_DiagEvent_t;

typedef struct {
	Can_Slider_DiagEvent_t events[CAN_SLIDER_EVT_LOG_CAPACITY];
	uint32_t next_seq;       /* seq của sự kiện kế tiếp (bắt đầu = 1) */
	uint32_t total_emitted;
} Can_Slider_DiagEventLog_t;
extern Can_Slider_DiagEventLog_t can_slider_evt_log;

/* Mẫu truy vết (28 byte) */
typedef struct {
	uint32_t tick_ms;
	uint16_t thr_raw;        /* 0xFFFF = không có */
	uint16_t rpm;            /* 0xFFFF = không có */
	uint16_t dc_volt_dV;     /* 0xFFFF = không có */
	uint16_t dc_curr_raw;    /* 0xFFFF = không có */
	int16_t  motor_temp_C;
	int16_t  controller_temp_C;
	uint16_t age_180_ms;
	uint16_t age_280_ms;
	uint16_t quality_flags;
	uint8_t  dir_state;      /* 0xFF = mất */
	uint8_t  brake_state;    /* 0xFF = mất */
	uint8_t  raw_err_code;
	uint8_t  vcu_state;
	uint8_t  vcu_cmd_bits;   /* bit0 YPC, bit1 contactor, bit2 disable_motor (đều là LỆNH) */
	uint8_t  ch_states;      /* low nibble = 0x180, high nibble = 0x280 */
} Can_Slider_TraceSample_t;

typedef struct {
	Can_Slider_TraceSample_t samples[CAN_SLIDER_TRACE_CAPACITY];
	uint16_t head;             /* vị trí ghi kế tiếp */
	uint16_t count;
	uint8_t  frozen;
	uint8_t  trigger_reason;   /* Can_Slider_TraceTrigger_t */
	uint8_t  post_remaining;
	uint8_t  stall_active;
	volatile uint8_t rearm_request; /* ghi 1 qua Live Expressions để nạp lại */
	uint16_t feedback_avail_mask;
	uint32_t trigger_tick;
	uint32_t trigger_count;
	uint32_t last_sample_tick;
	uint32_t stall_start_tick;
	uint32_t sample_seq;
} Can_Slider_TraceBuffer_t;
extern Can_Slider_TraceBuffer_t can_slider_trace;

void Can_Slider_DiagReset(void);
void Can_Slider_SetMonitorTimeouts(uint32_t timeout_180_ms, uint32_t timeout_280_ms);
void Can_Slider_GetMonitorTimeouts(uint32_t *timeout_180_ms, uint32_t *timeout_280_ms);
bool Can_Slider_IsKnownErrorCode(uint8_t raw_code);
void Can_Slider_UpdateVcuObsContext(const Can_Slider_VcuObsInput_t *vcu_in);
void Can_Slider_CaptureSnapshot(Can_Slider_Snapshot_t *out);
void Can_Slider_DiagnosticTask(const Can_Slider_VcuObsInput_t *vcu_in);
void Can_Slider_TraceRearm(void);
uint32_t Can_Slider_EvtLog_GetLastSeq(void);
bool Can_Slider_EvtLog_Get(uint32_t seq, Can_Slider_DiagEvent_t *out);

#ifdef __cplusplus
}
#endif

#endif /* CONTROLLER_SLIDER_CAN_SLIDER_H_ */
