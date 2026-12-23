/*
 * VCU_State.h
 *
 *  Created on: Nov 19, 2025
 *      Author: quang
 */

#ifndef VCU_STATE_VCU_STATE_H_
#define VCU_STATE_VCU_STATE_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "Can_Slider.h"
#include "jikong_can.h"
#include "imd.h"
#include <stdbool.h>

typedef enum {
	VCU_STATE_INIT = 0,        // INIT & SELF-CHECK - khởi tạo lúc khởi động
	VCU_STATE_CAN = 1,         // CAN MODE - giám sát hệ thống và điều khiển qua CAN
	VCU_STATE_PHYSICAL = 2,    // Physical MODE - giám sát hệ thống và điều khiển qua chân ga, cần số
	VCU_STATE_CHARGE = 3,      // CHARGER MODE - chế độ sạc pin
	VCU_STATE_ERROR = 4,       // ERROR STATE - giám sát lỗi, mô tả lỗi
} vcu_state_t;

extern vcu_state_t vcu_state;

typedef enum {
	DISABLE_MOTOR = 1,
	ENABLE_MOTOR = 0,
} motor_status_t;

extern motor_status_t motor_status;

void VCU_StateSetMotorStatus(motor_status_t status);
motor_status_t VCU_StateGetMotorStatus(void);

#ifdef VCU_MULTI_LEVEL_IGNITION
typedef enum {
	IGNITION_LEVEL_0 = 0,      // Cả 2 input đều OFF (PA5=HIGH, PA4=HIGH)
	IGNITION_LEVEL_1 = 1,      // Nấc 1 ON (PA5=LOW, PA4=HIGH) - chỉ bật relay YPC
	IGNITION_LEVEL_2 = 2,      // Nấc 1 + Nấc 2 cùng ON (PA5=LOW, PA4=LOW) - cho phép đóng contactor
	IGNITION_LEVEL_INVALID = 3 // Tổ hợp không hợp lệ (PA5=HIGH, PA4=LOW)
} ignition_level_t;
#endif

typedef struct {
	bool init_completed;          // Khởi tạo hoàn tất
	bool bms_ok;                  // BMS báo OK, không lỗi pin
	bool slider_ok;               // Bộ controller slider ở trạng thái cho phép chạy
	bool charger_plugged;         // Đang cắm sạc (đọc từ BMS: bms.swSta.chgPlug)
	bool charger_stopped_full;    // Sạc đã dừng do đầy (đọc từ BMS: chg_dev_sw hoặc SOC >= 100%)
	bool charger_error;           // Lỗi sạc từ BMS (đọc từ bms.bmsErrInfo)
	bool bms_critical_error;      // Lỗi BMS
	bool slider_critical_error;   // Lỗi bộ điều khiển
	bool driver_can_lost;         // Mất nhận CAN từ driver khi contactor đang ON
	bool hmi_lost;                // Mất kết nối HMI qua Modbus
	bool system_fault;            // Lỗi hệ thống
	bool disable_motor_request; // Ngắt động cơ
	bool contactor_request;       // Yêu cầu bật contactor (true = ON, false = OFF)
	bool KSI;					// Bật tắt chìa khóa (true = ON, false = OFF)
	bool ypc_request;             // Yêu cầu bật relay màn hình YPC
#ifdef VCU_MULTI_LEVEL_IGNITION
	ignition_level_t ignition_level; // Nấc khóa điện suy ra từ 2 input
#endif
} vcu_state_inputs_t;

typedef struct {
	bool contactor_on;      // Relay 6 (PE2) đóng coil contactor chính
	bool ypc_on;            // Relay 5 (PE3) cấp nguồn màn hình YPC
	bool disable_motor;     // Relay 4 (PE4) ngắt động cơ
} vcu_state_outputs_t;

typedef struct {
    vcu_state_inputs_t inputs;         // các tín hiệu vào
	imd_status_t imd;               // trạng thái đo/cảnh báo IMD
	vcu_state_outputs_t outputs;      // Lệnh xuất ra relay/driver
	uint32_t last_ksi_tick;    // Mốc thời gian bật chìa khóa
	uint32_t contactor_on_tick; // Mốc thời gian contactor_on chuyển sang true
	bool last_KSI;					// Trạng thái chìa khóa gần nhất
	uint32_t precharge_start_tick; // Mốc CAN đầu tiên từ driver sau khi KSI ON
	bool accel_safety_interlock_active; // KSI ON khi đang đạp ga -> yêu cầu nhả ga rồi đạp lại
	bool accel_press_since_ksi_on; // Đã nhấn ga ít nhất 1 lần kể từ khi KSI ON
	uint32_t last_accel_release_tick; // Mốc thời gian nhả ga gần nhất
	bool slider_critical_error; // Lỗi slider
	bool bms_critical_error; // Lỗi BMS
	bool critical_fault_active; // Có lỗi nghiêm trọng đang tác động lên state machine
	bool system_fault_active; // Có lỗi hệ thống đang tác động lên state machine
	bool accel_init;
	bool accel_charge;
	bool accel_error;
#ifdef VCU_MULTI_LEVEL_IGNITION
	bool level1_active;                   // Nấc 1 sau chống dội (true = ON)
	bool level2_active;                   // Nấc 2 sau chống dội (true = ON)
	ignition_level_t last_ignition_level; // Nấc khóa trước đó
	uint32_t level1_on_tick;              // Mốc bật Nấc 1 (tính 3s đóng contactor)
	uint32_t level2_off_tick;             // Mốc rời Nấc 2 (tính 3s nhả contactor)
#endif
} vcu_state_context_t;
extern vcu_state_context_t vcu_ctx;

typedef struct {
	uint8_t count_error_slider;
	uint8_t count_error_bms;
	uint8_t count_error_charger;
} boat_error_count_t;

void VCU_StateInit(void);
void VCU_StateTask(void);
vcu_state_t VCU_StateGet(void);
const vcu_state_outputs_t *VCU_StateOutputs(void);
const char *VCU_StateToString(vcu_state_t state);
bool VCU_HasCriticalFaultActive(void);
bool VCU_HasSystemFaultActive(void);
bool VCU_IsManualMotorControlAllowed(void);
void VCU_FillObsInput(Can_Slider_VcuObsInput_t *out); /* ĐỢT 1: chỉ đọc, phục vụ quan sát */

#ifdef __cplusplus
}
#endif

#endif /* VCU_STATE_VCU_STATE_H_ */
