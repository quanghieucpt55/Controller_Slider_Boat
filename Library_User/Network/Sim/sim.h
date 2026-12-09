#ifndef __SIM9_H_
#define __SIM9_H_
#include "cytypes.h"

typedef enum e_sim_status e_sim_status;
enum e_sim_status
{
    Sim_StartUp_Status=0,
    Sim_NoSim_Status,
    Sim_CheckSignal_Status_1,
	Sim_CheckSignal_Status_2,
    Sim_CheckNetwork_Status,
    Sim_Connecting_Status,
    Sim_Connected_Status,
    Sim_Disconnected_Status,
    Sim_Sleep_Status
};
extern e_sim_status simStatus; // trạng thái kết nối 4g của sim

// Trạng thái làm việc của sim
typedef enum e_sim_work e_sim_work;
enum e_sim_work
{
    COUNT_SIM_PWON=0,
    COUNT_SIM_SELECT=1,
    COUNT_SIM_STARTUP=2,
    COUNT_SIM_SETUP=3,
    COUNT_SIM_CONNECT=4,
    COUNT_MQTT_ESTABLISH=5,
    COUNT_MQTT_COMUNICATION=6,
    COUNT_SIM_DISCONNECT=7,
    COUNT_SIM_SLEEP=10
};

typedef enum 
{
    SIM_MESSAGE_TYPE_PING=0,
    SIM_MESSAGE_TYPE_EVENT=1,
} e_sim_messageType_t;

/* Mã phản hồi AT gần nhất dùng cho Modbus FC04 debug */
typedef enum
{
    SIM_AT_RESP_NONE         = 0,
    SIM_AT_RESP_OK           = 1,
    SIM_AT_RESP_CONNECT      = 2,
    SIM_AT_RESP_ERROR        = 3,
    SIM_AT_RESP_CME_ERROR    = 4,
    SIM_AT_RESP_CONNECT_FAIL = 5,
    SIM_AT_RESP_CLOSED       = 6,
    SIM_AT_RESP_NO_CARRIER   = 7,
    SIM_AT_RESP_QIACT        = 8,
    SIM_AT_RESP_QIGETERROR   = 9,
    SIM_AT_RESP_QIOPEN_URC   = 10,
    SIM_AT_RESP_TIMEOUT      = 11,
    SIM_AT_RESP_OTHER        = 12
} e_sim_at_resp_t;

/* Trạng thái PDP từ AT+QIACT? */
typedef enum
{
    SIM_PDP_STATE_INACTIVE      = 0, /* Context 1 chưa active */
    SIM_PDP_STATE_ACTIVE_IP_OK  = 1, /* Context 1 active & có IP hợp lệ (!= 0.0.0.0) */
    SIM_PDP_STATE_ACTIVE_NO_IP  = 2, /* Context 1 active nhưng IP = 0.0.0.0 / không hợp lệ */
    SIM_PDP_STATE_ERROR         = 3  /* Lệnh AT+QIACT báo lỗi */
} e_sim_pdp_state_t;

void Sim_Work(void);
void Sim_Init(void);
uint8_t Sim_SignalQuanlityPercent(void);
void Sim_RequireSendImmediate(void);
uint8_t Sim_GetModeSecurity(void);
void Sim_UartIsrHandle(void);
uint8_t IsSimConnectedServer(void);

/* Debug getters cho Modbus FC04 (không tự xóa lỗi trước khi người dùng đọc) */
uint16_t Sim_GetDebugTcpError(void);
uint16_t Sim_GetDebugTcpWaitSec(void);
uint16_t Sim_GetDebugTcpRetryTotal(void);
uint16_t Sim_GetDebugPdpState(void);
uint16_t Sim_GetDebugUartRxCount(void);
uint16_t Sim_GetDebugLastAtResp(void);
uint16_t Sim_GetDebugLastErrResp(void);
uint16_t Sim_GetDebugLastCmeError(void);
uint16_t Sim_GetDebugLastAtWord(uint8_t word_idx);

extern uint8_t simStep,simCount;
extern uint8_t simRetryCount;
#endif
