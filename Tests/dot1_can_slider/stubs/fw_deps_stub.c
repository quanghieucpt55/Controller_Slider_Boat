/* Định nghĩa mock HAL + các phụ thuộc firmware khác (chỉ dùng cho test HOST).
 * Giá trị trả về cố định để so sánh byte-theo-byte giữa bản gốc và bản sửa. */
#include "stm32f4xx_hal.h"
#include "main.h"
#include "jikong_can.h"
#include "imd.h"
#include "driver_fault_config.h"
#include "boat_log.h"
#include "gps_types.h"
#include "sd_logger.h"
#include "event_sync.h"
#include "trip_manager.h"
#include "modbus_slave_comp.h"
#if defined(__has_include) && __has_include("mppt_master.h")
#include "mppt_master.h"
#define HAVE_MPPT_MASTER_H 1
#endif
#include "sim.h"
#include "sdcard_spi.h"
#include <string.h>

/* ---------------- HAL mock ---------------- */
GPIO_TypeDef mock_gpio_port[5] = {
    {0xFFFFu, 0u}, {0xFFFFu, 0u}, {0xFFFFu, 0u}, {0xFFFFu, 0u}, {0xFFFFu, 0u}
};
CAN_TypeDef mock_can_inst[2];
CAN_HandleTypeDef hcan1 = { &mock_can_inst[0] };
CAN_HandleTypeDef hcan2 = { &mock_can_inst[1] };

uint32_t mock_tick_ms = 0u;
bool mock_irq_masked = false;
uint32_t mock_irq_mask_calls = 0u;
CAN_RxHeaderTypeDef mock_rx_hdr;
uint8_t mock_rx_data[8];
uint32_t mock_rx_fill = 0u;
bool mock_rx_fail = false;
uint32_t mock_can_tx_count = 0u;
bool mock_hmi_online = true;

uint32_t HAL_GetTick(void) { return mock_tick_ms; }
uint32_t __get_PRIMASK(void) { return mock_irq_masked ? 1u : 0u; }
void __disable_irq(void) { mock_irq_masked = true; mock_irq_mask_calls++; }
void __enable_irq(void) { mock_irq_masked = false; }

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
    return ((port->IDR & pin) != 0u) ? GPIO_PIN_SET : GPIO_PIN_RESET;
}
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState st)
{
    if (st == GPIO_PIN_SET) port->ODR |= pin; else port->ODR &= ~(uint32_t)pin;
}

HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *h, const CAN_FilterTypeDef *f) { (void)h; (void)f; return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *h, uint32_t it) { (void)h; (void)it; return HAL_OK; }
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef *h, uint32_t fifo) { (void)h; (void)fifo; return mock_rx_fill; }
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *h, uint32_t fifo, CAN_RxHeaderTypeDef *hdr, uint8_t d[])
{
    (void)h; (void)fifo;
    if (mock_rx_fail) return HAL_ERROR;
    *hdr = mock_rx_hdr;
    memcpy(d, mock_rx_data, 8);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *h, const CAN_TxHeaderTypeDef *hdr, const uint8_t d[], uint32_t *mbx)
{
    (void)h; (void)hdr; (void)d; (void)mbx; mock_can_tx_count++; return HAL_OK;
}

/* ---------------- phụ thuộc firmware khác ---------------- */
BMS_Jikong_t bms;
volatile uint32_t bms_jikong_last_rx_tick = 0u;
void BMS_Jikong_Service(void) {}
gps_data_t gpsData;

static driver_fault_thresholds_t s_thr = { 80, 120, 72, 128, 75, 110, 74, 126 };
void DriverFaultConfig_Init(void) {}
const driver_fault_thresholds_t *DriverFaultConfig_Get(void) { return &s_thr; }
bool DriverFaultConfig_Validate(const driver_fault_thresholds_t *c, uint16_t *s) { (void)c; if (s) *s = 0; return true; }
bool DriverFaultConfig_Set(const driver_fault_thresholds_t *c) { (void)c; return true; }
bool DriverFaultConfig_Save(void) { return true; }

void IMD_SetModeCmd(uint16_t m) { (void)m; }
void IMD_SetEnActiveHigh(uint16_t a) { (void)a; }
uint16_t IMD_GetModeActive(void) { return 0u; }
uint16_t IMD_GetEnGpioRaw(void) { return 3u; }
uint32_t IMD_GetRisoPosOhm(void) { return 1234567u; }
uint32_t IMD_GetRisoNegOhm(void) { return 2345678u; }
uint16_t IMD_GetIsoPosMv(void) { return 1111u; }
uint16_t IMD_GetIsoNegMv(void) { return 2222u; }
uint16_t IMD_GetBasePosMv(void) { return 33u; }
uint16_t IMD_GetBaseNegMv(void) { return 44u; }
uint16_t IMD_GetPolePosDv(void) { return 555u; }
uint16_t IMD_GetPoleNegDv(void) { return 666u; }
uint16_t IMD_GetVpackUsedDv(void) { return 757u; }
void IMD_SetVpackCmd(uint16_t v) { (void)v; }
uint16_t IMD_GetVpackCmd(void) { return 0u; }
bool IMD_IsPosFault(void) { return false; }
bool IMD_IsNegFault(void) { return false; }
bool IMD_IsBothFault(void) { return false; }
bool IMD_IsMeasureFault(void) { return false; }
void IMD_GetStatus(imd_status_t *st) { memset(st, 0, sizeof(*st)); }

uint8_t Sim_SignalQuanlityPercent(void) { return 77u; }
uint8_t IsSimConnectedServer(void) { return 1u; }
void GNSS_GetDiagInfo(gnss_diag_info_t *o) { memset(o, 0, sizeof(*o)); o->status = 2u; o->legacy_state = 3u; }
void SDLogger_GetDiag(sd_logger_diag_t *o) { memset(o, 0, sizeof(*o)); o->mount_state = 1u; o->csv_write_count = 9u; o->offline_pending = 2u; }
uint16_t SDCard_GetStatus(void) { return SD_STATUS_READY; }

bool ModbusSlaveComp_IsOnline(uint32_t t) { (void)t; return mock_hmi_online; }

void TripManager_CaptureSnapshot(trip_snapshot_t *out)
{
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
    }
}

void EventSync_CaptureSnapshot(event_sync_snapshot_t *out)
{
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
    }
}

#ifdef HAVE_MPPT_MASTER_H
void MpptMaster_CaptureSnapshot(mppt_snapshot_t *out)
{
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
    }
}
#endif
