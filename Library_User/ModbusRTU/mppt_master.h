/*
 * mppt_master.h
 * Modbus RTU Master cố định cho Bộ sạc Năng lượng Mặt trời MPPT
 * Phần cứng: USART1 (PA9 = TX, PA10 = RX) -> Cách ly B4 (ADUM1201ARZ) -> MAX2 (MAX3485 Header A2/B2)
 * Giao thức: 2400 bps, 8N1, Slave ID = 1, FC03, đọc 20 thanh ghi 40001..40020 (0x0000..0x0013)
 */

#ifndef MPPT_MASTER_H_
#define MPPT_MASTER_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

#define MPPT_MODBUS_SLAVE_ID       (1u)
#define MPPT_MODBUS_BAUDRATE       (2400u)
#define MPPT_REG_START_ADDR        (0x0000u)
#define MPPT_REG_COUNT             (20u)

/* Thời gian tối đa không nhận được gói hợp lệ trước khi báo mất kết nối MPPT (~4.5 chu kỳ 1Hz) */
#define MPPT_LINK_TIMEOUT_MS       (4500u)

/* Cờ trạng thái & lỗi thanh ghi 40004 theo tài liệu External MPPT communication MODBUS 1.0 */
#define MPPT_FLAG_ERR_INT_OVERTEMP (1u << 0)  /* Bit 0: Quá nhiệt nội bộ bộ sạc MPPT */
#define MPPT_FLAG_ERR_BAT_OVERTEMP (1u << 1)  /* Bit 1: Quá nhiệt đầu dò pin ngoài */
#define MPPT_FLAG_ERR_DC_LOAD_OC   (1u << 2)  /* Bit 2: Quá dòng ngõ ra tải DC */
#define MPPT_FLAG_ERR_PV_OVERVOLT  (1u << 3)  /* Bit 3: Quá áp tấm pin mặt trời PV */
#define MPPT_FLAG_PV_VOLT_LOW      (1u << 4)  /* Bit 4: Áp PV thấp (trời râm/tối — KHÔNG phải lỗi hỏng máy) */
#define MPPT_FLAG_ERR_CHG_OVERVOLT (1u << 5)  /* Bit 5: Điện áp sạc quá cao */
#define MPPT_FLAG_FAST_CHG         (1u << 6)  /* Bit 6: Sạc nhanh (Fast charging) */
#define MPPT_FLAG_EQUALIZE_CHG     (1u << 7)  /* Bit 7: Sạc cân bằng (Uniformly charging) */
#define MPPT_FLAG_FLOAT_CHG        (1u << 8)  /* Bit 8: Sạc thả nổi (Float charge) */
#define MPPT_FLAG_MPPT_TRACKING    (1u << 9)  /* Bit 9: Đang dò đỉnh công suất cực đại MPPT */
#define MPPT_FLAG_STANDBY          (1u << 15) /* Bit 15: Chế độ chờ (Standby) */

/* Mặt nạ các lỗi bảo vệ thực sự cần cảnh báo người vận hành (loại trừ Bit 4 áp PV thấp ban đêm) */
#define MPPT_ALARM_FAULT_MASK      (MPPT_FLAG_ERR_INT_OVERTEMP | MPPT_FLAG_ERR_BAT_OVERTEMP | \
                                    MPPT_FLAG_ERR_DC_LOAD_OC   | MPPT_FLAG_ERR_PV_OVERVOLT  | \
                                    MPPT_FLAG_ERR_CHG_OVERVOLT)
#define MPPT_ACTIVE_CHARGE_MASK    (MPPT_FLAG_FAST_CHG | MPPT_FLAG_EQUALIZE_CHG | \
                                    MPPT_FLAG_FLOAT_CHG | MPPT_FLAG_MPPT_TRACKING)

/* Dữ liệu giải mã trực tiếp 20 thanh ghi 40001..40020 */
typedef struct {
    uint8_t  valid;
    uint8_t  slave_id;          /* 40001: 1..127 */
    uint8_t  device_type;       /* 40002: 0x01 = MPPT Controller */
    uint8_t  dc_output_state;   /* 40003: 0=OFF, 1=ON */
    uint8_t  battery_type;      /* 40007: 0=Lead-acid, 1=GEL, 2=LiFePO4, 3=Li-ion, 4=User */
    uint16_t status_flags;      /* 40004: Bitmap trạng thái sạc & cảnh báo */
    uint16_t chg_volt_pct;      /* 40005: % */
    uint16_t chg_curr_pct;      /* 40006: % */
    uint16_t eq_volt_dV;        /* 40008: 0.1 V */
    uint16_t float_volt_dV;     /* 40009: 0.1 V */
    uint16_t dischg_lim_dV;     /* 40010: 0.1 V */
    uint16_t chg_curr_lim_dA;   /* 40011: 0.1 A */
    uint16_t pv_volt_dV;        /* 40012: Điện áp PV đầu vào (0.1 V) */
    uint16_t chg_volt_dV;       /* 40013: Điện áp sạc (0.1 V) */
    uint16_t chg_curr_dA;       /* 40014: Dòng sạc (0.1 A) */
    uint16_t batt_volt_dV;      /* 40015: Điện áp ắc quy/pin (0.1 V) */
    uint16_t dc_load_curr_dA;   /* 40016: Dòng ngõ ra tải DC (0.1 A) */
    int16_t  module_temp_C;     /* 40017: Nhiệt độ bo công suất MPPT (°C) */
    int16_t  batt_temp_C;       /* 40018: Nhiệt độ cảm biến pin ngoài (°C) */
    uint32_t total_energy_Wh;   /* 40019(Hi)..40020(Lo): Tổng điện năng phát (Wh) */
    uint32_t update_cnt;
    uint32_t last_rx_tick;
    uint16_t regs[20];
} mppt_live_data_t;

/* Biến chẩn đoán gọn nhẹ qua SWD */
typedef struct {
    uint32_t tx_frames_sent;
    uint32_t rx_bytes_total;
    uint32_t rx_valid_frames;
    uint32_t rx_crc_err_frames;
    uint32_t uart_err_cnt;
    uint32_t tx_watchdog_resets;
    mppt_live_data_t live;
} mppt_diag_t;

extern volatile mppt_diag_t g_mppt_diag;

/* Bản chụp nguyên tử (atomic snapshot) phục vụ Modbus FC04, Hộp đen SD CSV và Gói 4G MQTT */
typedef struct {
    bool     ever_seen;
    bool     online;
    bool     comm_lost;        /* true khi đã từng kết nối rồi đứt >4.5s, hoặc sau 8s từ lúc boot chưa thấy */
    uint8_t  slave_id;
    uint8_t  dc_output_state;
    uint8_t  battery_type;     /* 0=Lead-acid, 1=GEL, 2=LiFePO4, 3=Li-ion, 4=User */
    uint16_t status_flags;     /* Raw 40004 */
    uint16_t fault_flags;      /* status_flags & MPPT_ALARM_FAULT_MASK */
    uint16_t pv_volt_dV;       /* 0.1 V */
    uint16_t chg_volt_dV;      /* 0.1 V */
    uint16_t chg_curr_dA;      /* 0.1 A */
    uint16_t batt_volt_dV;     /* 0.1 V */
    uint16_t dc_load_curr_dA;  /* 0.1 A */
    uint32_t power_W;          /* Công suất sạc tức thời (W) = round(chg_V * chg_A) */
    int16_t  module_temp_C;    /* °C */
    int16_t  batt_temp_C;      /* °C */
    uint32_t total_energy_Wh;  /* Tổng sản lượng điện mặt trời tích lũy (Wh) */
    uint16_t eq_volt_dV;       /* 0.1 V */
    uint16_t float_volt_dV;    /* 0.1 V */
    uint16_t dischg_lim_dV;    /* 0.1 V */
    uint16_t chg_curr_lim_dA;  /* 0.1 A */
    uint16_t age_ms;           /* Tuổi gói hợp lệ gần nhất (ms), 0xFFFF nếu chưa có / >65535 */
    uint32_t update_cnt;
} mppt_snapshot_t;

void MpptMaster_Init(UART_HandleTypeDef *huart);
void MpptMaster_Task(void);
void MpptMaster_CaptureSnapshot(mppt_snapshot_t *out);
void MpptMaster_UartIsr(UART_HandleTypeDef *huart);

#ifdef __cplusplus
}
#endif

#endif /* MPPT_MASTER_H_ */
