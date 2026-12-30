#ifndef _BOAT_LOG_H_
#define _BOAT_LOG_H_

#include <stdint.h>
#include <stdbool.h>
#include "cytypes.h"
#include "realtime.h"

#define TOTAL_EVENT_BOAT_LOG 50

typedef enum e_event_log_t e_event_log_t;
enum e_event_log_t
{
    Pow_Status_Driver = 1,         // Contactor đóng/mở

    Error_BMS,                     // Lỗi BMS
    Error_Driver,                  // Lỗi Driver

    ChDirection_Motor,             // chuyển hướng motor
    Sudden_Acceleration,           // tăng tốc độ đột ngột
    Motor_Status,                  // Kích hoạt phanh

    ChStatus_GPS,                  // Thay đổi trạng thái GPS

    ChState_VCU,                  // Thay đổi trạng thái VCU
    Error_MPPT = 9,               // Lỗi bảo vệ hoặc mất/khôi phục kết nối bộ sạc MPPT Solar (A2/B2)

    /* ĐỢT 1: sự kiện chẩn đoán CAN Slider — CHỈ ghi EVENTS.CSV trên thẻ SD,
     * KHÔNG đẩy vào EEPROM / khung MQTT 8 byte (giữ nguyên định dạng mạng). */
    Evt_Can180_Lost = 20,          // Mất khung 0x180+ID
    Evt_Can180_Recovered = 21,     // 0x180+ID có lại
    Evt_Can280_Lost = 22,          // Mất khung 0x280+ID
    Evt_Can280_Recovered = 23,     // 0x280+ID có lại
    Evt_Driver_DirConflict = 24,   // (forward,reverse)=(1,1): 1=vào, 0=ra
    Evt_Driver_RawErrUnknown = 25, // Mã lỗi thô d[7] lạ (không có trong bảng)
    Evt_Driver_BrakeFb = 26,       // Brake driver báo (J2.24) đổi trạng thái
    Evt_Driver_DirInvalid = 27,    // Chiều ngoài miền {0,1}: 1=vào, 0=ra
    Evt_Driver_RawErrChg = 28,     // Mã lỗi thô d[7] đổi (mã đã biết); value = mã mới
    Evt_Vcu_RelayCmd = 29,         // Lệnh rơ-le VCU đổi: b0 YPC b1 contactor b2 disable_motor

    /* ĐỢT 3: sự kiện hộp đen hệ thống / mạng / hàng đợi — CHỈ ghi EVENTS.CSV trên thẻ SD */
    Evt_System_Boot = 30,          // Khởi động VCU; value = reset_reason bitmask
    Evt_Net_LinkChg = 31,          // Trạng thái MQTT 4G đổi: 1=Online, 0=Offline
    Evt_Queue_Full = 32,           // Cảnh báo đầy hàng đợi sự kiện (không ghi đè im lặng)
};

/* Lưu dữ liệu của các event */
typedef struct {
    uint32_t pow_status;
    uint32_t err_bms;
    uint32_t err_driver;
    uint32_t motor_direc;
    uint32_t rpm_accel;
    uint32_t motor_status;
    uint32_t gps_status;
    uint32_t vcu_state;
    uint32_t err_mppt;
} current_event_data_t;
extern current_event_data_t current_event_data;

typedef struct boat_event_log_t boat_event_log_t;
struct boat_event_log_t
{
    uint8_t date_time[6]; // thời gian xảy ra
    e_event_log_t event; // sự kiện
    uint32_t event_data; // dữ liệu sự kiện
}CY_PACKED_ATTR;


typedef struct boat_package_event_log_t boat_package_event_log_t;
struct boat_package_event_log_t
{
    uint32_t id;
    boat_event_log_t log;
}CY_PACKED_ATTR;

typedef struct {
    int32_t latitude;   // deg*1e7, signed (S/W âm)
    int32_t longitude;  // deg*1e7, signed (S/W âm)
    uint16_t sog;
    uint16_t cog;
    uint8_t state;
} gps_data_t;
extern gps_data_t gpsData;

/** Cập nhật gpsData từ GNSS */
void BoatGPS_Task(void);

/** Tác vụ định kỳ quản lý chuyến đi (gọi trong main loop sau VCU_StateTask) */
void BoatTrip_MainTask(void);

cystatus BoatEventLog_ReadPacket(boat_package_event_log_t * buf,uint8_t pos);

void BoatEventLog_Init(void);
void BoatEventLog_Write(e_event_log_t event,uint32_t event_data);
void BoatEventLog_WriteEx(e_event_log_t event, uint32_t event_data, uint32_t prev_data);
void BoatEventLog_Read(uint8_t * buf,uint32_t buf_size,
                        uint8_t pack_start,uint8_t pack_end);

uint32_t BoatEventLog_GetCurrentPos(void);
uint8_t IsHaveMsgQueueBoatEventLog(void);
uint8_t IsHaveMsgInRomBoatEventLog(void);
uint8_t BoatEventLog_Dequeue(uint8_t * buf);
void BoatEventLog_LoadFromRomToQueue(void);

void BoatEventUpdate(void);

/**
 * Lấy thời gian hiệu lực cho hệ thống Log / FatFs / MQTT:
 * - Ưu tiên 1: currentTime từ RTC DS1302 (hoặc đã đồng bộ từ Server/GPS).
 * - Ưu tiên 2: Giờ vệ tinh GPS L70 quy đổi sang giờ Việt Nam (UTC+7).
 * - Ưu tiên 3: Thời gian Uptime kể từ lúc bật mạch (trả về false để báo chưa có ngày lịch thực).
 */
bool Boat_GetEffectiveTime(realtime_t *out);

/** Đẩy sự kiện lưu bù từ thẻ SD vào hàng đợi gửi MQTT (trả true nếu queue RAM còn chỗ). */
bool BoatEventLog_PushFromOffline(const boat_event_log_t *ev);

#endif
