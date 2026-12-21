#pragma once
#include <stdint.h>
#include "realtime.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Trạng thái GPS nội bộ tương thích HMI / MQTT cũ (gpsData.state):
 * - 0: lỗi/không có dữ liệu (hoặc quá 5s mất truyền thông)
 * - 1: có dữ liệu NMEA nhưng chưa có giờ
 * - 2: đã có giờ UTC hợp lệ nhưng chưa fix tọa độ
 * - 3: định vị hợp lệ
 */
typedef enum
{
    GNSS_STATE_0_ERROR     = 0,
    GNSS_STATE_1_RECV_DATA = 1,
    GNSS_STATE_2_TIME      = 2,
    GNSS_STATE_3_ACTIVE    = 3
} gnss_state_t;

/**
 * Trạng thái GPS chuẩn kiểm thử Modbus FC04 (GPS_STATUS):
 * - 0: Không có dữ liệu / mất truyền thông (> 5s không nhận được NMEA hợp lệ)
 * - 1: Có NMEA hợp lệ nhưng chưa định vị
 * - 2: Đã định vị hợp lệ
 */
typedef enum
{
    GPS_STATUS_NO_DATA = 0,
    GPS_STATUS_NO_FIX  = 1,
    GPS_STATUS_FIXED   = 2
} gps_test_status_t;

#ifndef CY_PACKED_ATTR
  #if defined(__GNUC__)
    #define CY_PACKED_ATTR __attribute__((packed))
  #else
    #define CY_PACKED_ATTR
  #endif
#endif

typedef struct CY_PACKED_ATTR gnss_data_t
{
    uint8_t    haveData;    // 1: định vị hợp lệ, 0: chưa định vị
    uint8_t    state;       // xem gnss_state_t (0..3)
    uint8_t    northSouth;  // 'N'/'S'
    uint8_t    eastWest;    // 'E'/'W'
    realtime_t dateTime;    // thời gian UTC
    uint32_t   latitude;    // abs(lat)*1e7 (độ)
    uint32_t   longitude;   // abs(lon)*1e7 (độ)
    uint32_t   speed;       // km/h*100
    uint32_t   cog;         // độ*100
} gnss_data_t;

/**
 * Cấu trúc dữ liệu đầy đủ phục vụ điều khiển, telemetry và Modbus FC04 kiểm thử L70.
 */
typedef struct
{
    uint16_t status;          /* 0: Không dữ liệu, 1: Có NMEA chưa fix, 2: Đã fix */
    uint32_t rx_count;        /* Tổng số byte UART3 nhận được */
    uint32_t nmea_count;      /* Tổng số bản tin NMEA hợp lệ checksum */
    uint16_t rmc_count;       /* Số bản tin GPRMC/GNRMC hợp lệ */
    uint16_t gga_count;       /* Số bản tin GPGGA/GNGGA hợp lệ */
    uint16_t checksum_err;    /* Số bản tin NMEA sai checksum */
    uint16_t uart_err;        /* Số lỗi phần cứng UART3 (ORE/FE/NE/PE) */
    uint16_t satellites;      /* Số vệ tinh đang sử dụng */
    uint16_t fix_quality;     /* Fix Quality từ GGA (0=Invalid, 1=GPS, 2=DGPS...) */
    uint16_t speed_kmh_x10;   /* Vận tốc * 10 (0.1 km/h) */
    uint16_t speed_kmh_x100;  /* Vận tốc * 100 (0.01 km/h) */
    int32_t  lat_deg_1e6;     /* Vĩ độ * 1,000,000 (N dương, S âm) */
    int32_t  lon_deg_1e6;     /* Kinh độ * 1,000,000 (E dương, W âm) */
    int32_t  lat_deg_1e7;     /* Vĩ độ * 10,000,000 (N dương, S âm) */
    int32_t  lon_deg_1e7;     /* Kinh độ * 10,000,000 (E dương, W âm) */
    uint16_t course_deg_x10;  /* Hướng di chuyển * 10 (0.1 độ) */
    uint16_t course_deg_x100; /* Hướng di chuyển * 100 (0.01 độ) */
    uint16_t hdop_x100;       /* HDOP * 100 */
    uint16_t utc_hour;        /* Giờ UTC (0..23) */
    uint16_t utc_minute;      /* Phút UTC (0..59) */
    uint16_t utc_second;      /* Giây UTC (0..59) */
    uint16_t utc_day;         /* Ngày UTC (1..31) */
    uint16_t utc_month;       /* Tháng UTC (1..12) */
    uint16_t utc_year;        /* Năm UTC (2000..2099) */
    uint8_t  utc_time_valid;  /* 1: Đã nhận giờ UTC hợp lệ */
    uint8_t  utc_date_valid;  /* 1: Đã nhận ngày UTC hợp lệ */
    uint16_t rx_age_sec;      /* Số giây từ lần nhận NMEA hợp lệ gần nhất (0xFFFF nếu chưa có) */
    uint16_t heartbeat;       /* Tăng mỗi khi nhận 1 bản tin NMEA hợp lệ */
    uint16_t rst_state;       /* Trạng thái chân PE15 (0=LOW, 1=HIGH) */
    uint16_t last_rx_byte;    /* Byte UART3 nhận gần nhất */
    uint8_t  legacy_state;    /* 0..3 tương thích gpsData.state */
} gnss_diag_info_t;

#ifdef __cplusplus
}
#endif
