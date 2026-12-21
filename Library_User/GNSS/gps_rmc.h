#pragma once
#include <stdint.h>
#include <stddef.h>
#include "gps_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Parser NMEA 0183 cho module Quectel L70 (hỗ trợ GPRMC, GNRMC, GPGGA, GNGGA):
 * - DMA/Task: gom byte không blocking qua gps_rmc_feed_byte()
 * - Main loop: kiểm tra checksum, phân tích câu NMEA và cập nhật timeout 5s qua gps_rmc_process()
 */

void gps_rmc_init(void);

/** Xóa trạng thái định vị & buffer dòng khi thực hiện phần cứng RESET GPS (giữ bộ đếm chẩn đoán). */
void gps_rmc_on_hw_reset(void);

/**
 * Feed 1 byte vào bộ gom câu NMEA.
 * Trả 1 nếu vừa kết thúc 1 dòng NMEA ('\r' hoặc '\n'), ngược lại 0.
 */
int gps_rmc_feed_byte(uint8_t b);

/**
 * Phân tích tất cả các dòng NMEA đã gom trong hàng đợi và kiểm tra timeout 5s.
 * Trả 1 nếu phân tích được ít nhất 1 câu RMC/GGA hợp lệ.
 */
int gps_rmc_process(void);

/** Cập nhật kiểm tra mất truyền thông 5s theo tick hiện tại (ms). */
void gps_rmc_check_timeout(uint32_t now_ms);

/** Lấy gói GPS tương thích cũ (gnss_data_t). Trả 1 nếu có cập nhật mới. */
int gps_rmc_pop(gnss_data_t *out);

/** Xoá cờ dữ liệu mới. */
void gps_rmc_clear_new(void);

/** Đọc snapshot trạng thái & thống kê NMEA hiện tại (không bao gồm bộ đếm tầng UART/GPIO). */
void gps_rmc_get_nmea_diag(gnss_diag_info_t *out, uint32_t now_ms);

#ifdef __cplusplus
}
#endif
