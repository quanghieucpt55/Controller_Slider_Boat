#pragma once
/**
 * Driver giao tiếp GPS Quectel L70 trên USART3 (PB10/PB11) + DMA1_Stream1 Circular + PE15 (GPS_RST):
 * - Nhận dữ liệu liên tục bằng DMA Circular không blocking
 * - Tự động xử lý và khôi phục lỗi phần cứng UART (ORE, FE, NE, PE) mà không dừng DMA
 */

#include "stm32f4xx_hal.h"
#include "gps_types.h"

#ifdef __cplusplus
extern "C" {
#endif

HAL_StatusTypeDef GNSS_UART_DMA_Start(UART_HandleTypeDef *huart);
HAL_StatusTypeDef GNSS_UART_DMA_Stop(void);
void              GNSS_UART_DMA_Task(void);
void              GNSS_UART_DMA_IrqHandler(UART_HandleTypeDef *huart);
void              GNSS_GetDiagInfo(gnss_diag_info_t *out);

#ifdef __cplusplus
}
#endif
