#include "gnss_uart_dma.h"
#include "gps_rmc.h"
#include "main.h"
#include <string.h>

#ifndef GNSS_UART_DMA_RX_BUF_SIZE
#define GNSS_UART_DMA_RX_BUF_SIZE 512u
#endif

static UART_HandleTypeDef *s_gnss_uart = NULL;
static uint8_t             s_rx_buf[GNSS_UART_DMA_RX_BUF_SIZE];
static volatile uint16_t   s_old_pos   = 0u;

static void gnss_start_dma_stream(UART_HandleTypeDef *huart)
{
    if ((huart == NULL) || (huart->hdmarx == NULL)) {
        return;
    }

    uint32_t sr = READ_REG(huart->Instance->SR);
    if ((sr & (USART_SR_PE | USART_SR_FE | USART_SR_NE | USART_SR_ORE)) != 0u) {
        volatile uint32_t dr = READ_REG(huart->Instance->DR);
        (void)dr;
    }

    huart->ErrorCode = HAL_UART_ERROR_NONE;
    s_old_pos = 0u;

    if (HAL_UART_Receive_DMA(huart, s_rx_buf, (uint16_t)sizeof(s_rx_buf)) == HAL_OK) {
        __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
        __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_TC);
    }
}

static void gnss_check_and_recover_uart_dma(void)
{
    UART_HandleTypeDef *huart = s_gnss_uart;
    if ((huart == NULL) || (huart->hdmarx == NULL)) {
        return;
    }

    uint32_t sr = READ_REG(huart->Instance->SR);
    if ((sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) != 0u) {
        volatile uint32_t dr = READ_REG(huart->Instance->DR);
        (void)dr;
    }

    uint8_t dma_en  = ((huart->hdmarx->Instance->CR & DMA_SxCR_EN) != 0u) ? 1u : 0u;
    uint8_t dmar_en = ((huart->Instance->CR3 & USART_CR3_DMAR) != 0u) ? 1u : 0u;
    if (!dma_en || !dmar_en) {
        (void)HAL_UART_DMAStop(huart);
        gnss_start_dma_stream(huart);
    }
}

void GNSS_UART_DMA_IrqHandler(UART_HandleTypeDef *huart)
{
    if ((huart == NULL) || (huart->Instance == NULL)) {
        return;
    }

    uint32_t sr = READ_REG(huart->Instance->SR);
    uint32_t err_mask = (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE);

    if ((sr & err_mask) != 0u) {
        volatile uint32_t dr = READ_REG(huart->Instance->DR);
        (void)dr;
        huart->ErrorCode = HAL_UART_ERROR_NONE;
        return;
    }

    HAL_UART_IRQHandler(huart);
}

static void gnss_uart_dma_consume_new_bytes(void)
{
    UART_HandleTypeDef *huart = s_gnss_uart;
    if ((huart == NULL) || (huart->hdmarx == NULL)) {
        return;
    }

    uint16_t buf_size = (uint16_t)sizeof(s_rx_buf);
    uint16_t ndtr     = (uint16_t)__HAL_DMA_GET_COUNTER(huart->hdmarx);
    if ((ndtr == 0u) || (ndtr > buf_size)) {
        ndtr = buf_size;
    }
    uint16_t new_pos = (uint16_t)(buf_size - ndtr);
    uint16_t old_pos = s_old_pos;

    if (new_pos == old_pos) {
        return;
    }

    if (new_pos > old_pos) {
        for (uint16_t i = old_pos; i < new_pos; i++) {
            (void)gps_rmc_feed_byte(s_rx_buf[i]);
        }
    } else {
        for (uint16_t i = old_pos; i < buf_size; i++) {
            (void)gps_rmc_feed_byte(s_rx_buf[i]);
        }
        for (uint16_t i = 0u; i < new_pos; i++) {
            (void)gps_rmc_feed_byte(s_rx_buf[i]);
        }
    }

    s_old_pos = new_pos;
}

HAL_StatusTypeDef GNSS_UART_DMA_Start(UART_HandleTypeDef *huart)
{
    /* PE15 = LOW mặc định để GPS L70 hoạt động bình thường */
    HAL_GPIO_WritePin(GPS_RST_GPIO_Port, GPS_RST_Pin, GPIO_PIN_RESET);

    if ((huart == NULL) || (huart->hdmarx == NULL)) {
        return HAL_ERROR;
    }

    if (s_gnss_uart != NULL) {
        (void)GNSS_UART_DMA_Stop();
    }

    s_gnss_uart = huart;
    memset(s_rx_buf, 0, sizeof(s_rx_buf));

    gps_rmc_init();
    gnss_start_dma_stream(huart);
    return HAL_OK;
}

HAL_StatusTypeDef GNSS_UART_DMA_Stop(void)
{
    if (s_gnss_uart == NULL) {
        return HAL_OK;
    }

    HAL_StatusTypeDef st = HAL_UART_DMAStop(s_gnss_uart);
    s_gnss_uart = NULL;
    s_old_pos   = 0u;
    return st;
}

void GNSS_UART_DMA_Task(void)
{
    gnss_check_and_recover_uart_dma();
    gnss_uart_dma_consume_new_bytes();
    (void)gps_rmc_process();
}

void GNSS_GetDiagInfo(gnss_diag_info_t *out)
{
    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));
    gps_rmc_get_nmea_diag(out, HAL_GetTick());
}
