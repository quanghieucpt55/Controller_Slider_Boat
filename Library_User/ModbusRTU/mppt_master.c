/*
 * mppt_master.c
 * Modbus RTU Master cố định cho Bộ sạc Năng lượng Mặt trời MPPT (Header A2/B2)
 *
 * Cấu hình cố định:
 *   - Ngoại vi: USART1 phần cứng (PA9 = USART1_TX, PA10 = USART1_RX Pull-up)
 *   - Tốc độ:   2400 bps, 8N1 (khởi tạo 1 lần từ MX_USART1_UART_Init, giữ hoạt động liên tục)
 *   - Khung hỏi cố định mỗi 1 giây: 01 03 00 00 00 14 45 C5 (Slave 1, FC03, 20 thanh ghi 0x0000..0x0013)
 *   - Khung đáp chuẩn: 45 byte ([01][03][28][40B Data][CRC16_LE], ~188 ms trên đường dây 2400 bps)
 */

#include "mppt_master.h"
#include <string.h>

volatile mppt_diag_t g_mppt_diag;

static UART_HandleTypeDef *s_huart = NULL;

#define MPPT_POLL_ONLINE_MS        (1000u) /* Chu kỳ hỏi 1 Hz khi đang ONLINE */
#define MPPT_POLL_OFFLINE_MS       (600u)  /* Chu kỳ hỏi nhanh khi chờ bật nguồn MPPT */
#define MPPT_FIRST_BYTE_TIMEOUT_MS (240u)  /* Chờ byte đầu tiên sau khi phát xong lệnh */
#define MPPT_IDLE_EOF_MS           (32u)   /* Khoảng lặng kết thúc khung (~7.5 ký tự @ 2400 bps) */
#define MPPT_MAX_FRAME_MS          (650u)  /* Giới hạn tổng thời gian thu 1 khung 45 byte */
#define MPPT_TX_WATCHDOG_MS        (150u)  /* 8 byte @ 2400 bps = 33.3 ms -> >150 ms là kẹt TX */

#define MPPT_RX_RING_SIZE          (256u)
static volatile uint8_t  s_rx_ring[MPPT_RX_RING_SIZE];
static volatile uint16_t s_rx_head = 0u;
static volatile uint16_t s_rx_tail = 0u;
static volatile uint32_t s_last_rx_byte_tick = 0u;

static uint8_t           s_tx_buf[8];
static volatile uint8_t  s_tx_len = 0u;
static volatile uint8_t  s_tx_idx = 0u;
static volatile uint8_t  s_tx_busy = 0u;
static volatile uint32_t s_tx_start_tick = 0u;
static volatile uint32_t s_tx_done_tick = 0u;

static uint8_t           s_frame_buf[128];
static uint16_t          s_frame_len = 0u;
static uint8_t           s_waiting_reply = 0u;
static uint32_t          s_last_poll_done_tick = 0u;

static uint16_t mppt_crc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFu;
    for (uint16_t pos = 0u; pos < len; pos++) {
        crc ^= (uint16_t)data[pos];
        for (uint8_t i = 0u; i < 8u; i++) {
            if ((crc & 0x0001u) != 0u) {
                crc >>= 1u;
                crc ^= 0xA001u;
            } else {
                crc >>= 1u;
            }
        }
    }
    return crc;
}

static void mppt_arm_usart1_rx(void)
{
    if ((s_huart == NULL) || (s_huart->Instance == NULL)) {
        return;
    }
    volatile uint32_t sr = READ_REG(s_huart->Instance->SR);
    volatile uint32_t dr = READ_REG(s_huart->Instance->DR);
    (void)sr;
    (void)dr;
    __HAL_UART_ENABLE_IT(s_huart, UART_IT_RXNE);
}

static void mppt_recover_usart1(void)
{
    if (s_huart == NULL) {
        return;
    }
    s_tx_busy = 0u;
    s_tx_idx  = 0u;
    s_tx_len  = 0u;
    (void)HAL_UART_DeInit(s_huart);
    s_huart->gState  = HAL_UART_STATE_RESET;
    s_huart->RxState = HAL_UART_STATE_RESET;
    (void)HAL_UART_Init(s_huart);
    mppt_arm_usart1_rx();
}

static void mppt_flush_rx(void)
{
    s_rx_tail = s_rx_head;
    s_frame_len = 0u;
}

static void mppt_pull_rx_ring(void)
{
    while (s_rx_tail != s_rx_head) {
        uint8_t b = s_rx_ring[s_rx_tail];
        s_rx_tail = (uint16_t)((s_rx_tail + 1u) % MPPT_RX_RING_SIZE);
        if (s_frame_len < sizeof(s_frame_buf)) {
            s_frame_buf[s_frame_len++] = b;
        }
    }
}

static void mppt_send_query(void)
{
    if ((s_huart == NULL) || (s_tx_busy != 0u)) {
        return;
    }

    mppt_flush_rx();

    s_tx_buf[0] = MPPT_MODBUS_SLAVE_ID;
    s_tx_buf[1] = 0x03u;
    s_tx_buf[2] = (uint8_t)((MPPT_REG_START_ADDR >> 8) & 0xFFu);
    s_tx_buf[3] = (uint8_t)(MPPT_REG_START_ADDR & 0xFFu);
    s_tx_buf[4] = (uint8_t)((MPPT_REG_COUNT >> 8) & 0xFFu);
    s_tx_buf[5] = (uint8_t)(MPPT_REG_COUNT & 0xFFu);
    uint16_t crc = mppt_crc16(s_tx_buf, 6u);
    s_tx_buf[6] = (uint8_t)(crc & 0xFFu);
    s_tx_buf[7] = (uint8_t)((crc >> 8) & 0xFFu);

    s_tx_idx = 0u;
    s_tx_len = 8u;
    const uint32_t now = HAL_GetTick();
    s_tx_start_tick = now;
    s_tx_done_tick  = now;
    s_tx_busy       = 1u;

    g_mppt_diag.tx_frames_sent++;

    mppt_arm_usart1_rx();
    __HAL_UART_ENABLE_IT(s_huart, UART_IT_TXE);
}

static void mppt_decode_20_registers(const uint8_t *payload40)
{
    for (uint8_t i = 0u; i < 20u; i++) {
        uint16_t w = ((uint16_t)payload40[i * 2u] << 8) | (uint16_t)payload40[i * 2u + 1u];
        g_mppt_diag.live.regs[i] = w;
    }

    g_mppt_diag.live.slave_id        = (uint8_t)(g_mppt_diag.live.regs[0] & 0xFFu);
    g_mppt_diag.live.device_type     = (uint8_t)(g_mppt_diag.live.regs[1] & 0xFFu);
    g_mppt_diag.live.dc_output_state = (uint8_t)(g_mppt_diag.live.regs[2] & 0xFFu);
    g_mppt_diag.live.status_flags    = g_mppt_diag.live.regs[3];
    g_mppt_diag.live.chg_volt_pct    = g_mppt_diag.live.regs[4];
    g_mppt_diag.live.chg_curr_pct    = g_mppt_diag.live.regs[5];
    g_mppt_diag.live.battery_type    = (uint8_t)(g_mppt_diag.live.regs[6] & 0xFFu);
    g_mppt_diag.live.eq_volt_dV      = g_mppt_diag.live.regs[7];
    g_mppt_diag.live.float_volt_dV   = g_mppt_diag.live.regs[8];
    g_mppt_diag.live.dischg_lim_dV   = g_mppt_diag.live.regs[9];
    g_mppt_diag.live.chg_curr_lim_dA = g_mppt_diag.live.regs[10];
    g_mppt_diag.live.pv_volt_dV      = g_mppt_diag.live.regs[11];
    g_mppt_diag.live.chg_volt_dV     = g_mppt_diag.live.regs[12];
    g_mppt_diag.live.chg_curr_dA     = g_mppt_diag.live.regs[13];
    g_mppt_diag.live.batt_volt_dV    = g_mppt_diag.live.regs[14];
    g_mppt_diag.live.dc_load_curr_dA = g_mppt_diag.live.regs[15];
    g_mppt_diag.live.module_temp_C   = (int16_t)g_mppt_diag.live.regs[16];
    g_mppt_diag.live.batt_temp_C     = (int16_t)g_mppt_diag.live.regs[17];
    g_mppt_diag.live.total_energy_Wh = ((uint32_t)g_mppt_diag.live.regs[18] << 16) |
                                       (uint32_t)g_mppt_diag.live.regs[19];
    g_mppt_diag.live.valid           = 1u;
    g_mppt_diag.live.update_cnt++;
    g_mppt_diag.live.last_rx_tick    = HAL_GetTick();
}

static void mppt_process_response(void)
{
    if (s_frame_len == 0u) {
        return;
    }

    const uint8_t *rx = s_frame_buf;
    uint16_t len = s_frame_len;

    /* Bỏ qua self-echo 8 byte nếu có */
    if ((len >= 8u) && (memcmp(rx, s_tx_buf, 8u) == 0)) {
        rx  += 8u;
        len = (uint16_t)(len - 8u);
    }

    /* Trượt tìm đúng đầu khung [01][03][28...] nếu có 1..3 byte nhiễu lúc MPPT vừa đóng nguồn */
    while ((len > 45u) && !((rx[0] == MPPT_MODBUS_SLAVE_ID) && (rx[1] == 0x03u) && (rx[2] == 40u))) {
        rx++;
        len--;
    }

    if ((len == 45u) && (rx[0] == MPPT_MODBUS_SLAVE_ID) && (rx[1] == 0x03u) && (rx[2] == 40u)) {
        uint16_t calc_crc = mppt_crc16(rx, 43u);
        uint16_t recv_le  = (uint16_t)rx[43] | ((uint16_t)rx[44] << 8);
        if (calc_crc == recv_le) {
            g_mppt_diag.rx_valid_frames++;
            mppt_decode_20_registers(&rx[3]);
            return;
        }
    }

    g_mppt_diag.rx_crc_err_frames++;
}

static bool mppt_reply_window_elapsed(uint32_t now)
{
    if (s_tx_busy != 0u) {
        return false;
    }
    if (s_frame_len == 0u) {
        return ((now - s_tx_done_tick) >= MPPT_FIRST_BYTE_TIMEOUT_MS);
    }
    if ((now - s_last_rx_byte_tick) >= MPPT_IDLE_EOF_MS) {
        return true;
    }
    if ((now - s_tx_done_tick) >= MPPT_MAX_FRAME_MS) {
        return true;
    }
    return false;
}

void MpptMaster_Init(UART_HandleTypeDef *huart)
{
    memset((void *)&g_mppt_diag, 0, sizeof(g_mppt_diag));
    s_huart = huart;
    s_rx_head = 0u;
    s_rx_tail = 0u;
    s_frame_len = 0u;
    s_tx_busy = 0u;
    s_waiting_reply = 0u;
    s_last_poll_done_tick = HAL_GetTick();

    mppt_arm_usart1_rx();
}

void MpptMaster_CaptureSnapshot(mppt_snapshot_t *out)
{
    if (out == NULL) {
        return;
    }

    memset(out, 0, sizeof(*out));
    const uint32_t now = HAL_GetTick();

    mppt_live_data_t lv;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    lv = g_mppt_diag.live;
    if (primask == 0u) {
        __enable_irq();
    }

    if (lv.valid == 0u) {
        out->ever_seen = false;
        out->online    = false;
        out->comm_lost = (now >= 8000u);
        out->age_ms    = 0xFFFFu;
        return;
    }

    const uint32_t elapsed = now - lv.last_rx_tick;
    out->ever_seen = true;
    out->online    = (elapsed <= MPPT_LINK_TIMEOUT_MS);
    out->comm_lost = !out->online;
    out->age_ms    = (elapsed > 0xFFFEu) ? 0xFFFEu : (uint16_t)elapsed;

    out->slave_id        = lv.slave_id;
    out->dc_output_state = lv.dc_output_state;
    out->battery_type    = lv.battery_type;
    out->eq_volt_dV      = lv.eq_volt_dV;
    out->float_volt_dV   = lv.float_volt_dV;
    out->dischg_lim_dV   = lv.dischg_lim_dV;
    out->chg_curr_lim_dA = lv.chg_curr_lim_dA;
    out->total_energy_Wh = lv.total_energy_Wh;
    out->update_cnt      = lv.update_cnt;

    if (out->online) {
        out->status_flags    = lv.status_flags;
        out->fault_flags     = (uint16_t)(lv.status_flags & MPPT_ALARM_FAULT_MASK);
        out->pv_volt_dV      = lv.pv_volt_dV;
        out->chg_volt_dV     = lv.chg_volt_dV;
        out->chg_curr_dA     = lv.chg_curr_dA;
        out->batt_volt_dV    = lv.batt_volt_dV;
        out->dc_load_curr_dA = lv.dc_load_curr_dA;
        out->power_W         = ((uint32_t)lv.chg_volt_dV * (uint32_t)lv.chg_curr_dA + 50u) / 100u;
        out->module_temp_C   = lv.module_temp_C;
        out->batt_temp_C     = lv.batt_temp_C;
    }
}

void MpptMaster_Task(void)
{
    const uint32_t now = HAL_GetTick();

    /* TX Watchdog phòng kẹt cờ phát phần cứng */
    if ((s_tx_busy != 0u) && ((now - s_tx_start_tick) >= MPPT_TX_WATCHDOG_MS)) {
        g_mppt_diag.tx_watchdog_resets++;
        s_waiting_reply = 0u;
        mppt_recover_usart1();
        s_last_poll_done_tick = now;
        return;
    }

    mppt_pull_rx_ring();

    if (s_waiting_reply == 0u) {
        const bool is_online = (g_mppt_diag.live.valid != 0u) &&
                               ((now - g_mppt_diag.live.last_rx_tick) <= MPPT_LINK_TIMEOUT_MS);
        const uint32_t interval_ms = is_online ? MPPT_POLL_ONLINE_MS : MPPT_POLL_OFFLINE_MS;

        if ((s_tx_busy == 0u) && ((now - s_last_poll_done_tick) >= interval_ms)) {
            mppt_send_query();
            s_waiting_reply = 1u;
        }
    } else if (mppt_reply_window_elapsed(now)) {
        mppt_process_response();
        s_frame_len = 0u;
        s_waiting_reply = 0u;
        s_last_poll_done_tick = now;
    }
}

void MpptMaster_UartIsr(UART_HandleTypeDef *huart)
{
    if ((huart == NULL) || (huart->Instance == NULL)) {
        return;
    }

    uint32_t sr  = READ_REG(huart->Instance->SR);
    uint32_t cr1 = READ_REG(huart->Instance->CR1);

    if ((sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) != 0u) {
        uint8_t b = (uint8_t)(READ_REG(huart->Instance->DR) & 0xFFu);

        if ((sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) != 0u) {
            g_mppt_diag.uart_err_cnt++;
        }

        if (((sr & USART_SR_RXNE) != 0u) && ((sr & (USART_SR_FE | USART_SR_PE)) == 0u)) {
            g_mppt_diag.rx_bytes_total++;
            s_last_rx_byte_tick = HAL_GetTick();
            uint16_t next_head = (uint16_t)((s_rx_head + 1u) % MPPT_RX_RING_SIZE);
            if (next_head != s_rx_tail) {
                s_rx_ring[s_rx_head] = b;
                s_rx_head = next_head;
            }
        }
    }

    if (((sr & USART_SR_TXE) != 0u) && ((cr1 & USART_CR1_TXEIE) != 0u)) {
        if (s_tx_idx < s_tx_len) {
            huart->Instance->DR = s_tx_buf[s_tx_idx++];
        } else {
            __HAL_UART_DISABLE_IT(huart, UART_IT_TXE);
            __HAL_UART_ENABLE_IT(huart, UART_IT_TC);
        }
    }

    if (((sr & USART_SR_TC) != 0u) && ((cr1 & USART_CR1_TCIE) != 0u)) {
        __HAL_UART_DISABLE_IT(huart, UART_IT_TC);
        s_tx_busy = 0u;
        s_tx_done_tick = HAL_GetTick();
    }
}
