/*
 * control_trace.c — kịch bản điều khiển xác định (deterministic) dùng CHUNG cho
 * bản GỐC (git HEAD trước Đợt 1) và bản SỬA. Chỉ dùng API/biến cũ để cả hai bản biên dịch được.
 * In dấu vết lệnh đầu ra (rơ-le), trạng thái VCU, cờ lỗi, số khung TX và các khung Modbus FC04 cũ
 * (thanh ghi 0..159) để so sánh từng byte.
 *
 * scenario 0: chạy bình thường (khóa 2 nấc, ga có sẵn lúc khởi động -> interlock, 72V, tiến/lùi, tắt khóa)
 * scenario 1: sau khi chạy bình thường, 0x180 thật ngừng nhưng khung 0x180 DLC=4 (hỏng) vẫn đến
 */
#include <stdio.h>
#include <string.h>
#include "stm32f4xx_hal.h"
#include "main.h"
#include "Can_Slider.h"
#include "VCU_State.h"
#include "jikong_can.h"
#include "modbus_slave_base.h"
#include "modbus_msg_handle.h"

static uint8_t s_req[8];
static uint8_t s_resp[600];

static void ct_rx(uint32_t id, uint32_t dlc, const uint8_t *d)
{
    memset(&mock_rx_hdr, 0, sizeof(mock_rx_hdr));
    mock_rx_hdr.StdId = id;
    mock_rx_hdr.IDE = CAN_ID_STD;
    mock_rx_hdr.RTR = CAN_RTR_DATA;
    mock_rx_hdr.DLC = dlc;
    memcpy(mock_rx_data, d, 8);
    mock_rx_fill = 1u;
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
    mock_rx_fill = 0u;
}

static void ct_send_driver(uint8_t fwd, uint8_t rev, uint16_t rpm, uint8_t thr, uint16_t volt_dv, uint8_t err)
{
    uint8_t a[8] = { fwd, rev, 0, (uint8_t)(rpm >> 8), (uint8_t)rpm, 65, 65, err };
    uint8_t b[8] = { (uint8_t)(volt_dv >> 8), (uint8_t)volt_dv, 0, 10, 0, thr, 0, 0 };
    ct_rx(0x180u, 8u, a);
    ct_rx(0x280u, 8u, b);
}

static void ct_mb_read(uint16_t start, uint16_t qty, FILE *out)
{
    Packet_Modbus_Slaver pkt;
    memset(&pkt, 0, sizeof(pkt));
    s_req[0] = 1u; s_req[1] = 4u;
    s_req[2] = (uint8_t)(start >> 8); s_req[3] = (uint8_t)start;
    s_req[4] = (uint8_t)(qty >> 8);   s_req[5] = (uint8_t)qty;
    {
        const uint16_t crc = ModbusSlaver_CalculateCRC(s_req, 8);
        s_req[6] = (uint8_t)(crc >> 8); s_req[7] = (uint8_t)crc;
    }
    pkt.id_slaver = 1u;
    pkt.buf_recv = s_req; pkt.len_buf_recv = 8u; pkt.size_buf_recv = 8u;
    pkt.buf_resp = s_resp; pkt.size_buf_resp = sizeof(s_resp);
    pkt.OnMessageRecvHandle = SlaverSerial_MessageHandle;
    pkt.systemInforRefresh = SlaverSerial_Update;
    if (ModbusSlaver_DecodeMsg(&pkt) != SUCCESSFUL) {
        fprintf(out, "MB decode FAIL\n");
        return;
    }
    Slaver_Do(&pkt);
    Slaver_PrepareRespond(&pkt);
    fprintf(out, "MB %u %u len=%u:", (unsigned)start, (unsigned)qty, (unsigned)pkt.len_buf_resp);
    for (uint16_t i = 0; i < pkt.len_buf_resp; i++) {
        fprintf(out, "%02X", s_resp[i]);
    }
    fprintf(out, "\n");
}

typedef struct {
    int st, ypc, ctr, dis, ksi, lvl, lost, sok, ilk, crit, sysf, dir, thr, v10, rpm;
    unsigned long rx_tick;
    unsigned tx;
} ct_rec_t;

static void ct_rec(ct_rec_t *r)
{
    r->st = (int)vcu_state;
    r->ypc = vcu_ctx.outputs.ypc_on;
    r->ctr = vcu_ctx.outputs.contactor_on;
    r->dis = vcu_ctx.outputs.disable_motor;
    r->ksi = vcu_ctx.inputs.KSI;
    r->lvl = (int)vcu_ctx.inputs.ignition_level;
    r->lost = vcu_ctx.inputs.driver_can_lost;
    r->sok = vcu_ctx.inputs.slider_ok;
    r->ilk = vcu_ctx.accel_safety_interlock_active;
    r->crit = vcu_ctx.critical_fault_active;
    r->sysf = vcu_ctx.system_fault_active;
    r->dir = can_slider.motor_direc;
    r->thr = can_slider.slider_2.thr_Val;
    r->v10 = (int)(can_slider.slider_2.battery_voltage * 10.0f + 0.5f);
    r->rpm = can_slider.slider_1.motor_rpm;
    r->rx_tick = can_slider.last_rx_tick;
    r->tx = mock_can_tx_count;
}

void control_trace_run(int scenario, FILE *out)
{
    ct_rec_t prev, cur;
    uint16_t volt = 757u;
    uint8_t thr = 30u, fwd = 0u, rev = 0u;
    uint16_t rpm = 0u;
    bool junk_mode = false, driver_stop = false;

    memset(&prev, 0xFF, sizeof(prev));
    mock_tick_ms = 0u;
    mock_gpio_port[0].IDR = 0xFFFFu;
    bms.batt1.voltage_V = 75.3f;
    bms.batt1.soc_percent = 80;
    mock_can_tx_count = 0u;
    VCU_StateInit();

    const uint32_t end_tick = (scenario == 0) ? 26000u : 14000u;
    for (uint32_t t = 0; t <= end_tick; t++) {
        mock_tick_ms = t;

        if (t == 50u)    mock_gpio_port[0].IDR &= ~(uint32_t)GPIO_PIN_5; /* nấc 1 ON */
        if (t == 3200u)  mock_gpio_port[0].IDR &= ~(uint32_t)GPIO_PIN_4; /* nấc 2 ON */
        if (t == 8000u)  thr = 0u;                                       /* nhả ga -> hết interlock */
        if (scenario == 0) {
            if (t == 12000u) volt = 710u;   /* 71.0 V < 72 V */
            if (t == 12500u) volt = 757u;
            if (t == 16000u) { thr = 40u; fwd = 1u; rpm = 1500u; }
            if (t == 17000u) { thr = 0u;  fwd = 0u; rpm = 0u; }
            if (t == 19000u) mock_gpio_port[0].IDR |= GPIO_PIN_4;       /* rời nấc 2 */
            if (t == 23000u) mock_gpio_port[0].IDR |= GPIO_PIN_5;       /* tắt khóa */
        } else {
            if (t == 9000u) { driver_stop = true; junk_mode = true; }
        }

        if (vcu_ctx.outputs.contactor_on && ((t % 100u) == 7u)) {
            if (!driver_stop) {
                ct_send_driver(fwd, rev, rpm, thr, volt, 0u);
            } else if (junk_mode) {
                const uint8_t j[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };
                ct_rx(0x180u, 4u, j); /* khung 0x180 DLC=4 (hỏng) */
            }
        }

        VCU_StateTask();

        ct_rec(&cur);
        if (memcmp(&cur, &prev, sizeof(cur)) != 0 && (cur.st != prev.st || cur.ypc != prev.ypc ||
            cur.ctr != prev.ctr || cur.dis != prev.dis || cur.ksi != prev.ksi || cur.lvl != prev.lvl ||
            cur.lost != prev.lost || cur.sok != prev.sok || cur.ilk != prev.ilk || cur.crit != prev.crit ||
            cur.sysf != prev.sysf || cur.dir != prev.dir || cur.thr != prev.thr || cur.tx != prev.tx)) {
            fprintf(out, "T=%lu st=%d ypc=%d ctr=%d dis=%d ksi=%d lvl=%d lost=%d sok=%d ilk=%d crit=%d sys=%d dir=%d thr=%d v10=%d rpm=%d tx=%u\n",
                    (unsigned long)t, cur.st, cur.ypc, cur.ctr, cur.dis, cur.ksi, cur.lvl, cur.lost, cur.sok,
                    cur.ilk, cur.crit, cur.sysf, cur.dir, cur.thr, cur.v10, cur.rpm, cur.tx);
        }
        prev = cur;

        if ((t % 3000u) == 1500u) {
            fprintf(out, "T=%lu GPIOE_ODR=%04lX rx_tick=%lu\n", (unsigned long)t,
                    (unsigned long)mock_gpio_port[4].ODR, (unsigned long)can_slider.last_rx_tick);
            ct_mb_read(0u, 100u, out);
            ct_mb_read(100u, 60u, out);
        }
    }
    fprintf(out, "END tx_count=%u\n", (unsigned)mock_can_tx_count);
}
