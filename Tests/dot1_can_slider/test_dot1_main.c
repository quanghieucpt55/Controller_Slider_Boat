/*
 * test_dot1_main.c — kiểm thử ngoại tuyến ĐỢT 1 trên PC.
 * Biên dịch cùng MÃ FIRMWARE THẬT: Can_Slider.c, VCU_State.c, modbus_slave_base.c, modbus_msg_handle.c
 * (HAL/tick giả). KHÔNG có parser thứ hai. Không phát CAN ra thiết bị.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "stm32f4xx_hal.h"
#include "main.h"
#include "Can_Slider.h"
#include "VCU_State.h"
#include "modbus_slave_base.h"
#include "modbus_slave_define.h"
#include "modbus_msg_handle.h"

static int g_pass = 0, g_fail = 0;
#define CHECK(c) do { if (c) { g_pass++; } else { g_fail++; printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)
#define CHECK_EQ(a, b) do { unsigned long long _a = (unsigned long long)(a), _b = (unsigned long long)(b); \
    if (_a == _b) { g_pass++; } else { g_fail++; printf("  FAIL %s:%d: %s == %s  (got %llu / 0x%llX, want %llu / 0x%llX)\n", __FILE__, __LINE__, #a, #b, _a, _a, _b, _b); } } while (0)
#define TEST(name) printf("[TEST] %s\n", name)

/* ------------------------------------------------------------------ helpers */
static void reset_all(uint32_t start_tick)
{
    mock_tick_ms = start_tick;
    mock_irq_masked = false;
    mock_irq_mask_calls = 0u;
    mock_rx_fail = false;
    mock_rx_fill = 0u;
    mock_can_tx_count = 0u;
    mock_hmi_online = true;
    mock_gpio_port[0].IDR = 0xFFFFu;
    memset(&bms, 0, sizeof(bms));
    Can_Slider_Init(&hcan1);
    VCU_StateInit();
}

static void inject(CAN_HandleTypeDef *h, uint32_t std, uint32_t ide, uint32_t rtr, uint32_t dlc, const uint8_t *d)
{
    memset(&mock_rx_hdr, 0, sizeof(mock_rx_hdr));
    mock_rx_hdr.StdId = std;
    mock_rx_hdr.ExtId = std;
    mock_rx_hdr.IDE = ide;
    mock_rx_hdr.RTR = rtr;
    mock_rx_hdr.DLC = dlc;
    memcpy(mock_rx_data, d, 8);
    mock_rx_fill = 1u;
    HAL_CAN_RxFifo0MsgPendingCallback(h);
    mock_rx_fill = 0u;
}
static void f180(const uint8_t *d) { inject(&hcan1, 0x180u, CAN_ID_STD, CAN_RTR_DATA, 8u, d); }
static void f280(const uint8_t *d) { inject(&hcan1, 0x280u, CAN_ID_STD, CAN_RTR_DATA, 8u, d); }

/* 0x180: fwd,rev,brake, rpm (big-endian như firmware thật), mt, ct, err */
static const uint8_t *D180(uint8_t fwd, uint8_t rev, uint8_t br, uint16_t rpm, uint8_t err)
{
    static uint8_t b[8];
    b[0] = fwd; b[1] = rev; b[2] = br; b[3] = (uint8_t)(rpm >> 8); b[4] = (uint8_t)rpm; b[5] = 80u; b[6] = 70u; b[7] = err;
    return b;
}
/* 0x280: volt(dV) BE, curr BE, mode, thr */
static const uint8_t *D280(uint16_t volt_dv, uint16_t curr, uint8_t mode, uint8_t thr)
{
    static uint8_t b[8];
    b[0] = (uint8_t)(volt_dv >> 8); b[1] = (uint8_t)volt_dv; b[2] = (uint8_t)(curr >> 8); b[3] = (uint8_t)curr;
    b[4] = mode; b[5] = thr; b[6] = 0u; b[7] = 0u;
    return b;
}

static Can_Slider_Snapshot_t snap(void)
{
    Can_Slider_Snapshot_t s;
    Can_Slider_CaptureSnapshot(&s);
    return s;
}

static Can_Slider_VcuObsInput_t obs_active(void)
{
    Can_Slider_VcuObsInput_t o;
    memset(&o, 0, sizeof(o));
    o.ksi_active = true;
    o.ign_level1_active = true;
    o.ign_level2_active = true;
    o.cmd_ypc_on = true;
    o.cmd_contactor_on = true;
    o.cmd_disable_motor = false;
    o.vcu_state = 2u;
    o.contactor_on_tick = 0u;
    o.startup_grace_ms = 0u; /* coi như đã qua ân hạn khởi động -> ACTIVE_EXPECTED */
    return o;
}

static uint32_t count_evt(uint8_t type)
{
    uint32_t n = 0u;
    const uint32_t last = Can_Slider_EvtLog_GetLastSeq();
    for (uint32_t q = 1u; q <= last; q++) {
        Can_Slider_DiagEvent_t e;
        if (Can_Slider_EvtLog_Get(q, &e) && (e.type == type)) {
            n++;
        }
    }
    return n;
}

/* Chạy tác vụ chẩn đoán theo bước step_ms, gửi khung mỗi 100 ms nếu bật */
static void run_until(uint32_t end, uint32_t step, int send180, int send280, const uint8_t *d180, const uint8_t *d280)
{
    const Can_Slider_VcuObsInput_t o = obs_active();
    while (mock_tick_ms < end) {
        mock_tick_ms += step;
        if ((mock_tick_ms / 100u) != ((mock_tick_ms - step) / 100u)) { /* vừa vượt mốc 100 ms */
            if (send180) f180(d180);
            if (send280) f280(d280);
        }
        Can_Slider_DiagnosticTask(&o);
    }
}

static uint16_t crc16(const uint8_t *p, size_t n)
{
    uint16_t c = 0xFFFFu;
    for (size_t i = 0; i < n; i++) {
        c ^= p[i];
        for (int k = 0; k < 8; k++) c = (c & 1u) ? (uint16_t)((c >> 1) ^ 0xA001u) : (uint16_t)(c >> 1);
    }
    return c;
}

static uint8_t s_req[8], s_resp[600];
static uint16_t s_resp_len;
static int mb_read(uint16_t start, uint16_t qty)
{
    Packet_Modbus_Slaver pkt;
    memset(&pkt, 0, sizeof(pkt));
    s_req[0] = 1u; s_req[1] = 4u;
    s_req[2] = (uint8_t)(start >> 8); s_req[3] = (uint8_t)start;
    s_req[4] = (uint8_t)(qty >> 8);   s_req[5] = (uint8_t)qty;
    const uint16_t c = crc16(s_req, 6);
    s_req[6] = (uint8_t)(c & 0xFFu); s_req[7] = (uint8_t)(c >> 8); /* Modbus: CRC low trước */
    pkt.id_slaver = 1u;
    pkt.buf_recv = s_req; pkt.len_buf_recv = 8u; pkt.size_buf_recv = 8u;
    pkt.buf_resp = s_resp; pkt.size_buf_resp = sizeof(s_resp);
    pkt.OnMessageRecvHandle = SlaverSerial_MessageHandle;
    pkt.systemInforRefresh = SlaverSerial_Update;
    if (ModbusSlaver_DecodeMsg(&pkt) != SUCCESSFUL) return 0;
    Slaver_Do(&pkt);
    Slaver_PrepareRespond(&pkt);
    s_resp_len = pkt.len_buf_resp;
    return 1;
}
static uint16_t rg(uint16_t idx) /* đọc thanh ghi thứ idx trong phản hồi hiện tại */
{
    return (uint16_t)(((uint16_t)s_resp[3 + 2 * idx] << 8) | s_resp[4 + 2 * idx]);
}

/* ------------------------------------------------------------------ tests */
static void test_boot(void)
{
    TEST("1. Vua bat nguon: chua nhan gi -> KHONG suy ra N / ga 0 / khong loi");
    reset_all(5000u);
    Can_Slider_Snapshot_t s = snap();
    CHECK_EQ(s.ch180_state, SLIDER_CH_NEVER_RX);
    CHECK_EQ(s.ch280_state, SLIDER_CH_NEVER_RX);
    CHECK_EQ(s.age_180_ms, 0xFFFFu);
    CHECK_EQ(s.age_280_ms, 0xFFFFu);
    CHECK_EQ(s.thr_raw_report, 0xFFFFu);
    CHECK_EQ(s.thr_last_good, 0xFFFFu);
    CHECK_EQ(s.dir_state, SLIDER_DIR_LOST);
    CHECK_EQ(s.brake_state, SLIDER_BRAKE_LOST);
    CHECK_EQ(s.drv_err_class, SLIDER_DRV_ERR_LOST);
    CHECK_EQ(s.quality_flags, 0u);
    CHECK_EQ(s.pair_skew_ms, 0xFFFFu);
    CHECK(!Can_Slider_IsAlive(1000u));
    CHECK(!mock_irq_masked);
    /* thông tin: parser cũ để motor_direc=0 (=N) và ga=0 khi chưa nhận gì */
    CHECK_EQ(can_slider.motor_direc, 0u);
    CHECK_EQ(can_slider.slider_2.thr_Val, 0u);
}

static void test_first_rx_tick0(void)
{
    TEST("2. Nhan khung dau tien o tick = 0 (khong dung tick==0 lam dau chua nhan)");
    reset_all(0u);
    f180(D180(0, 0, 0, 0, 0));
    Can_Slider_Snapshot_t s = snap();
    CHECK(s.quality_flags & SLIDER_QF_CH180_EVER_RX);
    CHECK_EQ(s.ch180_state, SLIDER_CH_FRESH_VALID);
    CHECK_EQ(s.age_180_ms, 0u);
    CHECK_EQ(s.ch280_state, SLIDER_CH_NEVER_RX);
    /* Duong dieu khien CU van dung last_rx_tick==0 lam 'chua nhan' -> IsAlive sai o tick 0 (rui ro con lai, KHONG sua) */
    CHECK(!Can_Slider_IsAlive(1000u));
    CHECK_EQ(can_slider.last_rx_tick, 0u);
}

static void test_reference_vectors(void)
{
    TEST("3. Vector tham khao cua prompt qua parser firmware that + vector tuong duong big-endian");
    reset_all(1000u);
    const uint8_t r180[8] = {0x01, 0x00, 0x00, 0xB8, 0x0B, 0x50, 0x46, 0x00};
    const uint8_t r280[8] = {0xD0, 0x02, 0x7B, 0x00, 0x01, 0x25, 0x00, 0x00};
    f180(r180);
    f280(r280);
    Can_Slider_Snapshot_t s = snap();
    CHECK_EQ(s.dir_state, SLIDER_DIR_FORWARD);
    CHECK_EQ(s.raw_control_mode, 1u);
    CHECK_EQ(s.thr_raw_report, 37u);
    CHECK_EQ(s.motor_temp_C, 40);
    CHECK_EQ(s.controller_temp_C, 30);
    CHECK(!(s.quality_flags & SLIDER_QF_THR_PCT_VERIFIED)); /* khong bao 37% */
    /* Macro GET_U16_LE cua firmware thuc la BIG-endian: B8 0B -> 0xB80B (khac vi du little-endian cua prompt = 3000) */
    printf("  [thong tin] vector tham khao qua parser hien tai: rpm=%u (prompt ky vong 3000 neu little-endian), V=%.1f A=%.1f\n",
           (unsigned)s.motor_rpm, (double)can_slider.slider_2.battery_voltage, (double)can_slider.slider_2.dc_current);
    CHECK_EQ(s.motor_rpm, 0xB80Bu);
    CHECK_EQ(s.dc_volt_dV, 0xD002u);

    reset_all(1000u);
    const uint8_t h180[8] = {0x01, 0x00, 0x00, 0x0B, 0xB8, 0x50, 0x46, 0x00};
    const uint8_t h280[8] = {0x02, 0xD0, 0x00, 0x7B, 0x01, 0x25, 0x00, 0x00};
    f180(h180);
    f280(h280);
    s = snap();
    CHECK_EQ(s.motor_rpm, 3000u);
    CHECK_EQ(s.motor_temp_C, 40);
    CHECK_EQ(s.controller_temp_C, 30);
    CHECK_EQ(s.dc_volt_dV, 720u);
    CHECK_EQ(s.dc_curr_raw, 123u);
    CHECK_EQ(s.raw_control_mode, 1u);
    CHECK_EQ(s.thr_raw_report, 37u);
    CHECK(can_slider.slider_2.battery_voltage > 71.9f && can_slider.slider_2.battery_voltage < 72.1f);
    CHECK(can_slider.slider_2.dc_current > 12.2f && can_slider.slider_2.dc_current < 12.4f);
    CHECK_EQ(can_slider.slider_2.thr_Val, 37u);
}

static void test_only_one_and_skew(void)
{
    TEST("4. Chi co 0x180 / chi co 0x280 / ca hai / lech thoi diem");
    reset_all(1000u);
    f180(D180(1, 0, 0, 500, 0));
    Can_Slider_Snapshot_t s = snap();
    CHECK_EQ(s.ch180_state, SLIDER_CH_FRESH_VALID);
    CHECK_EQ(s.ch280_state, SLIDER_CH_NEVER_RX);
    CHECK_EQ(s.thr_raw_report, 0xFFFFu);       /* khong suy ra ga = 0 */
    CHECK_EQ(s.dir_state, SLIDER_DIR_FORWARD);
    CHECK(!(s.quality_flags & SLIDER_QF_PAIR_COINCIDENT_OK));

    reset_all(1000u);
    f280(D280(757, 0, 0, 12));
    s = snap();
    CHECK_EQ(s.ch280_state, SLIDER_CH_FRESH_VALID);
    CHECK_EQ(s.ch180_state, SLIDER_CH_NEVER_RX);
    CHECK_EQ(s.dir_state, SLIDER_DIR_LOST);    /* khong suy ra N */
    CHECK_EQ(s.thr_raw_report, 12u);

    reset_all(1000u);
    f180(D180(0, 0, 0, 0, 0));
    mock_tick_ms = 1100u;
    f280(D280(757, 0, 0, 0));
    s = snap();
    CHECK_EQ(s.pair_skew_ms, 100u);
    CHECK(s.quality_flags & SLIDER_QF_PAIR_COINCIDENT_OK);
    mock_tick_ms = 1400u;
    f280(D280(757, 0, 0, 0));
    s = snap();
    CHECK_EQ(s.pair_skew_ms, 400u);            /* 0x180 tuoi 400 ms con han (<=500) nhung lech > 250 ms */
    CHECK(!(s.quality_flags & SLIDER_QF_PAIR_COINCIDENT_OK));
}

static void test_independent_loss(void)
{
    TEST("5. Mat rieng tung ID, mat ca hai, phuc hoi hai thu tu, dung 1 su kien moi lan chuyen");
    reset_all(1000u);
    mock_tick_ms = 1000u;
    f180(D180(1, 0, 0, 800, 0));
    f280(D280(757, 0, 0, 20));
    run_until(2000u, 10u, 1, 1, D180(1, 0, 0, 800, 0), D280(757, 0, 0, 20));
    CHECK_EQ(count_evt(SLIDER_EVT_CH180_RECOVERED), 1u);   /* lan dau co du lieu */
    CHECK_EQ(count_evt(SLIDER_EVT_CH280_RECOVERED), 1u);

    /* ngung 0x280 (khung cuoi @2000); 0x180 van den */
    run_until(2490u, 1u, 1, 0, D180(1, 0, 0, 800, 0), NULL);
    Can_Slider_Snapshot_t s = snap();
    CHECK_EQ(s.ch280_state, SLIDER_CH_FRESH_VALID);        /* tuoi 490 */
    run_until(2500u, 1u, 1, 0, D180(1, 0, 0, 800, 0), NULL);
    s = snap();
    CHECK_EQ(s.age_280_ms, 500u);
    CHECK_EQ(s.ch280_state, SLIDER_CH_FRESH_VALID);        /* tuoi == timeout -> con han */
    run_until(2501u, 1u, 1, 0, D180(1, 0, 0, 800, 0), NULL);
    s = snap();
    CHECK_EQ(s.ch280_state, SLIDER_CH_EXPIRED);            /* tuoi timeout+1 -> qua han */
    CHECK_EQ(s.thr_raw_report, 0xFFFFu);                    /* mat 0x280 -> khong suy ra ga=0 */
    CHECK_EQ(s.thr_last_good, 20u);                         /* van giu mau tot cuoi */
    CHECK_EQ(s.ch180_state, SLIDER_CH_FRESH_VALID);         /* kenh kia khong bi anh huong */
    CHECK_EQ(s.dir_state, SLIDER_DIR_FORWARD);
    run_until(3000u, 10u, 1, 0, D180(1, 0, 0, 800, 0), NULL);
    CHECK_EQ(count_evt(SLIDER_EVT_CH280_LOST), 1u);
    CHECK_EQ(count_evt(SLIDER_EVT_CH180_LOST), 0u);
    s = snap();
    CHECK(s.quality_flags & SLIDER_QF_UNEXPECTED_LOSS);     /* dang chay (>6 s) -> mat 0x280 la bat thuong */

    /* mat ca hai */
    run_until(3600u, 10u, 0, 0, NULL, NULL);
    CHECK_EQ(count_evt(SLIDER_EVT_CH180_LOST), 1u);
    CHECK_EQ(count_evt(SLIDER_EVT_CH280_LOST), 1u);
    s = snap();
    CHECK_EQ(s.dir_state, SLIDER_DIR_LOST);                 /* mat 0x180 khong suy ra N */
    CHECK_EQ(s.drv_err_class, SLIDER_DRV_ERR_LOST);
    CHECK_EQ(s.brake_state, SLIDER_BRAKE_LOST);

    /* phuc hoi: 0x180 truoc, 0x280 sau */
    run_until(4000u, 10u, 1, 0, D180(0, 0, 0, 0, 0), NULL);
    CHECK_EQ(count_evt(SLIDER_EVT_CH180_RECOVERED), 2u);
    CHECK_EQ(count_evt(SLIDER_EVT_CH280_RECOVERED), 1u);
    s = snap();
    CHECK_EQ(s.thr_raw_report, 0xFFFFu);                    /* 0x280 van mat */
    run_until(4300u, 10u, 1, 1, D180(0, 0, 0, 0, 0), D280(757, 0, 0, 5));
    CHECK_EQ(count_evt(SLIDER_EVT_CH280_RECOVERED), 2u);
    s = snap();
    CHECK_EQ(s.thr_raw_report, 5u);

    /* mat ca hai lan nua, phuc hoi 0x280 truoc, 0x180 sau */
    run_until(5000u, 10u, 0, 0, NULL, NULL);
    run_until(5200u, 10u, 0, 1, NULL, D280(757, 0, 0, 6));
    CHECK_EQ(count_evt(SLIDER_EVT_CH280_RECOVERED), 3u);
    CHECK_EQ(count_evt(SLIDER_EVT_CH180_RECOVERED), 2u);    /* 0x180 chua ve */
    run_until(5400u, 10u, 1, 1, D180(0, 0, 0, 0, 0), D280(757, 0, 0, 6));
    CHECK_EQ(count_evt(SLIDER_EVT_CH180_RECOVERED), 3u);
    CHECK_EQ(count_evt(SLIDER_EVT_CH180_LOST), 2u);
    CHECK_EQ(count_evt(SLIDER_EVT_CH280_LOST), 2u);
    CHECK(!mock_irq_masked);
}

static void test_timeouts_boundary_and_config(void)
{
    TEST("6a. Bien timeout - 1 / timeout / timeout + 1 va timeout cau hinh duoc");
    reset_all(0x1000u);
    f180(D180(0, 0, 0, 0, 0));
    f280(D280(757, 0, 0, 0));
    mock_tick_ms = 0x1000u + 499u; Can_Slider_Snapshot_t s = snap();
    CHECK_EQ(s.ch180_state, SLIDER_CH_FRESH_VALID);
    mock_tick_ms = 0x1000u + 500u; s = snap();
    CHECK_EQ(s.ch180_state, SLIDER_CH_FRESH_VALID);
    mock_tick_ms = 0x1000u + 501u; s = snap();
    CHECK_EQ(s.ch180_state, SLIDER_CH_EXPIRED);
    CHECK_EQ(s.ch280_state, SLIDER_CH_EXPIRED);

    reset_all(0x2000u);
    Can_Slider_SetMonitorTimeouts(100u, 1000u);
    uint32_t t180 = 0u, t280 = 0u;
    Can_Slider_GetMonitorTimeouts(&t180, &t280);
    CHECK_EQ(t180, 100u);
    CHECK_EQ(t280, 1000u);
    f180(D180(0, 0, 0, 0, 0));
    f280(D280(757, 0, 0, 0));
    mock_tick_ms = 0x2000u + 100u; s = snap();
    CHECK_EQ(s.ch180_state, SLIDER_CH_FRESH_VALID);
    mock_tick_ms = 0x2000u + 101u; s = snap();
    CHECK_EQ(s.ch180_state, SLIDER_CH_EXPIRED);
    CHECK_EQ(s.ch280_state, SLIDER_CH_FRESH_VALID);
    /* timeout giam sat tach khoi tham so bao ve: DRIVER_CAN_LOST_TIMEOUT_MS=2000 van la cua duong dieu khien */
    CHECK(Can_Slider_IsAlive(2000u));
}

static void test_tick_wrap(void)
{
    TEST("6b. Tran tick uint32 va chong 'song lai' sau 2^32 ms");
    reset_all(0xFFFFFF00u);
    f180(D180(0, 0, 0, 0, 0));
    mock_tick_ms = 0x00000050u; Can_Slider_Snapshot_t s = snap();   /* tuoi 0x150 = 336 */
    CHECK_EQ(s.age_180_ms, 336u);
    CHECK_EQ(s.ch180_state, SLIDER_CH_FRESH_VALID);
    mock_tick_ms = 0x000000F5u; s = snap();                          /* tuoi 501 */
    CHECK_EQ(s.ch180_state, SLIDER_CH_EXPIRED);
    /* di tiep 3 x 2^30 ms roi toi dung last+10 sau 1 vong 2^32 */
    mock_tick_ms += 0x40000000u; s = snap();
    mock_tick_ms += 0x40000000u; s = snap();
    mock_tick_ms += 0x40000000u; s = snap();
    mock_tick_ms = (uint32_t)(0xFFFFFF00u + 10u); s = snap();
    CHECK_EQ(s.ch180_state, SLIDER_CH_EXPIRED);                      /* KHONG song lai */
    CHECK_EQ(s.dir_state, SLIDER_DIR_LOST);
    /* DUONG CU (last_rx_tick dung chung): hieu unsigned = 10 ms -> 'song lai' (rui ro con lai, chi ghi nhan) */
    CHECK(Can_Slider_IsAlive(1000u));
    /* khung moi hop le -> phuc hoi dung nguon */
    f180(D180(0, 0, 0, 0, 0));
    s = snap();
    CHECK_EQ(s.ch180_state, SLIDER_CH_FRESH_VALID);
}

static void test_corrupt_frames(void)
{
    TEST("7. Khung hong/sai bus/IDE/RTR/ID/DLC/HAL loi: khong nuoi tuoi, khong doc ngoai mang");
    reset_all(1000u);
    f180(D180(0, 0, 1, 0, 0));
    f280(D280(757, 0, 0, 33));
    const uint32_t rx_tick0 = can_slider.last_rx_tick;
    const uint32_t lf180 = can_slider_diag.ch_180.last_frame_tick;
    const uint32_t lf280 = can_slider_diag.ch_280.last_frame_tick;
    const uint32_t v180 = can_slider_diag.ch_180.valid_frame_count;
    const uint32_t v280 = can_slider_diag.ch_280.valid_frame_count;
    const uint32_t irq0 = mock_irq_mask_calls;
    mock_tick_ms = 1300u;
    const uint8_t junk[8] = {1, 1, 1, 1, 1, 1, 1, 1};
    const uint8_t thr99[8] = {0, 0, 0, 0, 0, 99, 0, 0};

    inject(&hcan2, 0x180u, CAN_ID_STD, CAN_RTR_DATA, 8u, junk);               /* sai bus */
    CHECK_EQ(can_slider_diag.rx_err_wrong_bus, 1u);
    mock_rx_fail = true;
    inject(&hcan1, 0x180u, CAN_ID_STD, CAN_RTR_DATA, 8u, junk);               /* HAL loi */
    mock_rx_fail = false;
    CHECK_EQ(can_slider_diag.rx_err_hal, 1u);
    inject(&hcan1, 0x180u, CAN_ID_EXT, CAN_RTR_DATA, 8u, junk);               /* IDE ext */
    CHECK_EQ(can_slider_diag.rx_err_ide, 1u);
    inject(&hcan1, 0x180u, CAN_ID_STD, CAN_RTR_REMOTE, 8u, junk);             /* RTR remote */
    CHECK_EQ(can_slider_diag.rx_err_rtr, 1u);
    inject(&hcan1, 0x181u, CAN_ID_STD, CAN_RTR_DATA, 8u, junk);               /* ID khong lien quan */
    inject(&hcan1, 0x380u, CAN_ID_STD, CAN_RTR_DATA, 8u, junk);
    CHECK_EQ(can_slider_diag.rx_err_unknown_id, 2u);
    for (uint32_t dlc = 0u; dlc <= 7u; dlc++) {                              /* 0x180 can DLC == 8 */
        inject(&hcan1, 0x180u, CAN_ID_STD, CAN_RTR_DATA, dlc, junk);
    }
    CHECK_EQ(can_slider_diag.ch_180.bad_dlc_count, 8u);
    for (uint32_t dlc = 0u; dlc <= 5u; dlc++) {                              /* 0x280 can DLC >= 6 */
        inject(&hcan1, 0x280u, CAN_ID_STD, CAN_RTR_DATA, dlc, thr99);
    }
    CHECK_EQ(can_slider_diag.ch_280.bad_dlc_count, 6u);
    CHECK_EQ(can_slider_diag.rx_err_dlc, 14u);
    CHECK_EQ(can_slider_diag.rx_rejected_total, 1u + 1u + 1u + 1u + 2u + 14u);
    CHECK_EQ(can_slider_diag.ch_180.valid_frame_count, v180);
    CHECK_EQ(can_slider_diag.ch_280.valid_frame_count, v280);
    CHECK_EQ(can_slider_diag.ch_180.last_frame_tick, lf180);
    CHECK_EQ(can_slider_diag.ch_280.last_frame_tick, lf280);
    CHECK_EQ(can_slider.last_rx_tick, rx_tick0);                             /* khung hong khong nuoi last_rx_tick */
    CHECK_EQ(can_slider.slider_2.thr_Val, 33u);                              /* parser cu khong chay tren khung DLC ngan */
    CHECK_EQ(mock_irq_mask_calls, irq0);                                     /* ISR khong dung vung gang */

    /* khung hong xen ke KHONG giu cho kenh con han: van het han dung han */
    mock_tick_ms = 1400u; inject(&hcan1, 0x180u, CAN_ID_STD, CAN_RTR_DATA, 3u, junk);
    mock_tick_ms = 1501u;
    Can_Slider_Snapshot_t s = snap();
    CHECK_EQ(s.ch180_state, SLIDER_CH_EXPIRED);
    CHECK_EQ(s.ch280_state, SLIDER_CH_EXPIRED);

    /* DLC 6,7,8 cho 0x280 deu hop le */
    reset_all(2000u);
    for (uint32_t dlc = 6u; dlc <= 8u; dlc++) {
        inject(&hcan1, 0x280u, CAN_ID_STD, CAN_RTR_DATA, dlc, D280(757, 0, 0, (uint8_t)dlc));
    }
    CHECK_EQ(can_slider_diag.ch_280.valid_frame_count, 3u);
    CHECK_EQ(can_slider_diag.rx_rejected_total, 0u);
    CHECK_EQ(mock_can_tx_count, 0u);
}

static void test_values_and_direction(void)
{
    TEST("8. Ga 0/255, 4 cap co chieu, ngoai mien, ma loi la, dung hoan toan nhung dang chon tien");
    reset_all(1000u);
    const Can_Slider_VcuObsInput_t o = obs_active();
    Can_Slider_DiagnosticTask(&o);

    f280(D280(757, 0, 0, 0));
    Can_Slider_Snapshot_t s = snap();
    CHECK_EQ(s.thr_raw_report, 0u);
    f280(D280(757, 0, 0, 255));
    s = snap();
    CHECK_EQ(s.thr_raw_report, 255u);
    CHECK(!(s.quality_flags & SLIDER_QF_THR_PCT_VERIFIED));

    f180(D180(0, 0, 0, 0, 0)); s = snap(); CHECK_EQ(s.dir_state, SLIDER_DIR_NEUTRAL);
    f180(D180(1, 0, 0, 0, 0)); s = snap(); CHECK_EQ(s.dir_state, SLIDER_DIR_FORWARD); CHECK_EQ(can_slider.motor_direc, 1u);
    f180(D180(0, 1, 0, 0, 0)); s = snap(); CHECK_EQ(s.dir_state, SLIDER_DIR_REVERSE); CHECK_EQ(can_slider.motor_direc, 2u);

    /* (1,1): xung dot, khong phai N; khong lam moi tuoi mau tot */
    mock_tick_ms = 1100u; f180(D180(0, 0, 0, 0, 0));
    mock_tick_ms = 1300u; f180(D180(1, 1, 0, 0, 0));
    s = snap();
    CHECK_EQ(s.dir_state, SLIDER_DIR_CONFLICT);
    CHECK_EQ(s.ch180_state, SLIDER_CH_CONFLICT);
    CHECK(s.quality_flags & SLIDER_QF_DIR_CONFLICT);
    CHECK(!(s.quality_flags & SLIDER_QF_DIR_VALID));
    CHECK_EQ(s.age_180_ms, 0u);
    CHECK_EQ(s.good_age_180_ms, 200u);                                       /* mau hong khong cap nhat tuoi mau tot */
    CHECK_EQ(can_slider_diag.ch_180.conflict_count, 1u);
    CHECK_EQ(can_slider.motor_direc, 0u);                                    /* parser cu gop (1,1) vao N — khong sua */
    Can_Slider_DiagnosticTask(&o);
    CHECK_EQ(count_evt(SLIDER_EVT_DRV_DIR_CONFLICT), 1u);
    Can_Slider_DiagnosticTask(&o);
    CHECK_EQ(count_evt(SLIDER_EVT_DRV_DIR_CONFLICT), 1u);                    /* 1 su kien moi lan chuyen */
    mock_tick_ms = 1400u; f180(D180(1, 0, 0, 0, 0));
    Can_Slider_DiagnosticTask(&o);
    CHECK_EQ(count_evt(SLIDER_EVT_DRV_DIR_CONFLICT), 2u);                    /* vao + ra */

    /* ngoai mien */
    mock_tick_ms = 1500u; f180(D180(2, 0, 0, 0, 0)); s = snap();
    CHECK_EQ(s.dir_state, SLIDER_DIR_OUT_OF_DOMAIN);
    CHECK_EQ(s.raw_forward, 2u);
    CHECK_EQ(s.ch180_state, SLIDER_CH_CONTENT_INVALID);
    mock_tick_ms = 1520u; f180(D180(0, 0xFF, 0, 0, 0)); s = snap();
    CHECK_EQ(s.dir_state, SLIDER_DIR_OUT_OF_DOMAIN);
    CHECK_EQ(s.raw_reverse, 0xFFu);
    mock_tick_ms = 1540u; f180(D180(0, 0, 5, 0, 0)); s = snap();
    CHECK_EQ(s.brake_state, SLIDER_BRAKE_OUT_OF_DOMAIN);
    CHECK_EQ(s.ch180_state, SLIDER_CH_CONTENT_INVALID);
    CHECK(can_slider_diag.content_err_total >= 4u);

    /* Brake driver bao (J2.24): doi trang thai -> 1 su kien; khac lenh PE4 cua VCU */
    mock_tick_ms = 1560u; f180(D180(0, 0, 0, 0, 0)); Can_Slider_DiagnosticTask(&o);
    const uint32_t b0 = count_evt(SLIDER_EVT_DRV_BRAKE_CHG);
    mock_tick_ms = 1580u; f180(D180(0, 0, 1, 0, 0)); Can_Slider_DiagnosticTask(&o);
    s = snap();
    CHECK_EQ(s.brake_state, SLIDER_BRAKE_LOCK_REQ);
    CHECK_EQ(count_evt(SLIDER_EVT_DRV_BRAKE_CHG), b0 + 1u);
    CHECK_EQ(s.vcu_cmd_status_word & SLIDER_VCU_W_DISABLE_MOTOR_CMD, 0u);    /* lenh VCU rieng, khong dong nhat */

    /* ma loi la 0x99 */
    mock_tick_ms = 1600u; f180(D180(1, 0, 0, 0, 0x99)); Can_Slider_DiagnosticTask(&o);
    s = snap();
    CHECK_EQ(s.drv_err_class, SLIDER_DRV_ERR_UNKNOWN_CODE);                  /* KHONG bao 'khong loi' */
    CHECK_EQ(s.raw_err_code, 0x99u);
    CHECK(s.quality_flags & SLIDER_QF_DRV_ERR_UNKNOWN);
    CHECK_EQ(can_slider.slider_1.error_code, 0u);                            /* parser cu mu truoc ma la — ghi nhan */
    CHECK_EQ(count_evt(SLIDER_EVT_DRV_RAW_ERR_CHG), 1u);
    f180(D180(1, 0, 0, 0, 0)); Can_Slider_DiagnosticTask(&o);
    CHECK_EQ(count_evt(SLIDER_EVT_DRV_RAW_ERR_CHG), 2u);
    f180(D180(1, 0, 0, 0, OVER_CURRENT)); s = snap();
    CHECK_EQ(s.drv_err_class, SLIDER_DRV_ERR_KNOWN);
    CHECK_EQ(can_slider.slider_1.error_code, 0x0001u);
    CHECK(!mock_irq_masked);
}

static void test_stall_trace(void)
{
    TEST("9. Truy vet: ga>=1 + da chon so + RPM=0 + driver KHONG bao loi >=1 s -> dong bang bo dem vong");
    reset_all(10000u);
    Can_Slider_VcuObsInput_t o = obs_active();
    o.contactor_on_tick = 0u;
    mock_tick_ms = 10000u;
    f180(D180(1, 0, 0, 0, 0));
    f280(D280(757, 5, 0, 30));
    Can_Slider_DiagnosticTask(&o);
    CHECK_EQ(can_slider_trace.frozen, 0u);
    while (mock_tick_ms < 14500u) {
        mock_tick_ms += 10u;
        if ((mock_tick_ms % 100u) == 0u) {
            f180(D180(1, 0, 0, 0, 0));
            f280(D280(757, 5, 0, 30));
        }
        Can_Slider_DiagnosticTask(&o);
    }
    CHECK_EQ(can_slider_trace.trigger_reason, SLIDER_TRACE_TRIG_THR_NO_RPM_NO_ERR);
    CHECK_EQ(can_slider_trace.frozen, 1u);
    CHECK_EQ(can_slider_trace.post_remaining, 0u);
    CHECK_EQ(can_slider_trace.count, 27u);                                   /* 10 truoc + 1 tai kich hoat + 16 sau */
    CHECK_EQ(can_slider_trace.trigger_count, 1u);
    CHECK(can_slider_trace.trigger_tick >= 11000u && can_slider_trace.trigger_tick <= 11010u);
    /* mau tai kich hoat */
    const Can_Slider_TraceSample_t *t = &can_slider_trace.samples[(can_slider_trace.head + CAN_SLIDER_TRACE_CAPACITY - 17u) % CAN_SLIDER_TRACE_CAPACITY];
    CHECK_EQ(t->thr_raw, 30u);
    CHECK_EQ(t->rpm, 0u);
    CHECK_EQ(t->raw_err_code, 0u);
    CHECK_EQ(t->dir_state, SLIDER_DIR_FORWARD);
    CHECK_EQ(t->vcu_cmd_bits & 0x2u, 0x2u);                                  /* lenh contactor */
    CHECK_EQ(can_slider_trace.feedback_avail_mask, SLIDER_FB_AVAIL_MASK);
    CHECK_EQ(can_slider_trace.feedback_avail_mask & 0x38u, 0u);              /* khong co phan hoi tiep diem/PE4/enable */
    const uint32_t seq0 = can_slider_trace.sample_seq;
    for (int i = 0; i < 20; i++) { mock_tick_ms += 100u; Can_Slider_DiagnosticTask(&o); }
    CHECK_EQ(can_slider_trace.sample_seq, seq0);                              /* da dong bang -> khong ghi de */
    can_slider_trace.rearm_request = 1u;
    Can_Slider_DiagnosticTask(&o);
    CHECK_EQ(can_slider_trace.frozen, 0u);
    CHECK_EQ(can_slider_trace.count, 1u);

    /* ga>=1 nhung RPM>0 -> KHONG kich hoat */
    reset_all(10000u);
    mock_tick_ms = 10000u;
    for (int i = 0; i < 300; i++) {
        mock_tick_ms += 10u;
        if ((mock_tick_ms % 100u) == 0u) { f180(D180(1, 0, 0, 800, 0)); f280(D280(757, 5, 0, 30)); }
        Can_Slider_DiagnosticTask(&o);
    }
    CHECK_EQ(can_slider_trace.trigger_reason, SLIDER_TRACE_TRIG_NONE);
    CHECK_EQ(can_slider_trace.frozen, 0u);

    /* mat 0x180 khi dang chay -> kich hoat */
    run_until(mock_tick_ms + 1000u, 10u, 0, 1, NULL, D280(757, 5, 0, 30));
    CHECK_EQ(can_slider_trace.trigger_reason, SLIDER_TRACE_TRIG_CH180_LOST);
}

static void test_modbus_block(void)
{
    TEST("10. Modbus FC04 160..183 doc tu MOT ban chup; thanh ghi cu khong doi");
    reset_all(1000u);
    mock_tick_ms = 1000u;
    f180(D180(1, 0, 0, 1200, 0));
    f280(D280(757, 12, 0, 37));
    mock_tick_ms = 1050u;
    f180(D180(1, 0, 0, 1200, 0));
    CHECK(mb_read(160u, 24u));
    CHECK_EQ(s_resp_len, 3u + 48u + 2u);
    CHECK_EQ(s_resp[0], 1u);
    CHECK_EQ(s_resp[1], 4u);
    CHECK_EQ(s_resp[2], 48u);
    const uint16_t crc = crc16(s_resp, s_resp_len - 2u);
    CHECK_EQ(s_resp[s_resp_len - 2u], (crc & 0xFFu));
    CHECK_EQ(s_resp[s_resp_len - 1u], (crc >> 8));
    const uint32_t seq1 = ((uint32_t)rg(0) << 16) | rg(1);
    CHECK_EQ(seq1, can_slider_diag.snapshot_seq);
    CHECK_EQ(rg(2), SLIDER_CH_FRESH_VALID);
    CHECK_EQ(rg(3), 0u);                                                      /* 0x180 vua nhan o 1050 */
    CHECK_EQ(rg(4), SLIDER_CH_FRESH_VALID);
    CHECK_EQ(rg(5), 50u);                                                     /* 0x280 nhan o 1000 */
    const uint16_t want_q = SLIDER_QF_CH180_EVER_RX | SLIDER_QF_CH180_FRESH | SLIDER_QF_CH180_CONTENT_OK |
                            SLIDER_QF_CH280_EVER_RX | SLIDER_QF_CH280_FRESH | SLIDER_QF_CH280_CONTENT_OK |
                            SLIDER_QF_PAIR_COINCIDENT_OK | SLIDER_QF_DIR_VALID | SLIDER_QF_THR_VALID |
                            SLIDER_QF_BRAKE_FB_VALID | SLIDER_QF_DRV_ERR_VALID;
    CHECK_EQ(rg(6), want_q);
    CHECK_EQ(rg(7), 37u);                                                     /* ga THO */
    CHECK_EQ(rg(8), 37u);
    CHECK_EQ(rg(9), SLIDER_DIR_FORWARD);
    CHECK_EQ(rg(10), 0x0100u);
    CHECK_EQ(rg(11), SLIDER_BRAKE_INACTIVE);
    CHECK_EQ(rg(12), SLIDER_VCU_W_DISABLE_MOTOR_CMD);                         /* sau VCU_StateInit: chi LENH disable_motor (PE4)=1, khoa tat, nguon KEY_OFF */
    CHECK_EQ(rg(19), 0u);
    CHECK_EQ(rg(22), 0u);
    CHECK_EQ(rg(23), 0u);
    CHECK_EQ(rg(13), 0u);
    CHECK_EQ(rg(14), SLIDER_DRV_ERR_NONE);
    CHECK_EQ(rg(15), 50u);
    CHECK_EQ(rg(16), 2u);
    CHECK_EQ(rg(17), 1u);
    CHECK_EQ(rg(18), 0u);
    CHECK_EQ(rg(20), 50u);
    CHECK_EQ(rg(21), 0xFFFFu);                                                /* chua du 2 khung 0x280 */
    for (uint16_t i = 0; i < 24u; i++) CHECK_EQ(rg(i), inputReg[160u + i]);
    /* mot lan doc moi -> seq tang dung 1 */
    CHECK(mb_read(160u, 24u));
    const uint32_t seq2 = ((uint32_t)rg(0) << 16) | rg(1);
    CHECK_EQ(seq2, seq1 + 1u);

    /* thanh ghi cu: ADR_INPUT_BALANCE 104 = motor_direc; toc do 105 = rpm */
    CHECK(mb_read(102u, 8u));
    CHECK_EQ(rg(2), 1u);
    CHECK_EQ(rg(3), 1200u);
    CHECK_EQ(rg(0), 757u);                                                    /* 3x102 = dien ap driver V*10 */

    /* mat 0x280 -> 0xFFFF, giu mau tot cuoi */
    mock_tick_ms = 1700u;
    f180(D180(1, 0, 0, 1200, 0x99));
    CHECK(mb_read(160u, 24u));
    CHECK_EQ(rg(4), SLIDER_CH_EXPIRED);
    CHECK_EQ(rg(7), 0xFFFFu);
    CHECK_EQ(rg(8), 37u);
    CHECK_EQ(rg(13), 0x99u);
    CHECK_EQ(rg(14), SLIDER_DRV_ERR_UNKNOWN_CODE);
    CHECK(rg(6) & SLIDER_QF_DRV_ERR_UNKNOWN);
    /* lien lac 0x180 mat */
    mock_tick_ms = 2400u;
    CHECK(mb_read(160u, 24u));
    CHECK_EQ(rg(2), SLIDER_CH_EXPIRED);
    CHECK_EQ(rg(9), 0xFFFFu);
    CHECK_EQ(rg(10), 0xFFFFu);
    CHECK_EQ(rg(11), 0xFFFFu);
    CHECK_EQ(rg(13), 0xFFFFu);
    CHECK_EQ(rg(14), 0xFFFFu);
    /* vung ngoai khoi moi (184..191) = 0, khong lan sang bo nho khac */
    CHECK(mb_read(184u, 8u));
    for (uint16_t i = 0; i < 8u; i++) CHECK_EQ(rg(i), 0u);
    CHECK(SIZE_INPUT_REG >= 192u);
    CHECK(!mock_irq_masked);
}

static void test_sizes_and_isr_cost(void)
{
    TEST("11. Chi phi RAM va vung gang");
    printf("  sizeof(can_slider_diag)=%u B, evt_log=%u B, trace=%u B, snapshot=%u B, ChannelTrack=%u B, obs=%u B\n",
           (unsigned)sizeof(can_slider_diag), (unsigned)sizeof(can_slider_evt_log), (unsigned)sizeof(can_slider_trace),
           (unsigned)sizeof(Can_Slider_Snapshot_t), (unsigned)sizeof(Can_Slider_ChannelTrack_t), (unsigned)sizeof(Can_Slider_VcuObsInput_t));
    reset_all(100u);
    const uint32_t before = mock_irq_mask_calls;
    Can_Slider_Snapshot_t s;
    Can_Slider_CaptureSnapshot(&s);
    CHECK_EQ(mock_irq_mask_calls - before, 1u);                               /* dung 1 vung gang / ban chup */
    CHECK(!mock_irq_masked);
    const uint32_t b2 = mock_irq_mask_calls;
    f180(D180(0, 0, 0, 0, 0));
    f280(D280(757, 0, 0, 0));
    CHECK_EQ(mock_irq_mask_calls, b2);                                        /* ISR khong dung PRIMASK, khong chan lau */
    CHECK_EQ(mock_can_tx_count, 0u);
}

static void test_power_context(void)
{
    TEST("11b. Ngu canh nguon: khoa tat / contactor chua dong / an han khoi dong / dang chay");
    reset_all(100000u);
    Can_Slider_VcuObsInput_t o;
    memset(&o, 0, sizeof(o));
    o.startup_grace_ms = 6000u;
    Can_Slider_UpdateVcuObsContext(&o);
    Can_Slider_Snapshot_t s = snap();
    CHECK_EQ(s.power_context, SLIDER_PWR_KEY_OFF);
    o.ksi_active = true; Can_Slider_UpdateVcuObsContext(&o); s = snap();
    CHECK_EQ(s.power_context, SLIDER_PWR_CONTACTOR_OFF);
    o.cmd_contactor_on = true; o.contactor_on_tick = 100000u; Can_Slider_UpdateVcuObsContext(&o); s = snap();
    CHECK_EQ(s.power_context, SLIDER_PWR_STARTUP_GRACE);
    CHECK(!(s.quality_flags & SLIDER_QF_UNEXPECTED_LOSS));                    /* chua nhan duoc gi trong an han: khong phai mat bat thuong */
    mock_tick_ms = 100000u + 6000u; s = snap();
    CHECK_EQ(s.power_context, SLIDER_PWR_ACTIVE_EXPECTED);
    CHECK(s.quality_flags & SLIDER_QF_UNEXPECTED_LOSS);                       /* het an han ma van khong co khung */
    CHECK_EQ((s.vcu_cmd_status_word >> 12) & 0x3u, SLIDER_PWR_ACTIVE_EXPECTED);
}

static void test_no_tx_and_legacy_control(void)
{
    TEST("12. VCU: khong phat CAN TX; khoa 2 nac + lien dong ga van dung (xem them so sanh dau vet goc/sua)");
    reset_all(0u);
    for (uint32_t t = 0; t <= 8000u; t++) {
        mock_tick_ms = t;
        if (t == 50u)   mock_gpio_port[0].IDR &= ~(uint32_t)GPIO_PIN_5;
        if (t == 3200u) mock_gpio_port[0].IDR &= ~(uint32_t)GPIO_PIN_4;
        if (vcu_ctx.outputs.contactor_on && ((t % 100u) == 7u)) {
            f180(D180(0, 0, 0, 0, 0));
            f280(D280(757, 0, 0, (t < 6000u) ? 30u : 0u));
        }
        VCU_StateTask();
        if (t == 3000u)  { CHECK_EQ(vcu_ctx.outputs.ypc_on, 1); CHECK_EQ(vcu_ctx.outputs.contactor_on, 0); }
        if (t == 3300u)  { CHECK_EQ(vcu_ctx.outputs.contactor_on, 1); }
        if (t == 5000u)  { CHECK_EQ(vcu_ctx.accel_safety_interlock_active, 1); CHECK_EQ(vcu_ctx.outputs.disable_motor, 1); }
        if (t == 8000u)  { CHECK_EQ(vcu_state, VCU_STATE_PHYSICAL); CHECK_EQ(vcu_ctx.outputs.disable_motor, 0); }
        Can_Slider_DiagnosticTask(&(Can_Slider_VcuObsInput_t){0}); /* khong anh huong dieu khien */
    }
    CHECK_EQ(mock_can_tx_count, 0u);
    CHECK_EQ((GPIOE->ODR & GPIO_PIN_2) != 0u, 1u);                            /* PE2 relay 6 contactor */
    CHECK_EQ((GPIOE->ODR & GPIO_PIN_3) != 0u, 1u);                            /* PE3 relay 5 YPC */
    CHECK_EQ((GPIOE->ODR & GPIO_PIN_4) != 0u, 0u);                            /* PE4 relay 4 disable motor */
}

int main(void)
{
    test_boot();
    test_first_rx_tick0();
    test_reference_vectors();
    test_only_one_and_skew();
    test_independent_loss();
    test_timeouts_boundary_and_config();
    test_tick_wrap();
    test_corrupt_frames();
    test_values_and_direction();
    test_stall_trace();
    test_modbus_block();
    test_sizes_and_isr_cost();
    test_power_context();
    test_no_tx_and_legacy_control();
    printf("\n==== KET QUA: %d PASS, %d FAIL ====\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
