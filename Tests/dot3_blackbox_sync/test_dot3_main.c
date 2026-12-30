/* =========================================================================
 *  BO KIEM THU DON VI TREN PC — VCU DOT 3 (HOP DEN SD CARD & DONG BO 4G/MQTT)
 *  Bien dich truc tiep ma firmware that:
 *    event_sync.c, boat_frame.c, mqtt_publish.c, mqtt_funtion.c,
 *    modbus_slave_base.c, modbus_msg_handle.c, Can_Slider.c, VCU_State.c,
 *    trip_manager.c, gps_rmc.c
 * ========================================================================= */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "event_sync.h"
#include "boat_log.h"
#include "boat_frame.h"
#include "mqtt_publish.h"
#include "modbus_slave_base.h"
#include "modbus_msg_handle.h"
#include "modbus_slave_define.h"
#include "Can_Slider.h"
#include "VCU_State.h"
#include "jikong_can.h"
#include "trip_manager.h"

extern uint32_t mock_tick_ms;
extern realtime_t currentTime;
extern uint8_t mock_sim_connected;
extern uint16_t mock_sd_evt_csv_cnt;
extern BMS_Jikong_t bms;

static int g_pass = 0;
static int g_fail = 0;

#define CHECK(cond, msg) do { \
    if (cond) { g_pass++; } \
    else { g_fail++; printf("  [FAIL] %s:%d: %s\n", __FILE__, __LINE__, msg); } \
} while (0)

/* ==================== Gia lap the nho SD ben vung (EVT_Q.BIN) ==================== */
#define MOCK_SD_MAX_SLOTS 128u

typedef struct {
    bool                 ready;
    bool                 fail_next_hdr_write;
    bool                 fail_next_rec_write;
    uint32_t             compact_calls;
    event_sync_hdr_t     hdr_slots[EVT_SYNC_HDR_SLOTS];
    bool                 hdr_written[EVT_SYNC_HDR_SLOTS];
    event_sync_record_t  rec_slots[MOCK_SD_MAX_SLOTS];
    bool                 rec_written[MOCK_SD_MAX_SLOTS];
} mock_sd_image_t;

static bool sd_mock_is_ready(void *ctx)
{
    mock_sd_image_t *img = (mock_sd_image_t *)ctx;
    return img->ready;
}

static bool sd_mock_read_hdr(void *ctx, uint8_t slot, event_sync_hdr_t *out)
{
    mock_sd_image_t *img = (mock_sd_image_t *)ctx;
    if (!img->ready || (slot >= EVT_SYNC_HDR_SLOTS) || !img->hdr_written[slot]) {
        return false;
    }
    *out = img->hdr_slots[slot];
    return true;
}

static bool sd_mock_write_hdr(void *ctx, uint8_t slot, const event_sync_hdr_t *hdr)
{
    mock_sd_image_t *img = (mock_sd_image_t *)ctx;
    if (!img->ready || (slot >= EVT_SYNC_HDR_SLOTS)) {
        return false;
    }
    if (img->fail_next_hdr_write) {
        img->fail_next_hdr_write = false;
        return false;
    }
    img->hdr_slots[slot]   = *hdr;
    img->hdr_written[slot] = true;
    return true;
}

static bool sd_mock_read_rec(void *ctx, uint32_t slot, event_sync_record_t *out)
{
    mock_sd_image_t *img = (mock_sd_image_t *)ctx;
    if (!img->ready || (slot >= MOCK_SD_MAX_SLOTS) || !img->rec_written[slot]) {
        return false;
    }
    *out = img->rec_slots[slot];
    return true;
}

static bool sd_mock_write_rec(void *ctx, uint32_t slot, const event_sync_record_t *rec)
{
    mock_sd_image_t *img = (mock_sd_image_t *)ctx;
    if (!img->ready || (slot >= MOCK_SD_MAX_SLOTS)) {
        return false;
    }
    if (img->fail_next_rec_write) {
        img->fail_next_rec_write = false;
        return false;
    }
    img->rec_slots[slot]   = *rec;
    img->rec_written[slot] = true;
    return true;
}

static bool sd_mock_compact(void *ctx)
{
    mock_sd_image_t *img = (mock_sd_image_t *)ctx;
    if (!img->ready) {
        return false;
    }
    img->compact_calls++;
    return true;
}

static event_sync_storage_ops_t make_sd_ops(mock_sd_image_t *img)
{
    event_sync_storage_ops_t ops;
    ops.is_ready       = sd_mock_is_ready;
    ops.read_hdr_slot  = sd_mock_read_hdr;
    ops.write_hdr_slot = sd_mock_write_hdr;
    ops.read_record    = sd_mock_read_rec;
    ops.write_record   = sd_mock_write_rec;
    ops.compact_queue  = sd_mock_compact;
    ops.ctx            = img;
    return ops;
}

static void drain_storage(uint32_t now_ms, int max_steps)
{
    for (int i = 0; i < max_steps; i++) {
        if (!EventSync_ServiceStorage(now_ms)) {
            break;
        }
    }
}

/* ==================== Gia lap MQTT Server chong trung lap ==================== */
#define MOCK_SRV_MAX 128u

typedef struct {
    uint32_t boot_id;
    uint32_t seq;
    uint8_t  code;
    uint32_t val;
    uint8_t  dup_seen;
} srv_event_t;

typedef struct {
    srv_event_t items[MOCK_SRV_MAX];
    uint32_t    unique_cnt;
    uint32_t    raw_rx_cnt;
    uint32_t    dup_rx_cnt;
} mock_server_t;

static void srv_receive(mock_server_t *srv, const event_sync_record_t *rec, uint8_t dup)
{
    srv->raw_rx_cnt++;
    for (uint32_t i = 0u; i < srv->unique_cnt; i++) {
        if ((srv->items[i].boot_id == rec->boot_session_id) &&
            (srv->items[i].seq == rec->event_seq)) {
            srv->dup_rx_cnt++;
            srv->items[i].dup_seen++;
            return;
        }
    }
    if (srv->unique_cnt < MOCK_SRV_MAX) {
        srv->items[srv->unique_cnt].boot_id  = rec->boot_session_id;
        srv->items[srv->unique_cnt].seq      = rec->event_seq;
        srv->items[srv->unique_cnt].code     = rec->event_code;
        srv->items[srv->unique_cnt].val      = rec->event_data;
        srv->items[srv->unique_cnt].dup_seen = dup;
        srv->unique_cnt++;
    }
}

static bool srv_has_event(const mock_server_t *srv, uint32_t boot_id, uint32_t seq, uint8_t code, uint32_t val)
{
    for (uint32_t i = 0u; i < srv->unique_cnt; i++) {
        if ((srv->items[i].boot_id == boot_id) &&
            (srv->items[i].seq == seq) &&
            (srv->items[i].code == code) &&
            (srv->items[i].val == val)) {
            return true;
        }
    }
    return false;
}

/* ==================== TEST 01: Peek/Publish/PUBACK/Commit + Wire MQTT QoS1 ==================== */
static void test_01_peek_publish_puback_wire(void)
{
    printf("[Test 01] Peek -> MQTT QoS1 wire -> Matching PUBACK -> Commit\n");
    mock_sd_image_t sd;
    memset(&sd, 0, sizeof(sd));
    sd.ready = true;
    event_sync_storage_ops_t ops = make_sd_ops(&sd);

    event_sync_config_t cfg;
    EventSync_GetDefaultConfig(&cfg);
    cfg.sd_capacity = 32u;
    cfg.burst_pace_ms = 200u;

    EventSync_Init(&cfg, &ops);
    EventSync_OnStorageMounted(1000u);
    EventSync_OnLinkStateChanged(true, 1000u);
    drain_storage(1000u, 8);

    event_sync_record_t enq;
    CHECK(EventSync_Enqueue(Error_Driver, 0x0002u, 0u, EVT_SRC_DRIVER, &currentTime, true, 10u, true, &enq),
          "enqueue event 1");
    CHECK(enq.boot_session_id == 1u && enq.event_seq == 1u, "boot_id=1, seq=1");
    CHECK(g_evt_sync_live.events_generated == 1u, "generated=1");

    /* Chay storage: ghi ben vung xuong SD truoc khi gui */
    drain_storage(1010u, 8);
    CHECK(g_evt_sync_live.events_persisted == 1u, "persisted=1 before send");
    CHECK(EventSync_GetPendingCount() == 1u, "pending=1 before PUBACK");

    /* Peek & gui MQTT QoS-1 */
    event_sync_record_t sent;
    uint16_t pkt_id = 0u;
    uint8_t dup = 0xFFu;
    CHECK(EventSync_BeginSend(1020u, &sent, &pkt_id, &dup), "BeginSend succeeds");
    CHECK(pkt_id == 1u && dup == 0u, "first attempt pkt_id=1, dup=0");
    CHECK(EventSync_GetPendingCount() == 1u, "pending STILL 1 while in-flight (not popped!)");

    /* Kiem tra ma hoa khung MQTT QoS-1 that + giai ma nguoc */
    uint8_t payload8[16];
    uint32_t plen = Boat_Frame_Event_FromRecord(&sent, payload8, sizeof(payload8));
    CHECK(plen == 8u && payload8[7] == (uint8_t)Error_Driver, "legacy 8B payload matches");

    uint8_t wire[128];
    uint32_t wlen = 0u;
    lwmqtt_string_t topic = { .len = 21u, .data = "scharge/event/1000000" };
    lwmqtt_message_t msg = { .qos = LWMQTT_QOS1, .retained = false, .payload = payload8, .payload_len = plen, .id = pkt_id };
    CHECK(lwmqtt_encode_publish(wire, sizeof(wire), &wlen, dup, pkt_id, topic, msg) == LWMQTT_SUCCESS,
          "lwmqtt_encode_publish OK");

    uint8_t *p = wire;
    lwmqtt_message_t dec;
    memset(&dec, 0, sizeof(dec));
    CHECK(MQTT_decodePublish(&p, wlen, &dec) == LWMQTT_SUCCESS, "MQTT_decodePublish OK");
    CHECK(dec.qos == LWMQTT_QOS1 && dec.id == pkt_id && dec.payload_len == 8u, "decoded QoS1 packet_id & 8B payload");

    /* Gia lap Broker gui PUBACK(pkt_id) -> giai ma bang MQTT_decodePuback */
    uint8_t puback_wire[4] = { 0x40u, 0x02u, (uint8_t)(pkt_id >> 8), (uint8_t)(pkt_id & 0xFFu) };
    uint8_t *pa = puback_wire;
    lwmqtt_message_t dec_ack;
    CHECK(MQTT_decodePuback(&pa, 4u, &dec_ack) == LWMQTT_SUCCESS && dec_ack.id == pkt_id, "MQTT_decodePuback OK");

    CHECK(EventSync_OnPuback(dec_ack.id, 1100u), "matching PUBACK commits");
    drain_storage(1110u, 8);
    CHECK(g_evt_sync_live.events_acked == 1u, "acked=1");
    CHECK(EventSync_GetPendingCount() == 0u, "pending=0 after commit");
    CHECK(sd.compact_calls == 1u, "EVT_Q.BIN compacted when empty");
}

/* ==================== TEST 02: Wrong ACK, Late ACK, Dup ACK, Timeout Retry DUP=1 ==================== */
static void test_02_bad_acks_and_retry_dup(void)
{
    printf("[Test 02] Wrong ACK, Late ACK, Dup ACK, Timeout & Backoff Retry (DUP=1)\n");
    mock_sd_image_t sd;
    memset(&sd, 0, sizeof(sd));
    sd.ready = true;
    event_sync_storage_ops_t ops = make_sd_ops(&sd);

    event_sync_config_t cfg;
    EventSync_GetDefaultConfig(&cfg);
    cfg.sd_capacity    = 32u;
    cfg.ack_timeout_ms = 6000u;
    cfg.backoff_min_ms = 1000u;
    cfg.backoff_max_ms = 8000u;
    cfg.burst_pace_ms  = 200u;

    EventSync_Init(&cfg, &ops);
    EventSync_OnStorageMounted(1000u);
    EventSync_OnLinkStateChanged(true, 1000u);
    EventSync_Enqueue(Error_BMS, 0x10u, 0u, EVT_SRC_BMS, &currentTime, true, 12u, true, NULL);
    drain_storage(1000u, 8);

    event_sync_record_t r1, r2;
    uint16_t id1 = 0u, id2 = 0u;
    uint8_t dup1 = 9u, dup2 = 9u;

    CHECK(EventSync_BeginSend(2000u, &r1, &id1, &dup1), "send attempt 1");
    CHECK(dup1 == 0u && id1 == 1u, "attempt 1 dup=0, id=1");

    /* Wrong packet_id PUBACK -> KHONG commit! */
    CHECK(!EventSync_OnPuback(999u, 2500u), "wrong PUBACK(999) rejected");
    CHECK(EventSync_GetPendingCount() == 1u, "pending still 1 after wrong PUBACK");
    CHECK(g_evt_sync_live.wrong_ack_cnt == 1u, "wrong_ack_cnt=1");

    /* Qua han 6s -> PollTimeout -> KHONG commit, tang backoff 1000ms */
    EventSync_PollTimeout(8000u);
    CHECK(g_evt_sync_live.timeout_cnt == 1u && g_evt_sync_live.retry_cnt == 1u, "timeout & retry counted");
    CHECK(EventSync_GetPendingCount() == 1u, "pending still 1 after timeout");
    CHECK(!EventSync_BeginSend(8500u, &r2, &id2, &dup2), "blocked during 1s backoff");

    /* Sau 1s backoff -> gui lai cung su kien voi DUP=1 va pkt_id=2 */
    CHECK(EventSync_BeginSend(9000u, &r2, &id2, &dup2), "retry attempt 2 after backoff");
    CHECK(dup2 == 1u && id2 == 2u, "attempt 2 dup=1, id=2");
    CHECK(r2.boot_session_id == r1.boot_session_id && r2.event_seq == r1.event_seq, "same stable event identity");

    /* PUBACK tre cua goi cu id1=1 -> bi bo qua, KHONG commit */
    CHECK(!EventSync_OnPuback(id1, 9100u), "late PUBACK(1) rejected while waiting for id=2");
    CHECK(g_evt_sync_live.wrong_ack_cnt == 2u, "wrong_ack_cnt=2");
    CHECK(EventSync_GetPendingCount() == 1u, "pending still 1");

    /* PUBACK khop id2=2 -> COMMIT! */
    CHECK(EventSync_OnPuback(id2, 9200u), "matching PUBACK(2) accepted");
    CHECK(EventSync_GetPendingCount() == 0u && g_evt_sync_live.events_acked == 1u, "committed cleanly");

    /* PUBACK trung lap id2=2 -> bi bo qua, acked van = 1 */
    CHECK(!EventSync_OnPuback(id2, 9300u), "duplicate PUBACK(2) ignored");
    CHECK(g_evt_sync_live.dup_or_late_ack_cnt == 1u && g_evt_sync_live.events_acked == 1u, "no double commit");
}

/* ==================== TEST 03: 03 CHU KY MAT/CO SONG 4G (CHI TIEU E — SO KH&CN) ==================== */
static void test_03_three_4g_drop_recovery_cycles(void)
{
    printf("[Test 03] 03 4G Drop/Recovery Cycles (100%% sync, 0 loss, 0 duplicate)\n");
    mock_sd_image_t sd;
    memset(&sd, 0, sizeof(sd));
    sd.ready = true;
    event_sync_storage_ops_t ops = make_sd_ops(&sd);

    event_sync_config_t cfg;
    EventSync_GetDefaultConfig(&cfg);
    cfg.sd_capacity   = 64u;
    cfg.burst_pace_ms = 200u;

    EventSync_Init(&cfg, &ops);
    EventSync_OnStorageMounted(1000u);
    EventSync_OnLinkStateChanged(true, 1000u);
    drain_storage(1000u, 8);

    mock_server_t srv;
    memset(&srv, 0, sizeof(srv));

    event_sync_record_t expected[64];
    uint32_t exp_cnt = 0u;
    uint32_t now = 2000u;

    /* ---- CHU KY 1: Rot mang GIUA CHUNG sau khi gui, truoc PUBACK + 12 su kien offline ---- */
    EventSync_Enqueue(Pow_Status_Driver, 1u, 0u, EVT_SRC_VCU, &currentTime, true, 2u, true, &expected[exp_cnt++]);
    drain_storage(now, 8);

    event_sync_record_t rec;
    uint16_t pid = 0u;
    uint8_t dup = 0u;
    CHECK(EventSync_BeginSend(now, &rec, &pid, &dup), "C1: mid-flight event sent");
    /* Gia su server da nhan goi nhung PUBACK bi mat do rot 4G! */
    srv_receive(&srv, &rec, dup);
    EventSync_OnLinkStateChanged(false, now + 500u);
    now += 1000u;

    /* 12 su kien phat sinh khi mat 4G (gom canh bao xuat hien roi het khi offline!) */
    for (uint32_t i = 0u; i < 12u; i++) {
        uint8_t code = (i == 3u || i == 4u) ? (uint8_t)Error_Driver : (uint8_t)ChDirection_Motor;
        uint32_t val = (i == 3u) ? 0x0040u : ((i == 4u) ? 0x0000u : (i % 3u));
        CHECK(EventSync_Enqueue(code, val, 0u, EVT_SRC_DRIVER, &currentTime, true, now / 1000u, i == 3u, &expected[exp_cnt++]),
              "C1 offline enqueue");
        drain_storage(now, 8);
        now += 1000u;
    }
    CHECK(EventSync_GetPendingCount() == 13u, "C1: all 13 events safely persisted offline");

    /* Co song 4G lai -> dong bo bu */
    EventSync_OnLinkStateChanged(true, now);
    while (EventSync_GetPendingCount() > 0u) {
        drain_storage(now, 4);
        if (EventSync_BeginSend(now, &rec, &pid, &dup)) {
            srv_receive(&srv, &rec, dup);
            CHECK(EventSync_OnPuback(pid, now + 50u), "C1 recovery PUBACK");
        }
        now += 250u;
    }
    drain_storage(now, 8);
    CHECK(srv.unique_cnt == 13u, "C1: 13/13 unique synced");
    CHECK(srv.dup_rx_cnt == 1u, "C1: mid-flight event retransmitted & deduped by server");

    /* ---- CHU KY 2: Rot 4G lan 2 + 15 su kien (co timeout + retry giua chung) ---- */
    EventSync_OnLinkStateChanged(false, now);
    now += 1000u;
    for (uint32_t i = 0u; i < 15u; i++) {
        uint8_t code = (i % 2u == 0u) ? (uint8_t)Error_BMS : (uint8_t)ChStatus_GPS;
        CHECK(EventSync_Enqueue(code, 100u + i, 0u, EVT_SRC_BMS, &currentTime, true, now / 1000u, true, &expected[exp_cnt++]),
              "C2 offline enqueue");
        drain_storage(now, 8);
        now += 500u;
    }

    EventSync_OnLinkStateChanged(true, now);
    bool injected_timeout = false;
    while (EventSync_GetPendingCount() > 0u) {
        drain_storage(now, 4);
        if (EventSync_BeginSend(now, &rec, &pid, &dup)) {
            if (!injected_timeout && (rec.event_seq == expected[18].event_seq)) {
                /* Gia lap 1 goi bi mat PUBACK -> timeout & retry voi DUP=1 */
                injected_timeout = true;
                now += 6100u;
                EventSync_PollTimeout(now);
            } else {
                srv_receive(&srv, &rec, dup);
                CHECK(EventSync_OnPuback(pid, now + 40u), "C2 recovery PUBACK");
            }
        }
        now += 300u;
    }
    drain_storage(now, 8);
    CHECK(srv.unique_cnt == 28u, "C2: 28/28 unique synced");

    /* ---- CHU KY 3: Rot 4G lan 3 + 20 su kien -> hoi phuc 100% ---- */
    EventSync_OnLinkStateChanged(false, now);
    now += 1000u;
    for (uint32_t i = 0u; i < 20u; i++) {
        CHECK(EventSync_Enqueue(ChState_VCU, i, 0u, EVT_SRC_VCU, &currentTime, true, now / 1000u, false, &expected[exp_cnt++]),
              "C3 offline enqueue");
        drain_storage(now, 8);
        now += 300u;
    }

    EventSync_OnLinkStateChanged(true, now);
    while (EventSync_GetPendingCount() > 0u) {
        drain_storage(now, 4);
        if (EventSync_BeginSend(now, &rec, &pid, &dup)) {
            srv_receive(&srv, &rec, dup);
            CHECK(EventSync_OnPuback(pid, now + 30u), "C3 recovery PUBACK");
        }
        now += 250u;
    }
    drain_storage(now, 8);

    CHECK(exp_cnt == 48u && srv.unique_cnt == 48u, "All 48/48 events synced across 3 4G drop/recovery cycles");
    CHECK(EventSync_GetPendingCount() == 0u, "pending=0 after 3 cycles");
    CHECK(g_evt_sync_live.link_drop_cnt == 3u && g_evt_sync_live.link_recover_cnt == 3u, "3 drops & 3 recoveries recorded");

    /* Doi chieu tung ban ghi 1-1 */
    bool all_found = true;
    for (uint32_t i = 0u; i < exp_cnt; i++) {
        if (!srv_has_event(&srv, expected[i].boot_session_id, expected[i].event_seq,
                           expected[i].event_code, expected[i].event_data)) {
            all_found = false;
            break;
        }
    }
    CHECK(all_found, "100% exact 1-to-1 match of all 48 generated events on server");
}

/* ==================== TEST 04: Power Loss (Mid-Flight, Torn A/B Header, Tail Write) ==================== */
static void test_04_power_loss_and_recovery(void)
{
    printf("[Test 04] Power-Loss Mid-Flight, Torn A/B Header & Tail Record Recovery\n");
    mock_sd_image_t sd;
    memset(&sd, 0, sizeof(sd));
    sd.ready = true;
    event_sync_storage_ops_t ops = make_sd_ops(&sd);

    event_sync_config_t cfg;
    EventSync_GetDefaultConfig(&cfg);
    cfg.sd_capacity   = 32u;
    cfg.burst_pace_ms = 0u;

    /* Boot 1: luu 2 su kien, gui su kien #1 nhung MAT NGUON truoc PUBACK */
    EventSync_Init(&cfg, &ops);
    EventSync_OnStorageMounted(1000u);
    EventSync_OnLinkStateChanged(true, 1000u);
    EventSync_Enqueue(Error_Driver, 0xAAu, 0u, EVT_SRC_DRIVER, &currentTime, true, 5u, true, NULL);
    EventSync_Enqueue(Error_BMS,    0xBBu, 0u, EVT_SRC_BMS,    &currentTime, true, 6u, true, NULL);
    drain_storage(1000u, 12);

    event_sync_record_t r1;
    uint16_t pid = 0u;
    uint8_t dup = 0u;
    CHECK(EventSync_BeginSend(1100u, &r1, &pid, &dup), "Boot 1: evt 1 in-flight");
    /* Gia lap: ghi su kien #3 xuong data slot NHUNG mat nguon truoc khi commit header A/B! */
    sd.fail_next_hdr_write = true;
    EventSync_Enqueue(Pow_Status_Driver, 0xCCu, 0u, EVT_SRC_VCU, &currentTime, true, 7u, true, NULL);
    EventSync_ServiceStorage(1200u); /* Ghi record 3 vao slot 2, nhung ghi header bi fail! */

    /* Gia lap them: khe header cu bi ghi do dang (corrupt CRC) */
    uint8_t corrupt_slot = (uint8_t)(g_evt_sync_live.active_hdr_slot ^ 1u);
    sd.hdr_slots[corrupt_slot].crc32 ^= 0xDEADBEEFUL;
    sd.hdr_written[corrupt_slot] = true;

    /* ---- REBOOT (Boot 2) ---- */
    EventSync_Init(&cfg, &ops);
    EventSync_SetResetReason(EVT_RESET_POR);
    EventSync_OnStorageMounted(100u);
    CHECK(EventSync_GetBootSessionId() == 2u, "Boot 2: boot_session_id incremented to 2");
    CHECK(g_evt_sync_live.tail_rec_recovered_cnt == 1u, "Boot 2: uncommitted tail record #3 recovered!");
    CHECK((g_evt_sync_live.flags & EVT_SYNC_FLAG_CORRUPT_RECOVERED) != 0u, "Boot 2: torn A/B header flagged");
    CHECK(EventSync_GetPendingCount() == 3u, "Boot 2: all 3 events (1 in-flight + 2 queued + 3 tail) intact!");

    EventSync_OnLinkStateChanged(true, 200u);
    uint32_t synced_vals[4] = {0};
    uint32_t cnt = 0u;
    uint32_t t = 200u;
    while (EventSync_GetPendingCount() > 0u && cnt < 4u) {
        drain_storage(t, 4);
        if (EventSync_BeginSend(t, &r1, &pid, &dup)) {
            synced_vals[cnt++] = r1.event_data;
            CHECK(r1.boot_session_id == 1u, "Boot 2: preserved original boot_session_id=1");
            CHECK(EventSync_OnPuback(pid, t + 10u), "Boot 2 PUBACK");
        }
        t += 50u;
    }
    CHECK(cnt == 3u && synced_vals[0] == 0xAAu && synced_vals[1] == 0xBBu && synced_vals[2] == 0xCCu,
          "Boot 2: all 3 events delivered in exact order after power loss");
}

/* ==================== TEST 05: Single Corrupt Record Isolation ==================== */
static void test_05_single_corrupt_record_isolation(void)
{
    printf("[Test 05] Single Corrupt Record CRC Isolation (rest of queue preserved)\n");
    mock_sd_image_t sd;
    memset(&sd, 0, sizeof(sd));
    sd.ready = true;
    event_sync_storage_ops_t ops = make_sd_ops(&sd);

    event_sync_config_t cfg;
    EventSync_GetDefaultConfig(&cfg);
    cfg.sd_capacity   = 32u;
    cfg.burst_pace_ms = 0u;

    EventSync_Init(&cfg, &ops);
    EventSync_OnStorageMounted(1000u);
    for (uint32_t i = 1u; i <= 5u; i++) {
        EventSync_Enqueue(ChState_VCU, i * 10u, 0u, EVT_SRC_VCU, &currentTime, true, i, false, NULL);
    }
    drain_storage(1000u, 20);
    CHECK(EventSync_GetPendingCount() == 5u, "5 records persisted");

    /* Lam hong CRC cua ban ghi #2 (slot 1) */
    sd.rec_slots[1].event_data ^= 0x5555u;

    EventSync_OnLinkStateChanged(true, 2000u);
    uint32_t vals[5] = {0};
    uint32_t cnt = 0u;
    uint32_t t = 2000u;
    for (int iter = 0; iter < 30 && EventSync_GetPendingCount() > 0u; iter++) {
        drain_storage(t, 4);
        event_sync_record_t r;
        uint16_t pid = 0u;
        uint8_t dup = 0u;
        if (EventSync_BeginSend(t, &r, &pid, &dup)) {
            vals[cnt++] = r.event_data;
            EventSync_OnPuback(pid, t + 10u);
        }
        t += 50u;
    }
    drain_storage(t, 8);
    CHECK(g_evt_sync_live.corrupt_rec_skipped_cnt == 1u, "only 1 corrupt record isolated");
    CHECK(cnt == 4u && vals[0] == 10u && vals[1] == 30u && vals[2] == 40u && vals[3] == 50u,
          "records #1, #3, #4, #5 delivered intact (NOT wiped!)");
}

/* ==================== TEST 06: Queue Full Policy (NO Silent Overwrite) ==================== */
static void test_06_queue_full_no_silent_overwrite(void)
{
    printf("[Test 06] Queue Full Policy (NO silent overwrite, warning flag & drop counter)\n");
    mock_sd_image_t sd;
    memset(&sd, 0, sizeof(sd));
    sd.ready = true;
    event_sync_storage_ops_t ops = make_sd_ops(&sd);

    event_sync_config_t cfg;
    EventSync_GetDefaultConfig(&cfg);
    cfg.sd_capacity   = 8u;
    cfg.burst_pace_ms = 0u;

    EventSync_Init(&cfg, &ops);
    EventSync_OnStorageMounted(1000u);

    uint32_t ok_cnt = 0u, rej_cnt = 0u;
    for (uint32_t i = 1u; i <= 12u; i++) {
        if (EventSync_Enqueue(Error_Driver, i, 0u, EVT_SRC_DRIVER, &currentTime, true, i, true, NULL)) {
            ok_cnt++;
        } else {
            rej_cnt++;
        }
        drain_storage(1000u + i * 10u, 8);
    }

    CHECK(ok_cnt == 8u && rej_cnt == 4u, "accepted 8, rejected 4 without silent overwrite");
    CHECK(EventSync_IsQueueFullWarning(), "EVT_SYNC_FLAG_QUEUE_FULL raised");
    CHECK(g_evt_sync_live.events_generated == 12u, "generated=12");
    CHECK(g_evt_sync_live.events_persisted == 8u, "persisted=8");
    CHECK(g_evt_sync_live.events_dropped_full == 4u, "dropped_full=4");

    /* Ket noi lai 4G: xac minh 8 ban ghi goc 1..8 con nguyen ven (khong bi ghi de) */
    EventSync_OnLinkStateChanged(true, 5000u);
    uint32_t synced = 0u;
    bool order_ok = true;
    uint32_t t = 5000u;
    while (EventSync_GetPendingCount() > 0u) {
        drain_storage(t, 4);
        event_sync_record_t r;
        uint16_t pid = 0u;
        uint8_t dup = 0u;
        if (EventSync_BeginSend(t, &r, &pid, &dup)) {
            synced++;
            if (r.event_data != synced) {
                order_ok = false;
            }
            EventSync_OnPuback(pid, t + 10u);
        }
        t += 50u;
    }
    CHECK(synced == 8u && order_ok, "original 8 unsent events 1..8 preserved intact");
    CHECK(!EventSync_IsQueueFullWarning(), "queue full flag cleared after drain");
}

/* ==================== TEST 07: No-SD RAM Fallback Mode ==================== */
static void test_07_ram_fallback_mode(void)
{
    printf("[Test 07] No-SD RAM Fallback Mode (Peek/Commit + No Silent Overwrite)\n");
    event_sync_config_t cfg;
    EventSync_GetDefaultConfig(&cfg);
    cfg.ram_capacity  = 4u;
    cfg.burst_pace_ms = 0u;

    EventSync_Init(&cfg, NULL);
    CHECK((g_evt_sync_live.flags & EVT_SYNC_FLAG_RAM_FALLBACK) != 0u, "RAM fallback flag active");

    CHECK(EventSync_Enqueue(Error_BMS, 1u, 0u, EVT_SRC_BMS, &currentTime, false, 1u, true, NULL), "ram 1");
    CHECK(EventSync_Enqueue(Error_BMS, 2u, 0u, EVT_SRC_BMS, &currentTime, false, 2u, true, NULL), "ram 2");
    CHECK(EventSync_Enqueue(Error_BMS, 3u, 0u, EVT_SRC_BMS, &currentTime, false, 3u, true, NULL), "ram 3");
    CHECK(EventSync_Enqueue(Error_BMS, 4u, 0u, EVT_SRC_BMS, &currentTime, false, 4u, true, NULL), "ram 4");
    CHECK(!EventSync_Enqueue(Error_BMS, 5u, 0u, EVT_SRC_BMS, &currentTime, false, 5u, true, NULL), "ram 5 rejected");
    CHECK(g_evt_sync_live.events_dropped_full == 1u, "ram dropped=1");

    EventSync_OnLinkStateChanged(true, 1000u);
    event_sync_record_t r;
    uint16_t pid = 0u;
    uint8_t dup = 0u;
    CHECK(EventSync_BeginSend(1000u, &r, &pid, &dup) && r.event_data == 1u && dup == 0u, "ram peek 1");
    CHECK(!EventSync_OnPuback(777u, 1100u), "ram wrong ACK rejected");
    EventSync_OnSendTimeout(7000u, false);
    CHECK(EventSync_BeginSend(9000u, &r, &pid, &dup) && r.event_data == 1u && dup == 1u, "ram retry 1 DUP=1");
    CHECK(EventSync_OnPuback(pid, 9100u), "ram commit 1");
    CHECK(EventSync_GetPendingCount() == 3u, "ram pending=3");
}

/* ==================== TEST 08: Circular Wrap-Around Stress ==================== */
static void test_08_circular_wrap_stress(void)
{
    printf("[Test 08] Circular Ring Wrap-Around Stress (45 events over 16-slot ring)\n");
    mock_sd_image_t sd;
    memset(&sd, 0, sizeof(sd));
    sd.ready = true;
    event_sync_storage_ops_t ops = make_sd_ops(&sd);

    event_sync_config_t cfg;
    EventSync_GetDefaultConfig(&cfg);
    cfg.sd_capacity   = 16u;
    cfg.burst_pace_ms = 0u;

    EventSync_Init(&cfg, &ops);
    EventSync_OnStorageMounted(1000u);
    EventSync_OnLinkStateChanged(true, 1000u);

    uint32_t next_expected = 1u;
    uint32_t t = 1000u;
    for (uint32_t i = 1u; i <= 45u; i++) {
        CHECK(EventSync_Enqueue(ChDirection_Motor, i, i - 1u, EVT_SRC_DRIVER, &currentTime, true, i, false, NULL),
              "wrap enqueue");
        drain_storage(t, 4);
        if ((i % 5u) == 0u || i == 45u) {
            while (EventSync_GetPendingCount() > 0u) {
                drain_storage(t, 4);
                event_sync_record_t r;
                uint16_t pid = 0u;
                uint8_t dup = 0u;
                if (EventSync_BeginSend(t, &r, &pid, &dup)) {
                    CHECK(r.event_data == next_expected, "wrap order match");
                    next_expected++;
                    EventSync_OnPuback(pid, t + 5u);
                }
                t += 20u;
            }
        }
        t += 20u;
    }
    drain_storage(t, 8);
    CHECK(next_expected == 46u && EventSync_GetPendingCount() == 0u && g_evt_sync_live.events_acked == 45u,
          "all 45 wrap-around events synced cleanly");
}

/* ==================== TEST 09: Legacy 350B Ping + Versioned V2 JSON Contract ==================== */
static void test_09_server_frames_and_v2_json(void)
{
    printf("[Test 09] Legacy 350B Frame Compatibility + Versioned V2 JSON Contract\n");
    bms.batt1.voltage_V   = 75.4f;
    bms.batt1.current_A   = -12.5f;
    bms.batt1.soc_percent = 84u;
    bms.cellVolt.max_cell_mV = 3340u;
    bms.cellVolt.min_cell_mV = 3328u;
    gpsData.state     = 3u;
    gpsData.latitude  = 110923456;
    gpsData.longitude = 1070345678;
    gpsData.sog       = 1250u;

    uint8_t ping350[360];
    uint32_t plen = Boat_Frame_Ping_Complete(ping350, sizeof(ping350));
    CHECK(plen == 350u, "legacy ping length=350B");
    CHECK(FrameCheck(ping350, plen) == 1u, "legacy ping checksum valid");

    char json[768];
    uint32_t jlen = Boat_Frame_TelemetryV2_Json(json, sizeof(json));
    CHECK(jlen > 100u && jlen < sizeof(json), "V2 telemetry JSON encoded");
    CHECK(strstr(json, "\"v\":2") != NULL, "V2 has schema version 2");
    CHECK(strstr(json, "\"dev\":1000000") != NULL, "V2 has device_id");
    CHECK(strstr(json, "\"fw\":\"V1.0.0\"") != NULL, "V2 has fw_ver");
    CHECK(strstr(json, "\"tls\":0") != NULL, "V2 honestly reports tls=0 (no fake TLS)");
    CHECK(strstr(json, "\"mppt\":{\"st\":") != NULL, "V2 includes live MPPT block");
    CHECK(strstr(json, "\"trip\":{") != NULL, "V2 includes trip & solar_wh fields");

    event_sync_record_t rec;
    memset(&rec, 0, sizeof(rec));
    rec.boot_session_id = 3u;
    rec.event_seq       = 19u;
    rec.event_code      = (uint8_t)Error_Driver;
    rec.event_data      = 0x0004u;
    rec.prev_data       = 0x0000u;
    rec.time_quality    = 1u;
    rec.source          = (uint8_t)EVT_SRC_DRIVER;
    rec.date_time[0] = 45u; rec.date_time[1] = 12u; rec.date_time[2] = 14u;
    rec.date_time[3] = 30u; rec.date_time[4] = 12u; rec.date_time[5] = 26u;

    char ev_json[320];
    uint32_t elen = Boat_Frame_EventV2_Json(ev_json, sizeof(ev_json), &rec, 1u);
    CHECK(elen > 60u && elen < sizeof(ev_json), "V2 event JSON encoded");
    CHECK(strstr(ev_json, "\"evt_id\":\"1000000-3-19\"") != NULL, "V2 event stable dedup id");
    CHECK(strstr(ev_json, "\"dup\":1") != NULL, "V2 event dup=1");
}

/* ==================== TEST 10: Modbus FC04 184..199 Live Diagnostic Snapshot ==================== */
static uint16_t calc_mb_crc16(const uint8_t *buf, uint16_t len)
{
    uint16_t crc = 0xFFFFu;
    for (uint16_t i = 0u; i < len; i++) {
        crc ^= buf[i];
        for (uint8_t b = 0u; b < 8u; b++) {
            if (crc & 1u) crc = (uint16_t)((crc >> 1) ^ 0xA001u);
            else crc >>= 1;
        }
    }
    return crc;
}

static void test_10_modbus_fc04_dot3_regs(void)
{
    printf("[Test 10] Modbus RTU FC04 184..199 Dot 3 Diagnostic Registers\n");
    mock_sd_image_t sd;
    memset(&sd, 0, sizeof(sd));
    sd.ready = true;
    event_sync_storage_ops_t ops = make_sd_ops(&sd);

    event_sync_config_t cfg;
    EventSync_GetDefaultConfig(&cfg);
    cfg.sd_capacity   = 4u;
    cfg.burst_pace_ms = 0u;

    telem_backfill_config_t tcfg;
    TelemBackfill_GetDefaultConfig(&tcfg);
    tcfg.send_pace_ms = 0u;

    EventSync_SetResetReason(EVT_RESET_IWDG | EVT_RESET_PIN);
    EventSync_Init(&cfg, &ops);
    TelemBackfill_Init(&tcfg, NULL); /* RAM mode cho telemetry trong test FC04 */
    EventSync_OnStorageMounted(1000u);
    EventSync_OnLinkStateChanged(true, 1000u);
    EventSync_OnLinkStateChanged(false, 1100u); /* 1 drop cycle */

    /* Luu 2 diem telemetry 30s khi offline */
    uint8_t f350[350];
    Boat_Frame_Ping_Complete(f350, sizeof(f350));
    CHECK(TelemBackfill_EnqueueFrame(f350, 350u, true, true, 1130u), "D3 MB tel 1");
    CHECK(TelemBackfill_EnqueueFrame(f350, 350u, true, true, 1160u), "D3 MB tel 2");

    for (uint32_t i = 1u; i <= 5u; i++) {
        EventSync_Enqueue(Error_Driver, i, 0u, EVT_SRC_DRIVER, &currentTime, true, i, true, NULL);
        drain_storage(1200u + i * 10u, 8);
    }
    /* 4 persisted, 1 dropped -> reconnect & ACK 1 event */
    EventSync_OnLinkStateChanged(true, 2000u);
    drain_storage(2000u, 8);
    event_sync_record_t r;
    uint16_t pid = 0u;
    uint8_t dup = 0u;
    CHECK(EventSync_BeginSend(2000u, &r, &pid, &dup), "D3 MB send 1");
    CHECK(!EventSync_OnPuback(1234u, 2010u), "D3 MB wrong ACK");
    CHECK(EventSync_OnPuback(pid, 2020u), "D3 MB valid ACK");
    drain_storage(2030u, 8);

    /* Doc 16 thanh ghi FC04 184..199 qua khung Modbus RTU that */
    mock_sd_evt_csv_cnt = 42u;
    uint8_t req[8] = { 0x01u, 0x04u, 0x00u, (uint8_t)ADR_INPUT_D3_FIRST, 0x00u, 16u, 0x00u, 0x00u };
    uint16_t crc = calc_mb_crc16(req, 6u);
    req[6] = (uint8_t)(crc & 0xFFu);
    req[7] = (uint8_t)(crc >> 8);

    uint8_t resp[64];
    memset(resp, 0, sizeof(resp));
    Packet_Modbus_Slaver pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.id_slaver           = SLAVER_ADDRESS;
    pkt.buf_recv            = req;
    pkt.len_buf_recv        = 8u;
    pkt.size_buf_recv       = sizeof(req);
    pkt.buf_resp            = resp;
    pkt.size_buf_resp       = sizeof(resp);
    pkt.OnMessageRecvHandle = SlaverSerial_MessageHandle;
    pkt.systemInforRefresh  = SlaverSerial_Update;

    CHECK(ModbusSlaver_DecodeMsg(&pkt) == SUCCESSFUL, "FC04 184..199 ModbusSlaver_DecodeMsg OK");
    Slaver_Do(&pkt);
    Slaver_PrepareRespond(&pkt);
    uint16_t rlen = pkt.len_buf_resp;
    CHECK(rlen == (3u + 16u * 2u + 2u), "FC04 184..199 response length = 37B");
    CHECK(resp[0] == 0x01u && resp[1] == 0x04u && resp[2] == 32u, "FC04 header valid");

    uint16_t regs[16];
    for (int i = 0; i < 16; i++) {
        regs[i] = (uint16_t)(((uint16_t)resp[3 + i * 2] << 8) | resp[4 + i * 2]);
    }

    CHECK(regs[0]  == 1u,                                    "184 BOOT_ID_LO=1");
    CHECK(regs[1]  == (EVT_RESET_IWDG | EVT_RESET_PIN),      "185 RESET_REASON matches");
    CHECK((regs[3] & EVT_SYNC_FLAG_SD_MOUNTED) != 0u,        "187 FLAGS SD_MOUNTED=1");
    CHECK((regs[3] & EVT_SYNC_FLAG_MQTT_LINK_UP) != 0u,      "187 FLAGS MQTT_LINK_UP=1");
    CHECK((regs[3] & EVT_SYNC_FLAG_TLS_ACTIVE) == 0u,        "187 FLAGS TLS_ACTIVE=0");
    CHECK((regs[3] & EVT_SYNC_FLAG_TEL_PENDING) != 0u,       "187 FLAGS TEL_PENDING=1");
    CHECK(regs[4]  == 5u,                                    "188 EVT_GENERATED=5");
    CHECK(regs[5]  == 4u,                                    "189 EVT_PERSISTED=4");
    CHECK(regs[6]  == 1u,                                    "190 EVT_ACKED=1");
    CHECK(regs[7]  == 3u,                                    "191 EVT_PENDING=3");
    CHECK(regs[8]  == 1u,                                    "192 EVT_DROPPED=1");
    CHECK(regs[10] == 1u,                                    "194 BAD_ACK_CNT=1");
    CHECK(regs[12] == 42u,                                   "196 CSV_EVT_CNT=42");
    CHECK(regs[13] == 2u,                                    "197 TEL_PENDING=2");
    CHECK(regs[14] == 0u,                                    "198 TEL_ACKED=0");
    CHECK(regs[15] == 1u,                                    "199 DROP_CYCLES=1");
}

/* ==================== Gia lap TEL_Q.BIN SD Image cho Test 11 ==================== */
#define MOCK_TEL_MAX_SLOTS 16u

typedef struct {
    bool                    ready;
    uint32_t                compact_calls;
    telem_backfill_hdr_t    hdr_slots[EVT_SYNC_HDR_SLOTS];
    bool                    hdr_written[EVT_SYNC_HDR_SLOTS];
    telem_backfill_record_t rec_slots[MOCK_TEL_MAX_SLOTS];
    bool                    rec_written[MOCK_TEL_MAX_SLOTS];
} mock_tel_sd_t;

static bool tel_mock_ready(void *c) { return ((mock_tel_sd_t *)c)->ready; }
static bool tel_mock_read_hdr(void *c, uint8_t s, telem_backfill_hdr_t *o)
{
    mock_tel_sd_t *m = (mock_tel_sd_t *)c;
    if (!m->ready || s >= EVT_SYNC_HDR_SLOTS || !m->hdr_written[s]) return false;
    *o = m->hdr_slots[s];
    return true;
}
static bool tel_mock_write_hdr(void *c, uint8_t s, const telem_backfill_hdr_t *h)
{
    mock_tel_sd_t *m = (mock_tel_sd_t *)c;
    if (!m->ready || s >= EVT_SYNC_HDR_SLOTS) return false;
    m->hdr_slots[s] = *h;
    m->hdr_written[s] = true;
    return true;
}
static bool tel_mock_read_rec(void *c, uint32_t s, telem_backfill_record_t *o)
{
    mock_tel_sd_t *m = (mock_tel_sd_t *)c;
    if (!m->ready || s >= MOCK_TEL_MAX_SLOTS || !m->rec_written[s]) return false;
    *o = m->rec_slots[s];
    return true;
}
static bool tel_mock_write_rec(void *c, uint32_t s, const telem_backfill_record_t *r)
{
    mock_tel_sd_t *m = (mock_tel_sd_t *)c;
    if (!m->ready || s >= MOCK_TEL_MAX_SLOTS) return false;
    m->rec_slots[s] = *r;
    m->rec_written[s] = true;
    return true;
}
static bool tel_mock_compact(void *c)
{
    mock_tel_sd_t *m = (mock_tel_sd_t *)c;
    if (!m->ready) return false;
    m->compact_calls++;
    return true;
}

static void drain_tel_storage(uint32_t now_ms, int max_steps)
{
    for (int i = 0; i < max_steps; i++) {
        if (!TelemBackfill_ServiceStorage(now_ms)) break;
    }
}

/* ==================== TEST 11: TEL_Q.BIN 30s Backfill & Strict Priority Behind EVT_Q.BIN ==================== */
static void test_11_telem_backfill_30s_and_priority(void)
{
    printf("[Test 11] TEL_Q.BIN 30s Backfill (scharge/backup) & Strict Priority Behind Events\n");
    mock_sd_image_t evt_sd;
    mock_tel_sd_t   tel_sd;
    memset(&evt_sd, 0, sizeof(evt_sd));
    memset(&tel_sd, 0, sizeof(tel_sd));
    evt_sd.ready = true;
    tel_sd.ready = true;

    event_sync_storage_ops_t evt_ops = make_sd_ops(&evt_sd);
    telem_backfill_storage_ops_t tel_ops = {
        .is_ready       = tel_mock_ready,
        .read_hdr_slot  = tel_mock_read_hdr,
        .write_hdr_slot = tel_mock_write_hdr,
        .read_record    = tel_mock_read_rec,
        .write_record   = tel_mock_write_rec,
        .compact_queue  = tel_mock_compact,
        .ctx            = &tel_sd
    };

    event_sync_config_t ecfg;
    EventSync_GetDefaultConfig(&ecfg);
    ecfg.sd_capacity   = 16u;
    ecfg.burst_pace_ms = 0u;

    telem_backfill_config_t tcfg;
    TelemBackfill_GetDefaultConfig(&tcfg);
    tcfg.sd_capacity        = 4u; /* Kiem tra ghi vong ring khi > 4 diem */
    tcfg.sample_period_ms   = 30000u;
    tcfg.send_pace_ms       = 1000u;
    tcfg.require_valid_time = true;

    EventSync_Init(&ecfg, &evt_ops);
    TelemBackfill_Init(&tcfg, &tel_ops);
    EventSync_OnStorageMounted(1000u);
    TelemBackfill_OnStorageMounted(1000u);
    EventSync_OnLinkStateChanged(true, 1000u);

    /* Khi online: KHONG lay mau offline */
    CHECK(!TelemBackfill_ShouldSampleOffline(35000u), "no offline sampling when online");

    /* Mat 4G tai t=10,000 ms */
    EventSync_OnLinkStateChanged(false, 10000u);
    CHECK(!TelemBackfill_ShouldSampleOffline(25000u), "not yet 30s at +15s");
    CHECK(TelemBackfill_ShouldSampleOffline(40000u),  "due at +30s");

    /* Tu choi luu khi chua co gio thuc (tranh day ngay gia len DecodeDateTimeBackup) */
    uint8_t frame350[350];
    Boat_Frame_Ping_Complete(frame350, sizeof(frame350));
    CHECK(!TelemBackfill_EnqueueFrame(frame350, 350u, false, false, 40000u),
          "rejects unsynced clock frame");

    /* Ghi 6 diem 30s lien tiep (t = 1..6 phut) vao ring capacity=4 -> giu 4 diem moi nhat #3..#6 */
    for (uint8_t m = 1u; m <= 6u; m++) {
        currentTime.minute = m;
        currentTime.sec    = 0u;
        bms.batt1.soc_percent = (uint8_t)(50u + m);
        CHECK(Boat_Frame_Ping_Complete(frame350, sizeof(frame350)) == 350u, "encode 350B point");
        CHECK(TelemBackfill_EnqueueFrame(frame350, 350u, true, true, 40000u + (uint32_t)m * 30000u),
              "enqueue 30s point");
        drain_tel_storage(40000u + (uint32_t)m * 30000u, 8);
    }
    CHECK(TelemBackfill_GetPendingCount() == 4u, "TEL_Q.BIN holds 4 newest points");
    CHECK(g_evt_sync_live.tel_overwritten_cnt == 2u, "2 oldest points ring-overwritten");

    /* Dong thoi phat sinh 2 su kien quan trong vao EVT_Q.BIN */
    EventSync_Enqueue(Error_Driver, 0x0002u, 0u, EVT_SRC_DRIVER, &currentTime, true, 250u, true, NULL);
    EventSync_Enqueue(Error_Driver, 0x0000u, 2u, EVT_SRC_DRIVER, &currentTime, true, 255u, false, NULL);
    drain_storage(255000u, 8);

    /* Co song 4G tro lai tai t=300,000 ms */
    EventSync_OnLinkStateChanged(true, 300000u);
    drain_storage(300000u, 4);
    drain_tel_storage(300000u, 4);

    /* KIEM CHUNG UU TIEN CUNG: Khi EVT_Q.BIN con 2 su kien, TEL_Q.BIN BI CHAN 100%! */
    telem_backfill_record_t trec;
    uint16_t tpid = 0u;
    uint8_t tdup = 0u;
    CHECK(!TelemBackfill_HasPendingToSend(), "TEL_Q.BIN blocked while EVT_Q.BIN pending > 0");
    CHECK(!TelemBackfill_BeginSend(300000u, &trec, &tpid, &tdup), "TelemBackfill_BeginSend blocked");

    /* Day het 2 su kien trong EVT_Q.BIN truoc */
    for (int e = 0; e < 2; e++) {
        drain_storage(300100u + (uint32_t)e * 50u, 4);
        event_sync_record_t erec;
        uint16_t epid = 0u;
        uint8_t edup = 0u;
        CHECK(EventSync_BeginSend(300100u + (uint32_t)e * 50u, &erec, &epid, &edup), "EVT send first");
        CHECK(EventSync_OnPuback(epid, 300120u + (uint32_t)e * 50u), "EVT PUBACK");
    }
    drain_storage(300300u, 8);
    CHECK(EventSync_GetPendingCount() == 0u, "EVT_Q.BIN drained to 0");

    /* Bay gio TEL_Q.BIN moi duoc phep rai 4 diem (phut 3, 4, 5, 6) len scharge/backup/1000000 */
    uint8_t expected_min = 3u;
    uint32_t now = 301000u;
    for (int k = 0; k < 4; k++) {
        drain_tel_storage(now, 4);
        CHECK(TelemBackfill_BeginSend(now, &trec, &tpid, &tdup), "TEL BeginSend after events clear");
        CHECK(FrameCheck(trec.payload, trec.payload_len) == 1u, "350B backup frame checksum valid");
        CHECK(trec.payload[1] == expected_min, "preserved exact offline timestamp minute (3..6)");
        CHECK(trec.payload[46] == (uint8_t)(50u + expected_min), "preserved exact offline SOC");

        /* Ma hoa thu goi MQTT scharge/backup/1000000 */
        uint8_t wire[420];
        uint32_t wlen = 0u;
        lwmqtt_string_t topic = { .len = 22u, .data = "scharge/backup/1000000" };
        lwmqtt_message_t msg = { .qos = LWMQTT_QOS1, .retained = false, .payload = trec.payload, .payload_len = trec.payload_len, .id = tpid };
        CHECK(lwmqtt_encode_publish(wire, sizeof(wire), &wlen, tdup, tpid, topic, msg) == LWMQTT_SUCCESS,
              "scharge/backup MQTT QoS1 wire encode OK");

        if (k == 0) {
            /* Thu sai PUBACK + timeout retry DUP=1 */
            CHECK(!TelemBackfill_OnPuback(8888u, now + 50u), "TEL wrong PUBACK rejected");
            TelemBackfill_OnSendTimeout(now + 6000u, false);
            now += 7500u;
            CHECK(TelemBackfill_BeginSend(now, &trec, &tpid, &tdup) && tdup == 1u, "TEL retry DUP=1");
        }
        CHECK(TelemBackfill_OnPuback(tpid, now + 100u), "TEL matching PUBACK commits");
        expected_min++;
        now += 1200u; /* ton trong send_pace_ms = 1000ms */
    }
    drain_tel_storage(now, 8);
    CHECK(TelemBackfill_GetPendingCount() == 0u && g_evt_sync_live.tel_acked == 4u, "all 4 newest 30s points synced");
    CHECK(tel_sd.compact_calls == 1u, "TEL_Q.BIN compacted when empty");
}

/* ==================== TEST 12: buf[6] (Group) Lossless Event Detail Encoding ==================== */
static void test_12_event_detail_byte_encoding(void)
{
    printf("[Test 12] Legacy 8B Event buf[6] (Group) Detail Encoding (Zero Backend Mod)\n");
    CHECK(Boat_EncodeLegacyEventDetailByte(Error_Driver, 0u) == 0u, "Driver fault cleared -> 0");
    CHECK(Boat_EncodeLegacyEventDetailByte(Error_Driver, 0x0002u) == 2u, "Driver bit1 -> 2");
    CHECK(Boat_EncodeLegacyEventDetailByte(Error_BMS, (1UL << 24)) == 25u, "BMS bit24 -> 25");
    CHECK(Boat_EncodeLegacyEventDetailByte(Error_Driver, 0x0042u) == (2u | 0x80u), "Multi-fault -> bit index | 0x80");
    CHECK(Boat_EncodeLegacyEventDetailByte(ChDirection_Motor, 0u) == 0u, "Gear N -> 0");
    CHECK(Boat_EncodeLegacyEventDetailByte(ChDirection_Motor, 1u) == 1u, "Gear D -> 1");
    CHECK(Boat_EncodeLegacyEventDetailByte(ChDirection_Motor, 2u) == 2u, "Gear R -> 2");
    CHECK(Boat_EncodeLegacyEventDetailByte(Sudden_Acceleration, 1520u) == 15u, "1520 RPM -> 15 (x100 RPM)");

    event_sync_record_t rec;
    memset(&rec, 0, sizeof(rec));
    rec.event_code = (uint8_t)ChDirection_Motor;
    rec.event_data = 2u; /* Reverse R */
    uint8_t f8[8];
    CHECK(Boat_Frame_Event_FromRecord(&rec, f8, sizeof(f8)) == 8u, "8B event encoded");
    CHECK(f8[6] == 2u && f8[7] == (uint8_t)ChDirection_Motor, "buf[6]=2 (Group=R), buf[7]=ChDirection_Motor");
}

/* ==================== TEST 13: MPPT Solar FC04 10..28 & 350B Frame Mapping ==================== */
#include "mppt_master.h"
extern mppt_snapshot_t mock_mppt_snap;
static void test_13_mppt_modbus_and_350b_encoding(void)
{
    printf("[Test 13] MPPT Solar Modbus FC04 10..28, CoilLogoSolar & 350B dgt-iot Frame Mapping\n");
    memset(&mock_mppt_snap, 0, sizeof(mock_mppt_snap));
    mock_mppt_snap.ever_seen       = true;
    mock_mppt_snap.online          = true;
    mock_mppt_snap.comm_lost       = false;
    mock_mppt_snap.slave_id        = 1u;
    mock_mppt_snap.dc_output_state = 0u;
    mock_mppt_snap.battery_type    = 2u; /* LiFePO4 */
    mock_mppt_snap.status_flags    = MPPT_FLAG_MPPT_TRACKING;
    mock_mppt_snap.fault_flags     = 0u;
    mock_mppt_snap.pv_volt_dV      = 1184u; /* 118.4 V */
    mock_mppt_snap.chg_volt_dV     = 825u;  /* 82.5 V */
    mock_mppt_snap.chg_curr_dA     = 100u;  /* 10.0 A */
    mock_mppt_snap.power_W         = 825u;  /* 825 W */
    mock_mppt_snap.batt_volt_dV    = 824u;
    mock_mppt_snap.module_temp_C   = 34;
    mock_mppt_snap.total_energy_Wh = 12345u;
    mock_mppt_snap.eq_volt_dV      = 876u;
    mock_mppt_snap.float_volt_dV   = 876u;
    mock_mppt_snap.dischg_lim_dV   = 684u;
    mock_mppt_snap.chg_curr_lim_dA = 400u;
    mock_mppt_snap.age_ms          = 310u;

    /* 1. Kiem tra FC04 10..28 (19 thanh ghi) */
    uint8_t req[8] = { 0x01u, 0x04u, 0x00u, 10u, 0x00u, 19u, 0x00u, 0x00u };
    uint16_t crc = calc_mb_crc16(req, 6u);
    req[6] = (uint8_t)(crc & 0xFFu);
    req[7] = (uint8_t)(crc >> 8);

    uint8_t resp[64];
    memset(resp, 0, sizeof(resp));
    Packet_Modbus_Slaver pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.id_slaver           = SLAVER_ADDRESS;
    pkt.buf_recv            = req;
    pkt.len_buf_recv        = 8u;
    pkt.size_buf_recv       = sizeof(req);
    pkt.buf_resp            = resp;
    pkt.size_buf_resp       = sizeof(resp);
    pkt.OnMessageRecvHandle = SlaverSerial_MessageHandle;
    pkt.systemInforRefresh  = SlaverSerial_Update;

    CHECK(ModbusSlaver_DecodeMsg(&pkt) == SUCCESSFUL, "FC04 10..28 decode OK");
    Slaver_Do(&pkt);
    Slaver_PrepareRespond(&pkt);
    uint16_t regs[19];
    for (int i = 0; i < 19; i++) {
        regs[i] = (uint16_t)(((uint16_t)resp[3 + i * 2] << 8) | resp[4 + i * 2]);
    }
    CHECK(regs[0]  == 0u,                      "10 SOLAR_FAULT=0 (OK)");
    CHECK(regs[1]  == 1u,                      "11 MPPT_LINK_STATE=1 (ONLINE)");
    CHECK(regs[2]  == MPPT_FLAG_MPPT_TRACKING, "12 STATUS_FLAGS=0x0200");
    CHECK(regs[3]  == 1184u,                   "13 PV_VOLT=118.4V");
    CHECK(regs[4]  == 825u,                    "14 CHG_VOLT=82.5V");
    CHECK(regs[5]  == 100u,                    "15 CHG_CURR=10.0A");
    CHECK(regs[6]  == 825u,                    "16 POWER_W=825W");
    CHECK(regs[9]  == 34u,                     "19 MODULE_TEMP=34C");
    CHECK((((uint32_t)regs[10] << 16) | regs[11]) == 12345u, "20..21 ENERGY_WH=12345Wh");
    CHECK(regs[12] == 2u,                      "22 BATT_TYPE=2 (LiFePO4)");
    CHECK(regs[13] == 876u && regs[16] == 400u,"23,26 SET_EQ=87.6V, CURR_LIM=40.0A");

    /* 2. Kiem tra 350B frame (TempAlu1/2, TubeTempT3, MaxVoltage, MaxCurrentCharger, RelayOutputCode, Ipump) */
    uint8_t f350[350];
    CHECK(Boat_Frame_Ping_Complete(f350, sizeof(f350)) == 350u, "350B MPPT frame len");
    CHECK(FrameCheck(f350, 350u) == 1u, "350B MPPT frame checksum 0xFF");
    uint16_t tube_t   = (uint16_t)(f350[56] | ((uint16_t)f350[57] << 8));
    int16_t  max_v    = (int16_t)(f350[72] | ((uint16_t)f350[73] << 8));
    int16_t  max_i_w  = (int16_t)(f350[74] | ((uint16_t)f350[75] << 8));
    uint16_t alu1_pv  = (uint16_t)(f350[225] | ((uint16_t)f350[226] << 8));
    uint16_t alu2_cur = (uint16_t)(f350[229] | ((uint16_t)f350[230] << 8));
    uint16_t relay    = (uint16_t)(f350[241] | ((uint16_t)f350[242] << 8));
    uint32_t ipump_wh = (uint32_t)f350[270] | ((uint32_t)f350[271] << 8) |
                        ((uint32_t)f350[272] << 16) | ((uint32_t)f350[273] << 24);
    CHECK(tube_t == 34u,                   "350B TubeTempT3 = 34C");
    CHECK(max_v == 8250,                   "350B MaxVoltage = 82.50V (x100)");
    CHECK(max_i_w == 825,                  "350B MaxCurrentCharger = 825W");
    CHECK(alu1_pv == 1184u && f350[227] == 0u, "350B TempAlu1 = 118.4V, IsOpen=0");
    CHECK(alu2_cur == 100u && f350[231] == 0u, "350B TempAlu2 = 10.0A, IsOpen=0");
    CHECK((relay & 0x00C0u) == 0x00C0u,    "350B RelayOutput bit6(V2) & bit7(Online) set");
    CHECK(((relay >> 8) & 0x07u) == 2u,    "350B RelayOutput mode = 2 (MPPT Tracking)");
    CHECK(ipump_wh == 12345u,              "350B Ipump = 12345 Wh (12.345 kWh)");

    /* 3. Kiem tra Error_MPPT legacy 8B detail byte */
    CHECK(Boat_EncodeLegacyEventDetailByte(Error_MPPT, MPPT_FLAG_ERR_PV_OVERVOLT) == 4u, "Error_MPPT bit3 -> 4");
    CHECK(Boat_EncodeLegacyEventDetailByte(Error_MPPT, 0x0040u) == 7u, "Error_MPPT comm_lost bit6 -> 7");
    memset(&mock_mppt_snap, 0, sizeof(mock_mppt_snap));
}

int main(void)
{
    printf("=============================================================\n");
    printf("  VCU DOT 3 UNIT TESTS — BLACKBOX SD CARD & 4G/MQTT SYNC\n");
    printf("=============================================================\n");

    test_01_peek_publish_puback_wire();
    test_02_bad_acks_and_retry_dup();
    test_03_three_4g_drop_recovery_cycles();
    test_04_power_loss_and_recovery();
    test_05_single_corrupt_record_isolation();
    test_06_queue_full_no_silent_overwrite();
    test_07_ram_fallback_mode();
    test_08_circular_wrap_stress();
    test_09_server_frames_and_v2_json();
    test_10_modbus_fc04_dot3_regs();
    test_11_telem_backfill_30s_and_priority();
    test_12_event_detail_byte_encoding();
    test_13_mppt_modbus_and_350b_encoding();

    printf("-------------------------------------------------------------\n");
    printf("TONG KET DOT 3: PASS = %d, FAIL = %d\n", g_pass, g_fail);
    printf("=============================================================\n");
    return (g_fail == 0) ? 0 : 1;
}
