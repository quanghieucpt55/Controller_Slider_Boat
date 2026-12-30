#include "event_sync.h"
#include <stddef.h>
#include <string.h>

/* =========================================================================
 *  DOT 3: HANG DOI SU KIEN BEN VUNG & DONG BO PEEK/COMMIT (THUAN C)
 * ========================================================================= */

typedef enum {
    IN_FLIGHT_NONE = 0u,
    IN_FLIGHT_SD   = 1u,
    IN_FLIGHT_RAM  = 2u
} in_flight_src_t;

typedef struct {
    event_sync_config_t      cfg;
    event_sync_storage_ops_t ops;
    uint8_t                  has_ops;
    uint8_t                  storage_mounted;
    uint8_t                  queue_loaded;
    uint8_t                  boot_session_assigned;
    uint8_t                  active_hdr_slot;
    uint8_t                  hdr_dirty;
    uint8_t                  sd_write_err;
    uint8_t                  corrupt_recovered;
    uint8_t                  link_up;

    uint16_t                 reset_reason;
    uint32_t                 boot_session_id;
    uint32_t                 next_event_seq;
    uint16_t                 next_pkt_id;

    /* Trang thai header SD hien hanh */
    event_sync_hdr_t         hdr;

    /* Bo dem RAM staging (FIFO, KHONG ghi de im lang khi day) */
    event_sync_record_t      ram_ring[EVT_SYNC_RAM_STAGING_CAP];
    uint32_t                 ram_head;
    uint32_t                 ram_tail;
    uint32_t                 ram_cnt;

    /* Bo dem prefetch 1 ban ghi head cua EVT_Q.BIN (de Sim_Work gui O(1) khong I/O) */
    uint8_t                  head_cache_valid;
    uint32_t                 head_cache_idx;
    event_sync_record_t      head_cache_rec;

    /* Trang thai gui in-flight (Peek -> Send -> Wait matching PUBACK -> Commit) */
    uint8_t                  in_flight_src;
    uint16_t                 in_flight_pkt_id;
    uint32_t                 in_flight_sd_idx;
    uint32_t                 in_flight_seq;
    uint32_t                 in_flight_boot_id;
    uint32_t                 in_flight_send_tick;
    uint8_t                  in_flight_attempts;

    /* Dieu tiet backoff & burst pacing */
    uint32_t                 last_attempt_seq;
    uint32_t                 last_attempt_boot_id;
    uint8_t                  last_attempt_valid;
    uint32_t                 next_allowed_send_tick;
    uint8_t                  backoff_shift;
    uint8_t                  have_send_gate;

    /* Bo dem tach biet (observability) */
    uint32_t                 events_generated;
    uint32_t                 events_persisted;
    uint32_t                 events_acked;
    uint32_t                 events_dropped_full;
    uint32_t                 retry_cnt;
    uint32_t                 timeout_cnt;
    uint32_t                 wrong_ack_cnt;
    uint32_t                 dup_or_late_ack_cnt;
    uint32_t                 sd_io_err_cnt;
    uint32_t                 corrupt_rec_skipped_cnt;
    uint32_t                 tail_rec_recovered_cnt;
    uint32_t                 link_drop_cnt;
    uint32_t                 link_recover_cnt;
    uint32_t                 last_ack_seq;
} event_sync_ctx_t;

static event_sync_ctx_t s_ctx;
event_sync_live_debug_t g_evt_sync_live;

/* ==================== Trang thai hang doi Telemetry bu 30s (TEL_Q.BIN) ==================== */
typedef struct {
    telem_backfill_config_t      cfg;
    telem_backfill_storage_ops_t ops;
    uint8_t                      has_ops;
    uint8_t                      storage_mounted;
    uint8_t                      queue_loaded;
    uint8_t                      active_hdr_slot;
    uint8_t                      hdr_dirty;
    uint8_t                      have_sample_tick;
    uint32_t                     last_sample_tick;
    uint32_t                     next_sample_seq;

    telem_backfill_hdr_t         hdr;

    telem_backfill_record_t      ram_ring[TEL_SYNC_RAM_STAGING_CAP];
    uint32_t                     ram_head;
    uint32_t                     ram_tail;
    uint32_t                     ram_cnt;

    uint8_t                      head_cache_valid;
    uint32_t                     head_cache_idx;
    telem_backfill_record_t      head_cache_rec;

    uint8_t                      in_flight_src;
    uint16_t                     in_flight_pkt_id;
    uint32_t                     in_flight_sd_idx;
    uint32_t                     in_flight_seq;
    uint32_t                     in_flight_send_tick;
    uint32_t                     last_attempt_seq;
    uint8_t                      last_attempt_valid;
    uint32_t                     next_allowed_send_tick;
    uint8_t                      have_send_gate;

    uint32_t                     tel_generated;
    uint32_t                     tel_persisted;
    uint32_t                     tel_acked;
    uint32_t                     tel_overwritten;
    uint32_t                     tel_corrupt_skipped;
    uint32_t                     tel_retry_cnt;
} telem_backfill_ctx_t;

static telem_backfill_ctx_t s_tel;

static uint32_t tel_sd_pending_count(void)
{
    if (!s_tel.queue_loaded || (s_tel.hdr.write_idx <= s_tel.hdr.read_idx)) {
        return 0u;
    }
    return (s_tel.hdr.write_idx - s_tel.hdr.read_idx);
}

/* ==================== Tien ich CRC32 (IEEE 802.3) ==================== */

uint32_t EventSync_CalcCrc32(const void *data, uint32_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFUL;
    for (uint32_t i = 0u; i < len; i++) {
        crc ^= (uint32_t)p[i];
        for (uint8_t b = 0u; b < 8u; b++) {
            if ((crc & 1UL) != 0UL) {
                crc = (crc >> 1) ^ 0xEDB88320UL;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc ^ 0xFFFFFFFFUL;
}

uint32_t EventSync_CalcHdrCrc32(const event_sync_hdr_t *hdr)
{
    if (hdr == NULL) {
        return 0u;
    }
    return EventSync_CalcCrc32(hdr, (uint32_t)offsetof(event_sync_hdr_t, crc32));
}

uint32_t EventSync_CalcRecCrc32(const event_sync_record_t *rec)
{
    if (rec == NULL) {
        return 0u;
    }
    return EventSync_CalcCrc32(rec, (uint32_t)offsetof(event_sync_record_t, crc32));
}

bool EventSync_ValidateHdr(const event_sync_hdr_t *hdr, uint32_t max_cap)
{
    if ((hdr == NULL) || (max_cap == 0u)) {
        return false;
    }
    if ((hdr->magic != EVT_SYNC_HDR_MAGIC) || (hdr->version != EVT_SYNC_VERSION)) {
        return false;
    }
    if (hdr->read_idx > hdr->write_idx) {
        return false;
    }
    if ((hdr->write_idx - hdr->read_idx) > max_cap) {
        return false;
    }
    return (hdr->crc32 == EventSync_CalcHdrCrc32(hdr));
}

bool EventSync_ValidateRec(const event_sync_record_t *rec)
{
    if (rec == NULL) {
        return false;
    }
    if (rec->magic != EVT_SYNC_REC_MAGIC) {
        return false;
    }
    if ((rec->event_seq == 0u) || (rec->event_code == 0u)) {
        return false;
    }
    return (rec->crc32 == EventSync_CalcRecCrc32(rec));
}

/* ==================== Tien ich noi bo ==================== */

static bool tick_reached(uint32_t now_ms, uint32_t target_ms)
{
    return ((int32_t)(now_ms - target_ms) >= 0);
}

static uint32_t sd_pending_count(void)
{
    if (!s_ctx.queue_loaded || (s_ctx.hdr.write_idx <= s_ctx.hdr.read_idx)) {
        return 0u;
    }
    return (s_ctx.hdr.write_idx - s_ctx.hdr.read_idx);
}

static uint32_t active_capacity(void)
{
    if (s_ctx.storage_mounted && s_ctx.queue_loaded) {
        return s_ctx.cfg.sd_capacity;
    }
    return s_ctx.cfg.ram_capacity;
}

static uint16_t compute_flags(void)
{
    uint16_t f = 0u;
    uint32_t sd_p = sd_pending_count();
    uint32_t total_p = sd_p + s_ctx.ram_cnt;
    uint32_t cap = active_capacity();

    if (s_ctx.storage_mounted) {
        f |= EVT_SYNC_FLAG_SD_MOUNTED;
    } else {
        f |= EVT_SYNC_FLAG_RAM_FALLBACK;
    }
    if (s_ctx.queue_loaded) {
        f |= EVT_SYNC_FLAG_QUEUE_LOADED;
    }
    if ((s_ctx.storage_mounted && s_ctx.queue_loaded && (sd_p >= s_ctx.cfg.sd_capacity)) ||
        (s_ctx.ram_cnt >= s_ctx.cfg.ram_capacity)) {
        f |= EVT_SYNC_FLAG_QUEUE_FULL;
    }
    if ((cap > 0u) && (((uint64_t)total_p * 100ULL) >= ((uint64_t)cap * (uint64_t)s_ctx.cfg.high_water_pct))) {
        f |= EVT_SYNC_FLAG_QUEUE_HIGH_WATER;
    }
    if (s_ctx.sd_write_err) {
        f |= EVT_SYNC_FLAG_SD_WRITE_ERR;
    }
    if (s_ctx.in_flight_src != IN_FLIGHT_NONE) {
        f |= EVT_SYNC_FLAG_IN_FLIGHT;
    }
    if (s_ctx.link_up) {
        f |= EVT_SYNC_FLAG_MQTT_LINK_UP;
    }
    if (s_ctx.corrupt_recovered) {
        f |= EVT_SYNC_FLAG_CORRUPT_RECOVERED;
    }
    if ((tel_sd_pending_count() + s_tel.ram_cnt) > 0u) {
        f |= EVT_SYNC_FLAG_TEL_PENDING;
    }
    /* EVT_SYNC_FLAG_TLS_ACTIVE giu 0 cho den khi co ket noi TLS that duoc xac minh */
    return f;
}

static uint8_t compute_sync_state(void)
{
    if (s_ctx.in_flight_src != IN_FLIGHT_NONE) {
        return (uint8_t)EVT_SYNC_STATE_IN_FLIGHT;
    }
    if (s_ctx.hdr_dirty && s_ctx.storage_mounted) {
        return (uint8_t)EVT_SYNC_STATE_COMMIT_PENDING;
    }
    if ((sd_pending_count() + s_ctx.ram_cnt) == 0u) {
        return (uint8_t)EVT_SYNC_STATE_IDLE;
    }
    if (!s_ctx.link_up) {
        return (uint8_t)EVT_SYNC_STATE_WAIT_LINK;
    }
    if (s_ctx.backoff_shift > 0u) {
        return (uint8_t)EVT_SYNC_STATE_BACKOFF;
    }
    return (uint8_t)EVT_SYNC_STATE_IDLE;
}

static void sync_live_debug(void)
{
    g_evt_sync_live.boot_session_id         = s_ctx.boot_session_id;
    g_evt_sync_live.reset_reason            = s_ctx.reset_reason;
    g_evt_sync_live.sync_state              = compute_sync_state();
    g_evt_sync_live.active_hdr_slot         = s_ctx.active_hdr_slot;
    g_evt_sync_live.flags                   = compute_flags();
    g_evt_sync_live.last_pkt_id             = s_ctx.in_flight_pkt_id;
    g_evt_sync_live.events_generated        = s_ctx.events_generated;
    g_evt_sync_live.events_persisted        = s_ctx.events_persisted;
    g_evt_sync_live.events_acked            = s_ctx.events_acked;
    g_evt_sync_live.events_pending_sd       = sd_pending_count();
    g_evt_sync_live.events_pending_ram      = s_ctx.ram_cnt;
    g_evt_sync_live.events_dropped_full     = s_ctx.events_dropped_full;
    g_evt_sync_live.sd_read_idx             = s_ctx.hdr.read_idx;
    g_evt_sync_live.sd_write_idx            = s_ctx.hdr.write_idx;
    g_evt_sync_live.in_flight_seq           = s_ctx.in_flight_seq;
    g_evt_sync_live.in_flight_boot_id       = s_ctx.in_flight_boot_id;
    g_evt_sync_live.last_ack_seq            = s_ctx.last_ack_seq;
    g_evt_sync_live.retry_cnt               = s_ctx.retry_cnt;
    g_evt_sync_live.timeout_cnt             = s_ctx.timeout_cnt;
    g_evt_sync_live.wrong_ack_cnt           = s_ctx.wrong_ack_cnt;
    g_evt_sync_live.dup_or_late_ack_cnt     = s_ctx.dup_or_late_ack_cnt;
    g_evt_sync_live.sd_io_err_cnt           = s_ctx.sd_io_err_cnt;
    g_evt_sync_live.corrupt_rec_skipped_cnt = s_ctx.corrupt_rec_skipped_cnt;
    g_evt_sync_live.tail_rec_recovered_cnt  = s_ctx.tail_rec_recovered_cnt;
    g_evt_sync_live.link_drop_cnt           = s_ctx.link_drop_cnt;
    g_evt_sync_live.link_recover_cnt        = s_ctx.link_recover_cnt;
    g_evt_sync_live.tel_generated           = s_tel.tel_generated;
    g_evt_sync_live.tel_persisted           = s_tel.tel_persisted;
    g_evt_sync_live.tel_acked               = s_tel.tel_acked;
    g_evt_sync_live.tel_pending_sd          = tel_sd_pending_count();
    g_evt_sync_live.tel_pending_ram         = s_tel.ram_cnt;
    g_evt_sync_live.tel_overwritten_cnt     = s_tel.tel_overwritten;
    g_evt_sync_live.tel_corrupt_skipped_cnt = s_tel.tel_corrupt_skipped;
    g_evt_sync_live.tel_retry_cnt           = s_tel.tel_retry_cnt;
}

static uint16_t alloc_next_pkt_id(void)
{
    s_ctx.next_pkt_id++;
    if (s_ctx.next_pkt_id == 0u) {
        s_ctx.next_pkt_id = 1u;
    }
    return s_ctx.next_pkt_id;
}

static bool commit_hdr_ab(void)
{
    if (!s_ctx.has_ops || !s_ctx.storage_mounted || (s_ctx.ops.write_hdr_slot == NULL)) {
        return false;
    }

    uint8_t next_slot = (uint8_t)(s_ctx.active_hdr_slot ^ 1u);
    event_sync_hdr_t h = s_ctx.hdr;
    h.magic           = EVT_SYNC_HDR_MAGIC;
    h.version         = EVT_SYNC_VERSION;
    h.hdr_seq         = s_ctx.hdr.hdr_seq + 1u;
    h.boot_session_id = s_ctx.boot_session_id;
    h.total_persisted = s_ctx.events_persisted;
    h.total_acked     = s_ctx.events_acked;
    h.total_dropped   = s_ctx.events_dropped_full;
    h.corrupt_skipped = s_ctx.corrupt_rec_skipped_cnt;
    h.flags           = compute_flags();
    h.crc32           = EventSync_CalcHdrCrc32(&h);

    if (!s_ctx.ops.write_hdr_slot(s_ctx.ops.ctx, next_slot, &h)) {
        s_ctx.sd_io_err_cnt++;
        s_ctx.sd_write_err = 1u;
        sync_live_debug();
        return false;
    }

    s_ctx.hdr             = h;
    s_ctx.active_hdr_slot = next_slot;
    s_ctx.hdr_dirty       = 0u;
    s_ctx.sd_write_err    = 0u;
    sync_live_debug();
    return true;
}

/* ==================== API cong khai ==================== */

void EventSync_GetDefaultConfig(event_sync_config_t *cfg)
{
    if (cfg == NULL) {
        return;
    }
    cfg->sd_capacity    = EVT_SYNC_DEFAULT_SD_CAP;
    cfg->ram_capacity   = EVT_SYNC_RAM_STAGING_CAP;
    cfg->ack_timeout_ms = EVT_SYNC_DEFAULT_ACK_TIMEOUT_MS;
    cfg->backoff_min_ms = EVT_SYNC_DEFAULT_BACKOFF_MIN_MS;
    cfg->backoff_max_ms = EVT_SYNC_DEFAULT_BACKOFF_MAX_MS;
    cfg->burst_pace_ms  = EVT_SYNC_DEFAULT_BURST_PACE_MS;
    cfg->high_water_pct = EVT_SYNC_HIGH_WATER_PCT;
}

void EventSync_Init(const event_sync_config_t *cfg, const event_sync_storage_ops_t *ops)
{
    uint16_t preserved_reset = s_ctx.reset_reason;
    memset(&s_ctx, 0, sizeof(s_ctx));
    memset(&g_evt_sync_live, 0, sizeof(g_evt_sync_live));

    s_ctx.reset_reason = preserved_reset;
    if (cfg != NULL) {
        s_ctx.cfg = *cfg;
    } else {
        EventSync_GetDefaultConfig(&s_ctx.cfg);
    }

    if (s_ctx.cfg.sd_capacity == 0u) {
        s_ctx.cfg.sd_capacity = EVT_SYNC_DEFAULT_SD_CAP;
    }
    if ((s_ctx.cfg.ram_capacity == 0u) || (s_ctx.cfg.ram_capacity > EVT_SYNC_RAM_STAGING_CAP)) {
        s_ctx.cfg.ram_capacity = EVT_SYNC_RAM_STAGING_CAP;
    }
    if (s_ctx.cfg.ack_timeout_ms == 0u) {
        s_ctx.cfg.ack_timeout_ms = EVT_SYNC_DEFAULT_ACK_TIMEOUT_MS;
    }
    if (s_ctx.cfg.backoff_min_ms == 0u) {
        s_ctx.cfg.backoff_min_ms = EVT_SYNC_DEFAULT_BACKOFF_MIN_MS;
    }
    if (s_ctx.cfg.backoff_max_ms < s_ctx.cfg.backoff_min_ms) {
        s_ctx.cfg.backoff_max_ms = s_ctx.cfg.backoff_min_ms;
    }
    if ((s_ctx.cfg.high_water_pct == 0u) || (s_ctx.cfg.high_water_pct > 100u)) {
        s_ctx.cfg.high_water_pct = EVT_SYNC_HIGH_WATER_PCT;
    }

    if (ops != NULL) {
        s_ctx.ops     = *ops;
        s_ctx.has_ops = 1u;
    }

    s_ctx.boot_session_id = 1u;
    s_ctx.next_event_seq  = 1u;
    s_ctx.next_pkt_id     = 0u;
    sync_live_debug();
}

void EventSync_SetResetReason(uint16_t reset_reason_mask)
{
    s_ctx.reset_reason = reset_reason_mask;
    g_evt_sync_live.reset_reason = reset_reason_mask;
}

uint16_t EventSync_GetResetReason(void)
{
    return s_ctx.reset_reason;
}

uint32_t EventSync_GetBootSessionId(void)
{
    return s_ctx.boot_session_id;
}

static bool hdr_is_all_zero(const event_sync_hdr_t *h)
{
    const uint8_t *p = (const uint8_t *)h;
    for (uint32_t i = 0u; i < (uint32_t)sizeof(*h); i++) {
        if (p[i] != 0u) {
            return false;
        }
    }
    return true;
}

void EventSync_OnStorageMounted(uint32_t now_ms)
{
    (void)now_ms;
    if (!s_ctx.has_ops || (s_ctx.ops.read_hdr_slot == NULL)) {
        return;
    }

    s_ctx.storage_mounted  = 1u;
    s_ctx.sd_write_err     = 0u;
    s_ctx.head_cache_valid = 0u;
    if (s_ctx.in_flight_src == IN_FLIGHT_SD) {
        s_ctx.in_flight_src = IN_FLIGHT_NONE;
    }

    event_sync_hdr_t slot_hdr[EVT_SYNC_HDR_SLOTS];
    bool valid[EVT_SYNC_HDR_SLOTS] = {false, false};
    bool read_ok[EVT_SYNC_HDR_SLOTS] = {false, false};

    for (uint8_t s = 0u; s < EVT_SYNC_HDR_SLOTS; s++) {
        memset(&slot_hdr[s], 0, sizeof(slot_hdr[s]));
        if (s_ctx.ops.read_hdr_slot(s_ctx.ops.ctx, s, &slot_hdr[s])) {
            read_ok[s] = true;
            valid[s]   = EventSync_ValidateHdr(&slot_hdr[s], s_ctx.cfg.sd_capacity);
        }
    }

    if (valid[0] && valid[1]) {
        /* Chon khe hop le co hdr_seq cao hon (xu ly wrap an toan) */
        if ((int32_t)(slot_hdr[1].hdr_seq - slot_hdr[0].hdr_seq) > 0) {
            s_ctx.hdr             = slot_hdr[1];
            s_ctx.active_hdr_slot = 1u;
        } else {
            s_ctx.hdr             = slot_hdr[0];
            s_ctx.active_hdr_slot = 0u;
        }
    } else if (valid[0]) {
        s_ctx.hdr             = slot_hdr[0];
        s_ctx.active_hdr_slot = 0u;
        if (read_ok[1] && !hdr_is_all_zero(&slot_hdr[1])) {
            s_ctx.corrupt_recovered = 1u;
        }
    } else if (valid[1]) {
        s_ctx.hdr             = slot_hdr[1];
        s_ctx.active_hdr_slot = 1u;
        if (read_ok[0] && !hdr_is_all_zero(&slot_hdr[0])) {
            s_ctx.corrupt_recovered = 1u;
        }
    } else {
        /* The moi hoac chua co EVT_Q.BIN hop le -> khoi tao sach */
        if ((read_ok[0] && !hdr_is_all_zero(&slot_hdr[0])) ||
            (read_ok[1] && !hdr_is_all_zero(&slot_hdr[1]))) {
            s_ctx.corrupt_recovered = 1u;
        }
        memset(&s_ctx.hdr, 0, sizeof(s_ctx.hdr));
        s_ctx.hdr.magic           = EVT_SYNC_HDR_MAGIC;
        s_ctx.hdr.version         = EVT_SYNC_VERSION;
        s_ctx.hdr.hdr_seq         = 0u;
        s_ctx.hdr.boot_session_id = 0u;
        s_ctx.active_hdr_slot     = 1u; /* De lan ghi dau tien vao khe 0 */
    }

    /* Khoi phuc ban ghi tail da ghi xong xuong data nhung mat nguon truoc khi commit header */
    if ((valid[0] || valid[1]) && (s_ctx.ops.read_record != NULL)) {
        uint32_t pending = s_ctx.hdr.write_idx - s_ctx.hdr.read_idx;
        if (pending < s_ctx.cfg.sd_capacity) {
            uint32_t tail_slot = s_ctx.hdr.write_idx % s_ctx.cfg.sd_capacity;
            event_sync_record_t tail_rec;
            memset(&tail_rec, 0, sizeof(tail_rec));
            if (s_ctx.ops.read_record(s_ctx.ops.ctx, tail_slot, &tail_rec) &&
                EventSync_ValidateRec(&tail_rec) &&
                (tail_rec.boot_session_id == s_ctx.hdr.boot_session_id) &&
                (tail_rec.event_seq > s_ctx.hdr.last_written_seq)) {
                s_ctx.hdr.write_idx++;
                s_ctx.hdr.last_written_seq = tail_rec.event_seq;
                s_ctx.hdr.total_persisted++;
                s_ctx.tail_rec_recovered_cnt++;
                s_ctx.corrupt_recovered = 1u;
                s_ctx.hdr_dirty = 1u;
            }
        }
    }

    /* Tang boot_session_id 1 lan duy nhat sau khi boot */
    if (!s_ctx.boot_session_assigned) {
        s_ctx.boot_session_id       = s_ctx.hdr.boot_session_id + 1u;
        s_ctx.boot_session_assigned = 1u;
        /* Cap nhat boot_session_id cho cac su kien som nam trong RAM staging truoc khi mount */
        for (uint32_t i = 0u; i < s_ctx.ram_cnt; i++) {
            uint32_t pos = (s_ctx.ram_tail + i) % s_ctx.cfg.ram_capacity;
            s_ctx.ram_ring[pos].boot_session_id = s_ctx.boot_session_id;
            s_ctx.ram_ring[pos].crc32 = EventSync_CalcRecCrc32(&s_ctx.ram_ring[pos]);
        }
        s_ctx.hdr_dirty = 1u;
    }

    /* Dong bo cac bo dem tich luy tu header ben vung */
    if (s_ctx.hdr.total_persisted > s_ctx.events_persisted) {
        s_ctx.events_persisted = s_ctx.hdr.total_persisted;
    }
    if (s_ctx.hdr.total_acked > s_ctx.events_acked) {
        s_ctx.events_acked = s_ctx.hdr.total_acked;
    }
    if (s_ctx.hdr.corrupt_skipped > s_ctx.corrupt_rec_skipped_cnt) {
        s_ctx.corrupt_rec_skipped_cnt = s_ctx.hdr.corrupt_skipped;
    }

    s_ctx.queue_loaded = 1u;
    sync_live_debug();
}

void EventSync_OnStorageUnmounted(void)
{
    s_ctx.storage_mounted  = 0u;
    s_ctx.queue_loaded     = 0u;
    s_ctx.head_cache_valid = 0u;
    if (s_ctx.in_flight_src == IN_FLIGHT_SD) {
        s_ctx.in_flight_src = IN_FLIGHT_NONE;
    }
    sync_live_debug();
}

bool EventSync_Enqueue(uint8_t event_code,
                       uint32_t event_data,
                       uint32_t prev_data,
                       event_sync_source_t source,
                       const realtime_t *ts,
                       bool time_synced,
                       uint32_t uptime_s,
                       bool critical_alarm,
                       event_sync_record_t *out_rec)
{
    s_ctx.events_generated++;

    /* KHONG ghi de im lang khi hang doi RAM staging da day */
    if (s_ctx.ram_cnt >= s_ctx.cfg.ram_capacity) {
        s_ctx.events_dropped_full++;
        sync_live_debug();
        return false;
    }

    /* Neu SD da mount va hang doi SD da dat 100% suc chua, cung canh bao & tu choi ghi de */
    if (s_ctx.storage_mounted && s_ctx.queue_loaded &&
        ((sd_pending_count() + s_ctx.ram_cnt) >= s_ctx.cfg.sd_capacity)) {
        s_ctx.events_dropped_full++;
        sync_live_debug();
        return false;
    }

    event_sync_record_t rec;
    memset(&rec, 0, sizeof(rec));
    rec.magic           = EVT_SYNC_REC_MAGIC;
    rec.boot_session_id = s_ctx.boot_session_id;
    rec.event_seq       = s_ctx.next_event_seq++;
    if (s_ctx.next_event_seq == 0u) {
        s_ctx.next_event_seq = 1u;
    }
    rec.uptime_s     = uptime_s;
    rec.event_data   = event_data;
    rec.prev_data    = prev_data;
    if (ts != NULL) {
        rec.date_time[0] = ts->sec;
        rec.date_time[1] = ts->minute;
        rec.date_time[2] = ts->hour;
        rec.date_time[3] = ts->day;
        rec.date_time[4] = ts->month;
        rec.date_time[5] = ts->year;
    }
    rec.event_code   = event_code;
    rec.time_quality = time_synced ? 1u : 0u;
    rec.source       = (uint8_t)source;
    rec.flags        = EVT_REC_FLAG_MQTT_REQUIRED | (critical_alarm ? EVT_REC_FLAG_CRITICAL_ALARM : 0u);
    rec.reserved     = 0u;
    rec.crc32        = EventSync_CalcRecCrc32(&rec);

    s_ctx.ram_ring[s_ctx.ram_head] = rec;
    s_ctx.ram_head = (s_ctx.ram_head + 1u) % s_ctx.cfg.ram_capacity;
    s_ctx.ram_cnt++;

    if (out_rec != NULL) {
        *out_rec = rec;
    }

    sync_live_debug();
    return true;
}

bool EventSync_ServiceStorage(uint32_t now_ms)
{
    (void)now_ms;
    if (!s_ctx.has_ops || !s_ctx.storage_mounted || !s_ctx.queue_loaded) {
        return false;
    }
    if ((s_ctx.ops.is_ready != NULL) && !s_ctx.ops.is_ready(s_ctx.ops.ctx)) {
        return false;
    }

    /* Uu tien 1: Commit header A/B dang cho (sau PUBACK, khoi tao boot_id, hoac bo qua CRC loi) */
    if (s_ctx.hdr_dirty) {
        bool queue_became_empty = (s_ctx.hdr.read_idx >= s_ctx.hdr.write_idx) && (s_ctx.hdr.write_idx > 0u);
        if (queue_became_empty) {
            s_ctx.hdr.read_idx  = 0u;
            s_ctx.hdr.write_idx = 0u;
        }
        if (commit_hdr_ab()) {
            if (queue_became_empty && (s_ctx.ops.compact_queue != NULL)) {
                (void)s_ctx.ops.compact_queue(s_ctx.ops.ctx);
            }
        }
        return true;
    }

    /* Uu tien 2: Luu ben vung 1 ban ghi tu RAM staging xuong EVT_Q.BIN */
    if (s_ctx.ram_cnt > 0u) {
        /* Neu ban ghi tail RAM dang in-flight o che do fallback, doi ACK xong moi chuyen */
        if (s_ctx.in_flight_src == IN_FLIGHT_RAM) {
            return false;
        }

        uint32_t sd_p = sd_pending_count();
        if (sd_p >= s_ctx.cfg.sd_capacity) {
            /* Hang doi SD da day: KHONG ghi de ban ghi cu chua duoc ACK! */
            sync_live_debug();
            return false;
        }

        if (s_ctx.ops.write_record == NULL) {
            return false;
        }

        event_sync_record_t rec = s_ctx.ram_ring[s_ctx.ram_tail];
        rec.flags |= EVT_REC_FLAG_PERSISTED_SD;
        rec.crc32  = EventSync_CalcRecCrc32(&rec);

        uint32_t write_slot = s_ctx.hdr.write_idx % s_ctx.cfg.sd_capacity;
        if (!s_ctx.ops.write_record(s_ctx.ops.ctx, write_slot, &rec)) {
            s_ctx.sd_io_err_cnt++;
            s_ctx.sd_write_err = 1u;
            sync_live_debug();
            return true;
        }

        /* Cap nhat header A/B trong cung nhip de dam bao ben vung */
        s_ctx.hdr.write_idx++;
        s_ctx.hdr.last_written_seq = rec.event_seq;
        s_ctx.events_persisted++;

        /* Neu hang doi SD truoc do rong, nap luon vao head_cache de gui ngay khong can doc lai */
        if (!s_ctx.head_cache_valid && ((s_ctx.hdr.read_idx + 1u) == s_ctx.hdr.write_idx)) {
            s_ctx.head_cache_rec   = rec;
            s_ctx.head_cache_idx   = s_ctx.hdr.read_idx;
            s_ctx.head_cache_valid = 1u;
        }

        /* Rut khoi RAM staging ngay sau khi da ghi xuong SD */
        s_ctx.ram_tail = (s_ctx.ram_tail + 1u) % s_ctx.cfg.ram_capacity;
        s_ctx.ram_cnt--;

        if (!commit_hdr_ab()) {
            /* Neu mat nguon/loi ghi header A/B luc nay, ban ghi van nam o tail slot va
             * se duoc tail-recovery thu hoi; danh dau hdr_dirty de thu commit lai. */
            s_ctx.hdr_dirty = 1u;
        }
        return true;
    }

    /* Uu tien 3: Nap san 1 ban ghi head cua EVT_Q.BIN vao head_cache (khong xoa, chi peek) */
    if ((sd_pending_count() > 0u) && !s_ctx.head_cache_valid && (s_ctx.ops.read_record != NULL)) {
        uint32_t read_slot = s_ctx.hdr.read_idx % s_ctx.cfg.sd_capacity;
        event_sync_record_t rec;
        memset(&rec, 0, sizeof(rec));
        if (!s_ctx.ops.read_record(s_ctx.ops.ctx, read_slot, &rec)) {
            s_ctx.sd_io_err_cnt++;
            s_ctx.sd_write_err = 1u;
            sync_live_debug();
            return true;
        }

        if (!EventSync_ValidateRec(&rec)) {
            /* Co lap DUY NHAT ban ghi hong CRC, KHONG xoa ca hang doi phia sau! */
            s_ctx.hdr.read_idx++;
            s_ctx.corrupt_rec_skipped_cnt++;
            s_ctx.corrupt_recovered = 1u;
            s_ctx.hdr_dirty         = 1u;
            sync_live_debug();
            return true;
        }

        s_ctx.head_cache_rec   = rec;
        s_ctx.head_cache_idx   = s_ctx.hdr.read_idx;
        s_ctx.head_cache_valid = 1u;
        s_ctx.sd_write_err     = 0u;
        sync_live_debug();
        return true;
    }

    return false;
}

void EventSync_OnLinkStateChanged(bool connected, uint32_t now_ms)
{
    if (connected) {
        if (!s_ctx.link_up) {
            s_ctx.link_up = 1u;
            if (s_ctx.link_drop_cnt > 0u) {
                s_ctx.link_recover_cnt++;
            }
            /* Ket noi lai 4G: cho phep day bu ngay khong phai doi backoff cu */
            s_ctx.backoff_shift  = 0u;
            s_ctx.have_send_gate = 0u;
            s_ctx.next_allowed_send_tick = now_ms;
            s_tel.have_send_gate = 0u;
            s_tel.next_allowed_send_tick = now_ms;
            s_tel.have_sample_tick = 0u;
        }
    } else {
        if (s_ctx.link_up) {
            s_ctx.link_up = 0u;
            s_ctx.link_drop_cnt++;
            /* Bat dau dem chu ky 30s luu quy dao offline */
            s_tel.have_sample_tick = 1u;
            s_tel.last_sample_tick = now_ms;
        }
        /* Rot mang giua chung: huy trang thai in-flight NHUNG TUYET DOI KHONG tang read_idx! */
        if (s_ctx.in_flight_src != IN_FLIGHT_NONE) {
            s_ctx.in_flight_src = IN_FLIGHT_NONE;
            s_ctx.retry_cnt++;
        }
        if (s_tel.in_flight_src != IN_FLIGHT_NONE) {
            s_tel.in_flight_src = IN_FLIGHT_NONE;
            s_tel.tel_retry_cnt++;
        }
    }
    sync_live_debug();
}

bool EventSync_HasPendingToSend(void)
{
    if (s_ctx.in_flight_src != IN_FLIGHT_NONE) {
        return false;
    }
    if (s_ctx.storage_mounted && s_ctx.queue_loaded) {
        return (s_ctx.head_cache_valid && (s_ctx.head_cache_idx == s_ctx.hdr.read_idx));
    }
    return (s_ctx.ram_cnt > 0u);
}

bool EventSync_BeginSend(uint32_t now_ms,
                         event_sync_record_t *out_rec,
                         uint16_t *out_packet_id,
                         uint8_t *out_dup)
{
    if ((out_rec == NULL) || (out_packet_id == NULL) || (out_dup == NULL)) {
        return false;
    }
    if (!s_ctx.link_up || (s_ctx.in_flight_src != IN_FLIGHT_NONE)) {
        return false;
    }
    if (s_ctx.have_send_gate && !tick_reached(now_ms, s_ctx.next_allowed_send_tick)) {
        return false;
    }

    event_sync_record_t rec;
    uint8_t src = IN_FLIGHT_NONE;

    if (s_ctx.storage_mounted && s_ctx.queue_loaded) {
        /* Khi co SD: luon uu tien gui tu head_cache cua EVT_Q.BIN (da luu ben vung truoc khi gui) */
        if (!s_ctx.head_cache_valid || (s_ctx.head_cache_idx != s_ctx.hdr.read_idx)) {
            return false;
        }
        rec = s_ctx.head_cache_rec;
        src = IN_FLIGHT_SD;
    } else if (s_ctx.ram_cnt > 0u) {
        /* Du phong khong co SD: peek tu RAM staging, KHONG pop cho den khi nhan dung PUBACK */
        rec = s_ctx.ram_ring[s_ctx.ram_tail];
        src = IN_FLIGHT_RAM;
    } else {
        return false;
    }

    uint8_t dup = 0u;
    if (s_ctx.last_attempt_valid &&
        (s_ctx.last_attempt_boot_id == rec.boot_session_id) &&
        (s_ctx.last_attempt_seq == rec.event_seq)) {
        dup = 1u;
    }

    uint16_t pkt_id = alloc_next_pkt_id();

    s_ctx.in_flight_src       = src;
    s_ctx.in_flight_pkt_id    = pkt_id;
    s_ctx.in_flight_sd_idx    = s_ctx.hdr.read_idx;
    s_ctx.in_flight_seq       = rec.event_seq;
    s_ctx.in_flight_boot_id   = rec.boot_session_id;
    s_ctx.in_flight_send_tick = now_ms;
    s_ctx.in_flight_attempts  = (dup != 0u) ? (uint8_t)(s_ctx.in_flight_attempts + 1u) : 1u;

    s_ctx.last_attempt_valid   = 1u;
    s_ctx.last_attempt_boot_id = rec.boot_session_id;
    s_ctx.last_attempt_seq     = rec.event_seq;

    *out_rec       = rec;
    *out_packet_id = pkt_id;
    *out_dup       = dup;

    sync_live_debug();
    return true;
}

bool EventSync_OnPuback(uint16_t packet_id, uint32_t now_ms)
{
    if (s_ctx.in_flight_src == IN_FLIGHT_NONE) {
        /* PUBACK tre hoac trung lap sau khi da commit -> bo qua an toan */
        s_ctx.dup_or_late_ack_cnt++;
        sync_live_debug();
        return false;
    }

    if ((packet_id == 0u) || (packet_id != s_ctx.in_flight_pkt_id)) {
        /* Sai packet_id -> TUYET DOI KHONG commit! */
        s_ctx.wrong_ack_cnt++;
        sync_live_debug();
        return false;
    }

    /* KHOP CHINH XAC packet_id -> Commit ban ghi! */
    if (s_ctx.in_flight_src == IN_FLIGHT_SD) {
        if (s_ctx.hdr.read_idx == s_ctx.in_flight_sd_idx) {
            s_ctx.hdr.read_idx++;
            s_ctx.hdr_dirty = 1u;
        }
        s_ctx.head_cache_valid = 0u;
    } else if (s_ctx.in_flight_src == IN_FLIGHT_RAM) {
        if (s_ctx.ram_cnt > 0u) {
            s_ctx.ram_tail = (s_ctx.ram_tail + 1u) % s_ctx.cfg.ram_capacity;
            s_ctx.ram_cnt--;
        }
    }

    s_ctx.events_acked++;
    s_ctx.last_ack_seq       = s_ctx.in_flight_seq;
    s_ctx.in_flight_src      = IN_FLIGHT_NONE;
    s_ctx.in_flight_attempts = 0u;
    s_ctx.last_attempt_valid = 0u;
    s_ctx.backoff_shift      = 0u;

    /* Dieu tiet nhip day bu de khong chiem het bang thong UART/CPU */
    if (s_ctx.cfg.burst_pace_ms > 0u) {
        s_ctx.next_allowed_send_tick = now_ms + s_ctx.cfg.burst_pace_ms;
        s_ctx.have_send_gate         = 1u;
    } else {
        s_ctx.have_send_gate = 0u;
    }

    sync_live_debug();
    return true;
}

void EventSync_OnSendTimeout(uint32_t now_ms, bool link_lost)
{
    if (s_ctx.in_flight_src != IN_FLIGHT_NONE) {
        /* KHONG tang read_idx -> ban ghi se duoc gui lai voi DUP=1! */
        s_ctx.in_flight_src = IN_FLIGHT_NONE;
        s_ctx.timeout_cnt++;
        s_ctx.retry_cnt++;

        uint32_t delay = s_ctx.cfg.backoff_min_ms << s_ctx.backoff_shift;
        if (delay > s_ctx.cfg.backoff_max_ms) {
            delay = s_ctx.cfg.backoff_max_ms;
        }
        if (s_ctx.backoff_shift < 4u) {
            s_ctx.backoff_shift++;
        }
        s_ctx.next_allowed_send_tick = now_ms + delay;
        s_ctx.have_send_gate         = 1u;
    }

    if (link_lost) {
        EventSync_OnLinkStateChanged(false, now_ms);
    } else {
        sync_live_debug();
    }
}

void EventSync_PollTimeout(uint32_t now_ms)
{
    if (s_ctx.in_flight_src == IN_FLIGHT_NONE) {
        return;
    }
    if ((now_ms - s_ctx.in_flight_send_tick) >= s_ctx.cfg.ack_timeout_ms) {
        EventSync_OnSendTimeout(now_ms, false);
    }
}

uint32_t EventSync_GetPendingCount(void)
{
    return sd_pending_count() + s_ctx.ram_cnt;
}

bool EventSync_IsQueueFullWarning(void)
{
    return ((compute_flags() & EVT_SYNC_FLAG_QUEUE_FULL) != 0u);
}

void EventSync_CaptureSnapshot(event_sync_snapshot_t *out)
{
    if (out == NULL) {
        return;
    }
    sync_live_debug();

    out->boot_session_id  = s_ctx.boot_session_id;
    out->reset_reason     = s_ctx.reset_reason;
    out->sync_state       = compute_sync_state();
    out->flags            = compute_flags();
    out->events_generated = s_ctx.events_generated;
    out->events_persisted = s_ctx.events_persisted;
    out->events_acked     = s_ctx.events_acked;
    out->events_pending   = EventSync_GetPendingCount();
    out->events_dropped   = s_ctx.events_dropped_full;
    out->retry_cnt        = s_ctx.retry_cnt;
    out->bad_ack_cnt      = s_ctx.wrong_ack_cnt + s_ctx.dup_or_late_ack_cnt;
    out->sd_err_cnt       = s_ctx.sd_io_err_cnt + s_ctx.corrupt_rec_skipped_cnt;
    out->last_pkt_id      = s_ctx.in_flight_pkt_id;
    out->last_ack_seq     = s_ctx.last_ack_seq;
    out->link_drop_cycles = s_ctx.link_drop_cnt;
    out->tel_generated    = s_tel.tel_generated;
    out->tel_persisted    = s_tel.tel_persisted;
    out->tel_acked        = s_tel.tel_acked;
    out->tel_pending      = TelemBackfill_GetPendingCount();
    out->tel_overwritten  = s_tel.tel_overwritten;
}

/* =========================================================================
 *  TRIEN KHAI HANG DOI TELEMETRY BU 30S (TEL_Q.BIN -> scharge/backup/<ID>)
 * ========================================================================= */

uint32_t TelemBackfill_CalcHdrCrc32(const telem_backfill_hdr_t *hdr)
{
    if (hdr == NULL) {
        return 0u;
    }
    return EventSync_CalcCrc32(hdr, (uint32_t)offsetof(telem_backfill_hdr_t, crc32));
}

uint32_t TelemBackfill_CalcRecCrc32(const telem_backfill_record_t *rec)
{
    if (rec == NULL) {
        return 0u;
    }
    return EventSync_CalcCrc32(rec, (uint32_t)offsetof(telem_backfill_record_t, crc32));
}

bool TelemBackfill_ValidateHdr(const telem_backfill_hdr_t *hdr, uint32_t max_cap)
{
    if ((hdr == NULL) || (max_cap == 0u)) {
        return false;
    }
    if ((hdr->magic != TEL_SYNC_HDR_MAGIC) || (hdr->version != TEL_SYNC_VERSION)) {
        return false;
    }
    if (hdr->read_idx > hdr->write_idx) {
        return false;
    }
    if ((hdr->write_idx - hdr->read_idx) > max_cap) {
        return false;
    }
    return (hdr->crc32 == TelemBackfill_CalcHdrCrc32(hdr));
}

bool TelemBackfill_ValidateRec(const telem_backfill_record_t *rec)
{
    if (rec == NULL) {
        return false;
    }
    if ((rec->magic != TEL_SYNC_REC_MAGIC) || (rec->payload_len != TEL_SYNC_FRAME_SIZE) ||
        (rec->sample_seq == 0u)) {
        return false;
    }
    return (rec->crc32 == TelemBackfill_CalcRecCrc32(rec));
}

static bool tel_commit_hdr_ab(void)
{
    if (!s_tel.has_ops || !s_tel.storage_mounted || (s_tel.ops.write_hdr_slot == NULL)) {
        return false;
    }

    uint8_t next_slot = (uint8_t)(s_tel.active_hdr_slot ^ 1u);
    telem_backfill_hdr_t h = s_tel.hdr;
    h.magic             = TEL_SYNC_HDR_MAGIC;
    h.version           = TEL_SYNC_VERSION;
    h.hdr_seq           = s_tel.hdr.hdr_seq + 1u;
    h.boot_session_id   = s_ctx.boot_session_id;
    h.total_persisted   = s_tel.tel_persisted;
    h.total_acked       = s_tel.tel_acked;
    h.total_overwritten = s_tel.tel_overwritten;
    h.corrupt_skipped   = s_tel.tel_corrupt_skipped;
    h.crc32             = TelemBackfill_CalcHdrCrc32(&h);

    if (!s_tel.ops.write_hdr_slot(s_tel.ops.ctx, next_slot, &h)) {
        s_ctx.sd_io_err_cnt++;
        sync_live_debug();
        return false;
    }

    s_tel.hdr             = h;
    s_tel.active_hdr_slot = next_slot;
    s_tel.hdr_dirty       = 0u;
    sync_live_debug();
    return true;
}

void TelemBackfill_GetDefaultConfig(telem_backfill_config_t *cfg)
{
    if (cfg == NULL) {
        return;
    }
    cfg->sd_capacity        = TEL_SYNC_DEFAULT_SD_CAP;
    cfg->ram_capacity       = TEL_SYNC_RAM_STAGING_CAP;
    cfg->sample_period_ms   = TEL_SYNC_SAMPLE_PERIOD_MS;
    cfg->send_pace_ms       = TEL_SYNC_DEFAULT_PACE_MS;
    cfg->ack_timeout_ms     = EVT_SYNC_DEFAULT_ACK_TIMEOUT_MS;
    cfg->require_valid_time = true;
}

void TelemBackfill_Init(const telem_backfill_config_t *cfg, const telem_backfill_storage_ops_t *ops)
{
    memset(&s_tel, 0, sizeof(s_tel));
    if (cfg != NULL) {
        s_tel.cfg = *cfg;
    } else {
        TelemBackfill_GetDefaultConfig(&s_tel.cfg);
    }

    if (s_tel.cfg.sd_capacity == 0u) {
        s_tel.cfg.sd_capacity = TEL_SYNC_DEFAULT_SD_CAP;
    }
    if ((s_tel.cfg.ram_capacity == 0u) || (s_tel.cfg.ram_capacity > TEL_SYNC_RAM_STAGING_CAP)) {
        s_tel.cfg.ram_capacity = TEL_SYNC_RAM_STAGING_CAP;
    }
    if (s_tel.cfg.sample_period_ms == 0u) {
        s_tel.cfg.sample_period_ms = TEL_SYNC_SAMPLE_PERIOD_MS;
    }
    if (ops != NULL) {
        s_tel.ops     = *ops;
        s_tel.has_ops = 1u;
    }
    s_tel.next_sample_seq = 1u;
    sync_live_debug();
}

void TelemBackfill_OnStorageMounted(uint32_t now_ms)
{
    (void)now_ms;
    if (!s_tel.has_ops || (s_tel.ops.read_hdr_slot == NULL)) {
        return;
    }

    s_tel.storage_mounted  = 1u;
    s_tel.head_cache_valid = 0u;
    if (s_tel.in_flight_src == IN_FLIGHT_SD) {
        s_tel.in_flight_src = IN_FLIGHT_NONE;
    }

    telem_backfill_hdr_t slot_hdr[EVT_SYNC_HDR_SLOTS];
    bool valid[EVT_SYNC_HDR_SLOTS] = {false, false};
    for (uint8_t s = 0u; s < EVT_SYNC_HDR_SLOTS; s++) {
        memset(&slot_hdr[s], 0, sizeof(slot_hdr[s]));
        if (s_tel.ops.read_hdr_slot(s_tel.ops.ctx, s, &slot_hdr[s])) {
            valid[s] = TelemBackfill_ValidateHdr(&slot_hdr[s], s_tel.cfg.sd_capacity);
        }
    }

    if (valid[0] && valid[1]) {
        if ((int32_t)(slot_hdr[1].hdr_seq - slot_hdr[0].hdr_seq) > 0) {
            s_tel.hdr             = slot_hdr[1];
            s_tel.active_hdr_slot = 1u;
        } else {
            s_tel.hdr             = slot_hdr[0];
            s_tel.active_hdr_slot = 0u;
        }
    } else if (valid[0]) {
        s_tel.hdr             = slot_hdr[0];
        s_tel.active_hdr_slot = 0u;
    } else if (valid[1]) {
        s_tel.hdr             = slot_hdr[1];
        s_tel.active_hdr_slot = 1u;
    } else {
        memset(&s_tel.hdr, 0, sizeof(s_tel.hdr));
        s_tel.hdr.magic       = TEL_SYNC_HDR_MAGIC;
        s_tel.hdr.version     = TEL_SYNC_VERSION;
        s_tel.active_hdr_slot = 1u;
    }

    if (s_tel.hdr.total_persisted > s_tel.tel_persisted) {
        s_tel.tel_persisted = s_tel.hdr.total_persisted;
    }
    if (s_tel.hdr.total_acked > s_tel.tel_acked) {
        s_tel.tel_acked = s_tel.hdr.total_acked;
    }
    if (s_tel.hdr.total_overwritten > s_tel.tel_overwritten) {
        s_tel.tel_overwritten = s_tel.hdr.total_overwritten;
    }
    if (s_tel.hdr.corrupt_skipped > s_tel.tel_corrupt_skipped) {
        s_tel.tel_corrupt_skipped = s_tel.hdr.corrupt_skipped;
    }

    s_tel.queue_loaded = 1u;
    sync_live_debug();
}

void TelemBackfill_OnStorageUnmounted(void)
{
    s_tel.storage_mounted  = 0u;
    s_tel.queue_loaded     = 0u;
    s_tel.head_cache_valid = 0u;
    if (s_tel.in_flight_src == IN_FLIGHT_SD) {
        s_tel.in_flight_src = IN_FLIGHT_NONE;
    }
    sync_live_debug();
}

bool TelemBackfill_ShouldSampleOffline(uint32_t now_ms)
{
    if (s_ctx.link_up) {
        return false;
    }
    if (!s_tel.have_sample_tick) {
        s_tel.have_sample_tick = 1u;
        s_tel.last_sample_tick = now_ms;
        return false;
    }
    return ((now_ms - s_tel.last_sample_tick) >= s_tel.cfg.sample_period_ms);
}

bool TelemBackfill_EnqueueFrame(const uint8_t *frame350, uint16_t len,
                                bool time_synced, bool gps_fixed, uint32_t now_ms)
{
    if ((frame350 == NULL) || (len != TEL_SYNC_FRAME_SIZE)) {
        return false;
    }

    s_tel.have_sample_tick = 1u;
    s_tel.last_sample_tick = now_ms;

    /* Backend DecodeDateTimeBackup yeu cau ngay/gio lich hop le; neu chua co RTC/GPS thi khong day len DB */
    if (s_tel.cfg.require_valid_time && !time_synced) {
        return false;
    }

    s_tel.tel_generated++;

    telem_backfill_record_t rec;
    memset(&rec, 0, sizeof(rec));
    rec.magic           = TEL_SYNC_REC_MAGIC;
    rec.boot_session_id = s_ctx.boot_session_id;
    rec.sample_seq      = s_tel.next_sample_seq++;
    if (s_tel.next_sample_seq == 0u) {
        s_tel.next_sample_seq = 1u;
    }
    rec.payload_len = TEL_SYNC_FRAME_SIZE;
    rec.flags       = (gps_fixed ? TEL_REC_FLAG_GPS_FIXED : 0u) |
                      (time_synced ? TEL_REC_FLAG_TIME_SYNCED : 0u);
    memcpy(rec.payload, frame350, TEL_SYNC_FRAME_SIZE);
    rec.crc32 = TelemBackfill_CalcRecCrc32(&rec);

    /* Voi telemetry 30s (khac voi su kien!), cho phep ghi vong ring giu cac diem moi nhat khi day */
    if (s_tel.ram_cnt >= s_tel.cfg.ram_capacity) {
        if (s_tel.in_flight_src == IN_FLIGHT_RAM) {
            return false;
        }
        s_tel.ram_tail = (s_tel.ram_tail + 1u) % s_tel.cfg.ram_capacity;
        s_tel.ram_cnt--;
        s_tel.tel_overwritten++;
    }

    s_tel.ram_ring[s_tel.ram_head] = rec;
    s_tel.ram_head = (s_tel.ram_head + 1u) % s_tel.cfg.ram_capacity;
    s_tel.ram_cnt++;
    sync_live_debug();
    return true;
}

bool TelemBackfill_ServiceStorage(uint32_t now_ms)
{
    (void)now_ms;
    if (!s_tel.has_ops || !s_tel.storage_mounted || !s_tel.queue_loaded) {
        return false;
    }
    if ((s_tel.ops.is_ready != NULL) && !s_tel.ops.is_ready(s_tel.ops.ctx)) {
        return false;
    }

    /* 1. Commit A/B header neu dirty */
    if (s_tel.hdr_dirty) {
        bool became_empty = (s_tel.hdr.read_idx >= s_tel.hdr.write_idx) && (s_tel.hdr.write_idx > 0u);
        if (became_empty) {
            s_tel.hdr.read_idx  = 0u;
            s_tel.hdr.write_idx = 0u;
        }
        if (tel_commit_hdr_ab()) {
            if (became_empty && (s_tel.ops.compact_queue != NULL)) {
                (void)s_tel.ops.compact_queue(s_tel.ops.ctx);
            }
        }
        return true;
    }

    /* 2. Ghi 1 diem tu RAM staging xuong TEL_Q.BIN (ghi vong ring neu vuot 1024 diem) */
    if ((s_tel.ram_cnt > 0u) && (s_tel.in_flight_src != IN_FLIGHT_RAM)) {
        if (s_tel.ops.write_record == NULL) {
            return false;
        }

        if (tel_sd_pending_count() >= s_tel.cfg.sd_capacity) {
            /* Day 8.5 gio: tien read_idx de giu 1024 diem quy dao gan nhat */
            s_tel.hdr.read_idx++;
            s_tel.tel_overwritten++;
            if (s_tel.head_cache_valid && (s_tel.head_cache_idx < s_tel.hdr.read_idx)) {
                s_tel.head_cache_valid = 0u;
            }
        }

        telem_backfill_record_t rec = s_tel.ram_ring[s_tel.ram_tail];
        uint32_t write_slot = s_tel.hdr.write_idx % s_tel.cfg.sd_capacity;
        if (!s_tel.ops.write_record(s_tel.ops.ctx, write_slot, &rec)) {
            s_ctx.sd_io_err_cnt++;
            sync_live_debug();
            return true;
        }

        s_tel.hdr.write_idx++;
        s_tel.hdr.last_written_seq = rec.sample_seq;
        s_tel.tel_persisted++;

        if (!s_tel.head_cache_valid && ((s_tel.hdr.read_idx + 1u) == s_tel.hdr.write_idx)) {
            s_tel.head_cache_rec   = rec;
            s_tel.head_cache_idx   = s_tel.hdr.read_idx;
            s_tel.head_cache_valid = 1u;
        }

        s_tel.ram_tail = (s_tel.ram_tail + 1u) % s_tel.cfg.ram_capacity;
        s_tel.ram_cnt--;

        if (!tel_commit_hdr_ab()) {
            s_tel.hdr_dirty = 1u;
        }
        return true;
    }

    /* 3. Prefetch 1 diem head cua TEL_Q.BIN (CHI khi EVT_Q.BIN khong con ban) */
    if ((tel_sd_pending_count() > 0u) && !s_tel.head_cache_valid && (s_tel.ops.read_record != NULL)) {
        uint32_t read_slot = s_tel.hdr.read_idx % s_tel.cfg.sd_capacity;
        telem_backfill_record_t rec;
        memset(&rec, 0, sizeof(rec));
        if (!s_tel.ops.read_record(s_tel.ops.ctx, read_slot, &rec)) {
            s_ctx.sd_io_err_cnt++;
            sync_live_debug();
            return true;
        }

        if (!TelemBackfill_ValidateRec(&rec)) {
            s_tel.hdr.read_idx++;
            s_tel.tel_corrupt_skipped++;
            s_tel.hdr_dirty = 1u;
            sync_live_debug();
            return true;
        }

        s_tel.head_cache_rec   = rec;
        s_tel.head_cache_idx   = s_tel.hdr.read_idx;
        s_tel.head_cache_valid = 1u;
        sync_live_debug();
        return true;
    }

    return false;
}

uint32_t TelemBackfill_GetPendingCount(void)
{
    return tel_sd_pending_count() + s_tel.ram_cnt;
}

bool TelemBackfill_HasPendingToSend(void)
{
    /* QUY TAC UU TIEN CUNG: Chi gui telemetry bu khi 100% su kien EVT_Q.BIN da sach! */
    if (!s_ctx.link_up || (EventSync_GetPendingCount() > 0u) || (s_ctx.in_flight_src != IN_FLIGHT_NONE)) {
        return false;
    }
    if (s_tel.in_flight_src != IN_FLIGHT_NONE) {
        return false;
    }
    if (s_tel.storage_mounted && s_tel.queue_loaded) {
        return (s_tel.head_cache_valid && (s_tel.head_cache_idx == s_tel.hdr.read_idx));
    }
    return (s_tel.ram_cnt > 0u);
}

bool TelemBackfill_BeginSend(uint32_t now_ms,
                             telem_backfill_record_t *out_rec,
                             uint16_t *out_packet_id,
                             uint8_t *out_dup)
{
    if ((out_rec == NULL) || (out_packet_id == NULL) || (out_dup == NULL)) {
        return false;
    }
    if (!TelemBackfill_HasPendingToSend()) {
        return false;
    }
    if (s_tel.have_send_gate && !tick_reached(now_ms, s_tel.next_allowed_send_tick)) {
        return false;
    }

    telem_backfill_record_t rec;
    uint8_t src = IN_FLIGHT_NONE;
    if (s_tel.storage_mounted && s_tel.queue_loaded) {
        rec = s_tel.head_cache_rec;
        src = IN_FLIGHT_SD;
    } else if (s_tel.ram_cnt > 0u) {
        rec = s_tel.ram_ring[s_tel.ram_tail];
        src = IN_FLIGHT_RAM;
    } else {
        return false;
    }

    uint8_t dup = (s_tel.last_attempt_valid && (s_tel.last_attempt_seq == rec.sample_seq)) ? 1u : 0u;
    uint16_t pkt_id = alloc_next_pkt_id();

    s_tel.in_flight_src       = src;
    s_tel.in_flight_pkt_id    = pkt_id;
    s_tel.in_flight_sd_idx    = s_tel.hdr.read_idx;
    s_tel.in_flight_seq       = rec.sample_seq;
    s_tel.in_flight_send_tick = now_ms;
    s_tel.last_attempt_valid  = 1u;
    s_tel.last_attempt_seq    = rec.sample_seq;

    *out_rec       = rec;
    *out_packet_id = pkt_id;
    *out_dup       = dup;

    sync_live_debug();
    return true;
}

bool TelemBackfill_OnPuback(uint16_t packet_id, uint32_t now_ms)
{
    if (s_tel.in_flight_src == IN_FLIGHT_NONE) {
        s_ctx.dup_or_late_ack_cnt++;
        sync_live_debug();
        return false;
    }
    if ((packet_id == 0u) || (packet_id != s_tel.in_flight_pkt_id)) {
        s_ctx.wrong_ack_cnt++;
        sync_live_debug();
        return false;
    }

    if (s_tel.in_flight_src == IN_FLIGHT_SD) {
        if (s_tel.hdr.read_idx == s_tel.in_flight_sd_idx) {
            s_tel.hdr.read_idx++;
            s_tel.hdr_dirty = 1u;
        }
        s_tel.head_cache_valid = 0u;
    } else if (s_tel.in_flight_src == IN_FLIGHT_RAM) {
        if (s_tel.ram_cnt > 0u) {
            s_tel.ram_tail = (s_tel.ram_tail + 1u) % s_tel.cfg.ram_capacity;
            s_tel.ram_cnt--;
        }
    }

    s_tel.tel_acked++;
    s_tel.in_flight_src      = IN_FLIGHT_NONE;
    s_tel.last_attempt_valid = 0u;
    if (s_tel.cfg.send_pace_ms > 0u) {
        s_tel.next_allowed_send_tick = now_ms + s_tel.cfg.send_pace_ms;
        s_tel.have_send_gate         = 1u;
    } else {
        s_tel.have_send_gate = 0u;
    }

    sync_live_debug();
    return true;
}

void TelemBackfill_OnSendTimeout(uint32_t now_ms, bool link_lost)
{
    if (s_tel.in_flight_src != IN_FLIGHT_NONE) {
        s_tel.in_flight_src = IN_FLIGHT_NONE;
        s_tel.tel_retry_cnt++;
        s_tel.next_allowed_send_tick = now_ms + ((s_tel.cfg.send_pace_ms > 1000u) ? s_tel.cfg.send_pace_ms : 1000u);
        s_tel.have_send_gate         = 1u;
    }
    if (link_lost) {
        EventSync_OnLinkStateChanged(false, now_ms);
    } else {
        sync_live_debug();
    }
}
