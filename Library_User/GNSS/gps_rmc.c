#include "gps_rmc.h"
#include "main.h"
#include <string.h>
#include <ctype.h>
#include <stdlib.h>

/* ====================== Cấu hình ====================== */
#ifndef GPS_RMC_MAX_LINE
#define GPS_RMC_MAX_LINE       128u
#endif

#define GPS_LINE_QUEUE_SIZE    8u
#define GPS_RMC_SAMPLE_Q_SIZE  8u
#define GPS_COMM_TIMEOUT_MS    5000u

static uint8_t gps_days_in_month(uint16_t year, uint8_t month)
{
    static const uint8_t k_dim[12] = {31u, 28u, 31u, 30u, 31u, 30u, 31u, 31u, 30u, 31u, 30u, 31u};
    if ((month < 1u) || (month > 12u)) {
        return 0u;
    }
    if (month == 2u) {
        int leap = ((year % 4u) == 0u) && (((year % 100u) != 0u) || ((year % 400u) == 0u));
        return leap ? 29u : 28u;
    }
    return k_dim[month - 1u];
}

/* ====================== Tiện ích chuyển đổi ====================== */

static int hex2nibble(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    c = (char)toupper((unsigned char)c);
    if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
    return -1;
}

static int parse_u8_2digits(const char *s, uint8_t *out)
{
    if (!isdigit((unsigned char)s[0]) || !isdigit((unsigned char)s[1])) return 0;
    *out = (uint8_t)((s[0] - '0') * 10 + (s[1] - '0'));
    return 1;
}

static int parse_u16_int(const char *s, uint16_t *out)
{
    if (!s || !*s) return 0;
    uint32_t val = 0u;
    int seen = 0;
    while (*s) {
        if (!isdigit((unsigned char)*s)) return 0;
        seen = 1;
        val = val * 10u + (uint32_t)(*s - '0');
        if (val > 0xFFFFu) val = 0xFFFFu;
        s++;
    }
    if (!seen) return 0;
    *out = (uint16_t)val;
    return 1;
}

/**
 * Chuyển tọa độ NMEA ddmm.mmmm (vĩ độ, max_deg=90) hoặc dddmm.mmmm (kinh độ, max_deg=180)
 * sang độ thập phân không dấu nhân 1e7 (làm tròn). Trả 0 nếu dữ liệu không hợp lệ.
 */
static int ddmm_to_deg1e7(const char *ddmm, uint32_t max_deg, uint32_t *out_deg1e7)
{
    if (!ddmm || !*ddmm) return 0;

    const char *dot = strchr(ddmm, '.');
    size_t len = strlen(ddmm);
    if (len < 3u) return 0;

    size_t int_len = dot ? (size_t)(dot - ddmm) : len;
    if (int_len < 3u || int_len > 5u) return 0;

    if (!isdigit((unsigned char)ddmm[int_len - 2u]) ||
        !isdigit((unsigned char)ddmm[int_len - 1u])) {
        return 0;
    }

    char deg_str[4] = {0};
    size_t deg_len = int_len - 2u;
    if (deg_len < 1u || deg_len > 3u) return 0;
    for (size_t i = 0u; i < deg_len; i++) {
        if (!isdigit((unsigned char)ddmm[i])) return 0;
        deg_str[i] = ddmm[i];
    }
    uint32_t deg = (uint32_t)atoi(deg_str);
    if (deg > max_deg) return 0;

    /* Phút: MM[.ffff...] */
    const char *p = ddmm + (int_len - 2u);
    uint64_t min_int = 0ULL;
    while (*p && *p != '.') {
        if (!isdigit((unsigned char)*p)) return 0;
        min_int = min_int * 10ULL + (uint64_t)(*p - '0');
        p++;
    }
    if (min_int >= 60ULL) return 0;

    uint64_t frac = 0ULL;
    int frac_digits = 0;
    if (*p == '.') {
        p++;
        while (*p && frac_digits < 7) {
            if (!isdigit((unsigned char)*p)) return 0;
            frac = frac * 10ULL + (uint64_t)(*p - '0');
            frac_digits++;
            p++;
        }
        /* Kiểm tra các chữ số lẻ còn lại vẫn phải là chữ số */
        while (*p) {
            if (!isdigit((unsigned char)*p)) return 0;
            p++;
        }
    }
    while (frac_digits < 7) {
        frac *= 10ULL;
        frac_digits++;
    }

    uint64_t min_scaled_1e7 = min_int * 10000000ULL + frac;
    uint64_t deg_scaled_1e7 = (uint64_t)deg * 10000000ULL;
    uint64_t add_1e7        = (min_scaled_1e7 + 30ULL) / 60ULL;
    uint64_t result         = deg_scaled_1e7 + add_1e7;

    if (result > ((uint64_t)max_deg * 10000000ULL)) {
        return 0;
    }

    *out_deg1e7 = (uint32_t)result;
    return 1;
}

/** Quy đổi deg*1e7 có dấu sang deg*1e6 có dấu (làm tròn). */
static int32_t deg1e7_to_deg1e6_signed(int32_t deg1e7)
{
    if (deg1e7 >= 0) {
        return (deg1e7 + 5) / 10;
    }
    return (deg1e7 - 5) / 10;
}

/** Đổi số thập phân dương -> *100 (có làm tròn chữ số thập phân thứ 3). */
static int dec_to_x100(const char *s, uint32_t *out)
{
    if (!s || !*s) return 0;
    uint64_t ip = 0ULL;
    int seen_digit = 0;

    while (*s && *s != '.') {
        if (!isdigit((unsigned char)*s)) return 0;
        seen_digit = 1;
        ip = ip * 10ULL + (uint64_t)(*s - '0');
        s++;
    }
    if (!seen_digit) return 0;

    uint64_t frac3 = 0ULL;
    if (*s == '.') {
        s++;
        int d = 0;
        while (*s && d < 3) {
            if (!isdigit((unsigned char)*s)) return 0;
            frac3 = frac3 * 10ULL + (uint64_t)(*s - '0');
            d++;
            s++;
        }
        while (*s) {
            if (!isdigit((unsigned char)*s)) return 0;
            s++;
        }
        while (d < 3) {
            frac3 *= 10ULL;
            d++;
        }
    }

    uint64_t val = ip * 100ULL + ((frac3 + 5ULL) / 10ULL);
    if (val > 0xFFFFFFFFULL) val = 0xFFFFFFFFULL;
    *out = (uint32_t)val;
    return 1;
}

/** Đổi vận tốc từ knot sang km/h*100 theo đúng hệ số 1.852 (làm tròn).
 *  Phát hiện giá trị lỗi/tràn trước khi nhân hoặc ép kiểu uint16_t. */
int gps_rmc_knots_to_kmh_x100(const char *knots_str, uint16_t *out_kmh_x100)
{
    if (!knots_str || !*knots_str || !out_kmh_x100) return 0;

    uint64_t ip = 0ULL;
    uint64_t frac = 0ULL;
    int frac_digits = 0;
    int seen_digit = 0;

    const char *s = knots_str;
    while (*s && *s != '.') {
        if (!isdigit((unsigned char)*s)) return 0;
        seen_digit = 1;
        /* 3538.6 knots ~ 6553.5 km/h (gioi han u16 km/h*100); chan tran truoc khi nhan */
        if (ip > 3539ULL) return 0;
        ip = ip * 10ULL + (uint64_t)(*s - '0');
        s++;
    }
    if (!seen_digit) return 0;

    if (*s == '.') {
        s++;
        while (*s && frac_digits < 3) {
            if (!isdigit((unsigned char)*s)) return 0;
            frac = frac * 10ULL + (uint64_t)(*s - '0');
            frac_digits++;
            s++;
        }
        /* Lam tron chu so thap phan thu 4 neu co (van kiem tra toan bo la chu so) */
        int round_4th = 0;
        if (*s) {
            if (!isdigit((unsigned char)*s)) return 0;
            round_4th = ((*s - '0') >= 5) ? 1 : 0;
            s++;
            while (*s) {
                if (!isdigit((unsigned char)*s)) return 0;
                s++;
            }
        }
        while (frac_digits < 3) {
            frac *= 10ULL;
            frac_digits++;
        }
        if (round_4th) {
            frac += 1ULL;
            if (frac >= 1000ULL) {
                frac = 0ULL;
                ip += 1ULL;
            }
        }
    } else {
        frac = 0ULL;
    }

    uint64_t knots_x1000 = ip * 1000ULL + frac;
    /* km/h * 100 = knots * 1.852 * 100 = (knots_x1000 * 1852) / 10000 */
    uint64_t kmh_x100 = (knots_x1000 * 1852ULL + 5000ULL) / 10000ULL;
    if (kmh_x100 > 0xFFFFULL) return 0;
    *out_kmh_x100 = (uint16_t)kmh_x100;
    return 1;
}

/* ====================== Bộ đệm dòng & trạng thái NMEA ====================== */

static char     s_cur_line[GPS_RMC_MAX_LINE];
static uint16_t s_cur_len     = 0u;
static uint8_t  s_in_sentence = 0u;

static char     s_line_queue[GPS_LINE_QUEUE_SIZE][GPS_RMC_MAX_LINE];
static uint8_t  s_q_head  = 0u;
static uint8_t  s_q_tail  = 0u;
static uint8_t  s_q_count = 0u;

/* Thống kê & dữ liệu GPS hiện tại */
static uint32_t s_nmea_count        = 0u;
static uint16_t s_rmc_count         = 0u;
static uint16_t s_gga_count         = 0u;
static uint16_t s_checksum_err      = 0u;
static uint16_t s_heartbeat         = 0u;
static uint8_t  s_has_valid_nmea    = 0u;
static uint32_t s_last_nmea_tick_ms = 0u;
static uint8_t  s_comm_lost         = 1u;

static uint8_t  s_rmc_fix_valid     = 0u;
static uint8_t  s_gga_fix_valid     = 0u;
static uint16_t s_fix_quality       = 0u;
static uint16_t s_satellites        = 0u;
static uint16_t s_hdop_x100         = 0u;

static int32_t  s_lat_1e7           = 0;
static int32_t  s_lon_1e7           = 0;
static int32_t  s_lat_1e6           = 0;
static int32_t  s_lon_1e6           = 0;
static uint8_t  s_ns_char           = 0u;
static uint8_t  s_ew_char           = 0u;
static uint32_t s_speed_kmh_x100    = 0u;
static uint16_t s_speed_kmh_x10     = 0u;
static uint32_t s_course_deg_x100   = 0u;
static uint16_t s_course_deg_x10    = 0u;

static uint16_t s_utc_hour          = 0u;
static uint16_t s_utc_minute        = 0u;
static uint16_t s_utc_second        = 0u;
static uint16_t s_utc_ms            = 0u;
static uint16_t s_utc_day           = 0u;
static uint16_t s_utc_month         = 0u;
static uint16_t s_utc_year          = 0u;
static uint8_t  s_utc_time_valid    = 0u;
static uint8_t  s_utc_date_valid    = 0u;

static gps_rmc_sample_t s_rmc_q[GPS_RMC_SAMPLE_Q_SIZE];
static uint8_t          s_rmc_q_head  = 0u;
static uint8_t          s_rmc_q_tail  = 0u;
static uint8_t          s_rmc_q_count = 0u;
static uint32_t         s_rmc_seq     = 0u;

static gnss_data_t      s_last_legacy;
static volatile uint8_t s_has_new = 0u;

static void rmc_queue_push(const gps_rmc_sample_t *sample)
{
    if (s_rmc_q_count >= GPS_RMC_SAMPLE_Q_SIZE) {
        /* Hàng đầy: bỏ mẫu cũ nhất để giữ mẫu mới nhất */
        s_rmc_q_tail = (uint8_t)((s_rmc_q_tail + 1u) % GPS_RMC_SAMPLE_Q_SIZE);
        s_rmc_q_count--;
    }
    s_rmc_q[s_rmc_q_head] = *sample;
    s_rmc_q_head = (uint8_t)((s_rmc_q_head + 1u) % GPS_RMC_SAMPLE_Q_SIZE);
    s_rmc_q_count++;
}

static void clear_fix_navigation_data(void)
{
    s_rmc_fix_valid   = 0u;
    s_gga_fix_valid   = 0u;
    s_lat_1e7         = 0;
    s_lon_1e7         = 0;
    s_lat_1e6         = 0;
    s_lon_1e6         = 0;
    s_ns_char         = 0u;
    s_ew_char         = 0u;
    s_speed_kmh_x100  = 0u;
    s_speed_kmh_x10   = 0u;
    s_course_deg_x100 = 0u;
    s_course_deg_x10  = 0u;
}

static uint16_t compute_gps_test_status(void)
{
    if (s_comm_lost || !s_has_valid_nmea) {
        return (uint16_t)GPS_STATUS_NO_DATA;
    }
    if (s_rmc_fix_valid || s_gga_fix_valid) {
        return (uint16_t)GPS_STATUS_FIXED;
    }
    return (uint16_t)GPS_STATUS_NO_FIX;
}

static uint8_t compute_legacy_state(void)
{
    uint16_t st = compute_gps_test_status();
    if (st == (uint16_t)GPS_STATUS_NO_DATA) {
        return (uint8_t)GNSS_STATE_0_ERROR;
    }
    if (st == (uint16_t)GPS_STATUS_FIXED) {
        return (uint8_t)GNSS_STATE_3_ACTIVE;
    }
    if (s_utc_time_valid) {
        return (uint8_t)GNSS_STATE_2_TIME;
    }
    return (uint8_t)GNSS_STATE_1_RECV_DATA;
}

static void refresh_legacy_snapshot(void)
{
    gnss_data_t g;
    memset(&g, 0, sizeof(g));

    uint16_t st = compute_gps_test_status();
    g.haveData  = (st == (uint16_t)GPS_STATUS_FIXED) ? 1u : 0u;
    g.state     = compute_legacy_state();

    if (g.haveData) {
        g.northSouth = s_ns_char;
        g.eastWest   = s_ew_char;
        g.latitude   = (uint32_t)((s_lat_1e7 >= 0) ? s_lat_1e7 : -s_lat_1e7);
        g.longitude  = (uint32_t)((s_lon_1e7 >= 0) ? s_lon_1e7 : -s_lon_1e7);
        g.speed      = s_speed_kmh_x100;
        g.cog        = s_course_deg_x100;
    }

    if (s_utc_time_valid) {
        g.dateTime.hour   = (uint8_t)s_utc_hour;
        g.dateTime.minute = (uint8_t)s_utc_minute;
        g.dateTime.sec    = (uint8_t)s_utc_second;
    }
    if (s_utc_date_valid) {
        g.dateTime.day   = (uint8_t)s_utc_day;
        g.dateTime.month = (uint8_t)s_utc_month;
        g.dateTime.year  = (uint8_t)(s_utc_year % 100u);
    }

    s_last_legacy = g;
    s_has_new     = 1u;
}

void gps_rmc_init(void)
{
    memset(s_cur_line, 0, sizeof(s_cur_line));
    s_cur_len     = 0u;
    s_in_sentence = 0u;

    memset(s_line_queue, 0, sizeof(s_line_queue));
    s_q_head  = 0u;
    s_q_tail  = 0u;
    s_q_count = 0u;

    s_nmea_count        = 0u;
    s_rmc_count         = 0u;
    s_gga_count         = 0u;
    s_checksum_err      = 0u;
    s_heartbeat         = 0u;
    s_has_valid_nmea    = 0u;
    s_last_nmea_tick_ms = 0u;
    s_comm_lost         = 1u;

    s_fix_quality    = 0u;
    s_satellites     = 0u;
    s_hdop_x100      = 0u;
    s_utc_hour       = 0u;
    s_utc_minute     = 0u;
    s_utc_second     = 0u;
    s_utc_ms         = 0u;
    s_utc_day        = 0u;
    s_utc_month      = 0u;
    s_utc_year       = 0u;
    s_utc_time_valid = 0u;
    s_utc_date_valid = 0u;

    memset(s_rmc_q, 0, sizeof(s_rmc_q));
    s_rmc_q_head  = 0u;
    s_rmc_q_tail  = 0u;
    s_rmc_q_count = 0u;
    s_rmc_seq     = 0u;

    clear_fix_navigation_data();
    memset(&s_last_legacy, 0, sizeof(s_last_legacy));
    s_has_new = 0u;
}

void gps_rmc_on_hw_reset(void)
{
    s_cur_len     = 0u;
    s_in_sentence = 0u;
    s_q_head      = 0u;
    s_q_tail      = 0u;
    s_q_count     = 0u;

    s_comm_lost      = 1u;
    s_fix_quality    = 0u;
    s_satellites     = 0u;
    s_hdop_x100      = 0u;
    s_utc_time_valid = 0u;
    s_utc_date_valid = 0u;
    s_utc_hour       = 0u;
    s_utc_minute     = 0u;
    s_utc_second     = 0u;
    s_utc_ms         = 0u;
    s_rmc_q_head     = 0u;
    s_rmc_q_tail     = 0u;
    s_rmc_q_count    = 0u;
    clear_fix_navigation_data();
    refresh_legacy_snapshot();
}

static int nmea_checksum_ok(const char *line)
{
    if (!line || line[0] != '$') return 0;

    const char *star = strchr(line, '*');
    if (!star || (star - line) < 2) return 0;

    /* Sau *HH phải kết thúc chuỗi (không có rác nối đuôi) */
    if (!star[1] || !star[2] || star[3] != '\0') return 0;

    int h1 = hex2nibble(star[1]);
    int h2 = hex2nibble(star[2]);
    if (h1 < 0 || h2 < 0) return 0;

    uint8_t expected = (uint8_t)((h1 << 4) | h2);
    uint8_t calc = 0u;
    for (const char *p = line + 1; p < star; p++) {
        calc ^= (uint8_t)(*p);
    }
    return (calc == expected) ? 1 : 0;
}

static int split_fields(char *s, char *fields[], int max_fields)
{
    int n = 0;
    fields[n++] = s;
    for (char *p = s; *p && n < max_fields; p++) {
        if (*p == ',') {
            *p = '\0';
            fields[n++] = p + 1;
        } else if (*p == '*') {
            *p = '\0';
            break;
        }
    }
    return n;
}

static int parse_utc_hhmmss_ex(const char *field, uint8_t *out_h, uint8_t *out_m,
                               uint8_t *out_s, uint16_t *out_ms)
{
    if (!field || strlen(field) < 6u) return 0;
    uint8_t hh = 0u, mm = 0u, ss = 0u;
    if (!parse_u8_2digits(&field[0], &hh) ||
        !parse_u8_2digits(&field[2], &mm) ||
        !parse_u8_2digits(&field[4], &ss)) {
        return 0;
    }
    if ((hh >= 24u) || (mm >= 60u) || (ss >= 60u)) {
        return 0;
    }

    uint16_t ms = 0u;
    const char *p = &field[6];
    if (*p != '\0') {
        if (*p != '.') return 0;
        p++;
        int d = 0;
        while (*p && d < 3) {
            if (!isdigit((unsigned char)*p)) return 0;
            ms = (uint16_t)(ms * 10u + (uint16_t)(*p - '0'));
            d++;
            p++;
        }
        while (*p) {
            if (!isdigit((unsigned char)*p)) return 0;
            p++;
        }
        while (d < 3) {
            ms = (uint16_t)(ms * 10u);
            d++;
        }
    }

    if (out_h)  *out_h  = hh;
    if (out_m)  *out_m  = mm;
    if (out_s)  *out_s  = ss;
    if (out_ms) *out_ms = ms;
    return 1;
}

static void parse_utc_hhmmss(const char *field)
{
    uint8_t hh = 0u, mm = 0u, ss = 0u;
    uint16_t ms = 0u;
    if (parse_utc_hhmmss_ex(field, &hh, &mm, &ss, &ms)) {
        s_utc_hour       = hh;
        s_utc_minute     = mm;
        s_utc_second     = ss;
        s_utc_ms         = ms;
        s_utc_time_valid = 1u;
    }
}

static int parse_signed_lat_lon(const char *lat_s, const char *ns_s,
                                const char *lon_s, const char *ew_s,
                                int32_t *out_lat_1e7, int32_t *out_lon_1e7,
                                uint8_t *out_ns, uint8_t *out_ew)
{
    if (!ns_s || (ns_s[0] != 'N' && ns_s[0] != 'S') || ns_s[1] != '\0') return 0;
    if (!ew_s || (ew_s[0] != 'E' && ew_s[0] != 'W') || ew_s[1] != '\0') return 0;

    uint32_t ulat = 0u, ulon = 0u;
    if (!ddmm_to_deg1e7(lat_s, 90u, &ulat)) return 0;
    if (!ddmm_to_deg1e7(lon_s, 180u, &ulon)) return 0;

    int32_t slat = (int32_t)ulat;
    int32_t slon = (int32_t)ulon;
    if (ns_s[0] == 'S') slat = -slat;
    if (ew_s[0] == 'W') slon = -slon;

    *out_lat_1e7 = slat;
    *out_lon_1e7 = slon;
    *out_ns      = (uint8_t)ns_s[0];
    *out_ew      = (uint8_t)ew_s[0];
    return 1;
}

/* Phân tích $GPRMC / $GNRMC */
static int parse_rmc_sentence(const char *line, uint32_t now_ms)
{
    char buf[GPS_RMC_MAX_LINE];
    strncpy(buf, line, sizeof(buf) - 1u);
    buf[sizeof(buf) - 1u] = '\0';

    char *fields[16] = {0};
    int n = split_fields(buf, fields, 16);
    if (n < 10) return 0;

    gps_rmc_sample_t smp;
    memset(&smp, 0, sizeof(smp));
    smp.rx_tick_ms = now_ms;

    uint8_t th = 0u, tm = 0u, ts = 0u;
    uint16_t tms = 0u;
    if (parse_utc_hhmmss_ex(fields[1], &th, &tm, &ts, &tms)) {
        s_utc_hour       = th;
        s_utc_minute     = tm;
        s_utc_second     = ts;
        s_utc_ms         = tms;
        s_utc_time_valid = 1u;
        smp.utc_time_valid = 1u;
        smp.utc_hour       = th;
        smp.utc_minute     = tm;
        smp.utc_second     = ts;
        smp.utc_ms         = tms;
    }

    /* Ngày tháng UTC: ddmmyy (kiểm tra đúng số ngày theo tháng/năm nhuận) */
    if (fields[9] && strlen(fields[9]) == 6u) {
        uint8_t dd = 0u, mo = 0u, yy = 0u;
        if (parse_u8_2digits(&fields[9][0], &dd) &&
            parse_u8_2digits(&fields[9][2], &mo) &&
            parse_u8_2digits(&fields[9][4], &yy)) {
            uint16_t full_y = (uint16_t)(2000u + yy);
            uint8_t dim = gps_days_in_month(full_y, mo);
            if ((dim > 0u) && (dd >= 1u) && (dd <= dim)) {
                s_utc_day          = dd;
                s_utc_month        = mo;
                s_utc_year         = full_y;
                s_utc_date_valid   = 1u;
                smp.utc_date_valid = 1u;
                smp.utc_day        = dd;
                smp.utc_month      = mo;
                smp.utc_year       = full_y;
            }
        }
    }

    char status = (fields[2] && fields[2][0] && fields[2][1] == '\0') ? fields[2][0] : 'V';
    char mode   = (n >= 13 && fields[12] && fields[12][0] && fields[12][1] == '\0') ? fields[12][0] : 0;
    smp.status_a  = (status == 'A') ? 1u : 0u;
    smp.mode_char = (uint8_t)mode;

    int32_t lat1e7 = 0, lon1e7 = 0;
    uint8_t ns = 0u, ew = 0u;
    int coord_ok = parse_signed_lat_lon(fields[3], fields[4], fields[5], fields[6],
                                        &lat1e7, &lon1e7, &ns, &ew);
    if (coord_ok) {
        smp.coord_valid = 1u;
        smp.lat_1e7     = lat1e7;
        smp.lon_1e7     = lon1e7;
    }

    uint16_t sp_u16 = 0u;
    if (fields[7] && fields[7][0] && gps_rmc_knots_to_kmh_x100(fields[7], &sp_u16)) {
        smp.sog_valid    = 1u;
        smp.sog_kmh_x100 = sp_u16;
    }

    uint32_t cog_x100 = 0u;
    if (fields[8] && fields[8][0] && dec_to_x100(fields[8], &cog_x100) && (cog_x100 <= 36000u)) {
        smp.cog_valid    = 1u;
        smp.cog_deg_x100 = (uint16_t)cog_x100;
    }

    if ((status == 'A') && (mode != 'N') && coord_ok) {
        smp.fix_valid   = 1u;
        s_rmc_fix_valid = 1u;
        if (s_fix_quality == 0u) {
            s_fix_quality = 1u;
        }
        s_lat_1e7 = lat1e7;
        s_lon_1e7 = lon1e7;
        s_lat_1e6 = deg1e7_to_deg1e6_signed(lat1e7);
        s_lon_1e6 = deg1e7_to_deg1e6_signed(lon1e7);
        s_ns_char = ns;
        s_ew_char = ew;

        /* Giữ tương thích cũ cho gpsData/HMI: nếu SOG hợp lệ cập nhật, nếu trống giữ 0 ở kênh cũ
         * nhưng smp.sog_valid = 0 để TripManager biết là thiếu SOG (không hiểu là dừng). */
        uint32_t sp_x100 = smp.sog_valid ? (uint32_t)smp.sog_kmh_x100 : 0u;
        s_speed_kmh_x100 = sp_x100;
        uint32_t sp_x10  = (sp_x100 + 5u) / 10u;
        s_speed_kmh_x10  = (sp_x10 > 0xFFFFu) ? 0xFFFFu : (uint16_t)sp_x10;

        uint32_t cog_legacy = smp.cog_valid ? (uint32_t)smp.cog_deg_x100 : 0u;
        s_course_deg_x100 = cog_legacy;
        s_course_deg_x10  = (uint16_t)((cog_legacy + 5u) / 10u);
    } else {
        /* Mất định vị: xóa ngay tọa độ và vận tốc cũ, tuyệt đối không giữ giá trị cũ */
        clear_fix_navigation_data();
        s_fix_quality = 0u;
    }

    s_rmc_seq++;
    smp.rmc_seq = s_rmc_seq;
    rmc_queue_push(&smp);

    s_rmc_count++;
    refresh_legacy_snapshot();
    return 1;
}

/* Phân tích $GPGGA / $GNGGA */
static int parse_gga_sentence(const char *line)
{
    char buf[GPS_RMC_MAX_LINE];
    strncpy(buf, line, sizeof(buf) - 1u);
    buf[sizeof(buf) - 1u] = '\0';

    char *fields[18] = {0};
    int n = split_fields(buf, fields, 18);
    if (n < 9) return 0;

    parse_utc_hhmmss(fields[1]);

    uint16_t fix_q = 0u;
    (void)parse_u16_int(fields[6], &fix_q);
    s_fix_quality = fix_q;

    uint16_t num_sv = 0u;
    (void)parse_u16_int(fields[7], &num_sv);
    s_satellites = num_sv;

    uint32_t hdop_x100 = 0u;
    if (fields[8] && fields[8][0]) {
        if (!dec_to_x100(fields[8], &hdop_x100)) {
            hdop_x100 = 0u;
        }
    }
    s_hdop_x100 = (hdop_x100 > 0xFFFFu) ? 0xFFFFu : (uint16_t)hdop_x100;

    int32_t lat1e7 = 0, lon1e7 = 0;
    uint8_t ns = 0u, ew = 0u;
    if ((fix_q >= 1u) && (fix_q != 6u) &&
        parse_signed_lat_lon(fields[2], fields[3], fields[4], fields[5],
                             &lat1e7, &lon1e7, &ns, &ew)) {
        s_gga_fix_valid = 1u;
        s_lat_1e7       = lat1e7;
        s_lon_1e7       = lon1e7;
        s_lat_1e6       = deg1e7_to_deg1e6_signed(lat1e7);
        s_lon_1e6       = deg1e7_to_deg1e6_signed(lon1e7);
        s_ns_char       = ns;
        s_ew_char       = ew;
    } else {
        /* GGA báo mất fix -> xóa tọa độ và vận tốc cũ */
        clear_fix_navigation_data();
    }

    s_gga_count++;
    refresh_legacy_snapshot();
    return 1;
}

static int handle_nmea_line(const char *line, uint32_t now_ms)
{
    if (!line || line[0] != '$') return 0;

    if (!nmea_checksum_ok(line)) {
        s_checksum_err++;
        return 0;
    }

    /* Bản tin NMEA hợp lệ checksum */
    s_nmea_count++;
    s_heartbeat++;
    s_has_valid_nmea    = 1u;
    s_last_nmea_tick_ms = now_ms;
    s_comm_lost         = 0u;

    if ((strncmp(line, "$GPRMC,", 7) == 0) || (strncmp(line, "$GNRMC,", 7) == 0)) {
        return parse_rmc_sentence(line, now_ms);
    }

    if ((strncmp(line, "$GPGGA,", 7) == 0) || (strncmp(line, "$GNGGA,", 7) == 0)) {
        return parse_gga_sentence(line);
    }

    /* Các câu NMEA hợp lệ khác (GSV, GSA, VTG, GLL, GPTXT) vẫn cập nhật trạng thái kết nối */
    refresh_legacy_snapshot();
    return 0;
}

int gps_rmc_feed_byte(uint8_t b)
{
    if (b == '$') {
        s_in_sentence = 1u;
        s_cur_len     = 0u;
        s_cur_line[s_cur_len++] = '$';
        return 0;
    }

    if (!s_in_sentence) {
        return 0;
    }

    if ((b == '\r') || (b == '\n')) {
        s_in_sentence = 0u;
        if (s_cur_len > 1u) {
            s_cur_line[s_cur_len] = '\0';
            if (s_q_count < GPS_LINE_QUEUE_SIZE) {
                memcpy(s_line_queue[s_q_head], s_cur_line, s_cur_len + 1u);
                s_q_head = (uint8_t)((s_q_head + 1u) % GPS_LINE_QUEUE_SIZE);
                s_q_count++;
            }
            s_cur_len = 0u;
            return 1;
        }
        s_cur_len = 0u;
        return 0;
    }

    /* Bảo vệ tràn buffer dòng NMEA */
    if (s_cur_len < (GPS_RMC_MAX_LINE - 1u)) {
        s_cur_line[s_cur_len++] = (char)b;
    } else {
        s_in_sentence = 0u;
        s_cur_len     = 0u;
    }

    return 0;
}

void gps_rmc_check_timeout(uint32_t now_ms)
{
    if (!s_has_valid_nmea) {
        return;
    }

    if (!s_comm_lost && ((now_ms - s_last_nmea_tick_ms) >= GPS_COMM_TIMEOUT_MS)) {
        /* Quá 5 giây không nhận được NMEA hợp lệ -> đánh dấu mất truyền thông & xóa dữ liệu định vị cũ */
        s_comm_lost      = 1u;
        s_fix_quality    = 0u;
        s_satellites     = 0u;
        s_hdop_x100      = 0u;
        s_utc_time_valid = 0u;
        s_utc_date_valid = 0u;
        s_utc_hour       = 0u;
        s_utc_minute     = 0u;
        s_utc_second     = 0u;
        clear_fix_navigation_data();
        refresh_legacy_snapshot();
    }
}

int gps_rmc_process_at(uint32_t now_ms)
{
    int got_valid = 0;

    while (s_q_count > 0u) {
        const char *line = s_line_queue[s_q_tail];
        if (handle_nmea_line(line, now_ms)) {
            got_valid = 1;
        }
        s_line_queue[s_q_tail][0] = '\0';
        s_q_tail = (uint8_t)((s_q_tail + 1u) % GPS_LINE_QUEUE_SIZE);
        s_q_count--;
    }

    gps_rmc_check_timeout(now_ms);
    return got_valid;
}

int gps_rmc_process(void)
{
    return gps_rmc_process_at(HAL_GetTick());
}

int gps_rmc_pop_sample(gps_rmc_sample_t *out)
{
    if (!out || (s_rmc_q_count == 0u)) {
        return 0;
    }
    *out = s_rmc_q[s_rmc_q_tail];
    s_rmc_q_tail = (uint8_t)((s_rmc_q_tail + 1u) % GPS_RMC_SAMPLE_Q_SIZE);
    s_rmc_q_count--;
    return 1;
}

int gps_rmc_pop(gnss_data_t *out)
{
    if (!out) return 0;
    if (!s_has_new) return 0;
    *out = s_last_legacy;
    s_has_new = 0u;
    return 1;
}

void gps_rmc_clear_new(void)
{
    s_has_new = 0u;
}

void gps_rmc_get_nmea_diag(gnss_diag_info_t *out, uint32_t now_ms)
{
    if (!out) return;

    gps_rmc_check_timeout(now_ms);

    out->status          = compute_gps_test_status();
    out->nmea_count      = s_nmea_count;
    out->rmc_count       = s_rmc_count;
    out->gga_count       = s_gga_count;
    out->checksum_err    = s_checksum_err;
    out->satellites      = s_satellites;
    out->fix_quality     = s_fix_quality;
    out->speed_kmh_x10   = s_speed_kmh_x10;
    out->speed_kmh_x100  = (s_speed_kmh_x100 > 0xFFFFu) ? 0xFFFFu : (uint16_t)s_speed_kmh_x100;
    out->lat_deg_1e6     = s_lat_1e6;
    out->lon_deg_1e6     = s_lon_1e6;
    out->lat_deg_1e7     = s_lat_1e7;
    out->lon_deg_1e7     = s_lon_1e7;
    out->course_deg_x10  = s_course_deg_x10;
    out->course_deg_x100 = (s_course_deg_x100 > 0xFFFFu) ? 0xFFFFu : (uint16_t)s_course_deg_x100;
    out->hdop_x100       = s_hdop_x100;
    out->utc_hour        = s_utc_hour;
    out->utc_minute      = s_utc_minute;
    out->utc_second      = s_utc_second;
    out->utc_day         = s_utc_day;
    out->utc_month       = s_utc_month;
    out->utc_year        = s_utc_year;
    out->utc_time_valid  = s_utc_time_valid;
    out->utc_date_valid  = s_utc_date_valid;

    if (!s_has_valid_nmea) {
        out->rx_age_sec = 0xFFFFu;
    } else {
        uint32_t age_s  = (now_ms - s_last_nmea_tick_ms) / 1000u;
        out->rx_age_sec = (age_s > 0xFFFEu) ? 0xFFFEu : (uint16_t)age_s;
    }

    out->heartbeat    = s_heartbeat;
    out->legacy_state = compute_legacy_state();
}
