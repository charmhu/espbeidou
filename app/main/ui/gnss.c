/*
 * GNSS NMEA 接入：UART0（6 针 UART 端子，RX=GPIO44），自适应波特率。
 *
 * 语句与字段（0 基字段序号，$ 之后逗号分隔，校验为 '*' 后两位十六进制异或）：
 *   GGA f2/f3 纬度 N/S、f4/f5 经度 E/W（ddmm.mmmm 度分格式）
 *       f6 定位质量(0/1/2/4/5)、f7 卫星数、f9 海拔高 MSL(米)
 *   VTG f1 真航迹向 COG(T)、f5 对地速度(节)
 *   RMC f1 UTC 时间、f2 状态 A/V、f3~f6 位置、f7 速度节、f8 航迹向、f9 日期 ddmmyy
 *   HPR f2 船艏向 HDG
 *   THS f1 船艏向 HDG、f2 状态（V 为无效）
 *
 * GSV 等其余语句只参与波特率校验计数，不解析。
 * RMC 首次有效时把系统钟设置为北京时间（已被 SNTP/GNSS 授时则跳过），
 * 这样顶栏时钟与数据报文的时间在无 WiFi 时也可用。
 */
#include "gnss.h"

#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <sys/time.h>

#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#define GNSS_UART_PORT       UART_NUM_0
#define GNSS_UART_TX_GPIO    43       /* 保留给控制台 TX，GNSS 不接此脚 */
#define GNSS_UART_RX_GPIO    44
#define GNSS_RX_BUF_SIZE     2048
#define GNSS_LINE_MAX        128
#define GNSS_TASK_STACK      4096
#define GNSS_TASK_PRIO       5

/* 自适应波特率：用户模块首选 115200，其余按常见度排列 */
static const int baud_rates[] = {115200, 9600, 38400, 57600, 4800};
#define BAUD_COUNT       (sizeof(baud_rates) / sizeof(baud_rates[0]))
#define TRY_WINDOW_US    (1500 * 1000LL)   /* 每个波特率给 1.5 s 判据时间 */
#define LOCK_TIMEOUT_US  (8   * 1000 * 1000LL) /* 锁定后 8 s 无有效语句则重新扫描 */
#define VALID_TO_LOCK    2                 /* 窗口内 2 条校验正确语句即锁定 */

static const char *TAG = "gnss";

static QueueHandle_t s_nav_queue;
static bool s_started;
static int64_t s_last_pub_us;   /* 最后一次发布融合帧的 esp_timer 时间戳 */

/* ---------------- NMEA 基础工具 ---------------- */

static int hex_value(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

/* 校验整句（line 不含 CR/LF，以 '$' 开头）：'$' 与 '*' 之间逐字节异或。 */
static bool nmea_checksum_ok(const char *line)
{
    if (line == NULL || line[0] != '$') return false;
    uint8_t xor_sum = 0;
    size_t i = 1;
    for (; line[i] != '\0'; ++i) {
        if (line[i] == '*') break;
        xor_sum ^= (uint8_t)line[i];
    }
    if (line[i] != '*') return false;
    int hi = hex_value(line[i + 1]);
    int lo = hex_value(line[i + 2]);
    if (hi < 0 || lo < 0 || line[i + 3] != '\0') return false;
    return (uint8_t)((hi << 4) | lo) == xor_sum;
}

/* 拷贝第 index 个逗号字段（不含逗号/星号）到 out；字段不存在返回 false。
 * 手动扫描，不修改原句、不使用 strtok，可对同一行重复取字段。 */
static bool get_field(const char *line, int index, char *out, size_t out_size)
{
    const char *p = line;
    if (*p == '$') ++p;
    int current = 0;
    while (current < index) {
        while (*p != '\0' && *p != ',' && *p != '*') ++p;
        if (*p != ',') return false;
        ++p;
        ++current;
    }
    size_t len = 0;
    const char *start = p;
    while (p[len] != '\0' && p[len] != ',' && p[len] != '*') ++len;
    if (len >= out_size) len = out_size - 1;
    memcpy(out, start, len);
    out[len] = '\0';
    return true;
}

static double field_double(const char *line, int index, bool *ok)
{
    char buf[32];
    if (!get_field(line, index, buf, sizeof(buf)) || buf[0] == '\0') {
        if (ok != NULL) *ok = false;
        return 0.0;
    }
    if (ok != NULL) *ok = true;
    return strtod(buf, NULL);
}

static int field_int(const char *line, int index, bool *ok)
{
    char buf[16];
    if (!get_field(line, index, buf, sizeof(buf)) || buf[0] == '\0') {
        if (ok != NULL) *ok = false;
        return 0;
    }
    if (ok != NULL) *ok = true;
    return atoi(buf);
}

/* ddmm.mmmm / dddmm.mmmm -> 十进制度：deg + min / 60 */
static double dm_to_deg(double raw)
{
    double deg = floor(raw / 100.0);
    double minutes = raw - deg * 100.0;
    return deg + minutes / 60.0;
}

static float normalize_deg(double angle)
{
    if (!isfinite(angle)) return 0.0f;
    angle = fmod(angle, 360.0);
    if (angle < 0.0) angle += 360.0;
    return (float)angle;
}

/* 语句体识别（跳过 '$' 与两位 Talker，如 GB/GP/GL/GA/GN/BD）。 */
static bool sentence_is(const char *line, const char *name)
{
    return strncmp(line + 3, name, strlen(name)) == 0;
}

/* ---------------- RMC 授时（UTC -> 北京） ---------------- */

static void apply_beijing_time(const char *time_field, const char *date_field)
{
    if (strlen(time_field) < 6 || strlen(date_field) < 6) return;

    /* 已授时（SNTP 或本函数此前成功）则不覆盖 */
    time_t now_sec;
    time(&now_sec);
    struct tm current;
    localtime_r(&now_sec, &current);
    if (current.tm_year + 1900 >= 2024) return;

    const char *t = time_field;
    const char *d = date_field;
    for (int i = 0; i < 6; ++i) {
        if (!isdigit((unsigned char)t[i]) || !isdigit((unsigned char)d[i])) return;
    }
    int year   = 2000 + (d[4] - '0') * 10 + (d[5] - '0');
    int month  = (d[2] - '0') * 10 + (d[3] - '0');
    int day    = (d[0] - '0') * 10 + (d[1] - '0');
    int hour   = (t[0] - '0') * 10 + (t[1] - '0');
    int minute = (t[2] - '0') * 10 + (t[3] - '0');
    int second = (t[4] - '0') * 10 + (t[5] - '0');
    if (year < 2024 || year > 2099 || month < 1 || month > 12 || day < 1 || day > 31) return;

    setenv("TZ", "CST-8", 1);   /* 北京 UTC+8；network.c 连 WiFi 后会再设一次，无副作用 */
    tzset();
    struct tm beijing = {
        .tm_year = year - 1900, .tm_mon = month - 1, .tm_mday = day,
        .tm_hour = hour + 8,    /* UTC+8，越界由 mktime 自动进位（含跨日/月） */
        .tm_min = minute, .tm_sec = second, .tm_isdst = 0,
    };
    time_t epoch = mktime(&beijing);
    if (epoch < 0) return;
    struct timeval tv = {.tv_sec = epoch, .tv_usec = 0};
    if (settimeofday(&tv, NULL) == 0) {
        ESP_LOGI(TAG, "system clock set from GNSS: %04d-%02d-%02d %02d:%02d:%02d CST",
                 beijing.tm_year + 1900, beijing.tm_mon + 1, beijing.tm_mday,
                 beijing.tm_hour, beijing.tm_min, beijing.tm_sec);
    }
}

/* ---------------- 语句解析，融合进同一帧 ---------------- */

static void parse_gga(const char *line, navigation_data_t *nav, bool *gga_seen)
{
    bool ok_lat = false, ok_lon = false, ok_fix = false, ok_sat = false, ok_alt = false;
    double lat = field_double(line, 2, &ok_lat);
    char ns[2] = "";  get_field(line, 3, ns, sizeof(ns));
    double lon = field_double(line, 4, &ok_lon);
    char ew[2] = "";  get_field(line, 5, ew, sizeof(ew));
    int quality = field_int(line, 6, &ok_fix);
    int sats = field_int(line, 7, &ok_sat);
    double alt = field_double(line, 9, &ok_alt);

    /* 只放行界面契约允许的质量码；3/6/7/8（PPS/推算/手动/模拟）整条 GGA 丢弃 */
    if (!ok_fix) return;
    if (quality != 0 && quality != 1 && quality != 2 && quality != 4 && quality != 5) return;
    nav->fix_type = (uint8_t)quality;
    if (ok_sat && sats >= 0 && sats <= 128) nav->satellites = (uint16_t)sats;

    /* quality=0（未定位）时位置字段可能为空；保留上一次已知位置，只刷新状态 */
    if (quality > 0 && ok_lat && ok_lon && (ns[0] == 'N' || ns[0] == 'S') &&
        (ew[0] == 'E' || ew[0] == 'W')) {
        double latitude = dm_to_deg(lat) * (ns[0] == 'S' ? -1.0 : 1.0);
        double longitude = dm_to_deg(lon) * (ew[0] == 'W' ? -1.0 : 1.0);
        if (fabs(latitude) <= 90.0 && fabs(longitude) <= 180.0) {
            nav->latitude_deg = latitude;
            nav->longitude_deg = longitude;
        }
    }
    if (ok_alt && isfinite(alt)) nav->altitude_m = (float)alt;
    *gga_seen = true;
}

static void parse_vtg(const char *line, navigation_data_t *nav)
{
    /* f1 真航迹向(T)；磁航向 f3 不取。f5 节、f7 km/h 可交叉校验 */
    char t_flag[2] = "";
    get_field(line, 2, t_flag, sizeof(t_flag));
    bool ok_cog = false, ok_spd = false;
    double cog = field_double(line, 1, &ok_cog);
    double knots = field_double(line, 5, &ok_spd);
    if (t_flag[0] == 'T' && ok_cog) nav->course_deg = normalize_deg(cog);
    if (ok_spd && knots >= 0.0) nav->speed_knots = (float)knots;
}

static void parse_rmc(const char *line, navigation_data_t *nav, bool *gga_seen)
{
    char status[2] = "";
    get_field(line, 2, status, sizeof(status));
    if (status[0] != 'A') return;   /* V=无效定位，整句不取 */

    char time_buf[16], date_buf[8];
    if (get_field(line, 1, time_buf, sizeof(time_buf)) &&
        get_field(line, 9, date_buf, sizeof(date_buf))) {
        apply_beijing_time(time_buf, date_buf);
    }

    bool ok_lat = false, ok_lon = false;
    double lat = field_double(line, 3, &ok_lat);
    char ns[2] = "";  get_field(line, 4, ns, sizeof(ns));
    double lon = field_double(line, 5, &ok_lon);
    char ew[2] = "";  get_field(line, 6, ew, sizeof(ew));
    if (ok_lat && ok_lon && (ns[0] == 'N' || ns[0] == 'S') &&
        (ew[0] == 'E' || ew[0] == 'W')) {
        double latitude = dm_to_deg(lat) * (ns[0] == 'S' ? -1.0 : 1.0);
        double longitude = dm_to_deg(lon) * (ew[0] == 'W' ? -1.0 : 1.0);
        if (fabs(latitude) <= 90.0 && fabs(longitude) <= 180.0) {
            nav->latitude_deg = latitude;
            nav->longitude_deg = longitude;
        }
    }
    bool ok_spd = false, ok_cog = false;
    double knots = field_double(line, 7, &ok_spd);
    double cog = field_double(line, 8, &ok_cog);
    if (ok_spd && knots >= 0.0) nav->speed_knots = (float)knots;
    if (ok_cog) nav->course_deg = normalize_deg(cog);
    *gga_seen = true;   /* RMC 状态 A 本身即定位有效，允许在缺 GGA 的模块上出帧 */
}

static void parse_hpr(const char *line, navigation_data_t *nav)
{
    bool ok = false;
    double heading = field_double(line, 2, &ok);   /* 第 3 字段：航向角 HDG */
    if (ok) nav->heading_deg = normalize_deg(heading);
}

static void parse_ths(const char *line, navigation_data_t *nav)
{
    char status[2] = "";
    get_field(line, 2, status, sizeof(status));
    if (status[0] == 'V') return;                   /* 无效航向 */
    bool ok = false;
    double heading = field_double(line, 1, &ok);
    if (ok) nav->heading_deg = normalize_deg(heading);
}

/* 返回 true 表示这是一条校验正确且本工程关心的语句（调用者据此出帧）。 */
static bool parse_line(const char *line, navigation_data_t *nav, bool *gga_seen)
{
    if (strlen(line) < 6 || line[0] != '$' || line[3] == '\0') return false;
    if (!nmea_checksum_ok(line)) return false;

    if (sentence_is(line, "GGA")) {
        parse_gga(line, nav, gga_seen);
    } else if (sentence_is(line, "VTG")) {
        parse_vtg(line, nav);
    } else if (sentence_is(line, "RMC")) {
        parse_rmc(line, nav, gga_seen);
    } else if (sentence_is(line, "HPR")) {
        parse_hpr(line, nav);
    } else if (sentence_is(line, "THS")) {
        parse_ths(line, nav);
    }
    return true;   /* GSV/GSA 等校验正确语句虽不解析，也证明波特率正确 */
}

/* ---------------- 接收任务：自适应波特率 + 逐字节组帧 ---------------- */

static void gnss_task(void *arg)
{
    (void)arg;
    navigation_data_t merged = {0};
    bool gga_seen = false;

    char line[GNSS_LINE_MAX];
    size_t line_len = 0;

    size_t baud_index = 0;
    bool locked = false;
    int valid_in_window = 0;
    int64_t window_start = esp_timer_get_time();
    int64_t last_valid_us = window_start;

    bool last_recognized = false;

    while (1) {
        uint8_t byte = 0;
        int read_n = uart_read_bytes(GNSS_UART_PORT, &byte, 1, pdMS_TO_TICKS(500));

        if (read_n == 1) {
            if (byte == '\n') {
                line[line_len] = '\0';
                if (line_len > 0 && line[line_len - 1] == '\r') line[line_len - 1] = '\0';
                line_len = 0;

                last_recognized = parse_line(line, &merged, &gga_seen);
                if (last_recognized) {
                    int64_t now_us = esp_timer_get_time();
                    last_valid_us = now_us;
                    if (!locked) {
                        ++valid_in_window;
                        if (valid_in_window >= VALID_TO_LOCK) {
                            locked = true;
                            ESP_LOGI(TAG, "NMEA locked at %d baud (RX=GPIO%d)",
                                     baud_rates[baud_index], GNSS_UART_RX_GPIO);
                        }
                    }
                    if (gga_seen) {
                        merged.dr_active = false;   /* 真实 GNSS 帧，非航位推算 */
                        xQueueOverwrite(s_nav_queue, &merged);
                        s_last_pub_us = esp_timer_get_time();
                    }
                }
            } else if (byte != '\r') {
                if (line_len < sizeof(line) - 1) {
                    line[line_len++] = (char)byte;
                } else {
                    line_len = 0;   /* 超长/垃圾行，丢弃重新组帧 */
                }
            }
        }

        int64_t now_us = esp_timer_get_time();
        if (!locked) {
            if (now_us - window_start >= TRY_WINDOW_US) {
                baud_index = (baud_index + 1) % BAUD_COUNT;
                uart_set_baudrate(GNSS_UART_PORT, baud_rates[baud_index]);
                uart_flush(GNSS_UART_PORT);
                line_len = 0;
                valid_in_window = 0;
                window_start = now_us;
            }
        } else if (now_us - last_valid_us >= LOCK_TIMEOUT_US) {
            ESP_LOGW(TAG, "no valid sentence for %llds, re-detecting baud",
                     (long long)(LOCK_TIMEOUT_US / 1000000));
            locked = false;
            baud_index = 0;
            uart_set_baudrate(GNSS_UART_PORT, baud_rates[0]);
            uart_flush(GNSS_UART_PORT);
            line_len = 0;
            valid_in_window = 0;
            window_start = now_us;
        }
    }
}

/* ---------------- 初始化与读取入口 ---------------- */

esp_err_t gnss_init(void)
{
    if (s_started) return ESP_OK;

    s_nav_queue = xQueueCreate(1, sizeof(navigation_data_t));
    if (s_nav_queue == NULL) return ESP_ERR_NO_MEM;

    const uart_config_t config = {
        .baud_rate = baud_rates[0],
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t result = uart_param_config(GNSS_UART_PORT, &config);
    if (result != ESP_OK) {
        ESP_LOGE(TAG, "uart_param_config failed: %s", esp_err_to_name(result));
        return result;
    }
    /* TX 保持 43（控制台），RX 44 接 GNSS；不装 RTS/CTS。 */
    result = uart_set_pin(GNSS_UART_PORT, GNSS_UART_TX_GPIO, GNSS_UART_RX_GPIO,
                          UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (result != ESP_OK) {
        ESP_LOGE(TAG, "uart_set_pin failed: %s", esp_err_to_name(result));
        return result;
    }
    /* 不使用 UART 事件队列：event_queue 传 0，任务用阻塞读 + 超时做波特率扫描。
     * TX 留 256 缓冲：UART0 兼作控制台（43 脚），避免日志写出被阻塞。 */
    result = uart_driver_install(GNSS_UART_PORT, GNSS_RX_BUF_SIZE, 256, 0, NULL, 0);
    if (result != ESP_OK) {
        ESP_LOGE(TAG, "uart_driver_install failed: %s", esp_err_to_name(result));
        return result;
    }
    uart_flush(GNSS_UART_PORT);

    if (xTaskCreate(gnss_task, "gnss_nmea", GNSS_TASK_STACK, NULL, GNSS_TASK_PRIO, NULL) != pdPASS) {
        ESP_LOGE(TAG, "create gnss_nmea task failed");
        return ESP_ERR_NO_MEM;
    }

    s_started = true;
    ESP_LOGI(TAG, "UART%d NMEA ready: RX=GPIO%d, auto-baud scan %d...",
             (int)GNSS_UART_PORT, GNSS_UART_RX_GPIO, baud_rates[0]);
    return ESP_OK;
}

bool gnss_read_navigation(navigation_data_t *out)
{
    if (s_nav_queue == NULL || out == NULL) return false;
    return xQueuePeek(s_nav_queue, out, 0) == pdTRUE;
}

int64_t gnss_last_pub_us(void)
{
    return s_last_pub_us;
}

/* 【GNSS 端兜底判定】供 DR 层调用：帧龄 + fix_type 综合判定 GNSS 是否定位在线。 */
bool dr_is_gnss_fixed(void)
{
    navigation_data_t nav;
    if (!gnss_read_navigation(&nav)) return false;
    if (nav.fix_type == 0) return false;
    int64_t age_us = esp_timer_get_time() - s_last_pub_us;
    return age_us <= (int64_t)3000 * 1000LL;   /* 3 秒超时，同 ui.c */
}
