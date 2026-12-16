#include "network.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_netif_sntp.h"
#include "esp_sntp.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#include <time.h>

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <lwip/sockets.h>

#define MAX_AP_COUNT 16          /* 最多显示/缓存多少个热点 */

static const char *TAG = "network";

static network_status_t status;
static network_ap_t access_points[MAX_AP_COUNT];
static char access_point_names[MAX_AP_COUNT][33];
static bool wifi_ready;
static esp_netif_t *station_netif;

/* Wi-Fi/IP 事件回调运行在系统事件任务里，这里只置位、不碰 LVGL，
 * 真正的状态更新放到 network_poll()（LVGL 任务）中做，避免两个任务同时改状态。 */
static volatile bool event_scan_done;
static volatile bool event_got_ip;
static volatile bool event_disconnected;
static volatile int  event_disconnect_reason;
static volatile bool user_requested_disconnect;
static char event_ip[16];

/* ---- 真实 UDP/TCP 传输 ----
 * socket 只在 LVGL 任务（点击回调 / poll_network 定时器）中访问，无需加锁。
 * 按“协议+IP+端口”复用：目标没变就沿用，发送失败或 Wi-Fi 断开时关闭，下包重建。 */
static int transport_sock = -1;
static network_protocol_t transport_proto = (network_protocol_t)-1;
static char transport_ip[16] = "";
static uint16_t transport_port;

static void transport_close(void)
{
    if (transport_sock >= 0) {
        close(transport_sock);
        transport_sock = -1;
    }
    transport_proto = (network_protocol_t)-1;
    transport_ip[0] = '\0';
    transport_port = 0;
}

/* 按目标创建（或复用）socket；TCP 用非阻塞 connect + select 限时 2s，避免卡死界面。 */
static network_result_t transport_ensure(const network_config_t *cfg)
{
    if (transport_sock >= 0 && transport_proto == cfg->protocol &&
        transport_port == cfg->port && strcmp(transport_ip, cfg->ip) == 0) {
        return NETWORK_OK;
    }
    transport_close();

    struct sockaddr_in dest;
    memset(&dest, 0, sizeof(dest));
    dest.sin_family = AF_INET;
    dest.sin_port = htons(cfg->port);
    if (inet_aton(cfg->ip, &dest.sin_addr) == 0) {
        return NETWORK_BAD_IP;
    }

    const int type = cfg->protocol == NETWORK_TCP ? SOCK_STREAM : SOCK_DGRAM;
    int sock = socket(AF_INET, type, 0);
    if (sock < 0) {
        ESP_LOGW(TAG, "socket() 失败 errno=%d", errno);
        return NETWORK_SEND_FAILED;
    }

    /* UDP sendto 最多阻塞 0.5s（ARP 解析/缓冲紧张时的兜底） */
    struct timeval udp_timeout = {.tv_sec = 0, .tv_usec = 500 * 1000};
    setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &udp_timeout, sizeof(udp_timeout));

    if (cfg->protocol == NETWORK_TCP) {
        const int flags_save = fcntl(sock, F_GETFL, 0);
        if (fcntl(sock, F_SETFL, flags_save | O_NONBLOCK) != 0) {
            close(sock);
            return NETWORK_SEND_FAILED;
        }
        int rc = connect(sock, (struct sockaddr *)&dest, sizeof(dest));
        if (rc != 0 && errno != EINPROGRESS) {
            ESP_LOGW(TAG, "TCP connect 立即失败 errno=%d (%s:%u)", errno, cfg->ip, (unsigned)cfg->port);
            close(sock);
            return NETWORK_SEND_FAILED;
        }
        if (rc != 0) {
            fd_set write_set;
            fd_set except_set;
            FD_ZERO(&write_set);
            FD_ZERO(&except_set);
            FD_SET(sock, &write_set);
            FD_SET(sock, &except_set);
            struct timeval connect_timeout = {.tv_sec = 2, .tv_usec = 0};
            rc = select(sock + 1, NULL, &write_set, &except_set, &connect_timeout);
            int socket_error = 0;
            socklen_t opt_len = sizeof(socket_error);
            if (rc <= 0 ||
                getsockopt(sock, SOL_SOCKET, SO_ERROR, &socket_error, &opt_len) != 0 ||
                socket_error != 0) {
                ESP_LOGW(TAG, "TCP connect 失败 rc=%d so_error=%d (%s:%u)",
                         rc, socket_error, cfg->ip, (unsigned)cfg->port);
                close(sock);
                return NETWORK_SEND_FAILED;
            }
        }
        /* 连接已建立：恢复阻塞模式，但 send 限时 1s */
        fcntl(sock, F_SETFL, flags_save);
        struct timeval tcp_timeout = {.tv_sec = 1, .tv_usec = 0};
        setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &tcp_timeout, sizeof(tcp_timeout));
    }

    transport_sock = sock;
    transport_proto = cfg->protocol;
    transport_port = cfg->port;
    snprintf(transport_ip, sizeof(transport_ip), "%s", cfg->ip);
    ESP_LOGI(TAG, "%s 通道就绪 -> %s:%u",
             cfg->protocol == NETWORK_TCP ? "TCP" : "UDP", cfg->ip, (unsigned)cfg->port);
    return NETWORK_OK;
}

/* 把完整报文送出；任何错误都关闭通道（下包自动重建）并返回 SEND_FAILED。 */
static network_result_t transport_write(const network_config_t *cfg, const char *packet, size_t length)
{
    network_result_t ensured = transport_ensure(cfg);
    if (ensured != NETWORK_OK) {
        return ensured;
    }

    if (cfg->protocol == NETWORK_UDP) {
        struct sockaddr_in dest;
        memset(&dest, 0, sizeof(dest));
        dest.sin_family = AF_INET;
        dest.sin_port = htons(cfg->port);
        inet_aton(cfg->ip, &dest.sin_addr);
        const int sent = sendto(transport_sock, packet, length, 0,
                                (struct sockaddr *)&dest, sizeof(dest));
        if (sent != (int)length) {
            ESP_LOGW(TAG, "UDP sendto 失败 sent=%d/%u errno=%d (%s:%u)",
                     sent, (unsigned)length, errno, cfg->ip, (unsigned)cfg->port);
            transport_close();
            return NETWORK_SEND_FAILED;
        }
        return NETWORK_OK;
    }

    size_t offset = 0;
    while (offset < length) {
        const int sent = send(transport_sock, packet + offset, length - offset, 0);
        if (sent <= 0) {
            ESP_LOGW(TAG, "TCP send 失败 sent=%d errno=%d (%s:%u)",
                     sent, errno, cfg->ip, (unsigned)cfg->port);
            transport_close();
            return NETWORK_SEND_FAILED;
        }
        offset += (size_t)sent;
    }
    return NETWORK_OK;
}

static const char *auth_text(wifi_auth_mode_t mode)
{
    switch (mode) {
        case WIFI_AUTH_OPEN:            return "OPEN";
        case WIFI_AUTH_WEP:             return "WEP";
        case WIFI_AUTH_WPA_PSK:         return "WPA";
        case WIFI_AUTH_WPA2_PSK:        return "WPA2";
        case WIFI_AUTH_WPA_WPA2_PSK:    return "WPA/WPA2";
        case WIFI_AUTH_WPA3_PSK:        return "WPA3";
        case WIFI_AUTH_WPA2_WPA3_PSK:   return "WPA2/WPA3";
        case WIFI_AUTH_WPA3_ENT_192:    return "WPA3-ENT";
        default:                        return "SECURED";
    }
}

/* 把断开原因翻译成界面能直接显示的中文（只用字库里已有的字） */
static void describe_disconnect(int reason)
{
    switch (reason) {
        case WIFI_REASON_NO_AP_FOUND:
            snprintf(status.status_text, sizeof(status.status_text), "连接失败: 热点无效");
            break;
        case WIFI_REASON_AUTH_FAIL:
        case WIFI_REASON_AUTH_EXPIRE:
        case WIFI_REASON_NOT_AUTHED:
        case WIFI_REASON_HANDSHAKE_TIMEOUT:
        case WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT:
            snprintf(status.status_text, sizeof(status.status_text), "连接失败: 密码无效");
            break;
        case WIFI_REASON_ASSOC_FAIL:
        case WIFI_REASON_CONNECTION_FAIL:
            snprintf(status.status_text, sizeof(status.status_text), "连接失败: 超时");
            break;
        default:
            snprintf(status.status_text, sizeof(status.status_text), "连接失败");
            break;
    }
}

/* ---- SNTP 网络授时 ----
 * 联网成功后启动一次 SNTP（阿里云 + 国家授时中心镜像），把终端系统时间同步为
 * 北京时间；参数页「时间校准」再把该时间写入姿态传感器内部时钟。
 * SNTP 服务在 lwIP 内常驻，断线重连后会自动重新同步，无需重复初始化。 */
static bool sntp_started;

static void network_start_sntp(void)
{
    if (sntp_started) {
        return;
    }
    /* 北京时区固定 UTC+8（POSIX 规则中时区西为正，故写 CST-8） */
    setenv("TZ", "CST-8", 1);
    tzset();

    /* CONFIG_LWIP_SNTP_MAX_SERVERS=1，只用阿里云 NTP（国内稳定，同步失败 lwIP 会自动重试）；
       如需备用服务器，可在 menuconfig 增大 SNTP 服务器数后改用 _MULTIPLE 配置。 */
    esp_sntp_config_t sntp_config = ESP_NETIF_SNTP_DEFAULT_CONFIG("ntp.aliyun.com");
    sntp_config.start = true;                  /* 初始化后立即启动 */
    esp_netif_sntp_init(&sntp_config);
    sntp_started = true;
    ESP_LOGI(TAG, "SNTP started (ntp.aliyun.com), TZ=CST-8");
}

static void network_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    if (base == WIFI_EVENT) {
        if (id == WIFI_EVENT_SCAN_DONE) {
            event_scan_done = true;
        } else if (id == WIFI_EVENT_STA_DISCONNECTED) {
            const wifi_event_sta_disconnected_t *info = (const wifi_event_sta_disconnected_t *)data;
            event_disconnect_reason = info->reason;
            event_disconnected = true;
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *info = (const ip_event_got_ip_t *)data;
        snprintf(event_ip, sizeof(event_ip), IPSTR, IP2STR(&info->ip_info.ip));
        event_got_ip = true;
        network_start_sntp();   /* 拿到 IP 即可访问 NTP 服务器 */
    }
}

void network_init(void)
{
    if (wifi_ready) {
        return;
    }

    memset(&status, 0, sizeof(status));
    status.connected_ap = -1;
    for (size_t index = 0; index < MAX_AP_COUNT; ++index) {
        access_points[index].ssid = access_point_names[index];
        access_points[index].auth = "OPEN";
    }

    /* Wi-Fi 驱动需要 NVS 保存 PHY 校准数据 */
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "nvs 需要擦除后重新初始化");
        nvs_flash_erase();
        err = nvs_flash_init();
    }
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "nvs_flash_init: %s", esp_err_to_name(err));
        return;
    }

    err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "esp_netif_init: %s", esp_err_to_name(err));
        return;
    }
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "esp_event_loop_create_default: %s", esp_err_to_name(err));
        return;
    }
    if (station_netif == NULL) {
        station_netif = esp_netif_create_default_wifi_sta();
        if (station_netif == NULL) {
            ESP_LOGE(TAG, "创建 STA netif 失败");
            return;
        }
    }

    const wifi_init_config_t init_config = WIFI_INIT_CONFIG_DEFAULT();
    err = esp_wifi_init(&init_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_init: %s", esp_err_to_name(err));
        return;
    }
    esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, network_event_handler, NULL, NULL);
    esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, network_event_handler, NULL, NULL);
    if (esp_wifi_set_mode(WIFI_MODE_STA) != ESP_OK ||
        esp_wifi_set_storage(WIFI_STORAGE_RAM) != ESP_OK ||
        esp_wifi_start() != ESP_OK) {
        ESP_LOGE(TAG, "Wi-Fi 启动失败");
        return;
    }
    esp_wifi_set_ps(WIFI_PS_NONE);   /* HMI 场景不用省电模式，避免响应变慢 */

    wifi_ready = true;
    ESP_LOGI(TAG, "Wi-Fi STA ready, 内部可用内存 %u 字节",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
}

const network_status_t *network_status(void) { return &status; }

const network_ap_t *network_ap(size_t index)
{
    return index < status.ap_count ? &access_points[index] : NULL;
}

network_result_t network_scan(uint32_t now)
{
    (void)now;
    if (!wifi_ready || status.state != NETWORK_OFFLINE) {
        return NETWORK_BUSY;
    }
    const wifi_scan_config_t scan_config = { 0 };
    if (esp_wifi_scan_start(&scan_config, false) != ESP_OK) {
        ESP_LOGW(TAG, "esp_wifi_scan_start 失败");
        return NETWORK_BUSY;
    }
    status.state = NETWORK_SCANNING;
    status.status_text[0] = '\0';
    return NETWORK_OK;
}

network_result_t network_connect(size_t ap_index, const char *password, uint32_t now)
{
    (void)now;
    if (!wifi_ready || status.state != NETWORK_OFFLINE) {
        return NETWORK_BUSY;
    }
    const network_ap_t *ap = network_ap(ap_index);
    if (ap == NULL) {
        return NETWORK_BAD_AP;
    }
    if (ap->secured && (password == NULL || strlen(password) < 8 || strlen(password) > 63)) {
        return NETWORK_BAD_PASSWORD;
    }

    wifi_config_t config = { 0 };
    snprintf((char *)config.sta.ssid, sizeof(config.sta.ssid), "%s", ap->ssid);
    if (password != NULL) {
        snprintf((char *)config.sta.password, sizeof(config.sta.password), "%s", password);
    }
    config.sta.threshold.authmode = ap->secured ? WIFI_AUTH_WPA_PSK : WIFI_AUTH_OPEN;
    config.sta.pmf_cfg.capable = true;
    config.sta.pmf_cfg.required = false;

    esp_err_t err = esp_wifi_set_config(WIFI_IF_STA, &config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_set_config: %s", esp_err_to_name(err));
        return NETWORK_BAD_AP;
    }
    err = esp_wifi_connect();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_connect: %s", esp_err_to_name(err));
        return NETWORK_BUSY;
    }

    user_requested_disconnect = false;
    status.connected_ap = (int)ap_index;
    status.state = NETWORK_CONNECTING;
    status.ip[0] = '\0';
    status.status_text[0] = '\0';
    ESP_LOGI(TAG, "正在连接 %s ...", ap->ssid);
    return NETWORK_OK;
}

void network_disconnect(void)
{
    if (!wifi_ready) {
        return;
    }
    user_requested_disconnect = true;
    esp_wifi_disconnect();
    transport_close();
    status.state = NETWORK_OFFLINE;
    status.connected_ap = -1;
    status.ip[0] = '\0';
    status.status_text[0] = '\0';
}

/* 读取真实扫描结果，按信号从强到弱排序，隐藏热点（空 SSID）不显示 */
static void apply_scan_result(void)
{
    uint16_t count = 0;
    if (esp_wifi_scan_get_ap_num(&count) != ESP_OK) {
        count = 0;
    }
    if (count > MAX_AP_COUNT) {
        count = MAX_AP_COUNT;
    }

    status.ap_count = 0;
    if (count > 0) {
        wifi_ap_record_t *records = calloc(count, sizeof(wifi_ap_record_t));
        if (records != NULL) {
            uint16_t found = count;
            if (esp_wifi_scan_get_ap_records(&found, records) == ESP_OK) {
                for (uint16_t index = 0; index < found && status.ap_count < MAX_AP_COUNT; ++index) {
                    if (records[index].ssid[0] == '\0') {
                        continue;
                    }
                    network_ap_t *ap = &access_points[status.ap_count];
                    snprintf(access_point_names[status.ap_count], sizeof(access_point_names[0]),
                             "%s", (const char *)records[index].ssid);
                    ap->ssid = access_point_names[status.ap_count];
                    ap->auth = auth_text(records[index].authmode);
                    ap->rssi = records[index].rssi;
                    ap->secured = records[index].authmode != WIFI_AUTH_OPEN;
                    ++status.ap_count;
                }
            }
            free(records);
        }
    }

    /* 按 RSSI 从强到弱排一下，界面上热点列表更符合直觉 */
    for (size_t index = 0; index < status.ap_count; ++index) {
        for (size_t other = index + 1; other < status.ap_count; ++other) {
            if (access_points[other].rssi > access_points[index].rssi) {
                network_ap_t swap_ap = access_points[index];
                access_points[index] = access_points[other];
                access_points[other] = swap_ap;
            }
        }
    }

    status.state = NETWORK_OFFLINE;
    ESP_LOGI(TAG, "扫描完成，共 %u 个热点", (unsigned)status.ap_count);
}

void network_poll(uint32_t now)
{
    (void)now;
    if (!wifi_ready) {
        return;
    }

    if (event_scan_done) {
        event_scan_done = false;
        apply_scan_result();
    }

    if (event_got_ip) {
        event_got_ip = false;
        snprintf(status.ip, sizeof(status.ip), "%s", event_ip);
        status.state = NETWORK_CONNECTED;
        status.status_text[0] = '\0';
        ESP_LOGI(TAG, "已连接，本机 IP %s", status.ip);
    }

    if (event_disconnected) {
        event_disconnected = false;
        const bool by_user = user_requested_disconnect;
        user_requested_disconnect = false;
        transport_close();   /* 链路掉了，socket 必须作废，重连后重建 */
        status.state = NETWORK_OFFLINE;
        status.connected_ap = -1;
        status.ip[0] = '\0';
        if (by_user) {
            status.status_text[0] = '\0';
        } else {
            describe_disconnect(event_disconnect_reason);
            ESP_LOGW(TAG, "连接断开，reason=%d", event_disconnect_reason);
        }
    }
}

network_result_t network_configure(network_config_t *config, network_protocol_t protocol,
                                   const char *ip, const char *port, uint16_t fields)
{
    if (config == NULL) {
        return NETWORK_BAD_IP;
    }
    /* 只接受点分十进制单播 IPv4，不做域名解析 */
    if (ip == NULL || strlen(ip) > 15) return NETWORK_BAD_IP;
    const char *cursor = ip;
    unsigned int parts[4];
    for (size_t index = 0; index < 4; ++index) {
        unsigned int value = 0;
        size_t digits = 0;
        while (*cursor >= '0' && *cursor <= '9') {
            value = value * 10 + (unsigned int)(*cursor++ - '0');
            if (++digits > 3 || value > 255) return NETWORK_BAD_IP;
        }
        if (digits == 0) return NETWORK_BAD_IP;
        parts[index] = value;
        if (index < 3) { if (*cursor++ != '.') return NETWORK_BAD_IP; }
        else if (*cursor != '\0') return NETWORK_BAD_IP;
    }
    if (parts[0] == 0 || parts[0] >= 224) return NETWORK_BAD_IP;

    if (port == NULL || *port == '\0' || strlen(port) > 5) return NETWORK_BAD_PORT;
    for (const char *scan = port; *scan; ++scan) {
        if (*scan < '0' || *scan > '9') return NETWORK_BAD_PORT;
    }
    const unsigned long number = strtoul(port, NULL, 10);
    if (number == 0 || number > 65535) return NETWORK_BAD_PORT;
    if (fields == 0 || (fields >> FIELD_COUNT) != 0) return NETWORK_NO_FIELDS;
    if (protocol != NETWORK_UDP && protocol != NETWORK_TCP) return NETWORK_BAD_PORT;

    *config = (network_config_t){.protocol = protocol, .port = (uint16_t)number, .fields = fields};
    snprintf(config->ip, sizeof(config->ip), "%s", ip);
    return NETWORK_OK;
}

network_result_t network_send(const network_config_t *config, const navigation_data_t *navigation,
                              const attitude_data_t *attitude)
{
    if (status.state != NETWORK_CONNECTED) {
        return NETWORK_NO_LINK;
    }
    if (config == NULL) {
        return NETWORK_BAD_IP;
    }

    network_config_t checked;
    char port[6];
    snprintf(port, sizeof(port), "%u", (unsigned int)config->port);
    network_result_t result = network_configure(&checked, config->protocol, config->ip, port, config->fields);
    if (result != NETWORK_OK) {
        return result;
    }

    /* 标量字段的 JSON 键名；TIME / LATLNG 为特殊拼写字段，不走该数组。 */
    static const char *keys[FIELD_COUNT] = {
        NULL, "satellites", "fix_type", NULL,
        "altitude_m", "speed_knots", "course_deg", "heading_deg", "roll_deg", "pitch_deg"
    };
    double values[FIELD_COUNT] = {0};
    /* bit1..7 为定位/航行字段（含 LATLNG 的 bit3），bit8/9 为姿态字段；TIME(bit0) 不依赖导航数据 */
    if ((config->fields & 0xFEu) != 0 && navigation == NULL) return NETWORK_NO_DATA;
    if ((config->fields & 0x300u) != 0 && attitude == NULL) return NETWORK_NO_DATA;
    if (navigation != NULL) {
        values[FIELD_SATELLITES] = navigation->satellites;
        values[FIELD_FIXTYPE] = (double)navigation->fix_type;   /* NMEA 质量码，整数输出 */
        values[FIELD_LATLNG] = 0.0;   /* 占位：经纬度在拼帧时直接取 navigation 原始值 */
        values[FIELD_ALTITUDE] = navigation->altitude_m;
        values[FIELD_SPEED] = navigation->speed_knots;
        values[FIELD_COURSE] = navigation->course_deg;
        values[FIELD_HEADING] = navigation->heading_deg;
    }
    if (attitude != NULL) {
        values[FIELD_ROLL] = attitude->roll_deg;
        values[FIELD_PITCH] = attitude->pitch_deg;
    }

    /* 时间字段：优先传感器 RTC，其次 SNTP 同步后的终端系统时间；两者都无效时不发送该字段 */
    char time_text[32];
    bool have_time = false;
    if ((config->fields & (1u << FIELD_TIME)) != 0) {
        rs485_time_t dev_time;
        if (rs485_read_time(&dev_time)) {
            snprintf(time_text, sizeof(time_text), "%04u-%02u-%02u %02u:%02u:%02u",
                     (unsigned)dev_time.year, (unsigned)dev_time.month, (unsigned)dev_time.day,
                     (unsigned)dev_time.hour, (unsigned)dev_time.minute, (unsigned)dev_time.second);
            have_time = true;
        } else {
            time_t now;
            time(&now);
            struct tm tm_local;
            localtime_r(&now, &tm_local);
            if (tm_local.tm_year + 1900 >= 2024) {
                snprintf(time_text, sizeof(time_text), "%04u-%02u-%02u %02u:%02u:%02u",
                         (unsigned)(tm_local.tm_year + 1900), (unsigned)(tm_local.tm_mon + 1),
                         (unsigned)tm_local.tm_mday, (unsigned)tm_local.tm_hour,
                         (unsigned)tm_local.tm_min, (unsigned)tm_local.tm_sec);
                have_time = true;
            }
        }
    }

    char packet[sizeof(status.last_packet)];
    size_t used = (size_t)snprintf(packet, sizeof(packet), "{");
    bool first_field = true;
    for (size_t index = 0; index < FIELD_COUNT; ++index) {
        if ((config->fields & (1u << index)) == 0) continue;
        int count;
        if (index == FIELD_TIME) {
            if (!have_time) continue;   /* 未授时时跳过，报文照常发送其余字段 */
            count = snprintf(packet + used, sizeof(packet) - used,
                             "%s\"time\":\"%s\"", first_field ? "" : ",", time_text);
        } else if (index == FIELD_LATLNG) {
            if (!isfinite(navigation->latitude_deg) || !isfinite(navigation->longitude_deg)) {
                return NETWORK_NO_DATA;
            }
            count = snprintf(packet + used, sizeof(packet) - used,
                             "%s\"latlng\":[%.6f,%.6f]", first_field ? "" : ",",
                             navigation->latitude_deg, navigation->longitude_deg);
        } else {
            if (!isfinite(values[index])) return NETWORK_NO_DATA;
            const int precision = (index == FIELD_SATELLITES || index == FIELD_FIXTYPE) ? 0 : 2;
            count = snprintf(packet + used, sizeof(packet) - used,
                             "%s\"%s\":%.*f", first_field ? "" : ",",
                             keys[index], precision, values[index]);
        }
        if (count < 0 || (size_t)count >= sizeof(packet) - used) return NETWORK_PACKET_TOO_LARGE;
        used += (size_t)count;
        first_field = false;
    }
    /* 航位推算标识：GNSS 丢星、坐标为陀螺推算时附加 "dr":1，提醒后台勿当真实定位 */
    if (navigation != NULL && navigation->dr_active) {
        int dr_n = snprintf(packet + used, sizeof(packet) - used, "%s\"dr\":1",
                            first_field ? "" : ",");
        if (dr_n < 0 || (size_t)dr_n >= sizeof(packet) - used) return NETWORK_PACKET_TOO_LARGE;
        used += (size_t)dr_n;
    }
    const int count = snprintf(packet + used, sizeof(packet) - used, "%s",
                               config->protocol == NETWORK_TCP ? "}\n" : "}");
    if (count < 0 || (size_t)count >= sizeof(packet) - used) return NETWORK_PACKET_TOO_LARGE;
    used += (size_t)count;

    /* 真实发送：UDP 单包 sendto；TCP 复用长连接 send。失败不计数、不留报文。 */
    network_result_t sent_result = transport_write(&checked, packet, used);
    if (sent_result != NETWORK_OK) {
        return sent_result;
    }

    memcpy(status.last_packet, packet, used + 1);
    status.last_size = used;
    status.last_target = checked;
    ++status.packets;
    return NETWORK_OK;
}
