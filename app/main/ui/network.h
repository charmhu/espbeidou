#ifndef NETWORK_H
#define NETWORK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "rs485.h"

typedef enum { NETWORK_OFFLINE, NETWORK_SCANNING, NETWORK_CONNECTING, NETWORK_CONNECTED } network_state_t;
typedef enum { NETWORK_UDP, NETWORK_TCP } network_protocol_t;
typedef enum {
    NETWORK_OK, NETWORK_BUSY, NETWORK_BAD_AP, NETWORK_BAD_PASSWORD,
    NETWORK_BAD_IP, NETWORK_BAD_PORT, NETWORK_NO_FIELDS, NETWORK_NO_LINK,
    NETWORK_NO_DATA, NETWORK_PACKET_TOO_LARGE, NETWORK_SEND_FAILED
} network_result_t;

/* 字段位掩码同时用于网络配置与界面勾选框，顺序必须与 ui.c 字段名数组一致。
 * TIME=北京时间字符串（优先传感器 RTC，其次 SNTP 同步后的系统时间）；
 * LATLNG=经纬度合并输出为 JSON 数组 [纬度,经度]，不再分开发送。 */
typedef enum {
    FIELD_TIME, FIELD_SATELLITES, FIELD_FIXTYPE, FIELD_LATLNG,
    FIELD_ALTITUDE, FIELD_SPEED, FIELD_COURSE, FIELD_HEADING, FIELD_ROLL, FIELD_PITCH,
    FIELD_COUNT
} network_field_t;

typedef struct {
    const char *ssid;   /* 指向网络模块内部缓冲，下次扫描前一直有效 */
    const char *auth;   /* 认证方式文本：OPEN / WEP / WPA / WPA2 / WPA3 ... */
    int rssi;           /* 信号强度 dBm（真实扫描值，负数） */
    bool secured;       /* 是否加密（界面据此决定要不要密码） */
} network_ap_t;

typedef struct {
    network_protocol_t protocol;
    char ip[16];
    uint16_t port;
    uint16_t fields;
} network_config_t;

typedef struct {
    network_state_t state;
    size_t ap_count;
    int connected_ap;
    uint32_t packets;
    size_t last_size;
    network_config_t last_target;
    char last_packet[768];
    char ip[16];          /* 连上热点后由 DHCP 拿到的本机 IP，未连接时为空串 */
    char status_text[48]; /* 最近一次连接失败的原因，供界面提示用 */
} network_status_t;

/* 【实现说明】扫描/连接/断开都是真实的 Wi-Fi STA 操作（esp_wifi）。
 * 事件回调只置位，最终状态更新在 network_poll() 里做（LVGL 任务），
 * 因此所有接口都按“单任务串行访问”使用：界面定时器里调 poll，其余在点击回调里调。
 * 报文发送（network_send）为真实网络传输：UDP 使用 sendto，TCP 使用带 2s 超时的
 * 非阻塞 connect + send；socket 按目标地址复用，Wi-Fi 断开时自动关闭。
 */

/* 初始化 Wi-Fi STA（NVS / netif / 事件循环 / esp_wifi）。可重复调用，第二次直接返回。
 * 建议在 app_main 里、创建界面之前调用，避免第一次扫描时才初始化造成卡顿。 */
void network_init(void);
/* 请求真实扫描；返回 OK 只代表请求已下发，扫描结果由 network_poll() 更新。 */
network_result_t network_scan(uint32_t now);
/* 连接指定热点：检查 SSID/密码长度后调用 esp_wifi_connect()。 */
network_result_t network_connect(size_t ap_index, const char *password, uint32_t now);
/* 断开或取消当前连接。 */
void network_disconnect(void);
/* 非阻塞推进状态机（消费 Wi-Fi/IP 事件），由界面定时器每 100 ms 调一次。 */
void network_poll(uint32_t now);
/* 获取内部只读状态，不要跨任务持有或修改。 */
const network_status_t *network_status(void);
/* 获取热点索引对应的只读记录，无效索引返回 NULL。 */
const network_ap_t *network_ap(size_t index);
/* 校验并输出配置；fields 按 FIELD_* 枚举位置设置位掩码。 */
network_result_t network_configure(network_config_t *config, network_protocol_t protocol,
                                   const char *ip, const char *port, uint16_t fields);
/* 生成 JSON 报文并通过 UDP/TCP 真实发送到 config 指定的目标；
 * 成功后报文保存在 status.last_packet 供预览，无所选数据时返回 NO_DATA，
 * 目标不可达/连接被拒/发送超时返回 SEND_FAILED（详细原因见串口日志）。 */
network_result_t network_send(const network_config_t *config, const navigation_data_t *navigation,
                              const attitude_data_t *attitude);

#endif
