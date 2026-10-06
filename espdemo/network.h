#ifndef NETWORK_H
#define NETWORK_H

#include <stddef.h>
#include "rs485.h"

typedef enum { NETWORK_OFFLINE, NETWORK_SCANNING, NETWORK_CONNECTING, NETWORK_CONNECTED } network_state_t;
typedef enum { NETWORK_UDP, NETWORK_TCP } network_protocol_t;
typedef enum {
    NETWORK_OK, NETWORK_BUSY, NETWORK_BAD_AP, NETWORK_BAD_PASSWORD,
    NETWORK_BAD_IP, NETWORK_BAD_PORT, NETWORK_NO_FIELDS, NETWORK_NO_LINK,
    NETWORK_NO_DATA, NETWORK_PACKET_TOO_LARGE
} network_result_t;

typedef enum {
    FIELD_SATELLITES, FIELD_ACCURACY, FIELD_LATITUDE, FIELD_LONGITUDE,
    FIELD_ALTITUDE, FIELD_SPEED, FIELD_COURSE, FIELD_HEADING, FIELD_ROLL, FIELD_PITCH,
    FIELD_COUNT
} network_field_t;

typedef struct {
    const char *ssid;
    int rssi;
    bool secured;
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
} network_status_t;

/* 【适配层边界】目前仅为桌面仿真；硬件 RS485 接入不依赖真实 Wi-Fi。
 * 全部接口目前按单任务串行访问设计，now 为单调递增的毫秒计数（允许回绕）。
 * 真实后端需异步完成扫描、连接及发送，详见 network.c 各函数移植注释。
 */

/* 初始化会话状态，不初始化真实 Wi-Fi。 */
void network_init(void);
/* 请求扫描；当前请求成功不等于扫描完成。 */
network_result_t network_scan(uint32_t now);
/* 请求连接指定热点；当前只检查模拟密码长度，不认证。 */
network_result_t network_connect(size_t ap_index, const char *password, uint32_t now);
/* 断开或取消当前模拟连接。 */
void network_disconnect(void);
/* 非阻塞推进模拟状态机，由界面定时器调用。 */
void network_poll(uint32_t now);
/* 获取内部只读状态，不要跨任务持有或修改。 */
const network_status_t *network_status(void);
/* 获取热点索引对应的只读记录，无效索引返回 NULL。 */
const network_ap_t *network_ap(size_t index);
/* 校验并输出配置；fields 按 FIELD_* 枚举位置设置位掩码。 */
network_result_t network_configure(network_config_t *config, network_protocol_t protocol,
                                   const char *ip, const char *port, uint16_t fields);
/* 生成并保存模拟 JSON，不发送网络流量；无所选数据时返回 NETWORK_NO_DATA。 */
network_result_t network_send(const network_config_t *config, const navigation_data_t *navigation,
                              const attitude_data_t *attitude);
/* 桌面自测，会重置状态，不供真实业务流程调用。 */
bool network_self_test(void);

#endif