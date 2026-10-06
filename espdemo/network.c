#include "network.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static network_status_t status;
static uint32_t operation_started;
static const network_ap_t access_points[] = {
    {"SIM-Marina", -42, true}, {"SIM-Bridge", -61, true}, {"SIM-Guest", -73, false}
};

/* 【可选硬件移植】本文件当前仅模拟 Wi-Fi/发送，未使用任何真实 socket。
 * 只接 RS485 时无需修改；启用真实网络时需替换模拟状态机并补充异步错误处理。
 * 当前接口由 LVGL 任务串行调用；网络事件任务应通过队列同步，不能并发改缓存。
 */

/* 清空会话状态；真机版在适当启动阶段完成网络初始化，避免重复初始化驱动。 */
void network_init(void)
{
    memset(&status, 0, sizeof(status));
    status.connected_ap = -1;
}

/* 返回内部只读状态，供界面显示；真实后端需保证快照及生命周期安全。 */
const network_status_t *network_status(void) { return &status; }

/* 返回扫描结果中的热点，越界返回 NULL；当前数据来自固定模拟列表。 */
const network_ap_t *network_ap(size_t index)
{
    return index < status.ap_count ? &access_points[index] : NULL;
}

/* 【真实 Wi-Fi 时替换】发起扫描，now 是毫秒时基；当前只记录模拟开始时间。
 * 真机应异步请求扫描，完成事件到达后更新结果，不能阻塞界面等待。
 */
network_result_t network_scan(uint32_t now)
{
    if (status.state != NETWORK_OFFLINE) return NETWORK_BUSY;
    status.state = NETWORK_SCANNING;
    status.ap_count = 0;
    operation_started = now;
    return NETWORK_OK;
}

/* 【真实 Wi-Fi 时替换】当前仅检查热点和密码长度，不执行认证。
 * 真机需提交凭据并处理认证失败、超时和获得 IP 等事件，不能按延时宣布成功。
 */
network_result_t network_connect(size_t ap_index, const char *password, uint32_t now)
{
    if (status.state != NETWORK_OFFLINE) return NETWORK_BUSY;
    const network_ap_t *ap = network_ap(ap_index);
    if (ap == NULL) return NETWORK_BAD_AP;
    if (ap->secured && (password == NULL || strlen(password) < 8 || strlen(password) > 63)) return NETWORK_BAD_PASSWORD;
    status.connected_ap = (int)ap_index;
    status.state = NETWORK_CONNECTING;
    operation_started = now;
    return NETWORK_OK;
}

/* 【真实 Wi-Fi 时替换】取消连接/断开；真机还需释放连接与传输资源。 */
void network_disconnect(void)
{
    status.state = NETWORK_OFFLINE;
    status.connected_ap = -1;
}

/* 【真实 Wi-Fi 时替换】当前经过 600/800 ms 就模拟扫描/连接成功。
 * 真机应非阻塞地消费网络事件并同步状态，不能保留这种定时判成功的逻辑。
 */
void network_poll(uint32_t now)
{
    if (status.state == NETWORK_SCANNING && (uint32_t)(now - operation_started) >= 600) {
        status.ap_count = sizeof(access_points) / sizeof(access_points[0]);
        status.state = NETWORK_OFFLINE;
    }
    if (status.state == NETWORK_CONNECTING && (uint32_t)(now - operation_started) >= 800) {
        status.state = NETWORK_CONNECTED;
    }
}

/* 校验点分十进制 IPv4 格式与首段范围，不支持域名/IPv6，也不检测可达性。
 * 此处并未结合子网掩码排除定向广播地址；真实后端应按实际网络补充约束。
 */
static bool valid_ip(const char *ip)
{
    if (ip == NULL || strlen(ip) > 15) return false;
    const char *cursor = ip;
    unsigned int parts[4];
    for (size_t index = 0; index < 4; ++index) {
        unsigned int value = 0;
        size_t digits = 0;
        while (*cursor >= '0' && *cursor <= '9') {
            value = value * 10 + (unsigned int)(*cursor++ - '0');
            if (++digits > 3 || value > 255) return false;
        }
        if (digits == 0) return false;
        parts[index] = value;
        if (index < 3) { if (*cursor++ != '.') return false; }
        else if (*cursor != '\0') return false;
    }
    return parts[0] > 0 && parts[0] < 224;
}

/* 【通常可复用】校验目标、端口、字段位掩码和协议，成功才写入 config。
 * 本函数仅生成配置，不创建 socket；config 必须指向可写结构。
 */
network_result_t network_configure(network_config_t *config, network_protocol_t protocol,
                                   const char *ip, const char *port, uint16_t fields)
{
    if (!valid_ip(ip)) return NETWORK_BAD_IP;
    if (port == NULL || *port == '\0' || strlen(port) > 5) return NETWORK_BAD_PORT;
    for (const char *cursor = port; *cursor; ++cursor) {
        if (*cursor < '0' || *cursor > '9') return NETWORK_BAD_PORT;
    }
    const unsigned long number = strtoul(port, NULL, 10);
    if (number == 0 || number > 65535) return NETWORK_BAD_PORT;
    if (fields == 0 || (fields >> FIELD_COUNT) != 0) return NETWORK_NO_FIELDS;
    if (protocol != NETWORK_UDP && protocol != NETWORK_TCP) return NETWORK_BAD_PORT;
    *config = (network_config_t){.protocol = protocol, .port = (uint16_t)number, .fields = fields};
    snprintf(config->ip, sizeof(config->ip), "%s", ip);
    return NETWORK_OK;
}

/* 【真实发送时替换】校验所选数据并生成 JSON，当前只保存报文、增加模拟计数。
 * navigation/attitude 可为 NULL，但被选中的字段必须有对应有效数据；
 * 输入应来自已校验的 UI 缓存，本函数不完整复查传感器的数值范围或数据年龄。
 * UDP 生成一个文档，TCP 末尾加换行；NETWORK_OK 当前不代表实际送达。
 * 真机应通过发送任务处理 UDP 错误、TCP 分段写入/断线重连和完成状态，
 * 同步调整 simulated_transport 标识、界面提示及异步结果接口，不能只删模拟字样。
 */
network_result_t network_send(const network_config_t *config, const navigation_data_t *navigation,
                              const attitude_data_t *attitude)
{
    if (status.state != NETWORK_CONNECTED) return NETWORK_NO_LINK;
    network_config_t checked;
    char port[6];
    snprintf(port, sizeof(port), "%u", (unsigned int)config->port);
    network_result_t result = network_configure(&checked, config->protocol, config->ip, port, config->fields);
    if (result != NETWORK_OK) return result;
    const char *keys[FIELD_COUNT] = {"satellites", "accuracy_m", "latitude_deg", "longitude_deg",
                                   "altitude_m", "speed_knots", "course_deg", "heading_deg", "roll_deg", "pitch_deg"};
    double values[FIELD_COUNT] = {0};
    if ((config->fields & 0xFFu) != 0 && navigation == NULL) return NETWORK_NO_DATA;
    if ((config->fields & 0x300u) != 0 && attitude == NULL) return NETWORK_NO_DATA;
    if (navigation != NULL) {
        values[FIELD_SATELLITES] = navigation->satellites;
        values[FIELD_ACCURACY] = navigation->accuracy_m;
        values[FIELD_LATITUDE] = navigation->latitude_deg;
        values[FIELD_LONGITUDE] = navigation->longitude_deg;
        values[FIELD_ALTITUDE] = navigation->altitude_m;
        values[FIELD_SPEED] = navigation->speed_knots;
        values[FIELD_COURSE] = navigation->course_deg;
        values[FIELD_HEADING] = navigation->heading_deg;
    }
    if (attitude != NULL) {
        values[FIELD_ROLL] = attitude->roll_deg;
        values[FIELD_PITCH] = attitude->pitch_deg;
    }
    char packet[sizeof(status.last_packet)];
    size_t used = (size_t)snprintf(packet, sizeof(packet), "{\"simulated_transport\":true");
    for (size_t index = 0; index < FIELD_COUNT; ++index) {
        if ((config->fields & (1u << index)) == 0) continue;
        if (!isfinite(values[index])) return NETWORK_NO_DATA;
        const int precision = index == FIELD_SATELLITES ? 0 :
                              (index == FIELD_LATITUDE || index == FIELD_LONGITUDE) ? 6 : 2;
        int count = snprintf(packet + used, sizeof(packet) - used, ",\"%s\":%.*f", keys[index], precision, values[index]);
        if (count < 0 || (size_t)count >= sizeof(packet) - used) return NETWORK_PACKET_TOO_LARGE;
        used += (size_t)count;
    }
    int count = snprintf(packet + used, sizeof(packet) - used, "%s", config->protocol == NETWORK_TCP ? "}\n" : "}");
    if (count < 0 || (size_t)count >= sizeof(packet) - used) return NETWORK_PACKET_TOO_LARGE;
    used += (size_t)count;
    memcpy(status.last_packet, packet, used + 1);
    status.last_size = used;
    status.last_target = checked;
    ++status.packets;
    return NETWORK_OK;
}

/* 【桌面测试】验证模拟后端状态与 JSON；会重置全局网络状态，勿在业务中调用。 */
bool network_self_test(void)
{
    network_init();
    network_config_t config;
    attitude_data_t sample = {.roll_deg = -8.5f, .pitch_deg = 3.25f};
    if (network_configure(&config, NETWORK_UDP, "192.168.1.10", "9000", 1u << FIELD_ROLL) != NETWORK_OK ||
        network_send(&config, NULL, &sample) != NETWORK_NO_LINK ||
        network_configure(&config, NETWORK_UDP, "256.1.1.1", "9000", 1) != NETWORK_BAD_IP ||
        network_configure(&config, NETWORK_UDP, "1.2.3.4garbage", "9000", 1) != NETWORK_BAD_IP ||
        network_configure(&config, NETWORK_UDP, "1.2.3.4", "0", 1) != NETWORK_BAD_PORT ||
        network_configure(&config, NETWORK_UDP, "1.2.3.4", "65536", 1) != NETWORK_BAD_PORT ||
        network_configure(&config, NETWORK_UDP, "1.2.3.4", "12x", 1) != NETWORK_BAD_PORT ||
        network_configure(&config, NETWORK_UDP, "1.2.3.4", "9000", 0) != NETWORK_NO_FIELDS) return false;
    if (network_scan(UINT32_MAX - 299) != NETWORK_OK || network_scan(0) != NETWORK_BUSY) return false;
    network_poll(300);
    if (status.ap_count != 3 || network_connect(10, "", 300) != NETWORK_BAD_AP ||
        network_connect(0, "short", 300) != NETWORK_BAD_PASSWORD ||
        network_connect(2, "", 300) != NETWORK_OK) return false;
    network_poll(1099);
    if (status.state != NETWORK_CONNECTING) return false;
    network_poll(1100);
    if (status.state != NETWORK_CONNECTED || network_send(&config, NULL, NULL) != NETWORK_NO_DATA ||
        network_send(&config, NULL, &sample) != NETWORK_OK || status.packets != 1 ||
        strstr(status.last_packet, "\"roll_deg\":-8.50") == NULL ||
        strstr(status.last_packet, "pitch_deg") != NULL || strchr(status.last_packet, '\n') != NULL) return false;
    config.protocol = NETWORK_TCP;
    config.fields |= 1u << FIELD_PITCH;
    if (network_send(&config, NULL, &sample) != NETWORK_OK ||
        status.last_packet[status.last_size - 1] != '\n' || status.last_target.protocol != NETWORK_TCP) return false;
    network_disconnect();
    if (network_send(&config, NULL, &sample) != NETWORK_NO_LINK) return false;
    network_init();
    return true;
}