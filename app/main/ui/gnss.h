#ifndef GNSS_H
#define GNSS_H

#include <stdbool.h>
#include "esp_err.h"
#include "rs485.h"   /* 复用 navigation_data_t：GNSS 与 Modbus 姿态仪共用导航数据契约 */

/* 【硬件接线】微雪 ESP32-S3-Touch-LCD-7 的 6 针 UART 端子（DIP 开关拨到排针侧）：
 *   GNSS TX  -> 端子 RXD（GPIO44，UART0 RX）
 *   GNSS GND -> GND
 *   GNSS VCC -> 3V3（模块若支持 5V 也可接 5V）
 *   GNSS RX  不接（模块单向发送 NMEA）
 * 刷机与监控走原生 USB（USB Serial/JTAG），不占用 GPIO43/44，故无冲突。
 *
 * 【波特率】上电按 115200/9600/38400/57600/4800 顺序扫描，
 * 1.5s 内收到 2 条校验正确的语句即锁定；锁定后 8s 无有效语句重新扫描。
 *
 * 【解析语句】GB/GP/GL/GA/GN Talker 的 GGA/VTG/RMC/HPR/THS。
 * 高程取 GGA 字段10 海拔高（MSL，米）；横摇/纵摇仍以 RS485 姿态仪为准。 */
esp_err_t gnss_init(void);

/* 非阻塞读取最新一帧融合后的导航数据；尚未收到首条 GGA 前返回 false。
 * 与 rs485_read_navigation 同语义：底层长度为 1 的覆盖队列 + peek。 */
bool gnss_read_navigation(navigation_data_t *out);

/* 最后一次发布导航帧的 esp_timer 时间戳（微秒）；从未发布返回 0。 */
int64_t gnss_last_pub_us(void);

/* GNSS 当前是否定位在线（帧龄<=3s 且 fix_type!=0）；供 DR 融合层判定丢星。 */
bool dr_is_gnss_fixed(void);

#endif
