#ifndef RS485_H
#define RS485_H

#include <stdbool.h>
#include <stdint.h>

/* 【协议适配约定】不是串口原始帧，不能直接 memcpy 原始字节到此结构。
 * 解码时处理字节序、有符号数和比例系数，并填全所有字段。
 * 若设备缺少部分字段，需先扩展有效性设计，不要用伪造的 0 代表有效测量。
 */
typedef struct {
    uint16_t satellites;  /* 卫星数量：0~128。 */
    double latitude_deg;  /* WGS84 十进制度：[-90, 90]，南纬为负。 */
    double longitude_deg; /* WGS84 十进制度：[-180, 180]，西经为负。 */
    float accuracy_m;     /* 定位精度：米，非负；不能直接填 HDOP。 */
    float altitude_m;     /* 高程：米，须确认传感器采用的高程基准。 */
    float speed_knots;    /* 船速：节，非负；km/h 除以 1.852，m/s 乘以 3600/1852。 */
    float course_deg;     /* 对地航向 COG：[0, 360)，驱动顶部航向刻度。 */
    float heading_deg;    /* 船艏向 HDG：[0, 360)，驱动船体朝向；不要与 COG 混用。 */
} navigation_data_t;

/* 姿态与定位分开更新和计时，轴向与正负号在适配层按安装方式统一。 */
typedef struct {
    float roll_deg;  /* 横摇：角度，[-180, 180]。 */
    float pitch_deg; /* 纵摇：角度，[-90, 90]。 */
} attitude_data_t;

/* 【必改入口】非阻塞读取新定位帧；data 必须可写，成功填满后返回 true。 */
bool rs485_read_navigation(navigation_data_t *data);
/* 【必改入口】非阻塞读取新姿态帧；无数据返回 false，不能重报旧帧。 */
bool rs485_read_attitude(attitude_data_t *data);

#endif