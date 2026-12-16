#ifndef RS485_H
#define RS485_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/* 【协议适配约定】不是串口原始帧，不能直接 memcpy 原始字节到此结构。
 * 解码时处理字节序、有符号数和比例系数，并填全所有字段。
 * 若设备缺少部分字段，需先扩展有效性设计，不要用伪造的 0 代表有效测量。
 */
typedef struct {
    uint16_t satellites;  /* 卫星数量：0~128。 */
    double latitude_deg;  /* WGS84 十进制度：[-90, 90]，南纬为负。 */
    double longitude_deg; /* WGS84 十进制度：[-180, 180]，西经为负。 */
    float altitude_m;     /* 高程：米，须确认传感器采用的高程基准。 */
    float speed_knots;    /* 船速：节，非负；km/h 除以 1.852，m/s 乘以 3600/1852。 */
    float course_deg;     /* 对地航向 COG：[0, 360)，驱动顶部航向刻度。 */
    float heading_deg;    /* 船艏向 HDG：[0, 360)，驱动船体朝向；不要与 COG 混用。 */
    uint8_t fix_type;     /* 定位类型：NMEA GGA 质量码，仅接受 0/1/2/4/5（未定位/单点/差分/RTK固定/RTK浮点）。 */
    bool dr_active;       /* true=坐标由航位推算（DR）产生：GNSS 丢星，陀螺积分航向+冻结船速推进，仅供参考 */
} navigation_data_t;

/* 姿态与定位分开更新和计时，轴向与正负号在适配层按安装方式统一。 */
typedef struct {
    float roll_deg;  /* 横摇：角度，[-180, 180]。 */
    float pitch_deg; /* 纵摇：角度，[-90, 90]。 */
} attitude_data_t;

/* 传感器内部 RTC 时间（寄存器 0x30~0x33 解码后的北京时间） */
typedef struct {
    uint16_t year;    /* 完整年份，如 2026 */
    uint8_t  month;   /* 1~12 */
    uint8_t  day;     /* 1~31 */
    uint8_t  hour;    /* 0~23 */
    uint8_t  minute;  /* 0~59 */
    uint8_t  second;  /* 0~59 */
} rs485_time_t;

/* 【硬件入口】启动 RS485 串口：UART1，RX=GPIO15 / TX=GPIO16，115200 8N1。
 * 内部会安装驱动并创建接收任务，把解析后的新数据放进各自的队列。
 * 在 app_main 里、创建界面之前调用一次即可；返回非 ESP_OK 只代表取不到
 * 串口数据，界面仍可正常工作（可在设置页打开“模拟数据”）。
 * 若你的板子收发方向需要 GPIO 控制，见 rs485.c 里的说明。 */
esp_err_t rs485_init(void);

/* 【必改入口】非阻塞读取新定位帧；data 必须可写，成功填满后返回 true。 */
bool rs485_read_navigation(navigation_data_t *data);
/* 【必改入口】非阻塞读取新姿态帧；无数据返回 false，不能重报旧帧。 */
bool rs485_read_attitude(attitude_data_t *data);
/* 非阻塞读取传感器 RTC 最新时间（约每秒更新一次）；从未读到过返回 false。 */
bool rs485_read_time(rs485_time_t *out);

/* 【航位推算用】IMU 原始角速度（度/秒，机体轴）+ 姿态角（与显示同源的补偿后值）。
 * 由姿态轮询任务随每帧姿态一并产出（约 10Hz），读取语义同 rs485_read_attitude。 */
typedef struct {
    float gx_dps, gy_dps, gz_dps;   /* 角速度，度/秒；gz 为绕机体竖轴的转艏速率 */
    float roll_deg, pitch_deg;      /* 横摇/纵摇（度），用于把角速度投影到水平面 */
} imu_motion_t;
bool rs485_read_motion(imu_motion_t *out);

/* 【时间校准】把终端系统时间（须已通过 SNTP 同步为北京时间）写入传感器 RTC。
 * 内部创建任务按协议发送：解锁 → 写 0x30~0x33（年月/日时/分秒/毫秒）→ 保存。
 * 系统时间未同步（早于 2024 年）时拒绝并返回 false；任务创建成功返回 true。 */
bool rs485_sync_clock(void);

/* 【姿态置0】向传感器发送原始 Modbus 命令帧（带互斥锁，与轮询任务串行）。
 * frame 为完整帧（地址+功能码+数据+CRC），len 为帧长；发送后不等响应。 */
void rs485_send_command(const uint8_t *frame, size_t len);

/* 【线加速度补偿】设置船载终端到船重心的距离（米）。
 * L>0 时启用杠杆臂补偿：从加速度计读数中扣除摇摆产生的向心/切向加速度，
 * 再还原重力向量并计算 roll/pitch；L=0 时退回传感器内置角度。 */
void rs485_set_lever_arm(float meters);

#endif
