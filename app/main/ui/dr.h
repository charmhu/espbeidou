#ifndef DR_H
#define DR_H

#include <stdbool.h>
#include "rs485.h"   /* navigation_data_t / imu_motion_t */

/* 航位推算（Dead Reckoning）融合层：GNSS 与惯导的组合导航。
 *
 * 原理（与手机"高德+惯导"同类，但绝不积分加速度）：
 *   - GNSS 定位有效（fix 1/2/4/5）时：直通真实数据，同时记录基准位置/船速，
 *     并用 GNSS 航向在线估计陀螺零偏（船近似直行时转艏速率≈0）；
 *   - GNSS 丢失（fix=0 或超时）时：冻结丢失前的船速，用陀螺 Z 轴角速度
 *     （经横摇/纵摇投影到水平面、扣除零偏）积分航向，位置沿航向按 v×Δt 推进，
 *     输出 dr_active=true 的推算坐标；
 *   - GNSS 恢复立即切回真实数据，结束推算。
 *
 * 精度预期：5 节、航向漂 1°、推算 1 分钟 ≈ 横向误差 3 米；误差随时间增长，
 * 超过 DR_MAX_SECONDS 后主动失效（界面回落到 "--"），不再输出误导性坐标。
 *
 * 【必须使用 esp_timer 单调时钟】SNTP/GNSS 授时会跳变系统墙钟，不能用于积分。 */
void dr_init(void);

/* 每 200ms 由 UI 轮询调用一次：
 *   gnss_valid/gnss  最新 GNSS 帧及其有效性（gnss_read_navigation 的语义：曾经收到过）
 *   imu_valid/imu    最新 IMU 角速度帧及其有效性（rs485_read_motion）
 *   out              融合输出；返回 true 时有效（真实或推算），false 时界面显示 "--"
 * 只在 LVGL 任务内调用，内部无锁。 */
bool dr_update(bool gnss_valid, const navigation_data_t *gnss,
               bool imu_valid, const imu_motion_t *imu,
               navigation_data_t *out);

/* 推算中或 GNSS 尚未定位时，推算位置仅存内存不输出；此接口仅供调试/报文判断 */
bool dr_is_active(void);

/* 当前已连续推算的秒数；非推算状态返回 0。 */
float dr_elapsed_s(void);

#endif
