#ifndef UI_H
#define UI_H

#include "rs485.h"

typedef enum {
	UI_NAVIGATION,
	UI_VESSEL,
	UI_SETTINGS,
	UI_WIFI
} ui_page_t;

/* 所有接口在 LVGL 所属任务执行，或遵循板级 LVGL 锁约定；不能在中断中调用。
 * UART 接收任务应把解析结果交给队列，由界面定时器取出。
 */

/* 【移植调用点】屏幕、触摸和 LVGL 就绪后调用一次；本函数不初始化硬件。 */
void ui_init(void);
/* 获取当前页面，供桌面测试或上层逻辑查询。 */
ui_page_t ui_get_page(void);
/* 查询是否使用合成数据；接真实传感器时应关闭模拟开关。 */
bool ui_is_simulation(void);
/* 返回内部只读定位缓存；无有效数据返回 NULL，不应跨任务长期持有指针。 */
const navigation_data_t *ui_get_navigation(void);
/* 校验并复制定位数据，成功才刷新时间戳；不解码协议，也不立即刷新控件。 */
bool ui_receive_navigation(const navigation_data_t *data);
/* 返回内部只读姿态缓存；有效性由独立超时控制，无效时返回 NULL。 */
const attitude_data_t *ui_get_attitude(void);
/* 校验并复制姿态数据；拒绝非法值，不刷新定位时间戳。 */
bool ui_receive_attitude(const attitude_data_t *data);

#endif