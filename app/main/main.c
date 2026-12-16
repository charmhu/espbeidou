/*
 * 船载终端主程序
 *
 * 启动顺序：RGB 屏 / 触摸 -> 背光 -> LVGL 适配器 -> 注册显示与触摸 -> 启动适配器
 *          -> RS485 串口接收任务 -> 创建演示界面（航行状态 / 3D 效果 / 信息设置 / Wi-Fi 配置）
 *
 * 界面代码在 ui/ui.c，数据来源在 ui/rs485.c（真实串口）与 ui/network.c（发送仿真）。
 */
#include <assert.h>

#include "esp_err.h"
#include "esp_log.h"
#include "esp_lv_adapter.h"
#include "lvgl.h"
#include "network.h"
#include "gnss.h"
#include "rs485.h"
#include "dr.h"
#include "ui.h"
#include "waveshare_rgb_lcd_port.h"

static const char *TAG = "app_main";

void app_main(void)
{
    /* LVGL 适配器在每次送显时都会打两行 "DIAGX:" 警告日志。
       串口 115200 下这两行要占用十几毫秒，而且是在送显路径里同步阻塞写出去的，
       会让点击/动画明显变迟钝。这里直接把它静音（组件自带调试输出，不影响功能）。 */
    esp_log_level_set("DIAGX", ESP_LOG_NONE);

    const esp_lv_adapter_rotation_t rotation = ESP_LV_ADAPTER_ROTATE_0;
    const esp_lv_adapter_tear_avoid_mode_t tear_mode = ESP_LV_ADAPTER_TEAR_AVOID_MODE_DEFAULT_RGB;

    esp_lcd_panel_handle_t panel_handle = NULL;
    esp_lcd_touch_handle_t touch_handle = NULL;

    ESP_ERROR_CHECK(waveshare_esp32_s3_rgb_lcd_init(
        tear_mode,
        rotation,
        &panel_handle,
        &touch_handle));
    ESP_ERROR_CHECK(waveshare_rgb_lcd_backlight_on());

    esp_lv_adapter_config_t adapter_config = ESP_LV_ADAPTER_DEFAULT_CONFIG();
    adapter_config.task_stack_size = 16 * 1024;   /* 新界面有自绘/软键盘，栈留足 */
    adapter_config.stack_in_psram = true;
    ESP_ERROR_CHECK(esp_lv_adapter_init(&adapter_config));

    esp_lv_adapter_display_config_t disp_config = ESP_LV_ADAPTER_DISPLAY_RGB_DEFAULT_CONFIG(
        panel_handle,
        NULL,
        EXAMPLE_LCD_H_RES,
        EXAMPLE_LCD_V_RES,
        rotation);
    disp_config.profile.use_psram = true;

    lv_display_t *disp = esp_lv_adapter_register_display(&disp_config);
    assert(disp != NULL);

    if (touch_handle != NULL) {
        esp_lv_adapter_touch_config_t touch_config = ESP_LV_ADAPTER_TOUCH_DEFAULT_CONFIG(disp, touch_handle);
        lv_indev_t *touch = esp_lv_adapter_register_touch(&touch_config);
        assert(touch != NULL);
    }

    ESP_ERROR_CHECK(esp_lv_adapter_start());

    /* Wi-Fi STA（真实扫描/连接）在界面创建之前初始化：
       第一次点“扫描热点”时不必再等驱动初始化，界面不会卡顿。 */
    network_init();

    /* 临时自检：开机自动扫一次，把真实热点打到串口上确认链路（验证完删除） */
    if (network_scan(0) == NETWORK_OK) {
        for (int attempt = 0; attempt < 50; ++attempt) {
            vTaskDelay(pdMS_TO_TICKS(100));
            network_poll(0);
            if (network_status()->state == NETWORK_OFFLINE) break;
        }
        const network_status_t *scanned = network_status();
        ESP_LOGI(TAG, "scan self-test: %u AP", (unsigned)scanned->ap_count);
        for (size_t index = 0; index < scanned->ap_count; ++index) {
            const network_ap_t *ap = network_ap(index);
            ESP_LOGI(TAG, "  [%u] %s  %d dBm  %s", (unsigned)index, ap->ssid, ap->rssi, ap->auth);
        }
    }

    /* RS485 先跑起来：没接传感器也只会收不到数据，界面不受影响。
       此时界面默认使用“模拟数据”，可在“信息设置”页关掉后看真实串口。 */
    esp_err_t rs485_result = rs485_init();
    if (rs485_result != ESP_OK) {
        ESP_LOGW(TAG, "RS485 init failed (%s), UI keeps simulation mode", esp_err_to_name(rs485_result));
    }
    /* 默认杠杆臂 8.0m（与船舶参数页默认值一致），用户保存参数时会覆盖 */
    rs485_set_lever_arm(8.0f);

    /* GNSS（6 针 UART 端子，RX=GPIO44）：未接模块只收不到数据，不影响其他功能。
     * RMC 有效时会把系统钟设为北京时间，顶栏时间/数据报文/时间校准无 WiFi 也可用。 */
    esp_err_t gnss_result = gnss_init();
    if (gnss_result != ESP_OK) {
        ESP_LOGW(TAG, "GNSS init failed (%s), no NMEA navigation", esp_err_to_name(gnss_result));
    }

    /* DR 航位推算融合层：GNSS 丢星时用陀螺积分航向 + 冻结船速推算坐标 */
    dr_init();

    ESP_LOGI(TAG, "starting marine navigation UI");
    if (esp_lv_adapter_lock(-1) == ESP_OK) {
        ui_init();
        esp_lv_adapter_unlock();
    }
}
