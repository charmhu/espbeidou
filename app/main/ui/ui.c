#include "ui.h"
#include "lvgl.h"
#include "network.h"
#include "gnss.h"
#include "rs485.h"
#include "dr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

LV_FONT_DECLARE(ui_font_cn);
LV_IMG_DECLARE(ui_wallpaper);

#define WALLPAPER_W 800
#define WALLPAPER_H 480

static const char *TAG = "ui";

/* 壁纸：源图是 400x240 的 RGB565，开机时按最近邻放大 2 倍到 800x480 存进 PSRAM。
 * 这样运行时它就是一张普通图片，局部重绘只是拷贝，不需要逐像素做缩放变换。 */
static lv_color_t *wallpaper_pixels;
static lv_img_dsc_t wallpaper_image;

static bool wallpaper_prepare(void)
{
    wallpaper_pixels = heap_caps_malloc((size_t)WALLPAPER_W * WALLPAPER_H * sizeof(lv_color_t),
                                        MALLOC_CAP_SPIRAM);
    if (wallpaper_pixels == NULL) {
        ESP_LOGW(TAG, "no PSRAM for wallpaper, use plain background");
        return false;
    }
    const int source_width = WALLPAPER_W / 2;
    const lv_color_t *source = (const lv_color_t *)ui_wallpaper.data;
    for (int y = 0; y < WALLPAPER_H; ++y) {
        const lv_color_t *source_row = source + (size_t)(y / 2) * source_width;
        lv_color_t *target_row = wallpaper_pixels + (size_t)y * WALLPAPER_W;
        for (int x = 0; x < WALLPAPER_W; ++x) {
            target_row[x] = source_row[x / 2];
        }
    }
    wallpaper_image.header.always_zero = 0;
    wallpaper_image.header.cf = LV_IMG_CF_TRUE_COLOR;
    wallpaper_image.header.w = WALLPAPER_W;
    wallpaper_image.header.h = WALLPAPER_H;
    wallpaper_image.data_size = (uint32_t)WALLPAPER_W * WALLPAPER_H * sizeof(lv_color_t);
    wallpaper_image.data = (const uint8_t *)wallpaper_pixels;
    return true;
}

static const uint32_t ink = 0x213544;
static const uint32_t muted = 0x526774;
static const uint32_t teal = 0x007B89;
static lv_obj_t *pages[4];
static lv_obj_t *navigation_buttons[4];
static lv_obj_t *dot_gnss;    /* 顶部状态灯：北斗 */
static lv_obj_t *dot_att;     /* 顶部状态灯：姿态 */
static lv_obj_t *dot_wifi;    /* 顶部状态灯：WiFi */
static lv_obj_t *title_time_label;   /* 顶部实时时间（传感器 RTC，未通时用系统时间） */
static lv_obj_t *satellites_label;
static lv_obj_t *fix_type_label;
static lv_obj_t *dr_label;    /* 「航位推算」橙色角标：仅 GNSS 丢星推算期间显示 */
static lv_obj_t *latitude_label;
static lv_obj_t *longitude_label;
static lv_obj_t *altitude_label;
static lv_obj_t *age_label;
static lv_obj_t *speed_label;
static lv_obj_t *speed_unit_label;
static lv_obj_t *course_label;
static lv_obj_t *heading_label;
static lv_obj_t *roll_label;
static lv_obj_t *pitch_label;
static lv_obj_t *vessel_roll_value;    /* 姿态页左侧 ROLL 实时读数 */
static lv_obj_t *vessel_pitch_value;   /* 姿态页右侧 PITCH 实时读数 */
static lv_obj_t *vessel_compass;
static lv_obj_t *vessel_heading_ring;   /* HDG 罗盘 + ROLL/PITCH 同心弧的透明覆盖层 */
static attitude_data_t attitude;
static bool valid_attitude;
static uint32_t attitude_received_at;
static lv_obj_t *vessel;
static lv_obj_t *vessel_sprite;   /* 贴图控件：航向变化时旋转，Roll/Pitch 变化时重光栅化 */
static uint16_t *vessel_sprite_pixels;   /* PSRAM 中的 RGB565 位图（前置声明，定义在后面） */
static void vessel_render_sprite(float roll_deg, float pitch_deg);   /* 前置声明 */
static navigation_data_t latest;
static ui_page_t active_page;
static bool valid_data;
static bool speed_kmh;
static uint32_t received_at;
static lv_obj_t *wifi_panels[2];
static lv_obj_t *wifi_scan_button;
static lv_obj_t *wifi_connect_button;
static lv_obj_t *wifi_connect_label;
static lv_obj_t *wifi_ap_dropdown;
static lv_obj_t *wifi_password;
static lv_obj_t *wifi_status_label;
static lv_obj_t *wifi_ip_label;
static lv_obj_t *network_ip;
static lv_obj_t *network_port;
static lv_obj_t *network_protocol;
static lv_obj_t *network_fields[FIELD_COUNT];
static lv_obj_t *network_auto;
static lv_obj_t *network_interval;
static lv_obj_t *network_result_label;
static lv_obj_t *network_count_label;
static lv_obj_t *input_dialog;
static lv_obj_t *input_editor;
static lv_obj_t *input_target;
static uint32_t last_send_at;
static bool automatic_send;

static void stop_automatic_send(void);

/* 【性能关键】玻璃质感统一样式。
 * LVGL 8 的阴影是按 shadow_width 一圈圈模糊出来的，非常费 CPU：原来 12 像素的
 * 阴影几乎让每个控件的绘制成本翻倍。这里压到 4 像素只留一点立体感；
 * 想再快就把 shadow_width 改成 0（界面会变平，但点击、切页明显更跟手）。 */
static void glass_style(lv_obj_t *object, int radius, lv_style_selector_t selector)
{
    lv_obj_set_style_radius(object, radius, selector);
    lv_obj_set_style_bg_color(object, lv_color_hex(0xFFFFFF), selector);
    lv_obj_set_style_bg_grad_color(object, lv_color_hex(0xEAF3F8), selector);
    lv_obj_set_style_bg_grad_dir(object, LV_GRAD_DIR_NONE, selector);
    lv_obj_set_style_bg_opa(object, 155, selector);
    lv_obj_set_style_border_color(object, lv_color_hex(0xFFFFFF), selector);
    lv_obj_set_style_border_opa(object, 225, selector);
    lv_obj_set_style_border_width(object, 1, selector);
    lv_obj_set_style_shadow_color(object, lv_color_hex(0x33586B), selector);
    lv_obj_set_style_shadow_opa(object, 26, selector);
    lv_obj_set_style_shadow_width(object, 4, selector);
    lv_obj_set_style_shadow_ofs_y(object, 2, selector);
}

/* 递归设置输入框、下拉框、开关等样式，不涉及传感器协议。 */
static void style_widgets(lv_obj_t *parent)
{
    for (uint32_t index = 0; index < lv_obj_get_child_cnt(parent); ++index) {
        lv_obj_t *object = lv_obj_get_child(parent, (int32_t)index);
        if (lv_obj_check_type(object, &lv_dropdown_class) || lv_obj_check_type(object, &lv_textarea_class)) {
            glass_style(object, 16, 0);
            lv_obj_set_style_text_color(object, lv_color_hex(ink), 0);
            lv_obj_set_style_border_color(object, lv_color_hex(0x3BA9B9), LV_STATE_FOCUSED);
            lv_obj_set_style_bg_opa(object, 100, LV_STATE_DISABLED);
            lv_obj_set_style_text_opa(object, 145, LV_STATE_DISABLED);
            if (lv_obj_check_type(object, &lv_dropdown_class)) {
                lv_obj_t *list = lv_dropdown_get_list(object);
                glass_style(list, 14, 0);
                lv_obj_set_style_bg_opa(list, 250, 0);
                lv_obj_set_style_bg_color(list, lv_color_hex(0xD1EDF2), LV_PART_SELECTED);
                lv_obj_set_style_text_color(list, lv_color_hex(ink), LV_PART_SELECTED);
            }
        } else if (lv_obj_check_type(object, &lv_switch_class)) {
            glass_style(object, LV_RADIUS_CIRCLE, 0);
            lv_obj_set_style_bg_color(object, lv_color_hex(0xB0C3CE), 0);
            lv_obj_set_style_bg_color(object, lv_color_hex(0x29A986), LV_PART_INDICATOR | LV_STATE_CHECKED);
            lv_obj_set_style_shadow_color(object, lv_color_hex(0x35505B), LV_PART_KNOB);
            lv_obj_set_style_shadow_width(object, 6, LV_PART_KNOB);
            lv_obj_set_style_shadow_opa(object, 35, LV_PART_KNOB);
        } else if (lv_obj_check_type(object, &lv_checkbox_class)) {
            glass_style(object, 7, LV_PART_INDICATOR);
            lv_obj_set_style_shadow_width(object, 0, LV_PART_INDICATOR);
            lv_obj_set_style_bg_color(object, lv_color_hex(teal), LV_PART_INDICATOR | LV_STATE_CHECKED);
            lv_obj_set_style_bg_grad_color(object, lv_color_hex(0x1999AA), LV_PART_INDICATOR | LV_STATE_CHECKED);
            lv_obj_set_style_bg_opa(object, LV_OPA_COVER, LV_PART_INDICATOR | LV_STATE_CHECKED);
            lv_obj_set_style_border_color(object, lv_color_hex(0xFFFFFF), LV_PART_INDICATOR | LV_STATE_CHECKED);
        }
        style_widgets(object);
    }
}

/* 创建固定布局容器；特定颜色值用于选择透明或玻璃外观。 */
static lv_obj_t *surface(lv_obj_t *parent, int x, int y, int width, int height, uint32_t color)
{
    lv_obj_t *object = lv_obj_create(parent);
    lv_obj_remove_style_all(object);
    lv_obj_set_pos(object, x, y);
    lv_obj_set_size(object, width, height);
    lv_obj_set_style_bg_color(object, lv_color_hex(color), 0);
    lv_obj_set_style_bg_opa(object, LV_OPA_COVER, 0);
    lv_obj_clear_flag(object, LV_OBJ_FLAG_SCROLLABLE);
    if (color == 0xF9FBF8) {
        /* 【性能关键】0xF9FBF8 是页面/画布底色。这里用不透明填充：
           LVGL 8 检测到上面有不透明对象后，就不会再重绘它下面的壁纸，
           每次局部刷新可以少搬一整块图片（外观几乎不变，只是不再透出壁纸纹理）。 */
        lv_obj_set_style_bg_opa(object, LV_OPA_COVER, 0);
    } else if (color == 0xEAF2ED || color == 0xF0F5F1) {
        glass_style(object, 20, 0);
    } else if (color == 0xDFE7E2) {
        lv_obj_set_style_bg_color(object, lv_color_hex(0x7394A4), 0);
        lv_obj_set_style_bg_opa(object, 60, 0);
    }
    return object;
}

/* 创建文字控件；新增屏幕上的汉字后需重新生成中文字库。 */
static lv_obj_t *text(lv_obj_t *parent, const char *value, int x, int y,
                      const lv_font_t *font, uint32_t color)
{
    lv_obj_t *label = lv_label_create(parent);
    lv_obj_set_pos(label, x, y);
    lv_obj_set_style_text_font(label, font, 0);
    lv_obj_set_style_text_color(label, lv_color_hex(color), 0);
    lv_label_set_text(label, value);
    return label;
}

/* 绘制页面分隔线，硬件移植通常无需修改。 */
static void divider(lv_obj_t *parent, int x, int y, int width, int height)
{
    surface(parent, x, y, width, height, 0xDFE7E2);
}

/* 查询当前页面，不切换页面。 */
ui_page_t ui_get_page(void) { return active_page; }
/* 返回当前有效的内部定位缓存；超时标志由 poll_navigation 更新。 */
const navigation_data_t *ui_get_navigation(void) { return valid_data ? &latest : NULL; }
/* 返回当前有效的内部姿态缓存，调用者不得修改或跨任务持有。 */
const attitude_data_t *ui_get_attitude(void) { return valid_attitude ? &attitude : NULL; }

/* 【接入后核对】角度必须有限且在约定范围内；非法数据不更新缓存和时间戳。
 * 此处只校验数值，不校验串口帧或 CRC；通常保留，协议解码放在 rs485.c。
 */
bool ui_receive_attitude(const attitude_data_t *data)
{
    if (data == NULL || !isfinite(data->roll_deg) || fabsf(data->roll_deg) > 180.0f ||
        !isfinite(data->pitch_deg) || fabsf(data->pitch_deg) > 90.0f) return false;
    attitude = *data;
    attitude_received_at = lv_tick_get();
    valid_attitude = true;
    return true;
}

/* 【接入后核对】接收已解码、已转换单位的完整定位数据，并复制到界面缓存。
 * 通过校验代表收到有效数据，不等于 GNSS 已获得有效定位解。
 * 校验失败返回 false；若扩展数据字段或有效性标记，应同步调整这里。
 */
bool ui_receive_navigation(const navigation_data_t *data)
{
    if (data == NULL || data->satellites > 128 ||
        !isfinite(data->latitude_deg) || fabs(data->latitude_deg) > 90.0 ||
        !isfinite(data->longitude_deg) || fabs(data->longitude_deg) > 180.0 ||
        (data->fix_type != 0 && data->fix_type != 1 && data->fix_type != 2 &&
         data->fix_type != 4 && data->fix_type != 5) ||
        !isfinite(data->altitude_m) || !isfinite(data->speed_knots) || data->speed_knots < 0 ||
        !isfinite(data->course_deg) || data->course_deg < 0 || data->course_deg >= 360 ||
        !isfinite(data->heading_deg) || data->heading_deg < 0 || data->heading_deg >= 360) return false;
    latest = *data;
    received_at = lv_tick_get();
    valid_data = true;
    return true;
}

/* 【显示可保留】将缓存格式化到两页控件，缺失值显示 --，并请求模型重绘。
 * kn/km/h 仅在显示时换算；这里不读取串口，也不修改原始测量单位。
 */
/* 顶部状态灯圆点：10px 圆，绿=在线，灰=离线。 */
#define DOT_ON   0x34C759
#define DOT_OFF  0xA6B3BA

/* 顶部时间：优先显示传感器 RTC（rs485 每秒更新）；传感器未通时退回终端系统时间
 * （SNTP 同步后可用）；两者都没有时显示 "--"。仅在秒变化时重设文本。 */
static void update_title_time(void)
{
    char buf[32];
    rs485_time_t dev_time;
    if (rs485_read_time(&dev_time)) {
        snprintf(buf, sizeof(buf), "%04u-%02u-%02u %02u:%02u:%02u",
                 (unsigned)dev_time.year, (unsigned)dev_time.month,
                 (unsigned)dev_time.day, (unsigned)dev_time.hour,
                 (unsigned)dev_time.minute, (unsigned)dev_time.second);
    } else {
        time_t now;
        time(&now);
        struct tm tm_local;
        localtime_r(&now, &tm_local);
        if (tm_local.tm_year + 1900 >= 2024) {
            snprintf(buf, sizeof(buf), "%04u-%02u-%02u %02u:%02u:%02u",
                     (unsigned)(tm_local.tm_year + 1900),
                     (unsigned)(tm_local.tm_mon + 1), (unsigned)tm_local.tm_mday,
                     (unsigned)tm_local.tm_hour, (unsigned)tm_local.tm_min,
                     (unsigned)tm_local.tm_sec);
        } else {
            snprintf(buf, sizeof(buf), "--");
        }
    }
    static char last_time_text[32];
    if (strcmp(buf, last_time_text) != 0) {
        lv_label_set_text(title_time_label, buf);
        strncpy(last_time_text, buf, sizeof(last_time_text) - 1);
        last_time_text[sizeof(last_time_text) - 1] = '\0';
    }
}

/* NMEA GGA 定位质量码 → 中文定位类型；接收校验只放行 0/1/2/4/5，其余显示 --。 */
static const char *fix_type_name(uint8_t fix_type)
{
    switch (fix_type) {
        case 0: return "未定位";
        case 1: return "单点定位";
        case 2: return "差分定位";
        case 4: return "RTK固定";
        case 5: return "RTK浮点";
        default: return "--";
    }
}

static void refresh_values(void)
{
    /* 北斗灯三态：RTK 固定(4)/浮点(5) 常绿；收到数据但非 RTK(0/1/2) 以 1s 周期绿闪；
       数据超时常灰；航位推算（DR）期间同样绿闪，提示坐标为推算值。
       200ms 刷新节拍下用 lv_tick 做 500ms 翻转。 */
    bool rtk_locked = valid_data && !latest.dr_active &&
                      (latest.fix_type == 4 || latest.fix_type == 5);
    bool gnss_green = valid_data && (rtk_locked || (lv_tick_get() / 500) % 2 == 0);
    lv_obj_set_style_bg_color(dot_gnss, lv_color_hex(gnss_green ? DOT_ON : DOT_OFF), 0);
    lv_obj_set_style_bg_color(dot_att, lv_color_hex(valid_attitude ? DOT_ON : DOT_OFF), 0);
    lv_obj_set_style_bg_color(dot_wifi,
                              lv_color_hex(network_status()->state == NETWORK_CONNECTED ? DOT_ON : DOT_OFF), 0);
    lv_label_set_text(speed_unit_label, speed_kmh ? "km/h" : "kn");
    if (valid_attitude) {
        lv_label_set_text_fmt(roll_label, "%+.2f", (double)attitude.roll_deg);
        lv_label_set_text_fmt(pitch_label, "%+.2f", (double)attitude.pitch_deg);
        lv_label_set_text_fmt(vessel_roll_value, "%+.2f\xC2\xB0", (double)attitude.roll_deg);
        lv_label_set_text_fmt(vessel_pitch_value, "%+.2f\xC2\xB0", (double)attitude.pitch_deg);
    } else {
        lv_label_set_text(roll_label, "--");
        lv_label_set_text(pitch_label, "--");
        lv_label_set_text(vessel_roll_value, "--.--\xC2\xB0");
        lv_label_set_text(vessel_pitch_value, "--.--\xC2\xB0");
    }
    if (!valid_data) {
        lv_obj_t *values[] = {satellites_label, fix_type_label, latitude_label, longitude_label,
                             altitude_label, age_label, speed_label, course_label, heading_label};
        for (size_t index = 0; index < sizeof(values) / sizeof(values[0]); ++index) {
            lv_label_set_text(values[index], "--");
        }
        lv_obj_add_flag(dr_label, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_label_set_text_fmt(satellites_label, "%02u", (unsigned int)latest.satellites);
        /* DR 推算期间：定位类型固定显示「航位推算」橙色，并亮出角标 */
        if (latest.dr_active) {
            lv_label_set_text(fix_type_label, "航位推算");
            lv_obj_set_style_text_color(fix_type_label, lv_color_hex(0xD76940), 0);
            lv_obj_clear_flag(dr_label, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_label_set_text(fix_type_label, fix_type_name(latest.fix_type));
            lv_obj_set_style_text_color(fix_type_label, lv_color_hex(teal), 0);
            lv_obj_add_flag(dr_label, LV_OBJ_FLAG_HIDDEN);
        }
        lv_label_set_text_fmt(latitude_label, "%.6f %s", fabs(latest.latitude_deg), latest.latitude_deg >= 0 ? "N" : "S");
        lv_label_set_text_fmt(longitude_label, "%.6f %s", fabs(latest.longitude_deg), latest.longitude_deg >= 0 ? "E" : "W");
        lv_label_set_text_fmt(altitude_label, "%.1f m", (double)latest.altitude_m);
        /* 数据年龄：GNSS 直通时显示帧龄；DR 推算时显示已连续推算时长 */
        if (latest.dr_active) {
            lv_label_set_text_fmt(age_label, "DR %.0f s", (double)dr_elapsed_s());
        } else {
            lv_label_set_text_fmt(age_label, "%.1f s", (double)lv_tick_elaps(received_at) / 1000.0);
        }
        /* 两种单位都保留两位小数：低速/系泊时微小速度不被抹掉（如 0.04 kn / 0.07 km/h） */
        if (speed_kmh) {
            lv_label_set_text_fmt(speed_label, "%.2f", (double)latest.speed_knots * 1.852);
        } else {
            lv_label_set_text_fmt(speed_label, "%.2f", (double)latest.speed_knots);
        }
        lv_label_set_text_fmt(course_label, "%05.1f", (double)latest.course_deg);
        lv_label_set_text_fmt(heading_label, "%05.1f", (double)latest.heading_deg);
    }
    /* 单位标签跟随船速数值宽度：两位小数比一位多一个字符，固定位置会重叠。
       20 = 航行卡片第 1 列起点 col_x[0]，4px 间距。 */
    lv_obj_update_layout(speed_label);
    lv_obj_set_x(speed_unit_label, 20 + (int32_t)lv_obj_get_width(speed_label) + 4);
    /* 【性能关键】只在角度真的变化时才重绘：
       船体模型只看 HDG，航向刻度带只看 COG，姿态弧只看 ROLL/PITCH。
       原来不管数据有没有变都整块重绘，等于每 200 ms 白算一百多个三角形。 */
    static float last_heading = -999.0f;
    static float last_course = -999.0f;
    static float last_roll = -999.0f;
    static float last_pitch = -999.0f;
    const float heading = valid_data ? latest.heading_deg : -999.0f;
    const float course = valid_data ? latest.course_deg : -999.0f;
    const float roll = valid_attitude ? attitude.roll_deg : -999.0f;
    const float pitch = valid_attitude ? attitude.pitch_deg : -999.0f;
    if (fabsf(heading - last_heading) > 0.05f) {
        last_heading = heading;
        /* v13 起改为静态位图 + lv_img 旋转，不再每帧实时光栅化三角面（卡顿根因）。
           位图在页面创建时已渲染成正北姿态，此处只需旋转控件角度，零计算成本。 */
        lv_img_set_angle(vessel_sprite, valid_data ? (int16_t)(heading * 10) : 0);
        lv_obj_invalidate(vessel_heading_ring);
    }
    if (fabsf(course - last_course) > 0.05f) {
        last_course = course;
        lv_obj_invalidate(vessel_compass);
    }
    if (fabsf(roll - last_roll) > 0.05f || fabsf(pitch - last_pitch) > 0.05f) {
        last_roll = roll;
        last_pitch = pitch;
        if (vessel_sprite_pixels != NULL) {
            vessel_render_sprite(
                valid_attitude ? attitude.roll_deg : 0.0f,
                valid_attitude ? attitude.pitch_deg : 0.0f);
            lv_obj_invalidate(vessel_sprite);   /* 位图变了，重贴图 */
        }
        lv_obj_invalidate(vessel_heading_ring);   /* 同心弧与指示圆点画在同一覆盖层 */
    }
}

/* 【接入关键路径】由 ui_init 注册为 200 ms 的 LVGL 定时器，运行在界面任务。
 * 读取两个 rs485_read_* 非阻塞入口；定位和姿态分别在 3000 ms 无有效新数据后失效。
 * 通常无需修改；如传感器周期更慢，按需求调整超时及设置页的提示文字。
 * 接收/解析应由驱动或后台任务完成，不要在本回调里等待串口或网络。
 */
static void poll_navigation(lv_timer_t *timer)
{
    (void)timer;
    navigation_data_t gnss_frame;
    attitude_data_t incoming_attitude;
    imu_motion_t motion;
    bool have_gnss = gnss_read_navigation(&gnss_frame);
    bool have_imu = rs485_read_motion(&motion);
    if (rs485_read_attitude(&incoming_attitude)) ui_receive_attitude(&incoming_attitude);
    /* 导航数据统一经 DR 融合层：GNSS 正常时直通；丢星时陀螺积分航向 +
       冻结船速推算坐标（dr_active=true）；推算超时后整体失效显示 "--"。 */
    navigation_data_t fused;
    if (dr_update(have_gnss, have_gnss ? &gnss_frame : NULL,
                  have_imu, have_imu ? &motion : NULL, &fused)) {
        ui_receive_navigation(&fused);
    } else {
        valid_data = false;
    }
    if (valid_attitude && lv_tick_elaps(attitude_received_at) >= 3000) valid_attitude = false;
    update_title_time();
    refresh_values();
}

/* 切换四个页面并更新侧栏选中状态；离开 Wi-Fi 页时清除密码。 */
static void change_page(lv_event_t *event)
{
    active_page = (ui_page_t)(uintptr_t)lv_event_get_user_data(event);
    if (active_page != UI_WIFI) lv_textarea_set_text(wifi_password, "");
    for (unsigned int index = 0; index < 4; ++index) {
        if (index == (unsigned int)active_page) {
            lv_obj_clear_flag(pages[index], LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_state(navigation_buttons[index], LV_STATE_CHECKED);
        } else {
            lv_obj_add_flag(pages[index], LV_OBJ_FLAG_HIDDEN);
            lv_obj_clear_state(navigation_buttons[index], LV_STATE_CHECKED);
        }
    }
}

/* 仅切换船速显示单位，不改变 RS485 数据或网络报文的节单位。 */
static void change_units(lv_event_t *event)
{
    speed_kmh = lv_dropdown_get_selected(lv_event_get_target(event)) == 1;
    refresh_values();
}

typedef struct { float horizontal; float forward; float height; } vertex_t;
typedef struct { vertex_t corner[3]; uint32_t color; float depth; } face_t;

/* 四边形拆成两个三角面，面片数组容量约定为 256，不涉及硬件接收。 */
static void vessel_quad(face_t *faces, size_t *count, vertex_t first, vertex_t second,
                        vertex_t third, vertex_t fourth, uint32_t color)
{
    LV_ASSERT(*count + 2 <= 256);
    faces[(*count)++] = (face_t){{first, second, third}, color, 0};
    faces[(*count)++] = (face_t){{first, third, fourth}, color, 0};
}

/* 绘制方位刻度带：固定中心橙色指针、刻度跨北向环绕。
 * user_data = 0 按 COG（航向）、= 1 按 HDG（船艏向）取角；两条刻度带共用本回调。
 * 控件高度按 46 px 排版：指针 0..7、刻度 5..19（v16 三级：主/中/细）、文字 19..44。
 * 仅由 LVGL 绘制事件调用；数据无效时隐藏方向文字，不在此读取传感器。
 */
static void draw_bearing_tape(lv_event_t *event)
{
    const int mode = (int)(intptr_t)lv_event_get_user_data(event);
    lv_draw_ctx_t *ctx = lv_event_get_draw_ctx(event);
    lv_area_t area;
    lv_obj_get_coords(lv_event_get_target(event), &area);
    const int center = (area.x1 + area.x2) / 2;   /* 中心跟随控件，刻度带可任意宽度 */
    lv_draw_line_dsc_t line;
    lv_draw_line_dsc_init(&line);
    line.width = 1;
    line.color = lv_color_hex(0x000000);   /* v17：COG 刻度改黑 */
    line.opa = LV_OPA_COVER;   /* v18.1：刻度永远全黑 */
    const float bearing_now = valid_data ? (mode == 1 ? latest.heading_deg : latest.course_deg) : 0;
    const int start = (int)floorf(bearing_now / 2) * 2;
    for (int offset = -66; offset <= 66; offset += 2) {
        int bearing = start + offset;
        int position = center + (int)lroundf(((float)bearing - bearing_now) * 4.4f);
        if (position < area.x1 + 22 || position > area.x2 - 22) continue;
        int normalized = ((bearing % 360) + 360) % 360;
        const bool major = normalized % 30 == 0;   /* 每 30°：长刻+数字（v16） */
        const bool mid = normalized % 10 == 0;     /* 每 10°：中刻 */
        line.opa = LV_OPA_COVER;   /* v18.1：刻度永远全黑 */
        lv_point_t p1 = {(lv_coord_t)position, (lv_coord_t)(area.y1 + 5)};
        lv_point_t p2 = {(lv_coord_t)position, (lv_coord_t)(area.y1 + (major ? 19 : mid ? 17 : 13))};
        lv_draw_line(ctx, &line, &p1, &p2);
        if (major && valid_data) {
            char caption[8];
            const char *directions[] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
            if (normalized % 90 == 0) snprintf(caption, sizeof(caption), "%s", directions[normalized / 45]);
            else snprintf(caption, sizeof(caption), "%03d", normalized);
            lv_draw_label_dsc_t label;
            lv_draw_label_dsc_init(&label);
            label.font = normalized % 90 == 0 ? &lv_font_montserrat_20 : &lv_font_montserrat_14;
            label.color = lv_color_hex(0x000000);   /* v17：刻度数字/字母改黑 */
            label.align = LV_TEXT_ALIGN_CENTER;
            lv_area_t bounds = {(lv_coord_t)(position - 22), (lv_coord_t)(area.y1 + 19),
                                (lv_coord_t)(position + 22), (lv_coord_t)(area.y1 + 44)};
            lv_draw_label(ctx, &label, &bounds, caption, NULL);   /* v8: 文本单独传参 */
        }
    }
    lv_draw_rect_dsc_t pointer;
    lv_draw_rect_dsc_init(&pointer);                              /* v8 三角形用矩形描述符传递颜色 */
    pointer.bg_color = lv_color_hex(valid_data ? 0xD76940 : 0x94A7AD);
    pointer.bg_opa = LV_OPA_COVER;
    lv_point_t tri[3] = {{(lv_coord_t)(center - 5), (lv_coord_t)area.y1},
                         {(lv_coord_t)(center + 5), (lv_coord_t)area.y1},
                         {(lv_coord_t)center, (lv_coord_t)(area.y1 + 7)}};
    lv_draw_triangle(ctx, &pointer, tri);
}

/* ====================== 船艏向圆形罗盘（正北向上 north-up） ======================
 * 盘面地理固定、永不旋转：N 恒在 12 点、E 在 3 点、S 在 6 点、W 在 9 点。
 * 橙色三角骑在环上（尖端朝圆心对准方位刻度），随 HDG 与船体精灵同步转动，
 * 数据源都是 heading_deg（船头相对地理正北的夹角，0~359.9，顺时针）。
 * 顶部 N 下方固定显示 HDG 名称与实时数值。圆心 (304,RING_CY)，只在 HDG 变化时重绘。 */
#define RING_R   168   /* 罗盘外半径 */
#define RING_CY  172   /* 圆心在船体画布内的 y（与船模旋转中心一致） */

static void draw_heading_ring(lv_event_t *event)
{
    lv_draw_ctx_t *ctx = lv_event_get_draw_ctx(event);
    lv_area_t area;
    lv_obj_get_coords(lv_event_get_target(event), &area);
    const float cx = (float)(area.x1 + 304);
    const float cy = (float)(area.y1 + RING_CY);
    const float heading = valid_data ? latest.heading_deg : 0.0f;

    /* 外圈：360 段短线拼成 3px 粗环；盘面固定，角度即地理方位角 */
    lv_draw_line_dsc_t ring;
    lv_draw_line_dsc_init(&ring);
    ring.width = 3;
    ring.color = lv_color_hex(0x7FA3B5);
    ring.opa = valid_data ? 242 : 60;
    for (int deg = 0; deg < 360; ++deg) {
        const float a = deg * 0.0174532925f;
        const float s = sinf(a), c = cosf(a);
        lv_point_t p1 = {(lv_coord_t)lroundf(cx + RING_R * s),
                         (lv_coord_t)lroundf(cy - RING_R * c)};
        lv_point_t p2 = {(lv_coord_t)lroundf(cx + (RING_R - 3) * s),
                         (lv_coord_t)lroundf(cy - (RING_R - 3) * c)};
        lv_draw_line(ctx, &ring, &p1, &p2);
    }

    /* 刻度：四级密度（v16）——每 90° cardinal 17px / 每 30° major 13px /
       每 10° mid 10px / 每 5° minor 6px（细线半透明），全部地理方位固定 */
    lv_draw_line_dsc_t tick;
    lv_draw_line_dsc_init(&tick);
    tick.color = lv_color_hex(0x000000);   /* v17：刻度改黑色（用户确认 A 方案） */
    for (int bearing = 0; bearing < 360; bearing += 5) {
        const bool cardinal = bearing % 90 == 0;
        const bool major = bearing % 30 == 0;
        const bool mid = bearing % 10 == 0;
        const int inner = RING_R - (cardinal ? 17 : major ? 13 : mid ? 10 : 6);
        tick.width = (cardinal || major) ? 2 : 1;
        tick.opa = LV_OPA_COVER;   /* v18.1：刻度永远全黑，层级只靠长短粗细；未连接状态由 -- 数值与灰三角表达 */
        const float a = bearing * 0.0174532925f;
        const float s = sinf(a), c = cosf(a);
        lv_point_t p1 = {(lv_coord_t)lroundf(cx + RING_R * s),
                         (lv_coord_t)lroundf(cy - RING_R * c)};
        lv_point_t p2 = {(lv_coord_t)lroundf(cx + inner * s),
                         (lv_coord_t)lroundf(cy - inner * c)};
        lv_draw_line(ctx, &tick, &p1, &p2);
    }

    /* N/E/S/W 固定在 R-36 的四个地理方位（上北下南左西右东） */
    const char *directions[] = {"N", "E", "S", "W"};
    for (int bearing = 0; bearing < 360; bearing += 90) {
        const float a = bearing * 0.0174532925f;
        const float rr = RING_R - 36;
        const int px = (int)lroundf(cx + rr * sinf(a));
        const int py = (int)lroundf(cy - rr * cosf(a));
        lv_draw_label_dsc_t label;
        lv_draw_label_dsc_init(&label);
        label.font = &lv_font_montserrat_20;
        label.color = lv_color_hex(0x000000);   /* v17：方位字母改黑 */
        label.align = LV_TEXT_ALIGN_CENTER;
        lv_area_t bounds = {(lv_coord_t)(px - 22), (lv_coord_t)(py - 12),
                            (lv_coord_t)(px + 22), (lv_coord_t)(py + 12)};
        lv_draw_label(ctx, &label, &bounds, directions[bearing / 90], NULL);
    }

    /* N 下方固定读数：HDG 名称（14px 浅青）+ 实时船艏向数值（20px 橙色，随 HDG 刷新）。
       覆盖层在船模之上，HDG 接近正北时文字压在船艏尖上仍清晰可读。 */
    lv_draw_label_dsc_t tag;
    lv_draw_label_dsc_init(&tag);
    tag.font = &lv_font_montserrat_14;
    tag.color = lv_color_hex(0x000000);   /* v17：HDG 名称改黑 */
    tag.align = LV_TEXT_ALIGN_CENTER;
    tag.letter_space = 2;
    lv_area_t tag_bounds = {area.x1 + 264, area.y1 + 60, area.x1 + 344, area.y1 + 78};
    lv_draw_label(ctx, &tag, &tag_bounds, "HDG", NULL);

    char hdg_text[12];
    if (valid_data) snprintf(hdg_text, sizeof(hdg_text), "%05.1f\xC2\xB0", (double)heading);
    else snprintf(hdg_text, sizeof(hdg_text), "--.-\xC2\xB0");
    lv_draw_label_dsc_t hdg_value;
    lv_draw_label_dsc_init(&hdg_value);
    hdg_value.font = &lv_font_montserrat_20;
    hdg_value.color = lv_color_hex(0x000000);   /* v17：HDG 数值改黑（三角保持橙色） */
    hdg_value.align = LV_TEXT_ALIGN_CENTER;
    lv_area_t value_bounds = {area.x1 + 244, area.y1 + 81, area.x1 + 364, area.y1 + 105};
    lv_draw_label(ctx, &hdg_value, &value_bounds, hdg_text, NULL);

    /* 活动橙色三角：骑在环上随 HDG 转到对应方位，尖端指向圆心对准刻度。
       径向 u=(sin a,-cos a)，切向 t=(cos a,sin a)；尖 r=R-9、底边 r=R+3，
       底边半宽 6——正北时底边恰在画布顶缘内，任何方位都不越出覆盖层。 */
    const float ha = heading * 0.0174532925f;
    const float hs = sinf(ha), hc = cosf(ha);
    const float tip_x = cx + (RING_R - 9) * hs;
    const float tip_y = cy - (RING_R - 9) * hc;
    const float base_x = cx + (RING_R + 3) * hs;
    const float base_y = cy - (RING_R + 3) * hc;
    lv_draw_rect_dsc_t pointer;
    lv_draw_rect_dsc_init(&pointer);
    pointer.bg_color = lv_color_hex(valid_data ? 0xD76940 : 0x94A7AD);
    pointer.bg_opa = LV_OPA_COVER;
    lv_point_t tri[3] = {{(lv_coord_t)lroundf(tip_x),            (lv_coord_t)lroundf(tip_y)},
                         {(lv_coord_t)lroundf(base_x - 6 * hc),   (lv_coord_t)lroundf(base_y - 6 * hs)},
                         {(lv_coord_t)lroundf(base_x + 6 * hc),   (lv_coord_t)lroundf(base_y + 6 * hs)}};
    lv_draw_triangle(ctx, &pointer, tri);
}

/* ====================== ROLL / PITCH 同心弧形标尺（v7） ======================
 * 两条弧与 HDG 罗盘严格同心，画在同一透明覆盖层上（圆心 304,RING_CY）。
 * 屏幕方位角约定：0=上，90=右，180=下，270=左；pt(r,a)=(cx+r sin a, cy-r cos a)。
 *   ROLL 左弧（量程±30）：ang(v)=270-(v/30)*45，负值在左上、正值在左下
 *   PITCH 右弧（量程±20）：ang(v)= 90+(v/20)*45，负值在右上、正值在右下
 * ±10 区间内 1° 一刻（短细线），其外 5° 一刻，10° 标数字，0 刻度加长加粗。
 * 弧上只画指示圆点；精确读数在两侧独立 label（build_vessel 创建），避免点字重合。
 * ============================================================================ */
#define GAUGE_R        220    /* 弧形轨道半径 */
#define GAUGE_DOT_R    206    /* 当前值指示圆点所在半径 */
#define GAUGE_HALF_DEG 45.0f  /* 每侧弧的圆心角 */

typedef struct {
    bool is_left;          /* true=ROLL 左弧，false=PITCH 右弧 */
    int max_value;         /* 量程（正整数度数） */
    uint32_t color;        /* 指示色（圆点与读数共用） */
} gauge_cfg_t;

static void draw_one_gauge(lv_draw_ctx_t *ctx, float cx, float cy, const gauge_cfg_t *cfg,
                           float value, bool alive)
{
    const float D2R = 0.0174532925f;
    const float span = (float)cfg->max_value;
    /* 数值 v -> 屏幕方位角：正值在上、负值在下（用户要求反转） */
    #define GAUGE_ANG(v) (cfg->is_left ? (270.0f + ((v) / span) * GAUGE_HALF_DEG) \
                                       : ( 90.0f - ((v) / span) * GAUGE_HALF_DEG))
    #define GAUGE_PT(px_r, px_a) \
        ((lv_point_t){(lv_coord_t)lroundf(cx + (px_r) * sinf((px_a) * D2R)), \
                      (lv_coord_t)lroundf(cy - (px_r) * cosf((px_a) * D2R))})

    /* 1. 轨道：90 段 1° 短线拼成 2px 半透明黑弧（v17 改黑） */
    lv_draw_line_dsc_t track;
    lv_draw_line_dsc_init(&track);
    track.width = 2;
    track.color = lv_color_hex(0x000000);
    track.opa = alive ? 140 : 50;   /* v18.1：轨道黑色拉高不透明度（原 0.35 灰感重） */
    for (int step = 0; step < 90; ++step) {
        const float v0 = -span + step * (2.0f * span / 90.0f);
        const float v1 = -span + (step + 1) * (2.0f * span / 90.0f);
        lv_point_t p1 = GAUGE_PT(GAUGE_R, GAUGE_ANG(v0));
        lv_point_t p2 = GAUGE_PT(GAUGE_R, GAUGE_ANG(v1));
        lv_draw_line(ctx, &track, &p1, &p2);
    }

    /* 2. 刻度：±10 内每 1°，其外每 5° */
    lv_draw_line_dsc_t tick;
    lv_draw_line_dsc_init(&tick);
    for (int v = -cfg->max_value; v <= cfg->max_value; ++v) {
        bool in_dense = (v >= -10 && v <= 10);
        if (!in_dense && (v % 5 != 0)) continue;
        const bool is_zero = (v == 0);
        const bool medium = (v % 5 == 0);
        const int len = is_zero ? 13 : medium ? (in_dense ? 8 : 7) : 4;
        const float a = GAUGE_ANG((float)v);
        tick.width = is_zero ? 2 : 1;
        tick.color = lv_color_hex(0x000000);   /* v17：刻度改黑 */
        tick.opa = LV_OPA_COVER;   /* v18.1：刻度永远全黑 */
        lv_point_t p1 = GAUGE_PT(GAUGE_R, a);
        lv_point_t p2 = GAUGE_PT(GAUGE_R - len, a);
        lv_draw_line(ctx, &tick, &p1, &p2);
    }

    /* 3. 数字：仅 10° 整数倍；v17 全部改黑。左弧右对齐，右弧左对齐 */
    for (int v = -cfg->max_value; v <= cfg->max_value; v += 10) {
        if (v % 10 != 0) continue;
        const bool is_zero = (v == 0);
        const float a = GAUGE_ANG((float)v);
        lv_point_t p = GAUGE_PT(GAUGE_R + 13, a);
        char caption[8];
        snprintf(caption, sizeof(caption), is_zero ? "0" : (v > 0 ? "+%d" : "%d"), v);
        lv_draw_label_dsc_t label;
        lv_draw_label_dsc_init(&label);
        label.font = &lv_font_montserrat_14;
        label.color = lv_color_hex(0x000000);   /* v17：数字改黑 */
        label.opa = LV_OPA_COVER;   /* v18.1：数字永远全黑 */
        label.align = cfg->is_left ? LV_TEXT_ALIGN_RIGHT : LV_TEXT_ALIGN_LEFT;
        const int half_h = label.font->line_height / 2;
        lv_area_t bounds = {
            (lv_coord_t)(cfg->is_left ? p.x - 46 : p.x),
            (lv_coord_t)(p.y - half_h),
            (lv_coord_t)(cfg->is_left ? p.x : p.x + 46),
            (lv_coord_t)(p.y + half_h)};
        lv_draw_label(ctx, &label, &bounds, caption, NULL);
    }

    /* 4. 当前值圆点（超量程时夹在弧端），指示色填充 + 2px 白边 */
    if (alive) {
        float clamped = value;
        if (clamped < -span) clamped = -span;
        if (clamped > span) clamped = span;
        lv_point_t p = GAUGE_PT(GAUGE_DOT_R, GAUGE_ANG(clamped));
        lv_draw_rect_dsc_t dot;
        lv_draw_rect_dsc_init(&dot);
        dot.radius = LV_RADIUS_CIRCLE;
        dot.bg_color = lv_color_hex(cfg->color);
        dot.bg_opa = LV_OPA_COVER;
        dot.border_color = lv_color_hex(0x526774);   /* v18：白边改深灰描边（浅底上白边消失） */
        dot.border_opa = LV_OPA_COVER;
        dot.border_width = 2;
        lv_area_t dot_area = {(lv_coord_t)(p.x - 8), (lv_coord_t)(p.y - 8),
                               (lv_coord_t)(p.x + 7), (lv_coord_t)(p.y + 7)};
        lv_draw_rect(ctx, &dot, &dot_area);
    }

    #undef GAUGE_ANG
    #undef GAUGE_PT
}

static void draw_attitude_gauges(lv_event_t *event)
{
    lv_draw_ctx_t *ctx = lv_event_get_draw_ctx(event);
    lv_area_t area;
    lv_obj_get_coords(lv_event_get_target(event), &area);
    const float cx = (float)(area.x1 + 304);
    const float cy = (float)(area.y1 + RING_CY);
    static const gauge_cfg_t roll_cfg =  {true,  30, 0xB27510};   /* 琥珀加深（v18 浅底） */
    static const gauge_cfg_t pitch_cfg = {false, 20, 0x0E7D96};   /* 青蓝加深（v18 浅底） */
    draw_one_gauge(ctx, cx, cy, &roll_cfg, attitude.roll_deg, valid_attitude);
    draw_one_gauge(ctx, cx, cy, &pitch_cfg, attitude.pitch_deg, valid_attitude);
}

/* ====================== 船体绘制（离屏位图方案） ======================
 * 【为什么要这样做】直接用 lv_draw_triangle 逐个面片画（175 个面片 ≈ 300+ 次
 * 三角形绘制）实测一次全量重绘要 52 ms：LVGL 8 每画一个三角形都要申请掩码缓冲、
 * 逐条扫描线混合，固定开销远大于像素本身。
 * 现在改成：自己把面片光栅化进 PSRAM 里的一张 RGB565 位图（背景填色键 = 透明），
 * 再用一个 lv_img 把这张图贴到画布上。
 *   - 航向不变时：一次刷新只需要贴一张图（几毫秒）；
 *   - 航向变化时：重画整张位图（光栅化 + 贴图，约 5 ms），比原来快 10 倍。
 *
 * 【想换成“导入的模型”】把 vessel_render_sprite() 换成“按航向取预渲染好的
 * 图片帧”即可（比如用 Blender 按每 5° 渲染一张 PNG，用 lv_img_conv 转成 C 数组），
 * 贴图控件、失效逻辑、色键透明这套机制都不用改。
 * ====================================================================== */
#define VESSEL_SPRITE_W 344    /* 位图宽度：船艏摆到侧面时最大跨度 + 余量 */
#define VESSEL_SPRITE_H 322    /* 位图高度：v13 ×1.2 后船艏投影 y≈-17，CY 取 161 容纳船艏不裁切 */
#define VESSEL_SPRITE_CX (VESSEL_SPRITE_W / 2)   /* 旋转中心在位图内的位置 */
#define VESSEL_SPRITE_CY (VESSEL_SPRITE_H / 2)

static lv_img_dsc_t vessel_sprite_dsc;
/* vessel_sprite_pixels 与 vessel_render_sprite 前置声明在文件顶部 */

/* 光栅化一个纯色三角形：只写像素、不做混合，比 lv_draw_triangle 快得多 */
static void vessel_fill_triangle(const lv_point_t *points, uint16_t color)
{
    lv_point_t v[3] = {points[0], points[1], points[2]};
    for (int i = 0; i < 2; ++i) {
        for (int j = i + 1; j < 3; ++j) {
            if (v[j].y < v[i].y) { lv_point_t swap = v[i]; v[i] = v[j]; v[j] = swap; }
        }
    }
    const int y0 = v[0].y, y1 = v[1].y, y2 = v[2].y;
    if (y0 == y2) return;   /* 退化成一条线，不用画 */

    for (int y = y0; y <= y2; ++y) {
        if (y < 0 || y >= VESSEL_SPRITE_H) continue;
        const int long_edge = v[0].x + (int)((int32_t)(v[2].x - v[0].x) * (y - y0) / (y2 - y0));
        int short_edge;
        if (y < y1) {
            short_edge = v[0].x + (int)((int32_t)(v[1].x - v[0].x) * (y - y0) / (y1 - y0));
        } else if (y2 == y1) {
            short_edge = v[1].x;
        } else {
            short_edge = v[1].x + (int)((int32_t)(v[2].x - v[1].x) * (y - y1) / (y2 - y1));
        }
        int left = LV_MIN(long_edge, short_edge);
        int right = LV_MAX(long_edge, short_edge);
        if (left < 0) left = 0;
        if (right >= VESSEL_SPRITE_W) right = VESSEL_SPRITE_W - 1;
        if (left > right) continue;
        uint16_t *row = vessel_sprite_pixels + (size_t)y * VESSEL_SPRITE_W + left;
        for (int x = left; x <= right; ++x) *row++ = color;
    }
}

/* v14：纯俯视 2D 船体投影 + Roll/Pitch 仿射压缩。
 * Roll 压缩 X 维度 cos(roll)，Pitch 压缩 Y 维度 cos(pitch)，近似 3D 倾斜。
 * heading 仍由 lv_img_set_angle 负责，这里只做正北姿态 + 姿态压缩。 */
static lv_point_t vessel_sprite_project_2d(vertex_t point, float roll_rad, float pitch_rad)
{
    const float cr = cosf(roll_rad);
    const float cp = cosf(pitch_rad);
    return (lv_point_t){
        (lv_coord_t)(VESSEL_SPRITE_CX + lroundf(point.horizontal * cr)),
        (lv_coord_t)(VESSEL_SPRITE_CY + lroundf(point.forward  * cp))
    };
}

/* 构造 v15 纯俯视 2D 内河驳船面片（精致版）。
 * 内河船特征：尖艏+方艉、艏甲板斜面、驾驶舱+窗带、货舱分隔线、艉板、系缆桩。
 * 全部 height=0（纯 2D），约 50 个三角面。3 色：#1E3A5F 体 / #C5CED2 甲板 / #EEF2F4 舱。 */
static size_t vessel_build_faces(face_t *faces)
{
    size_t count = 0;
    /* 船体外轮廓（尖艏+方艉），深蓝描边色 */
    const vertex_t hull[] = {
        {0,-122,0}, {24,-102,0}, {26,-80,0}, {26,82,0}, {26,108,0},
        {-26,108,0}, {-26,82,0}, {-26,-80,0}, {-24,-102,0}
    };
    for (size_t i = 0; i < 9; ++i) {
        faces[count++] = (face_t){{{0,0,0}, hull[i], hull[(i+1)%9]}, 0x1E3A5F, 0};
    }
    /* 甲板内轮廓（比外轮廓小一圈），浅灰填充 */
    const vertex_t deck[] = {
        {0,-114,0}, {20,-95,0}, {22,-75,0}, {22,80,0}, {22,104,0},
        {-22,104,0}, {-22,80,0}, {-22,-75,0}, {-20,-95,0}
    };
    for (size_t i = 0; i < 9; ++i) {
        faces[count++] = (face_t){{{0,0,0}, deck[i], deck[(i+1)%9]}, 0xC5CED2, 0};
    }
    /* 艏甲板斜面（三角形，深蓝） */
    faces[count++] = (face_t){{{0,-122,0}, {20,-95,0}, {-20,-95,0}}, 0x2A4A6E, 0};
    /* 前甲板区（艏与舱之间，浅灰带描边） */
    vessel_quad(faces, &count,
        (vertex_t){-20,-90,0}, (vertex_t){20,-90,0},
        (vertex_t){20,-55,0}, (vertex_t){-20,-55,0}, 0xB8C4C8);
    /* 驾驶舱（中前部，白色长盒） */
    vessel_quad(faces, &count,
        (vertex_t){-18,-50,0}, (vertex_t){18,-50,0},
        (vertex_t){18,5,0}, (vertex_t){-18,5,0}, 0xEEF2F4);
    /* 驾驶舱窗带（深蓝细矩形） */
    vessel_quad(faces, &count,
        (vertex_t){-15,-40,0}, (vertex_t){15,-40,0},
        (vertex_t){15,-33,0}, (vertex_t){-15,-33,0}, 0x2A4A6E);
    /* 货舱区域（中部到后部，浅灰甲板） */
    vessel_quad(faces, &count,
        (vertex_t){-20,10,0}, (vertex_t){20,10,0},
        (vertex_t){20,82,0}, (vertex_t){-20,82,0}, 0xB8C4C8);
    /* 货舱横向分隔线 ×3 */
    vessel_quad(faces, &count,
        (vertex_t){-20,28,0}, (vertex_t){20,28,0},
        (vertex_t){20,30,0}, (vertex_t){-20,30,0}, 0x1E3A5F);
    vessel_quad(faces, &count,
        (vertex_t){-20,46,0}, (vertex_t){20,46,0},
        (vertex_t){20,48,0}, (vertex_t){-20,48,0}, 0x1E3A5F);
    vessel_quad(faces, &count,
        (vertex_t){-20,64,0}, (vertex_t){20,64,0},
        (vertex_t){20,66,0}, (vertex_t){-20,66,0}, 0x1E3A5F);
    /* 中线 */
    vessel_quad(faces, &count,
        (vertex_t){-1,-50,0}, (vertex_t){1,-50,0},
        (vertex_t){1,82,0}, (vertex_t){-1,82,0}, 0x1E3A5F);
    /* 尾甲板区（艉板前，浅灰） */
    vessel_quad(faces, &count,
        (vertex_t){-20,84,0}, (vertex_t){20,84,0},
        (vertex_t){20,100,0}, (vertex_t){-20,100,0}, 0xB8C4C8);
    /* 艉板（方形，深蓝粗边强调） */
    vessel_quad(faces, &count,
        (vertex_t){-26,104,0}, (vertex_t){26,104,0},
        (vertex_t){26,110,0}, (vertex_t){-26,110,0}, 0x2A4A6E);
    /* 系缆桩（4 个小方块，艏艉各两个） */
    vessel_quad(faces, &count,
        (vertex_t){-15,-88,0}, (vertex_t){-11,-88,0},
        (vertex_t){-11,-84,0}, (vertex_t){-15,-84,0}, 0x1E3A5F);
    vessel_quad(faces, &count,
        (vertex_t){11,-88,0}, (vertex_t){15,-88,0},
        (vertex_t){15,-84,0}, (vertex_t){11,-84,0}, 0x1E3A5F);
    vessel_quad(faces, &count,
        (vertex_t){-15,96,0}, (vertex_t){-11,96,0},
        (vertex_t){-11,100,0}, (vertex_t){-15,100,0}, 0x1E3A5F);
    vessel_quad(faces, &count,
        (vertex_t){11,96,0}, (vertex_t){15,96,0},
        (vertex_t){15,100,0}, (vertex_t){11,100,0}, 0x1E3A5F);
    return count;
}

/* 把船体画进 PSRAM 位图（纯 2D + Roll/Pitch 仿射压缩）。
 * Roll/Pitch 变化时重新调用以重光栅化；heading 仍由 lv_img_set_angle 负责。
 * 背景是色键色，贴到屏幕上时透明。 */
static void vessel_render_sprite(float roll_deg, float pitch_deg)
{
    if (vessel_sprite_pixels == NULL) {
        return;
    }

    const float D2R = 0.0174532925f;
    const float roll_rad  = roll_deg  * D2R;
    const float pitch_rad = pitch_deg * D2R;

    const uint16_t key = LV_COLOR_CHROMA_KEY.full;
    const size_t pixel_count = (size_t)VESSEL_SPRITE_W * VESSEL_SPRITE_H;
    for (size_t index = 0; index < pixel_count; ++index) {
        vessel_sprite_pixels[index] = key;
    }

    static face_t faces[256];
    const size_t count = vessel_build_faces(faces);

    for (size_t index = 0; index < count; ++index) {
        lv_point_t points[3];
        for (size_t corner = 0; corner < 3; ++corner) {
            points[corner] = vessel_sprite_project_2d(faces[index].corner[corner], roll_rad, pitch_rad);
        }
        const int32_t twice_area = (points[1].x - points[0].x) * (points[2].y - points[0].y) -
                                   (points[1].y - points[0].y) * (points[2].x - points[0].x);
        if (twice_area == 0) continue;
        vessel_fill_triangle(points, lv_color_hex(faces[index].color).full);
    }

    /* 一次性自检：确认船体真的画进了位图（打印已绘制像素数和包围盒） */
    static bool checked;
    if (!checked) {
        checked = true;
        size_t drawn = 0;
        int min_x = VESSEL_SPRITE_W, max_x = -1, min_y = VESSEL_SPRITE_H, max_y = -1;
        for (int y = 0; y < VESSEL_SPRITE_H; ++y) {
            for (int x = 0; x < VESSEL_SPRITE_W; ++x) {
                if (vessel_sprite_pixels[(size_t)y * VESSEL_SPRITE_W + x] != key) {
                    ++drawn;
                    if (x < min_x) min_x = x;
                    if (x > max_x) max_x = x;
                    if (y < min_y) min_y = y;
                    if (y > max_y) max_y = y;
                }
            }
        }
        ESP_LOGI(TAG, "vessel sprite self-check: %u px, bbox=(%d,%d)-(%d,%d)",
                 (unsigned)drawn, min_x, min_y, max_x, max_y);
    }
}

/* 申请位图并准备好图片描述符；PSRAM 不足时返回 false（只是不显示船体） */
static bool vessel_sprite_prepare(void)
{
    vessel_sprite_pixels = heap_caps_malloc((size_t)VESSEL_SPRITE_W * VESSEL_SPRITE_H * sizeof(uint16_t),
                                            MALLOC_CAP_SPIRAM);
    if (vessel_sprite_pixels == NULL) {
        ESP_LOGW(TAG, "no PSRAM for vessel sprite");
        return false;
    }
    vessel_sprite_dsc.header.always_zero = 0;
    vessel_sprite_dsc.header.cf = LV_IMG_CF_TRUE_COLOR_CHROMA_KEYED;   /* 色键透明 */
    vessel_sprite_dsc.header.w = VESSEL_SPRITE_W;
    vessel_sprite_dsc.header.h = VESSEL_SPRITE_H;
    vessel_sprite_dsc.data_size = (uint32_t)VESSEL_SPRITE_W * VESSEL_SPRITE_H * sizeof(uint16_t);
    vessel_sprite_dsc.data = (const uint8_t *)vessel_sprite_pixels;
    return true;
}

/* ====================== 拟真水面（离屏位图，开机只渲染一次） ======================
 * 旧版水面只是 7 排正弦短线，发假且密度均匀。这里在 PSRAM 里渲染一张与画布等大的
 * RGB565 位图：纵向冷蓝渐变（远亮近深）+ 顶部天光 + 波谷暗线 + 多层碎波高光 +
 * 天光碎闪 + 船底接触阴影。纹理与航向无关，开机渲染一次后每帧只是贴图，零运行开销。
 * 水面按 35 度固定观察角铺色，不表示传感器数据。
 * ====================================================================== */
#define WATER_W 608
#define WATER_H 340
#define WATER_RADIUS 10          /* 圆角半径：四角烘焙成色键透明 */
static uint16_t *water_pixels;
static lv_img_dsc_t water_dsc;

/* 确定性 LCG：纹理每次开机完全一致，也避免引入全局随机状态。 */
static uint32_t water_rng_state = 7;
static float water_rand(void)
{
    water_rng_state = water_rng_state * 1103515245u + 12345u;
    water_rng_state &= 0x7FFFFFFFu;
    return (float)water_rng_state / (float)0x7FFFFFFFu;
}

/* 在水面位图上 alpha 混合一个像素（a 取 0..255）。 */
static inline void water_blend(int x, int y, uint8_t r, uint8_t g, uint8_t b, uint16_t a)
{
    if (x < 0 || x >= WATER_W || y < 0 || y >= WATER_H || a == 0) return;
    uint16_t *pixel = water_pixels + (size_t)y * WATER_W + x;
    lv_color_t dst;
    dst.full = *pixel;
    const uint8_t dr = (uint8_t)(dst.ch.red << 3);
    const uint8_t dg = (uint8_t)(dst.ch.green << 2);
    const uint8_t db = (uint8_t)(dst.ch.blue << 3);
    const uint8_t nr = (uint8_t)((uint32_t)r * a / 255 + (uint32_t)dr * (255 - a) / 255);
    const uint8_t ng = (uint8_t)((uint32_t)g * a / 255 + (uint32_t)dg * (255 - a) / 255);
    const uint8_t nb = (uint8_t)((uint32_t)b * a / 255 + (uint32_t)db * (255 - a) / 255);
    *pixel = lv_color_make(nr, ng, nb).full;
}

/* 一段带轻微弧度的碎波高光：中点拱起 lift 像素。 */
static inline void water_arc(int x0, int y0, int length, int lift,
                             uint8_t r, uint8_t g, uint8_t b, uint16_t a, bool thick)
{
    for (int dx = 0; dx <= length; ++dx) {
        const float t = (float)dx / length;
        const int yy = y0 - (int)lroundf(4.0f * lift * t * (1.0f - t));
        water_blend(x0 + dx, yy, r, g, b, a);
        if (thick) water_blend(x0 + dx, yy + 1, r, g, b, a / 2);
    }
}

/* 渲染拟真水面位图；PSRAM 不足时返回 false（调用方退化为纯色底，不影响船体显示）。 */
static bool water_prepare(void)
{
    water_pixels = heap_caps_malloc((size_t)WATER_W * WATER_H * sizeof(uint16_t), MALLOC_CAP_SPIRAM);
    if (water_pixels == NULL) {
        ESP_LOGW(TAG, "no PSRAM for water");
        return false;
    }

    /* 1. 纵向浅色海图风渐变：4 段保留深度感（v19 加深底部） */
    static const uint8_t stops[4][3] = {{0xEA, 0xF2, 0xF6}, {0xD9, 0xE7, 0xEE}, {0xC8, 0xD9, 0xE3}, {0xBD, 0xD0, 0xDC}};
    for (int y = 0; y < WATER_H; ++y) {
        const float t = (float)y / (WATER_H - 1);
        int i0, i1;
        float f;
        if (t <= 0.4f) { i0 = 0; i1 = 1; f = t / 0.4f; }
        else if (t <= 0.8f) { i0 = 1; i1 = 2; f = (t - 0.4f) / 0.4f; }
        else { i0 = 2; i1 = 3; f = (t - 0.8f) / 0.2f; }
        const uint8_t r = (uint8_t)(stops[i0][0] + (stops[i1][0] - stops[i0][0]) * f);
        const uint8_t g = (uint8_t)(stops[i0][1] + (stops[i1][1] - stops[i0][1]) * f);
        const uint8_t b = (uint8_t)(stops[i0][2] + (stops[i1][2] - stops[i0][2]) * f);
        const uint16_t color = lv_color_make(r, g, b).full;
        for (int x = 0; x < WATER_W; ++x) water_pixels[(size_t)y * WATER_W + x] = color;
    }

    /* 2. 顶部天光晕染 + 船底接触阴影，一次像素遍历算完两个圆形衰减 */
    for (int y = 0; y < WATER_H; ++y) {
        for (int x = 0; x < WATER_W; ++x) {
            const float nx = (x - 304) / 304.0f;
            const float ny = (y - 32) / (WATER_H * 0.78f);
            const float d = sqrtf(nx * nx + ny * ny);
            if (d < 1.0f) {
                float sa;
                if (d <= 0.55f) sa = 0.22f - (0.22f - 0.05f) * (d / 0.55f);
                else sa = 0.05f * (1.0f - (d - 0.55f) / 0.45f);
                water_blend(x, y, 0xFF, 0xFF, 0xFF, (uint16_t)(sa * 255));
            }
            const float ex = (x - 304) / 88.0f;
            const float ey = (y - 182) / 22.0f;
            const float e = sqrtf(ex * ex + ey * ey);
            if (e < 1.0f) {
                float ea;
                if (e <= 0.7f) ea = 0.55f - (0.55f - 0.22f) * (e / 0.7f);
                else ea = 0.22f * (1.0f - (e - 0.7f) / 0.3f);
                water_blend(x, y, 0x9A, 0xB4, 0xC8, (uint16_t)(ea * 255 * 0.45f));   /* v19：船底阴影改浅蓝灰（原 #0C2636 近黑） */
            }
        }
    }

    /* 3. 波谷暗线：v19 改浅蓝灰 #A8C5D6（原 #16384A 黑蓝），透明度大幅降低 */
    water_rng_state = 7;
    const int trough_rows = (WATER_H - 16) / 9;
    for (int row = 0; row < trough_rows; ++row) {
        const int y = 8 + row * 9 + (int)(water_rand() * 4);
        const uint16_t a = (uint16_t)((0.04f + row * 0.003f) * 255);   /* v19：透明度大幅降低（原 0.10+row*0.009） */
        for (int x = 2; x < WATER_W - 4; ) {
            const int len = 14 + (int)(water_rand() * (20 + row * 1.0f));
            const int gap = 10 + (int)(water_rand() * 26);
            const int yj = y + (int)((water_rand() - 0.5f) * 2);
            for (int dx = 0; dx < len && x + dx < WATER_W; ++dx) {
                water_blend(x + dx, yj, 0xA8, 0xC5, 0xD6, a);   /* v19：波谷线改浅蓝灰（原 #16384A 黑蓝） */
            }
            x += len + gap;
        }
    }

    /* 4. 多层碎波高光：越靠近船身（下方）越长、越亮、越粗 */
    const int ripple_rows = (WATER_H - 20) / 7;
    for (int row = 0; row < ripple_rows; ++row) {
        const int y = 10 + (int)(row * 7.6f + water_rand() * 5);
        const float depth = y / (float)WATER_H;
        const int pieces = 3 + (int)(water_rand() * 4);
        const uint8_t light = (uint8_t)(190 + depth * 45);
        for (int piece = 0; piece < pieces; ++piece) {
            const int x0 = 6 + (int)(water_rand() * (WATER_W - 70));
            const int len = 10 + (int)(water_rand() * (14 + depth * 46));
            const int lift = 2 + (int)(water_rand() * 3);
            const uint16_t a = (uint16_t)((0.06f + depth * 0.22f + water_rand() * 0.06f) * 255);
            water_arc(x0, y, len, lift, light, (uint8_t)(light + 12), (uint8_t)(light + 20),
                      a, depth > 0.5f);
        }
    }

    /* 5. 天光碎闪：短亮线，集中在中远水面 */
    const int glint_zone = (int)(WATER_H * 0.62f);
    for (int i = 0; i < 110; ++i) {
        const int x = 6 + (int)(water_rand() * (WATER_W - 12));
        const int y = 6 + (int)(powf(water_rand(), 1.6f) * glint_zone);
        const int len = 2 + (int)(water_rand() * 5);
        const uint16_t a = (uint16_t)((0.10f + water_rand() * 0.45f) * 255);
        for (int dx = 0; dx < len; ++dx) {
            const int jitter = water_rand() > 0.5f ? 0 : (water_rand() > 0.5f ? 1 : -1);
            water_blend(x + dx, y + jitter, 0xEA, 0xF6, 0xFB, a);
        }
    }

    /* 6. 圆角：四角圆外区域烘成色键色，贴图时透明（露出页面底色，形成圆角） */
    const uint16_t key = LV_COLOR_CHROMA_KEY.full;
    for (int y = 0; y < WATER_RADIUS; ++y) {
        for (int x = 0; x < WATER_RADIUS; ++x) {
            const int dx = WATER_RADIUS - x;
            const int dy = WATER_RADIUS - y;
            if (dx * dx + dy * dy > WATER_RADIUS * WATER_RADIUS) {
                water_pixels[(size_t)y * WATER_W + x] = key;
                water_pixels[(size_t)y * WATER_W + (WATER_W - 1 - x)] = key;
                water_pixels[(size_t)(WATER_H - 1 - y) * WATER_W + x] = key;
                water_pixels[(size_t)(WATER_H - 1 - y) * WATER_W + (WATER_W - 1 - x)] = key;
            }
        }
    }

    water_dsc.header.always_zero = 0;
    water_dsc.header.cf = LV_IMG_CF_TRUE_COLOR_CHROMA_KEYED;
    water_dsc.header.w = WATER_W;
    water_dsc.header.h = WATER_H;
    water_dsc.data_size = (uint32_t)WATER_W * WATER_H * sizeof(uint16_t);
    water_dsc.data = (const uint8_t *)water_pixels;
    return true;
}

/* 创建定位与航行页控件；新增测量字段时与 refresh_values 一起修改。
 * 排版约定：每张卡片顶部用小字英文标明数据来源（BEIDOU/GNSS、IMU），
 * 中文小标题灰色在上，测量数值大号彩色在下，避免标题与数据混在一起。 */
static void build_navigation(lv_obj_t *parent)
{
    /* ---- 卡片一：北斗定位（GNSS）---- */
    lv_obj_t *gnss_card = surface(parent, 24, 8, 608, 196, 0xEAF2ED);
    text(gnss_card, "BEIDOU / GNSS", 20, 14, &lv_font_montserrat_14, muted);
    text(gnss_card, "WGS 84", 524, 14, &lv_font_montserrat_14, muted);
    /* 第一行：卫星数量 / 定位类型 / 数据年龄 */
    text(gnss_card, "卫星数量", 20, 42, &ui_font_cn, muted);
    satellites_label = text(gnss_card, "--", 20, 66, &lv_font_montserrat_24, teal);
    text(gnss_card, "定位类型", 226, 42, &ui_font_cn, muted);
    /* 定位类型是中文状态（未定位/单点定位/差分定位/RTK固定/RTK浮点），必须用 ui_font_cn */
    fix_type_label = text(gnss_card, "--", 226, 70, &ui_font_cn, teal);
    /* 「航位推算」角标：GNSS 丢星时坐标由陀螺推算产生，橙色胶囊提示，平时隐藏 */
    dr_label = text(gnss_card, "航位推算", 416, 10, &ui_font_cn, 0xFFFFFF);
    lv_obj_set_style_bg_color(dr_label, lv_color_hex(0xD76940), 0);
    lv_obj_set_style_bg_opa(dr_label, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(dr_label, 11, 0);
    lv_obj_set_style_pad_hor(dr_label, 8, 0);
    lv_obj_set_style_pad_ver(dr_label, 2, 0);
    lv_obj_add_flag(dr_label, LV_OBJ_FLAG_HIDDEN);
    text(gnss_card, "数据年龄", 428, 42, &ui_font_cn, muted);
    age_label = text(gnss_card, "--", 428, 66, &lv_font_montserrat_24, teal);
    divider(gnss_card, 20, 116, 568, 1);
    /* 第二行：纬度 / 经度 / 高程（同一行三列） */
    text(gnss_card, "纬度", 20, 134, &ui_font_cn, muted);
    latitude_label = text(gnss_card, "--", 68, 134, &lv_font_montserrat_20, teal);
    text(gnss_card, "经度", 226, 134, &ui_font_cn, muted);
    longitude_label = text(gnss_card, "--", 274, 134, &lv_font_montserrat_20, teal);
    text(gnss_card, "高程", 428, 134, &ui_font_cn, muted);
    altitude_label = text(gnss_card, "--", 476, 134, &lv_font_montserrat_20, teal);

    /* ---- 卡片二：航行与姿态，船速/航迹向/船艏向(GNSS) 与 横摇/纵摇(IMU) 同一行五列 ---- */
    lv_obj_t *motion_card = surface(parent, 24, 220, 608, 132, 0xEAF2ED);
    static const int col_x[5] = {20, 134, 248, 362, 476};
    static const char *col_name[5] = {"船速", "航迹向", "船艏向", "横摇", "纵摇"};
    static const char *col_src[5] = {"GNSS", "GNSS / COG", "GNSS / HDG", "IMU / deg", "IMU / deg"};
    for (size_t i = 0; i < 5; ++i) {
        text(motion_card, col_name[i], col_x[i], 26, &ui_font_cn, muted);
        text(motion_card, col_src[i], col_x[i], 54, &lv_font_montserrat_14, muted);
        if (i > 0) divider(motion_card, col_x[i] - 7, 20, 1, 96);
    }
    speed_label = text(motion_card, "--", col_x[0], 78, &lv_font_montserrat_24, teal);
    speed_unit_label = text(motion_card, "kn", col_x[0] + 44, 85, &lv_font_montserrat_14, teal);
    course_label = text(motion_card, "--", col_x[1], 78, &lv_font_montserrat_24, teal);
    heading_label = text(motion_card, "--", col_x[2], 78, &lv_font_montserrat_24, teal);
    roll_label = text(motion_card, "--", col_x[3], 78, &lv_font_montserrat_24, teal);
    pitch_label = text(motion_card, "--", col_x[4], 78, &lv_font_montserrat_24, teal);
}

/* 创建船体姿态页：顶部纯 COG 航向刻度带，下方拟真水面与船体；
 * 船艏向是绕船的圆形罗盘，横摇/纵摇是与罗盘同心的两条细弧，读数在画布两侧。 */
static void build_vessel(lv_obj_t *parent)
{
    /* ---- 顶行：COG 刻度带，占满内容区宽度；左侧固定「COG」标识 ---- */
    vessel_compass = surface(parent, 24, 6, 608, 46, 0xF9FBF8);
    lv_obj_add_event_cb(vessel_compass, draw_bearing_tape, LV_EVENT_DRAW_MAIN, NULL);

    /* 「COG」底托：作为刻度带子对象画在刻度回调之后，遮住从下方滚过的刻度；
       刻度带中心橙色指针（x=328）与罗盘圆心对齐，不受底托影响。 */
    lv_obj_t *cog_tag = lv_obj_create(vessel_compass);
    lv_obj_remove_style_all(cog_tag);
    lv_obj_set_pos(cog_tag, 6, 4);
    lv_obj_set_size(cog_tag, 52, 38);
    lv_obj_set_style_bg_color(cog_tag, lv_color_hex(0xE3EDE8), 0);
    lv_obj_set_style_bg_opa(cog_tag, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(cog_tag, 6, 0);
    lv_obj_clear_flag(cog_tag, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    lv_obj_t *cog_tag_label = lv_label_create(cog_tag);
    lv_label_set_text(cog_tag_label, "COG");
    lv_obj_set_style_text_font(cog_tag_label, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(cog_tag_label, lv_color_hex(0x000000), 0);   /* v17：COG 文字改黑 */
    lv_obj_set_style_text_letter_space(cog_tag_label, 1, 0);
    lv_obj_center(cog_tag_label);

    /* ---- 船体画布：拟真圆角水面位图在下，船体精灵（色键透明）在上 ---- */
    vessel = surface(parent, 24, 56, 608, WATER_H, 0xF9FBF8);
    if (water_pixels != NULL) {
        lv_obj_t *water = lv_img_create(vessel);
        lv_img_set_src(water, &water_dsc);
        lv_obj_set_pos(water, 0, 0);
        lv_obj_clear_flag(water, LV_OBJ_FLAG_CLICKABLE);
    }
    /* 船体旋转中心固定在罗盘圆心 (304,RING_CY) */
    if (vessel_sprite_pixels != NULL) {
        vessel_sprite = lv_img_create(vessel);
        lv_img_set_src(vessel_sprite, &vessel_sprite_dsc);
        lv_obj_set_pos(vessel_sprite, 304 - VESSEL_SPRITE_CX, RING_CY - VESSEL_SPRITE_CY);
        lv_obj_clear_flag(vessel_sprite, LV_OBJ_FLAG_CLICKABLE);
        vessel_render_sprite(0.0f, 0.0f);   /* 初始正北平直姿态，之后 Roll/Pitch 变化时重光栅化 */
    }

    /* ---- HDG 罗盘 + ROLL/PITCH 同心弧：同一全透明覆盖层，叠在水面/船模之上 ---- */
    vessel_heading_ring = lv_obj_create(parent);
    lv_obj_remove_style_all(vessel_heading_ring);
    lv_obj_set_pos(vessel_heading_ring, 24, 56);
    lv_obj_set_size(vessel_heading_ring, 608, WATER_H);
    lv_obj_clear_flag(vessel_heading_ring, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(vessel_heading_ring, draw_heading_ring, LV_EVENT_DRAW_MAIN, NULL);
    lv_obj_add_event_cb(vessel_heading_ring, draw_attitude_gauges, LV_EVENT_DRAW_MAIN, NULL);

    /* ---- 两侧三行读数块（名称 / 数值 / deg），锚在 R=248 处，与 0 刻度数字错开 ---- */
    /* 画布内圆心 (304,172)：左块右缘 x=56（相对父右缘偏移 -552），右块左缘 x=552 */
    lv_obj_t *roll_name = text(vessel_heading_ring, "ROLL", 0, 146,
                               &lv_font_montserrat_14, 0xB27510);
    vessel_roll_value = text(vessel_heading_ring, "--.--\xC2\xB0", 0, 166,
                             &lv_font_montserrat_16, 0xB27510);
    lv_obj_t *roll_unit = text(vessel_heading_ring, "deg", 0, 194,
                               &lv_font_montserrat_14, 0xB27510);   /* v19：deg 跟随 ROLL 琥珀色 */
    lv_obj_set_style_text_letter_space(roll_name, 1, 0);
    lv_obj_align(roll_name, LV_ALIGN_TOP_RIGHT, -552, 146);
    lv_obj_align(vessel_roll_value, LV_ALIGN_TOP_RIGHT, -552, 166);
    lv_obj_align(roll_unit, LV_ALIGN_TOP_RIGHT, -552, 194);

    lv_obj_t *pitch_name = text(vessel_heading_ring, "PITCH", 0, 146,
                                &lv_font_montserrat_14, 0x0E7D96);
    vessel_pitch_value = text(vessel_heading_ring, "--.--\xC2\xB0", 0, 166,
                              &lv_font_montserrat_16, 0x0E7D96);
    lv_obj_t *pitch_unit = text(vessel_heading_ring, "deg", 0, 194,
                                &lv_font_montserrat_14, 0x0E7D96);   /* v19：deg 跟随 PITCH 青蓝色 */
    lv_obj_set_style_text_letter_space(pitch_name, 1, 0);
    lv_obj_align(pitch_name, LV_ALIGN_TOP_LEFT, 552, 146);
    lv_obj_align(vessel_pitch_value, LV_ALIGN_TOP_LEFT, 552, 166);
    lv_obj_align(pitch_unit, LV_ALIGN_TOP_LEFT, 552, 194);
}

/* 输入框定义在 Wi-Fi 页部分，这里前置声明以便船舶参数页使用。 */
static lv_obj_t *input_field(lv_obj_t *parent, const char *value, int x, int y, int width, uint32_t max_length);
/* 统一样式按钮定义在后面，参数页先用。 */
static lv_obj_t *command_button(lv_obj_t *parent, const char *caption, int x, int y, int width,
                                lv_event_cb_t callback);

/* 【锁定警告】未点「修改参数」时点击参数：全屏遮罩+警告卡，点任意处关闭。 */
static lv_obj_t *param_warn_dialog;
static lv_obj_t *param_length;
static lv_obj_t *param_width;
static lv_obj_t *param_antenna;
static lv_obj_t *param_sensor;
static lv_obj_t *param_units;
static lv_obj_t *param_units_cover;   /* 锁定时盖住下拉框，点击弹警告 */
static lv_obj_t *param_edit_btn;
static bool param_edit_mode;

static void close_param_warning(lv_event_t *event)
{
    (void)event;
    if (param_warn_dialog != NULL) {
        lv_obj_del(param_warn_dialog);
        param_warn_dialog = NULL;
    }
}

/* 通用警告弹窗（琥珀色感叹号 + 自定义文案），点击任意处关闭。 */
static void show_param_message(const char *message)
{
    if (param_warn_dialog != NULL) return;
    param_warn_dialog = lv_obj_create(lv_layer_top());
    lv_obj_remove_style_all(param_warn_dialog);
    lv_obj_set_size(param_warn_dialog, 800, 480);
    lv_obj_set_pos(param_warn_dialog, 0, 0);
    lv_obj_set_style_bg_color(param_warn_dialog, lv_color_hex(0x213544), 0);
    lv_obj_set_style_bg_opa(param_warn_dialog, LV_OPA_50, 0);
    lv_obj_add_flag(param_warn_dialog, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(param_warn_dialog, close_param_warning, LV_EVENT_CLICKED, NULL);

    lv_obj_t *card = lv_obj_create(param_warn_dialog);
    lv_obj_set_size(card, LV_SIZE_CONTENT, 92);
    lv_obj_align(card, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_style_pad_hor(card, 32, 0);
    lv_obj_set_style_pad_column(card, 14, 0);
    lv_obj_set_style_bg_color(card, lv_color_hex(0xFDF6E9), 0);
    lv_obj_set_style_bg_opa(card, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(card, 12, 0);
    lv_obj_set_style_border_color(card, lv_color_hex(0xF5A623), 0);
    lv_obj_set_style_border_width(card, 2, 0);
    lv_obj_clear_flag(card, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_flex_flow(card, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(card, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    /* 点卡片也不穿到遮罩下，但同样能关闭 */
    lv_obj_add_flag(card, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(card, close_param_warning, LV_EVENT_CLICKED, NULL);

    lv_obj_t *icon = lv_label_create(card);
    lv_label_set_text(icon, LV_SYMBOL_WARNING);
    lv_obj_set_style_text_font(icon, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(icon, lv_color_hex(0xF5A623), 0);

    lv_obj_t *msg = lv_label_create(card);
    lv_label_set_text(msg, message);
    lv_obj_set_style_text_font(msg, &ui_font_cn, 0);
    lv_obj_set_style_text_color(msg, lv_color_hex(0x213544), 0);
}

static void show_param_warning(void)
{
    show_param_message("请先点击修改参数！");
}

static void warn_on_click(lv_event_t *event)
{
    (void)event;
    show_param_warning();
}

/* 【姿态置0】校准序列：解锁 → 300ms → 校准 → 300ms → 保存。
 * 帧由厂商手册给定（含 CRC），发送用 rs485_send_command（带互斥锁，与轮询串行）。 */
static const uint8_t CALIB_UNLOCK[] = {0x50, 0x06, 0x00, 0x69, 0xB5, 0x88, 0x22, 0xA1};
static const uint8_t CALIB_ZERO[]   = {0x50, 0x06, 0x00, 0x01, 0x00, 0x08, 0xD4, 0x4D};
static const uint8_t CALIB_SAVE[]   = {0x50, 0x06, 0x00, 0x00, 0x00, 0x00, 0x84, 0x4B};
#define CALIB_STEP_DELAY_MS 300

/* 校准任务：独立于 LVGL 任务，逐步发帧，结束后自杀。 */
static void calibrate_task(void *arg)
{
    (void)arg;
    ESP_LOGI("ui", "calib: unlock");
    rs485_send_command(CALIB_UNLOCK, sizeof(CALIB_UNLOCK));
    vTaskDelay(pdMS_TO_TICKS(CALIB_STEP_DELAY_MS));
    ESP_LOGI("ui", "calib: zero");
    rs485_send_command(CALIB_ZERO, sizeof(CALIB_ZERO));
    vTaskDelay(pdMS_TO_TICKS(CALIB_STEP_DELAY_MS));
    ESP_LOGI("ui", "calib: save");
    rs485_send_command(CALIB_SAVE, sizeof(CALIB_SAVE));
    ESP_LOGI("ui", "calib: done");
    vTaskDelete(NULL);
}

/* 「姿态置零」按钮回调：须先进入编辑模式，否则弹锁定警告；启动校准任务不阻塞 UI。 */
static void calibrate_attitude(lv_event_t *event)
{
    (void)event;
    if (!param_edit_mode) {
        show_param_warning();
        return;
    }
    if (xTaskCreate(calibrate_task, "att_calib", 3072, NULL, 5, NULL) != pdPASS) {
        ESP_LOGE("ui", "calib task create failed");
    }
}

/* 「时间校准」按钮临时显示「校准中...」，约 1.2s 后恢复（覆盖 6 条 Modbus 指令时长）。 */
static void time_calib_restore(lv_timer_t *timer)
{
    lv_obj_t *button = (lv_obj_t *)timer->user_data;   /* LVGL8 直接取字段 */
    if (button != NULL) {
        lv_label_set_text(lv_obj_get_child(button, 0), "时间校准");
    }
    lv_timer_del(timer);
}

/* 「时间校准」按钮回调：同样须先进入编辑模式；再把 SNTP 同步后的终端时间写入传感器。 */
static void calibrate_time(lv_event_t *event)
{
    if (!param_edit_mode) {
        show_param_warning();
        return;
    }
    lv_obj_t *button = lv_event_get_current_target(event);
    if (!rs485_sync_clock()) {
        /* 终端时间尚未通过 SNTP 同步（未联网或 NTP 未应答），不能校准传感器 */
        show_param_message("时间未同步，请先连接网络！");
        return;
    }
    lv_label_set_text(lv_obj_get_child(button, 0), "校准中...");
    lv_timer_t *timer = lv_timer_create(time_calib_restore, 1200, button);
    lv_timer_set_repeat_count(timer, 1);
}

/* 船舶参数页：船长/船宽、北斗天线到船中心位置、船载终端距船重心距离，以及船速单位。
 * 参数目前只做界面录入（默认按内河货船给出示例值），供后续安装校准算法使用。
 * 默认锁定，点「修改参数」解锁编辑，点「保存参数」生效并锁定。
 * 控件指针与编辑状态声明在文件上方（校准回调也要判断编辑模式）。 */

/* 锁定/解锁输入框外观：锁定灰底灰字，解锁白底墨字。 */
static void param_field_style(lv_obj_t *field, bool locked)
{
    lv_obj_set_style_bg_color(field, lv_color_hex(locked ? 0xEDF2F4 : 0xFFFFFF), 0);
    lv_obj_set_style_text_color(field, lv_color_hex(locked ? 0x8FA3AC : 0x213544), 0);
    lv_obj_set_style_border_color(field, lv_color_hex(locked ? 0xD5DDE1 : 0x6FA8B8), 0);
}

/* 编辑开关：进入编辑→解锁+文案变「保存参数」；保存→锁定+文案变「修改参数」。 */
static void toggle_param_edit(lv_event_t *event)
{
    (void)event;
    param_edit_mode = !param_edit_mode;
    param_field_style(param_length, !param_edit_mode);
    param_field_style(param_width, !param_edit_mode);
    param_field_style(param_antenna, !param_edit_mode);
    param_field_style(param_sensor, !param_edit_mode);
    /* 下拉框锁定用覆盖层拦截：显示=锁定弹警告，隐藏=放行点击 */
    if (param_edit_mode) lv_obj_add_flag(param_units_cover, LV_OBJ_FLAG_HIDDEN);
    else                 lv_obj_clear_flag(param_units_cover, LV_OBJ_FLAG_HIDDEN);
    lv_label_set_text(lv_obj_get_child(param_edit_btn, 0),
                      param_edit_mode ? "保存参数" : "修改参数");

    /* 保存参数时：把「船载终端距船重心距离」传给 RS485 做线加速度补偿 */
    if (!param_edit_mode) {
        const char *txt = lv_textarea_get_text(param_sensor);
        float lever_arm = (txt != NULL) ? (float)atof(txt) : 0.0f;
        rs485_set_lever_arm(lever_arm);
    }
}

static void build_settings(lv_obj_t *parent)
{
    text(parent, "船舶参数", 24, 14, &ui_font_cn, ink);
    param_edit_btn = command_button(parent, "修改参数", 427, 4, 186, toggle_param_edit);
    /* 主操作按钮：深航海蓝实心 + 白色加粗字，比同页「姿态置零」浅青按钮更醒目 */
    lv_obj_set_style_bg_color(param_edit_btn, lv_color_hex(0x1E3A5F), 0);
    lv_obj_set_style_bg_grad_color(param_edit_btn, lv_color_hex(0x1E3A5F), 0);
    lv_obj_set_style_bg_opa(param_edit_btn, LV_OPA_COVER, 0);
    lv_obj_set_style_text_color(param_edit_btn, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_bg_color(param_edit_btn, lv_color_hex(0x2E507A), LV_STATE_PRESSED);

    /* 第一行：船长 | 船宽 同行排布 */
    text(parent, "船长(米)", 24, 66, &ui_font_cn, ink);
    param_length = input_field(parent, "60.0", 150, 55, 140, 8);
    text(parent, "船宽(米)", 320, 66, &ui_font_cn, ink);
    param_width = input_field(parent, "12.0", 446, 55, 167, 8);

    text(parent, "北斗天线到船中心位置(米)", 24, 116, &ui_font_cn, ink);
    param_antenna = input_field(parent, "32.0", 427, 105, 186, 8);
    text(parent, "船载终端距船重心距离(米)", 24, 166, &ui_font_cn, ink);
    param_sensor = input_field(parent, "8.0", 427, 155, 186, 8);

    divider(parent, 24, 212, 608, 1);
    text(parent, "显示单位", 24, 230, &ui_font_cn, muted);
    text(parent, "船速", 24, 268, &ui_font_cn, ink);
    param_units = lv_dropdown_create(parent);
    lv_obj_set_pos(param_units, 427, 257);
    lv_obj_set_size(param_units, 186, 44);
    lv_dropdown_set_options(param_units, "kn\nkm/h");
    lv_obj_set_style_text_font(param_units, &lv_font_montserrat_20, 0);
    lv_obj_add_event_cb(param_units, change_units, LV_EVENT_VALUE_CHANGED, NULL);
    /* 锁定覆盖层：盖住下拉框，点击弹「请先点击修改参数」 */
    param_units_cover = lv_obj_create(parent);
    lv_obj_remove_style_all(param_units_cover);
    lv_obj_set_size(param_units_cover, 186, 44);
    lv_obj_set_pos(param_units_cover, 427, 257);
    lv_obj_add_flag(param_units_cover, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(param_units_cover, warn_on_click, LV_EVENT_CLICKED, NULL);

    /* 默认锁定：输入框灰显，覆盖层在位 */
    param_edit_mode = false;
    param_field_style(param_length, true);
    param_field_style(param_width, true);
    param_field_style(param_antenna, true);
    param_field_style(param_sensor, true);

    /* 底部双按钮等宽并排（各 298x42，间距 12），均为浅青玻璃胶囊样式：
       时间校准（左）：把 SNTP 同步后的终端时间写入传感器 RTC；
       姿态置零（右）：解锁→校准→保存（各隔 300ms）。两者都仅编辑模式可用。 */
    command_button(parent, "时间校准", 24, 335, 298, calibrate_time);
    command_button(parent, "姿态置零", 334, 335, 298, calibrate_attitude);
}

/* 创建统一样式的操作按钮并绑定点击回调。 */
static lv_obj_t *command_button(lv_obj_t *parent, const char *caption, int x, int y, int width,
                                lv_event_cb_t callback)
{
    lv_obj_t *button = lv_btn_create(parent);
    lv_obj_set_pos(button, x, y);
    lv_obj_set_size(button, width, 42);
    glass_style(button, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(button, lv_color_hex(0xE0F8FF), 0);
    lv_obj_set_style_bg_grad_color(button, lv_color_hex(0xA2DCE9), 0);
    lv_obj_set_style_bg_opa(button, 215, 0);
    lv_obj_set_style_text_color(button, lv_color_hex(0x155269), 0);
    lv_obj_set_style_bg_color(button, lv_color_hex(0xB2DEEB), LV_STATE_PRESSED);
    lv_obj_set_style_shadow_width(button, 3, LV_STATE_PRESSED);
    lv_obj_set_style_bg_opa(button, 90, LV_STATE_DISABLED);
    lv_obj_set_style_text_opa(button, 125, LV_STATE_DISABLED);
    lv_obj_t *label = lv_label_create(button);
    lv_obj_set_style_text_font(label, &ui_font_cn, 0);
    lv_label_set_text(label, caption);
    lv_obj_center(label);
    lv_obj_add_event_cb(button, callback, LV_EVENT_CLICKED, NULL);
    return button;
}

/* 停止周期发送并同步开关状态，避免配置变更后继续使用旧目标。 */
static void stop_automatic_send(void)
{
    automatic_send = false;
    if (network_auto != NULL) lv_obj_clear_state(network_auto, LV_STATE_CHECKED);
}

/* IP、端口、协议、字段或间隔改变时停止自动发送，等待用户重新开启。 */
static void config_changed(lv_event_t *event)
{
    (void)event;
    stop_automatic_send();
    lv_label_set_text(network_result_label, "配置已修改");
}

/* 键盘确认才写回输入值；取消不写回，随后清理临时文本和弹窗。 */
static void close_input(lv_event_t *event)
{
    if (lv_event_get_code(event) == LV_EVENT_READY) {
        lv_textarea_set_text(input_target, lv_textarea_get_text(input_editor));
    }
    lv_textarea_set_text(input_editor, "");
    lv_obj_del_async(input_dialog);
    input_dialog = NULL;
    input_editor = NULL;
    input_target = NULL;
}

/* 打开 LVGL 触摸键盘；真实触摸驱动接好后可复用，无需直接读取触摸芯片。 */
static void open_input(lv_event_t *event)
{
    if (input_dialog != NULL) return;
    input_target = lv_event_get_target(event);
    /* 船舶参数页字段在锁定状态下弹警告（须先点「修改参数」） */
    if (!param_edit_mode &&
        (input_target == param_length || input_target == param_width ||
         input_target == param_antenna || input_target == param_sensor)) {
        input_target = NULL;
        show_param_warning();
        return;
    }
    input_dialog = surface(lv_layer_top(), 0, 0, 800, 480, 0xF9FBF8);
    lv_obj_set_style_bg_color(input_dialog, lv_color_hex(0xE4EEF3), 0);
    lv_obj_set_style_bg_opa(input_dialog, 245, 0);
    text(input_dialog, input_target == wifi_password ? "热点密码" :
         input_target == network_ip ? "目标 IPv4 地址" : "目标端口", 24, 16, &ui_font_cn, ink);
    input_editor = lv_textarea_create(input_dialog);
    lv_obj_set_pos(input_editor, 24, 55);
    lv_obj_set_size(input_editor, 752, 50);
    lv_obj_set_style_text_font(input_editor, &lv_font_montserrat_20, 0);
    lv_textarea_set_one_line(input_editor, true);
    lv_textarea_set_max_length(input_editor, input_target == wifi_password ? 63 : input_target == network_ip ? 15 : 5);
    lv_textarea_set_password_mode(input_editor, input_target == wifi_password);
    if (input_target != wifi_password) lv_textarea_set_accepted_chars(input_editor, input_target == network_ip ? "0123456789." : "0123456789");
    lv_textarea_set_text(input_editor, lv_textarea_get_text(input_target));
    lv_obj_t *keyboard = lv_keyboard_create(input_dialog);
    lv_obj_set_size(keyboard, 800, 355);
    lv_obj_align(keyboard, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_keyboard_set_mode(keyboard, input_target == wifi_password ? LV_KEYBOARD_MODE_TEXT_LOWER : LV_KEYBOARD_MODE_NUMBER);
    lv_keyboard_set_textarea(keyboard, input_editor);
    lv_obj_set_style_bg_color(keyboard, lv_color_hex(0xD0DEE7), 0);
    lv_obj_set_style_bg_opa(keyboard, 130, 0);
    glass_style(keyboard, 18, LV_PART_ITEMS);
    lv_obj_set_style_shadow_width(keyboard, 4, LV_PART_ITEMS);
    lv_obj_set_style_bg_color(keyboard, lv_color_hex(0xA6D9EA), LV_PART_ITEMS | LV_STATE_PRESSED);
    lv_obj_set_style_text_color(keyboard, lv_color_hex(ink), LV_PART_ITEMS);
    lv_obj_add_event_cb(keyboard, close_input, LV_EVENT_READY, NULL);
    lv_obj_add_event_cb(keyboard, close_input, LV_EVENT_CANCEL, NULL);
    style_widgets(input_dialog);
    lv_group_focus_obj(input_editor);
}

/* 创建单行输入框并关联软键盘，长度限制不是通信协议校验。 */
static lv_obj_t *input_field(lv_obj_t *parent, const char *value, int x, int y, int width, uint32_t max_length)
{
    lv_obj_t *field = lv_textarea_create(parent);
    lv_obj_set_pos(field, x, y);
    lv_obj_set_size(field, width, 42);
    lv_obj_set_style_text_font(field, &lv_font_montserrat_20, 0);
    lv_obj_set_style_pad_all(field, 8, 0);
    lv_textarea_set_one_line(field, true);
    lv_textarea_set_max_length(field, max_length);
    lv_textarea_set_text(field, value);
    lv_obj_add_event_cb(field, open_input, LV_EVENT_CLICKED, NULL);
    return field;
}

/* 把适配层结果转为中文提示（新增文案需确认 ui_font_cn 含对应字形）。 */
static const char *network_message(network_result_t result)
{
    switch (result) {
        case NETWORK_OK: return "发送完成";
        case NETWORK_BUSY: return "请先断开或等待操作完成";
        case NETWORK_BAD_AP: return "请先扫描并选择热点";
        case NETWORK_BAD_PASSWORD: return "密码需为 8-63 字节";
        case NETWORK_BAD_IP: return "请输入有效的单播 IPv4";
        case NETWORK_BAD_PORT: return "端口范围为 1-65535";
        case NETWORK_NO_FIELDS: return "请至少选择一个数据字段";
        case NETWORK_NO_LINK: return "请先连接热点";
        case NETWORK_NO_DATA: return "所选数据未就绪或已超时";
        case NETWORK_SEND_FAILED: return "发送失败";
        default: return "报文发送失败";
    }
}

/* 发起异步式扫描请求；实际实现位于 network_scan，不能在点击回调里等待。 */
static void scan_wifi(lv_event_t *event)
{
    (void)event;
    network_result_t result = network_scan(lv_tick_get());
    if (result != NETWORK_OK) lv_label_set_text(wifi_status_label, network_message(result));
}

/* 发起连接、取消或断开；切换链路时停止自动发送并清空密码输入。 */
static void connect_wifi(lv_event_t *event)
{
    (void)event;
    stop_automatic_send();
    if (network_status()->state == NETWORK_CONNECTED || network_status()->state == NETWORK_CONNECTING) {
        network_disconnect();
        lv_label_set_text(network_result_label, "发送已停止");
    } else {
        network_result_t result = network_connect(lv_dropdown_get_selected(wifi_ap_dropdown),
                                                  lv_textarea_get_text(wifi_password), lv_tick_get());
        if (result != NETWORK_OK) lv_label_set_text(wifi_status_label, network_message(result));
    }
    lv_textarea_set_text(wifi_password, "");
}

/* 热点变更时清空密码；开放热点禁用密码输入。 */
static void selected_ap(lv_event_t *event)
{
    (void)event;
    lv_textarea_set_text(wifi_password, "");
    const network_ap_t *ap = network_ap(lv_dropdown_get_selected(wifi_ap_dropdown));
    if (ap != NULL && !ap->secured) lv_obj_add_state(wifi_password, LV_STATE_DISABLED);
    else lv_obj_clear_state(wifi_password, LV_STATE_DISABLED);
}

/* 汇总目标和勾选字段，交给 network_send 真实发送（UDP/TCP）。
 * 传输层对连接/发送做了秒级超时限制，避免在 LVGL 任务里长时间卡住界面。
 */
static bool send_packet(void)
{
    uint16_t fields = 0;
    for (size_t index = 0; index < FIELD_COUNT; ++index) {
        if (lv_obj_has_state(network_fields[index], LV_STATE_CHECKED)) fields |= (uint16_t)(1u << index);
    }
    network_config_t config;
    network_result_t result = network_configure(&config, (network_protocol_t)lv_dropdown_get_selected(network_protocol),
        lv_textarea_get_text(network_ip), lv_textarea_get_text(network_port), fields);
    if (result == NETWORK_OK) result = network_send(&config, ui_get_navigation(), ui_get_attitude());
    lv_label_set_text(network_result_label, network_message(result));
    if (result != NETWORK_OK) stop_automatic_send();
    const network_status_t *state = network_status();
    lv_label_set_text_fmt(network_count_label, "SENT %lu / %u bytes", (unsigned long)state->packets, (unsigned int)state->last_size);
    last_send_at = lv_tick_get();
    return result == NETWORK_OK;
}

/* 手动发送按钮入口，复用配置校验和报文生成路径。 */
static void manual_send(lv_event_t *event)
{
    (void)event;
    send_packet();
}

/* 开启时立即发送一次，后续间隔由 poll_network 调度。 */
static void change_automatic(lv_event_t *event)
{
    automatic_send = lv_obj_has_state(lv_event_get_target(event), LV_STATE_CHECKED);
    if (automatic_send) send_packet();
    else lv_label_set_text(network_result_label, "发送已停止");
}

/* 异步销毁报文预览弹窗，避免在事件处理期间立即删除当前控件。 */
static void close_packet(lv_event_t *event)
{
    lv_obj_del_async(lv_obj_get_parent(lv_event_get_target(event)));
}

/* 显示最近一次实际发送成功的目标与 JSON（发送失败时不更新）。 */
static void show_packet(lv_event_t *event)
{
    (void)event;
    const network_status_t *state = network_status();
    lv_obj_t *dialog = surface(lv_layer_top(), 0, 0, 800, 480, 0xF9FBF8);
    lv_obj_set_style_bg_color(dialog, lv_color_hex(0xE4EEF3), 0);
    lv_obj_set_style_bg_opa(dialog, 245, 0);
    text(dialog, "最近发送报文", 24, 20, &ui_font_cn, ink);
    command_button(dialog, "关闭", 670, 14, 106, close_packet);
    char target[96];
    snprintf(target, sizeof(target), "%s  %s:%u  /  %u bytes", state->last_target.protocol == NETWORK_TCP ? "TCP" : "UDP",
             state->last_target.ip, (unsigned int)state->last_target.port, (unsigned int)state->last_size);
    text(dialog, state->packets != 0 ? target : "--", 24, 73, &lv_font_montserrat_20, teal);
    lv_obj_t *body = surface(dialog, 24, 114, 752, 306, 0xEAF2ED);
    lv_obj_add_flag(body, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_t *payload = text(body, state->packets != 0 ? state->last_packet : "--", 16, 14, &lv_font_montserrat_20, ink);
    lv_obj_set_width(payload, 714);
    lv_label_set_long_mode(payload, LV_LABEL_LONG_WRAP);
    text(dialog, "报文已真实发送", 24, 441, &ui_font_cn, muted);
}

/* 切换热点连接/数据发送面板，并清除密码输入。 */
static void switch_wifi_panel(lv_event_t *event)
{
    uint32_t selected = lv_btnmatrix_get_selected_btn(lv_event_get_target(event));
    if (selected > 1) return;
    for (uint32_t index = 0; index < 2; ++index) {
        if (index == selected) lv_obj_clear_flag(wifi_panels[index], LV_OBJ_FLAG_HIDDEN);
        else lv_obj_add_flag(wifi_panels[index], LV_OBJ_FLAG_HIDDEN);
    }
    lv_textarea_set_text(wifi_password, "");
}

/* 每 100 ms 推进网络状态机并刷新界面，按所选间隔触发周期发送；
 * 扫描/连接事件只做快照读取，不在 LVGL 回调里阻塞等待。
 */
static void poll_network(lv_timer_t *timer)
{
    (void)timer;
    static network_state_t previous = (network_state_t)-1;
    static size_t previous_count = (size_t)-1;
    network_poll(lv_tick_get());
    const network_status_t *state = network_status();
    if (state->state != previous || state->ap_count != previous_count) {
        if (state->ap_count != previous_count) {
            char options[1024] = "";   /* 真实扫描一次可能有十几个热点，行文本要留足空间 */
            size_t used = 0;
            for (size_t index = 0; index < state->ap_count; ++index) {
                const network_ap_t *ap = network_ap(index);
                const int written = snprintf(options + used, sizeof(options) - used,
                                             "%s%s   %d dBm   %s",
                                             index == 0 ? "" : "\n", ap->ssid, ap->rssi, ap->auth);
                if (written < 0 || (size_t)written >= sizeof(options) - used) break;
                used += (size_t)written;
            }
            lv_dropdown_set_options(wifi_ap_dropdown, state->ap_count != 0 ? options : "请先扫描");
        }
        const bool busy = state->state == NETWORK_SCANNING || state->state == NETWORK_CONNECTING;
        if (state->state != NETWORK_OFFLINE) lv_obj_add_state(wifi_scan_button, LV_STATE_DISABLED);
        else lv_obj_clear_state(wifi_scan_button, LV_STATE_DISABLED);
        if (busy || state->state == NETWORK_CONNECTED || state->ap_count == 0) lv_obj_add_state(wifi_ap_dropdown, LV_STATE_DISABLED);
        else lv_obj_clear_state(wifi_ap_dropdown, LV_STATE_DISABLED);
        if (state->state == NETWORK_SCANNING || state->ap_count == 0) lv_obj_add_state(wifi_connect_button, LV_STATE_DISABLED);
        else lv_obj_clear_state(wifi_connect_button, LV_STATE_DISABLED);
        if (state->state == NETWORK_CONNECTED || busy) lv_obj_add_state(wifi_password, LV_STATE_DISABLED);
        else selected_ap(NULL);
        lv_label_set_text(wifi_connect_label, state->state == NETWORK_CONNECTED ? "断开" :
                          state->state == NETWORK_CONNECTING ? "取消" : "连接");
        if (state->state == NETWORK_CONNECTED) {
            lv_label_set_text_fmt(wifi_status_label, "已连接  %s", network_ap((size_t)state->connected_ap)->ssid);
        } else if (state->state == NETWORK_SCANNING) {
            lv_label_set_text(wifi_status_label, "正在扫描...");
        } else if (state->state == NETWORK_CONNECTING) {
            lv_label_set_text(wifi_status_label, "正在连接...");
        } else if (state->status_text[0] != '\0') {
            lv_label_set_text(wifi_status_label, state->status_text);   /* 连接失败的原因 */
        } else {
            lv_label_set_text(wifi_status_label, state->ap_count != 0 ? "扫描完成 · 未连接" : "未连接");
        }
        if (wifi_ip_label != NULL) {
            lv_label_set_text(wifi_ip_label, state->state == NETWORK_CONNECTED ? state->ip : "未连接");
        }
        previous = state->state;
        previous_count = state->ap_count;
    }
    if (automatic_send) {
        const uint32_t intervals[] = {1000, 2000, 5000, 10000};
        if (lv_tick_elaps(last_send_at) >= intervals[lv_dropdown_get_selected(network_interval)]) send_packet();
    }
}

/* 创建 Wi-Fi/发送页：扫描、连接、报文收发均为真实 Wi-Fi STA + socket 实现。 */
static void build_wifi(lv_obj_t *parent)
{
    network_init();
    text(parent, "Wi-Fi配置", 24, 10, &ui_font_cn, ink);
    lv_obj_t *tabs = lv_btnmatrix_create(parent);
    static const char *tab_names[] = {"热点连接", "数据发送", ""};
    lv_btnmatrix_set_map(tabs, tab_names);
    lv_btnmatrix_set_btn_ctrl_all(tabs, LV_BTNMATRIX_CTRL_CHECKABLE);
    lv_btnmatrix_set_one_checked(tabs, true);
    lv_btnmatrix_set_btn_ctrl(tabs, 0, LV_BTNMATRIX_CTRL_CHECKED);
    lv_obj_set_pos(tabs, 24, 48);
    lv_obj_set_size(tabs, 608, 42);
    glass_style(tabs, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_pad_all(tabs, 3, 0);
    lv_obj_set_style_radius(tabs, LV_RADIUS_CIRCLE, LV_PART_ITEMS);
    lv_obj_set_style_bg_opa(tabs, LV_OPA_TRANSP, LV_PART_ITEMS);
    lv_obj_set_style_shadow_width(tabs, 0, LV_PART_ITEMS);
    lv_obj_set_style_border_width(tabs, 0, LV_PART_ITEMS);
    lv_obj_set_style_text_font(tabs, &ui_font_cn, LV_PART_ITEMS);
    lv_obj_set_style_text_color(tabs, lv_color_hex(muted), LV_PART_ITEMS);
    /* 未选中项：透明底、无边框、无阴影，弱化处理 */
    lv_obj_set_style_bg_opa(tabs, LV_OPA_TRANSP, LV_PART_ITEMS);
    lv_obj_set_style_border_width(tabs, 0, LV_PART_ITEMS);
    lv_obj_set_style_shadow_width(tabs, 0, LV_PART_ITEMS);
    /* 选中项：青色实底 + 白色文字 + 同色投影，在浅色面板上一眼可辨 */
    lv_obj_set_style_radius(tabs, LV_RADIUS_CIRCLE, LV_PART_ITEMS | LV_STATE_CHECKED);
    lv_obj_set_style_bg_color(tabs, lv_color_hex(teal), LV_PART_ITEMS | LV_STATE_CHECKED);
    lv_obj_set_style_bg_opa(tabs, LV_OPA_COVER, LV_PART_ITEMS | LV_STATE_CHECKED);
    lv_obj_set_style_text_color(tabs, lv_color_hex(0xFFFFFF), LV_PART_ITEMS | LV_STATE_CHECKED);
    lv_obj_set_style_border_width(tabs, 0, LV_PART_ITEMS | LV_STATE_CHECKED);
    lv_obj_set_style_shadow_color(tabs, lv_color_hex(teal), LV_PART_ITEMS | LV_STATE_CHECKED);
    lv_obj_set_style_shadow_opa(tabs, 110, LV_PART_ITEMS | LV_STATE_CHECKED);
    lv_obj_set_style_shadow_width(tabs, 10, LV_PART_ITEMS | LV_STATE_CHECKED);
    lv_obj_set_style_shadow_ofs_y(tabs, 3, LV_PART_ITEMS | LV_STATE_CHECKED);
    lv_obj_add_event_cb(tabs, switch_wifi_panel, LV_EVENT_VALUE_CHANGED, NULL);
    for (size_t index = 0; index < 2; ++index) wifi_panels[index] = surface(parent, 0, 96, 656, 304, 0xF9FBF8);
    lv_obj_add_flag(wifi_panels[1], LV_OBJ_FLAG_HIDDEN);
    lv_obj_t *connection = wifi_panels[0];
    wifi_scan_button = command_button(connection, "扫描热点", 24, 4, 132, scan_wifi);
    wifi_status_label = text(connection, "未连接", 176, 13, &ui_font_cn, muted);
    lv_obj_set_width(wifi_status_label, 456);
    wifi_ap_dropdown = lv_dropdown_create(connection);
    lv_obj_set_pos(wifi_ap_dropdown, 24, 68);
    lv_obj_set_size(wifi_ap_dropdown, 608, 44);
    lv_obj_set_style_text_font(wifi_ap_dropdown, &ui_font_cn, 0);
    lv_obj_set_style_text_font(wifi_ap_dropdown, &lv_font_montserrat_20, LV_PART_INDICATOR);
    lv_dropdown_set_options(wifi_ap_dropdown, "请先扫描");
    lv_obj_set_style_text_font(lv_dropdown_get_list(wifi_ap_dropdown), &ui_font_cn, 0);
    lv_obj_add_event_cb(wifi_ap_dropdown, selected_ap, LV_EVENT_VALUE_CHANGED, NULL);
    text(connection, "密码", 24, 142, &ui_font_cn, muted);
    wifi_password = input_field(connection, "", 144, 132, 296, 63);
    lv_textarea_set_password_mode(wifi_password, true);
    wifi_connect_button = command_button(connection, "连接", 462, 132, 170, connect_wifi);
    wifi_connect_label = lv_obj_get_child(wifi_connect_button, 0);
    divider(connection, 24, 205, 608, 1);
    text(connection, "网络接口", 24, 228, &ui_font_cn, muted);
    /* 必须用 ui_font_cn：未连接时显示中文“未连接”，该字体也含 ASCII，连上后 IP 同样可显示 */
    wifi_ip_label = text(connection, "未连接", 424, 231, &ui_font_cn, ink);
    lv_obj_t *sender = wifi_panels[1];
    text(sender, "IP", 24, 13, &lv_font_montserrat_16, muted);
    network_ip = input_field(sender, "192.168.1.100", 54, 0, 220, 15);
    text(sender, "PORT", 288, 13, &lv_font_montserrat_14, muted);
    network_port = input_field(sender, "9000", 342, 0, 108, 5);
    network_protocol = lv_dropdown_create(sender);
    lv_obj_set_pos(network_protocol, 468, 0);
    lv_obj_set_size(network_protocol, 164, 42);
    lv_dropdown_set_options(network_protocol, "UDP\nTCP");
    /* 顺序必须与 network.h 的 FIELD_* 枚举一致：时间/卫星/定位类型/经纬度/高程 + 船速/航迹向/船艏向/横摇/纵摇 */
    const char *names[FIELD_COUNT] = {"时间", "卫星", "定位类型", "经纬度", "高程", "船速", "航迹向", "船艏向", "横摇", "纵摇"};
    for (size_t index = 0; index < FIELD_COUNT; ++index) {
        lv_obj_t *checkbox = lv_checkbox_create(sender);
        network_fields[index] = checkbox;
        lv_checkbox_set_text(checkbox, names[index]);
        lv_obj_set_pos(checkbox, 24 + (int)(index % 5) * 122, 59 + (int)(index / 5) * 38);
        lv_obj_set_style_text_font(checkbox, &ui_font_cn, 0);
        lv_obj_set_style_pad_column(checkbox, 6, 0);
        lv_obj_set_style_bg_color(checkbox, lv_color_hex(teal), LV_PART_INDICATOR | LV_STATE_CHECKED);
        lv_obj_add_state(checkbox, LV_STATE_CHECKED);
        lv_obj_add_event_cb(checkbox, config_changed, LV_EVENT_VALUE_CHANGED, NULL);
    }
    divider(sender, 24, 139, 608, 1);
    text(sender, "定时", 24, 164, &ui_font_cn, ink);
    network_auto = lv_switch_create(sender);
    lv_obj_set_pos(network_auto, 87, 160);
    lv_obj_set_size(network_auto, 56, 32);
    lv_obj_add_event_cb(network_auto, change_automatic, LV_EVENT_VALUE_CHANGED, NULL);
    network_interval = lv_dropdown_create(sender);
    lv_obj_set_pos(network_interval, 165, 154);
    lv_obj_set_size(network_interval, 118, 42);
    lv_dropdown_set_options(network_interval, "1 s\n2 s\n5 s\n10 s");
    command_button(sender, "发送报文", 450, 154, 182, manual_send);
    network_result_label = text(sender, "尚未发送报文", 24, 220, &ui_font_cn, muted);
    lv_obj_set_width(network_result_label, 408);
    network_count_label = text(sender, "SENT 0 / 0 bytes", 24, 273, &lv_font_montserrat_16, muted);
    command_button(sender, "报文预览", 450, 245, 182, show_packet);
    lv_obj_add_event_cb(network_ip, config_changed, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_add_event_cb(network_port, config_changed, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_add_event_cb(network_protocol, config_changed, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_add_event_cb(network_interval, config_changed, LV_EVENT_VALUE_CHANGED, NULL);
    lv_timer_create(poll_network, 100, NULL);
    poll_network(NULL);
}

/* 【硬件移植：保留并调用】在板级显示/触摸/LVGL 初始化完成后调用一次。
 * 应在 LVGL 任务或厂商规定的锁内执行；这里仅创建 800x480 页面和定时器，
 * 不初始化 UART、屏幕总线或触摸芯片，也不负责运行 lv_timer_handler。
 * 200 ms 是界面取样周期，不是串口接收周期；后台驱动需持续接收避免丢帧。
 */
void ui_init(void)
{
    lv_obj_t *screen = lv_scr_act();
    lv_obj_set_style_bg_color(screen, lv_color_hex(0xE9F1F8), 0);
    lv_obj_set_style_bg_grad_color(screen, lv_color_hex(0xC7E8E2), 0);
    lv_obj_set_style_bg_grad_dir(screen, LV_GRAD_DIR_VER, 0);
    lv_obj_set_style_text_color(screen, lv_color_hex(ink), 0);
    lv_obj_clear_flag(screen, LV_OBJ_FLAG_SCROLLABLE);
    vessel_sprite_prepare();
    water_prepare();   /* 拟真水面位图（PSRAM 不足时仅退化为纯色底，不影响船体） */
    if (wallpaper_prepare()) {
        lv_obj_t *wallpaper = lv_img_create(screen);
        lv_img_set_src(wallpaper, &wallpaper_image);   /* 800x480，1:1 贴图 */
        lv_obj_center(wallpaper);
        lv_obj_clear_flag(wallpaper, LV_OBJ_FLAG_CLICKABLE);
    }
    surface(screen, 24, 22, 4, 31, teal);
    text(screen, "船舶定位", 40, 14, &ui_font_cn, ink);
    /* 品牌名右侧实时时间：16px 品牌青，随传感器 RTC/系统时间每秒刷新 */
    title_time_label = text(screen, "--", 132, 16, &lv_font_montserrat_16, teal);
    text(screen, "MARINE / NAVIGATION", 40, 43, &lv_font_montserrat_14, muted);
    /* 顶部三状态灯：短标签在上（56px 宽内居中）、9px 圆点居中在文字正下方，
       三组共用中心锚点（间距 70px），绿=有效，灰=离线（refresh_values 刷新）。 */
    static const int group_cx[3] = {462, 532, 602};    /* 各组中心 x */
    static const char *status_names[3] = {"北斗", "姿态", "WIFI"};
    lv_obj_t **dots[3] = {&dot_gnss, &dot_att, &dot_wifi};
    for (unsigned int index = 0; index < 3; ++index) {
        lv_obj_t *label = text(screen, status_names[index], group_cx[index] - 28, 14,
                               &ui_font_cn, muted);
        lv_obj_set_width(label, 56);
        lv_obj_set_style_text_align(label, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_t *dot = lv_obj_create(screen);
        lv_obj_remove_style_all(dot);
        lv_obj_set_size(dot, 9, 9);
        lv_obj_set_pos(dot, group_cx[index] - 4, 44);   /* 中心对齐标签中心 */
        lv_obj_set_style_radius(dot, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_opa(dot, LV_OPA_COVER, 0);
        lv_obj_set_style_bg_color(dot, lv_color_hex(DOT_OFF), 0);
        *dots[index] = dot;
    }
    divider(screen, 24, 72, 608, 1);
    for (unsigned int index = 0; index < 4; ++index) {
        pages[index] = surface(screen, 0, 80, 656, 400, 0xF9FBF8);
        if (index != 0) lv_obj_add_flag(pages[index], LV_OBJ_FLAG_HIDDEN);
    }
    build_navigation(pages[0]);
    build_vessel(pages[1]);
    build_settings(pages[2]);
    build_wifi(pages[3]);
    lv_obj_t *sidebar = surface(screen, 656, 0, 144, 480, 0xEAF0EB);
    glass_style(sidebar, 0, 0);
    lv_obj_set_style_bg_opa(sidebar, 100, 0);
    text(sidebar, "船载终端", 32, 20, &ui_font_cn, ink);
    divider(sidebar, 20, 54, 104, 1);

    /* 侧栏四个按钮等高、等间距排布：
       76 + 4*90 + 3*10 = 466，底部留 14 px，不再出现最后一个按钮被压矮、
       图标和文字挤在一起的情况（改动前第 4 个按钮只有 72 px 高）。 */
    const char *names[] = {"航行状态", "船体姿态", "船舶参数", "Wi-Fi配置"};
    const char *icons[] = {LV_SYMBOL_GPS, LV_SYMBOL_IMAGE, LV_SYMBOL_SETTINGS, LV_SYMBOL_WIFI};
    const int nav_top = 76;   /* 第一个按钮的 y 坐标 */
    const int nav_gap = 10;   /* 按钮之间的缝 */
    const int nav_h   = 90;   /* 每个按钮的高度 */
    for (unsigned int index = 0; index < 4; ++index) {
        lv_obj_t *button = lv_btn_create(sidebar);
        navigation_buttons[index] = button;
        lv_obj_set_pos(button, 8, nav_top + (int)index * (nav_h + nav_gap));
        lv_obj_set_size(button, 128, nav_h);
        glass_style(button, 24, 0);
        lv_obj_set_style_shadow_width(button, 0, 0);
        lv_obj_set_style_pad_all(button, 0, 0);
        lv_obj_set_style_pad_row(button, 4, 0);           /* 图标与文字之间的间距 */
        lv_obj_set_style_bg_opa(button, LV_OPA_TRANSP, 0);
        lv_obj_set_style_border_opa(button, LV_OPA_TRANSP, 0);
        glass_style(button, 24, LV_STATE_CHECKED);
        lv_obj_set_style_bg_opa(button, 200, LV_STATE_CHECKED);
        lv_obj_set_style_bg_grad_color(button, lv_color_hex(0xC0E7F4), LV_STATE_CHECKED);
        lv_obj_set_style_shadow_width(button, 0, LV_STATE_CHECKED);
        lv_obj_set_style_bg_opa(button, 160, LV_STATE_PRESSED);
        lv_obj_set_style_text_color(button, lv_color_hex(muted), 0);
        lv_obj_set_style_text_color(button, lv_color_hex(0x087AA0), LV_STATE_CHECKED);
        /* 按钮内部改成纵向 flex：图标在上、文字在下、整体居中，
           这样内容永远居中且不会互相重叠（原来用 TOP_MID/BOTTOM_MID 硬顶） */
        lv_obj_set_flex_flow(button, LV_FLEX_FLOW_COLUMN);
        lv_obj_set_flex_align(button, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_t *icon = lv_label_create(button);
        lv_label_set_text(icon, icons[index]);
        lv_obj_set_style_text_font(icon, &lv_font_montserrat_24, 0);
        lv_obj_t *label = lv_label_create(button);
        lv_label_set_text(label, names[index]);
        lv_obj_set_style_text_font(label, &ui_font_cn, 0);
        lv_obj_add_event_cb(button, change_page, LV_EVENT_CLICKED, (void *)(uintptr_t)index);
    }
    lv_obj_add_state(navigation_buttons[0], LV_STATE_CHECKED);
    style_widgets(screen);
    lv_timer_create(poll_navigation, 200, NULL);
    refresh_values();
}