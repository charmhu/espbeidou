#include "ui.h"
#include "lvgl.h"
#include "network.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

LV_FONT_DECLARE(ui_font_cn);
LV_IMAGE_DECLARE(ui_wallpaper);

static const uint32_t ink = 0x213544;
static const uint32_t muted = 0x526774;
static const uint32_t teal = 0x007B89;
static lv_obj_t *pages[4];
static lv_obj_t *navigation_buttons[4];
static lv_obj_t *status_label;
static lv_obj_t *source_label;
static lv_obj_t *satellites_label;
static lv_obj_t *accuracy_label;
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
static lv_obj_t *attitude_status_label;
static lv_obj_t *vessel_roll_label;
static lv_obj_t *vessel_pitch_label;
static lv_obj_t *vessel_course_label;
static lv_obj_t *vessel_compass;
static attitude_data_t attitude;
static bool valid_attitude;
static uint32_t attitude_received_at;
static lv_obj_t *vessel;
static lv_obj_t *vessel_heading_label;
static lv_obj_t *vessel_source_label;
static lv_obj_t *simulation_switch;
static navigation_data_t latest;
static ui_page_t active_page;
static bool simulation;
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

/* 【界面可保留】统一半透明、边框和阴影；实机绘制慢时可在这里降低特效。 */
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
    lv_obj_set_style_shadow_opa(object, 22, selector);
    lv_obj_set_style_shadow_width(object, 12, selector);
    lv_obj_set_style_shadow_ofs_y(object, 4, selector);
}

/* 递归设置输入框、下拉框、开关等样式，不涉及传感器协议。 */
static void style_widgets(lv_obj_t *parent)
{
    for (uint32_t index = 0; index < lv_obj_get_child_count(parent); ++index) {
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
    lv_obj_remove_flag(object, LV_OBJ_FLAG_SCROLLABLE);
    if (color == 0xF9FBF8) {
        lv_obj_set_style_bg_opa(object, LV_OPA_TRANSP, 0);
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
/* 查询合成数据开关；为 true 时不会读取 RS485。 */
bool ui_is_simulation(void) { return simulation; }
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
        !isfinite(data->accuracy_m) || data->accuracy_m < 0 ||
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
static void refresh_values(void)
{
    lv_label_set_text(status_label, simulation ? "模拟数据" : valid_data ? "已连接" : "未连接");
    lv_obj_set_style_text_color(status_label, lv_color_hex(simulation ? 0xA66316 : valid_data ? teal : muted), 0);
    lv_label_set_text(source_label, simulation ? "DEMO / SYNTHETIC" : valid_data ? "RS485 / RECEIVING" : "RS485 / NO SIGNAL");
    lv_label_set_text(vessel_source_label, simulation ? "模拟数据" : valid_data ? "定位已连接" : "无定位数据");
    lv_label_set_text(speed_unit_label, speed_kmh ? "km/h" : "kn");
    lv_label_set_text(attitude_status_label, simulation ? "姿态模拟" : valid_attitude ? "姿态已连接" : "姿态未连接");
    if (valid_attitude) {
        lv_label_set_text_fmt(roll_label, "%+.1f", (double)attitude.roll_deg);
        lv_label_set_text_fmt(pitch_label, "%+.1f", (double)attitude.pitch_deg);
        lv_label_set_text_fmt(vessel_roll_label, "%+.1f deg", (double)attitude.roll_deg);
        lv_label_set_text_fmt(vessel_pitch_label, "%+.1f deg", (double)attitude.pitch_deg);
    } else {
        lv_label_set_text(roll_label, "--");
        lv_label_set_text(pitch_label, "--");
        lv_label_set_text(vessel_roll_label, "-- deg");
        lv_label_set_text(vessel_pitch_label, "-- deg");
    }
    if (!valid_data) {
        lv_obj_t *values[] = {satellites_label, accuracy_label, latitude_label, longitude_label,
                             altitude_label, age_label, speed_label, course_label, heading_label,
                             vessel_heading_label};
        for (size_t index = 0; index < sizeof(values) / sizeof(values[0]); ++index) {
            lv_label_set_text(values[index], "--");
        }
        lv_label_set_text(vessel_course_label, "COG -- deg");
    } else {
        lv_label_set_text_fmt(satellites_label, "%02u", (unsigned int)latest.satellites);
        lv_label_set_text_fmt(accuracy_label, "%.2f m", (double)latest.accuracy_m);
        lv_label_set_text_fmt(latitude_label, "%.6f %s", fabs(latest.latitude_deg), latest.latitude_deg >= 0 ? "N" : "S");
        lv_label_set_text_fmt(longitude_label, "%.6f %s", fabs(latest.longitude_deg), latest.longitude_deg >= 0 ? "E" : "W");
        lv_label_set_text_fmt(altitude_label, "%.1f m", (double)latest.altitude_m);
        lv_label_set_text_fmt(age_label, "%.1f s", (double)lv_tick_elaps(received_at) / 1000.0);
        lv_label_set_text_fmt(speed_label, "%.1f", (double)latest.speed_knots * (speed_kmh ? 1.852 : 1.0));
        lv_label_set_text_fmt(course_label, "%05.1f", (double)latest.course_deg);
        lv_label_set_text_fmt(heading_label, "%05.1f", (double)latest.heading_deg);
        lv_label_set_text_fmt(vessel_heading_label, "%05.1f", (double)latest.heading_deg);
        lv_label_set_text_fmt(vessel_course_label, "COG %05.1f deg", (double)latest.course_deg);
    }
    lv_obj_invalidate(vessel);
    lv_obj_invalidate(vessel_compass);
}

/* 【接入关键路径】由 ui_init 注册为 200 ms 的 LVGL 定时器，运行在界面任务。
 * 模拟开启时生成示例；关闭后读取两个 rs485_read_* 非阻塞入口。
 * 定位和姿态分别在 3000 ms 无有效新数据后失效，随后统一刷新界面。
 * 通常无需修改；如传感器周期更慢，按需求调整超时及设置页的提示文字。
 * 接收/解析应由驱动或后台任务完成，不要在本回调里等待串口或网络。
 */
static void poll_navigation(lv_timer_t *timer)
{
    (void)timer;
    navigation_data_t incoming;
    attitude_data_t incoming_attitude;
    if (simulation) {
        const double phase = (double)lv_tick_get() / 5000.0;
        incoming = (navigation_data_t){
            .satellites = 24, .latitude_deg = 31.230416 + sin(phase) * 0.00012,
            .longitude_deg = 121.473701 + cos(phase) * 0.00012,
            .accuracy_m = 0.28f, .altitude_m = 4.6f,
            .speed_knots = (float)(8.4 + sin(phase) * 0.5),
            .course_deg = (float)(82.3 + sin(phase * 0.6) * 8.0),
            .heading_deg = (float)(86.7 + sin(phase * 0.6) * 12.0)
        };
        ui_receive_navigation(&incoming);
        incoming_attitude = (attitude_data_t){(float)(sin(phase * 1.7) * 8.0),
                                             (float)(cos(phase * 1.2) * 3.5)};
        ui_receive_attitude(&incoming_attitude);
    } else if (rs485_read_navigation(&incoming)) {
        ui_receive_navigation(&incoming);
    }
    if (!simulation && rs485_read_attitude(&incoming_attitude)) ui_receive_attitude(&incoming_attitude);
    if (valid_data && lv_tick_elaps(received_at) >= 3000) valid_data = false;
    if (valid_attitude && lv_tick_elaps(attitude_received_at) >= 3000) valid_attitude = false;
    refresh_values();
}

/* 切换四个页面并更新侧栏选中状态；离开 Wi-Fi 页时清除密码。 */
static void change_page(lv_event_t *event)
{
    active_page = (ui_page_t)(uintptr_t)lv_event_get_user_data(event);
    if (active_page != UI_WIFI) lv_textarea_set_text(wifi_password, "");
    for (unsigned int index = 0; index < 4; ++index) {
        if (index == (unsigned int)active_page) {
            lv_obj_remove_flag(pages[index], LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_state(navigation_buttons[index], LV_STATE_CHECKED);
        } else {
            lv_obj_add_flag(pages[index], LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_state(navigation_buttons[index], LV_STATE_CHECKED);
        }
    }
}

/* 切换模拟/真实数据入口，清除上一数据源有效状态并立即轮询一次。 */
static void change_simulation(lv_event_t *event)
{
    simulation = lv_obj_has_state(lv_event_get_target_obj(event), LV_STATE_CHECKED);
    valid_data = false;
    valid_attitude = false;
    memset(&latest, 0, sizeof(latest));
    poll_navigation(NULL);
}

/* 仅切换船速显示单位，不改变 RS485 数据或网络报文的节单位。 */
static void change_units(lv_event_t *event)
{
    speed_kmh = lv_dropdown_get_selected(lv_event_get_target_obj(event)) == 1;
    refresh_values();
}

typedef struct { float horizontal; float forward; float height; } vertex_t;
typedef struct { vertex_t corner[3]; uint32_t color; float depth; } face_t;

/* 绕竖轴旋转模型顶点，angle 为弧度；与传感器输出的角度单位不同。 */
static vertex_t rotate_vertex(vertex_t point, float angle)
{
    return (vertex_t){point.horizontal * cosf(angle) - point.forward * sinf(angle),
                      point.horizontal * sinf(angle) + point.forward * cosf(angle), point.height};
}

/* 将模型坐标透视投影到控件像素；更换屏幕布局时再调整中心和缩放。 */
static lv_point_precise_t project_vertex(vertex_t point, const lv_area_t *area)
{
    const float scale = 650.0f / (650.0f - point.forward * 0.8f - point.height * 0.4f);
    return (lv_point_precise_t){
        (int32_t)(area->x1 + 304 + point.horizontal * scale),
        (int32_t)(area->y1 + 165 + (point.forward * 0.56f - point.height) * scale)
    };
}

/* 四边形拆成两个三角面，面片数组容量约定为 256，不涉及硬件接收。 */
static void vessel_quad(face_t *faces, size_t *count, vertex_t first, vertex_t second,
                        vertex_t third, vertex_t fourth, uint32_t color)
{
    LV_ASSERT(*count + 2 <= 256);
    faces[(*count)++] = (face_t){{first, second, third}, color, 0};
    faces[(*count)++] = (face_t){{first, third, fourth}, color, 0};
}

/* 构造无底面的长方体，用于货舱围板、驾驶楼和桅杆。 */
static void vessel_box(face_t *faces, size_t *count, vertex_t low, vertex_t high,
                       uint32_t side_color, uint32_t top_color)
{
    vertex_t corners[8] = {
        {low.horizontal, low.forward, low.height}, {high.horizontal, low.forward, low.height},
        {high.horizontal, high.forward, low.height}, {low.horizontal, high.forward, low.height},
        {low.horizontal, low.forward, high.height}, {high.horizontal, low.forward, high.height},
        {high.horizontal, high.forward, high.height}, {low.horizontal, high.forward, high.height}
    };
    for (size_t index = 0; index < 4; ++index) {
        size_t next = (index + 1) % 4;
        vessel_quad(faces, count, corners[index], corners[next], corners[next + 4], corners[index + 4], side_color);
    }
    vessel_quad(faces, count, corners[4], corners[5], corners[6], corners[7], top_color);
}

/* 【绘图可保留】按 course_deg 绘制 COG 刻度，固定中心指针并跨北向环绕。
 * 仅由 LVGL 绘制事件调用；数据无效时隐藏方向文字，不在此读取传感器。
 */
static void draw_course_tape(lv_event_t *event)
{
    lv_layer_t *layer = lv_event_get_layer(event);
    lv_area_t area;
    lv_obj_get_coords(lv_event_get_target_obj(event), &area);
    const int center = area.x1 + 304;
    lv_draw_line_dsc_t line;
    lv_draw_line_dsc_init(&line);
    line.width = 1;
    line.color = lv_color_hex(0x66828F);
    line.opa = valid_data ? 210 : 65;
    const float course = valid_data ? latest.course_deg : 0;
    const int start = (int)floorf(course / 5) * 5;
    for (int offset = -65; offset <= 65; offset += 5) {
        int bearing = start + offset;
        int position = center + (int)lroundf(((float)bearing - course) * 4.4f);
        if (position < area.x1 + 22 || position > area.x2 - 22) continue;
        int normalized = ((bearing % 360) + 360) % 360;
        bool major = normalized % 15 == 0;
        line.p1 = (lv_point_precise_t){position, area.y1 + 6};
        line.p2 = (lv_point_precise_t){position, area.y1 + (major ? 18 : 12)};
        lv_draw_line(layer, &line);
        if (major && valid_data) {
            char caption[8];
            const char *directions[] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
            if (normalized % 45 == 0) snprintf(caption, sizeof(caption), "%s", directions[normalized / 45]);
            else snprintf(caption, sizeof(caption), "%03d", normalized);
            lv_draw_label_dsc_t label;
            lv_draw_label_dsc_init(&label);
            label.font = normalized % 45 == 0 ? &lv_font_montserrat_20 : &lv_font_montserrat_14;
            label.color = lv_color_hex(normalized % 45 == 0 ? ink : muted);
            label.align = LV_TEXT_ALIGN_CENTER;
            label.text = caption;
            label.text_local = 1;
            lv_area_t bounds = {position - 22, area.y1 + 23, position + 22, area.y1 + 47};
            lv_draw_label(layer, &label, &bounds);
        }
    }
    lv_draw_triangle_dsc_t pointer;
    lv_draw_triangle_dsc_init(&pointer);
    pointer.color = lv_color_hex(valid_data ? 0xD76940 : 0x94A7AD);
    pointer.opa = LV_OPA_COVER;
    pointer.p[0] = (lv_point_precise_t){center - 5, area.y1};
    pointer.p[1] = (lv_point_precise_t){center + 5, area.y1};
    pointer.p[2] = (lv_point_precise_t){center, area.y1 + 8};
    lv_draw_triangle(layer, &pointer);
}

/* 把斜三角形拆为平顶/平底三角形，避开软件绘制细长面片时的块状伪影。
 * 会改写传入的绘图描述符；换渲染后端时先验证，不要随意去掉拆分。
 */
static void draw_model_triangle(lv_layer_t *layer, lv_draw_triangle_dsc_t *triangle)
{
    for (size_t index = 0; index < 2; ++index) {
        for (size_t other = index + 1; other < 3; ++other) {
            if (triangle->p[index].y > triangle->p[other].y) {
                lv_point_precise_t swap = triangle->p[index];
                triangle->p[index] = triangle->p[other];
                triangle->p[other] = swap;
            }
        }
    }
    lv_point_precise_t top = triangle->p[0];
    lv_point_precise_t middle = triangle->p[1];
    lv_point_precise_t bottom = triangle->p[2];
    if (bottom.y == top.y) return;
    lv_point_precise_t split = {
        (int32_t)lroundf(top.x + (bottom.x - top.x) * (middle.y - top.y) / (bottom.y - top.y)), middle.y
    };
    if (middle.y != top.y && split.x != middle.x) {
        triangle->p[0] = top;
        triangle->p[1] = middle;
        triangle->p[2] = split;
        lv_draw_triangle(layer, triangle);
    }
    if (middle.y != bottom.y && split.x != middle.x) {
        triangle->p[0] = middle;
        triangle->p[1] = bottom;
        triangle->p[2] = split;
        lv_draw_triangle(layer, triangle);
    }
}

/* 【绘图可保留】绘制水纹和内河船，按 heading_deg 旋转、排序、投影面片。
 * 35 度偏移是固定观察角，不是传感器校准值；横摇/纵摇目前仅显示数值。
 * 静态面片缓存仅供 LVGL 任务使用；实机帧率不足时可减少面片和重绘频率。
 */
static void draw_vessel(lv_event_t *event)
{
    lv_layer_t *layer = lv_event_get_layer(event);
    lv_area_t area;
    lv_obj_get_coords(lv_event_get_target_obj(event), &area);
    lv_draw_line_dsc_t line;
    lv_draw_line_dsc_init(&line);
    line.color = lv_color_hex(0x739EA9);
    line.width = 1;
    line.opa = 75;
    for (int row = 0; row < 7; ++row) {
        for (int segment = 0; segment < 20; ++segment) {
            if ((segment + row * 2) % 5 >= 3) continue;
            float left = 20.0f + (float)segment * 28;
            float right = left + 28;
            float baseline = 94.0f + (float)row * 25;
            line.p1 = (lv_point_precise_t){area.x1 + left, area.y1 + baseline + 5 * sinf(left / 43 + row)};
            line.p2 = (lv_point_precise_t){area.x1 + right, area.y1 + baseline + 5 * sinf(right / 43 + row)};
            lv_draw_line(layer, &line);
        }
    }
    static face_t faces[256];
    size_t count = 0;
    const vertex_t outline[] = {{0,-164,3},{25,-143,3},{31,-104,3},{31,126,3},
                                {24,145,3},{-24,145,3},{-31,126,3},{-31,-104,3},{-25,-143,3}};
    for (size_t index = 0; index < 9; ++index) {
        vertex_t first = outline[index];
        vertex_t second = outline[(index + 1) % 9];
        vertex_t low_first = {first.horizontal * 0.82f, first.forward * 0.96f, -20};
        vertex_t low_second = {second.horizontal * 0.82f, second.forward * 0.96f, -20};
        vessel_quad(faces, &count, first, second, low_second, low_first, index < 4 ? 0x25688D : 0x184E77);
        vertex_t stripe_first = {first.horizontal * 0.88f, first.forward * 0.974f, -12};
        vertex_t stripe_second = {second.horizontal * 0.88f, second.forward * 0.974f, -12};
        vessel_quad(faces, &count, stripe_first, stripe_second, low_second, low_first, 0x31AFCD);
        faces[count++] = (face_t){{{0,0,3}, first, second}, 0xD0DEE2, 0};
    }
    vessel_box(faces, &count, (vertex_t){-23,-106,3}, (vertex_t){23,72,5}, 0x879BA3, 0x9AAFB7);
    vessel_box(faces, &count, (vertex_t){-27,-111,3}, (vertex_t){-23,77,15}, 0xADBFC8, 0xEFF5F7);
    vessel_box(faces, &count, (vertex_t){23,-111,3}, (vertex_t){27,77,15}, 0xADBFC8, 0xEFF5F7);
    vessel_box(faces, &count, (vertex_t){-23,-111,3}, (vertex_t){23,-106,15}, 0xADBFC8, 0xEFF5F7);
    vessel_box(faces, &count, (vertex_t){-23,72,3}, (vertex_t){23,77,15}, 0xADBFC8, 0xEFF5F7);
    for (int section = 0; section < 3; ++section) {
        float position = -65.0f + (float)section * 44;
        vessel_box(faces, &count, (vertex_t){-22,position,5}, (vertex_t){22,position + 2,6}, 0xB7C8CE, 0xC6D4D9);
    }
    vessel_box(faces, &count, (vertex_t){-24,87,3}, (vertex_t){24,130,20}, 0xDFE9ED, 0xF9FCFD);
    vessel_box(faces, &count, (vertex_t){-21,94,20}, (vertex_t){21,123,27}, 0xF0F5F7, 0xFFFFFF);
    vessel_box(faces, &count, (vertex_t){-21,94,27}, (vertex_t){21,123,35}, 0x315F79, 0x416F86);
    vessel_box(faces, &count, (vertex_t){-25,90,35}, (vertex_t){25,127,39}, 0xC9D7DE, 0xF7FBFC);
    vessel_box(faces, &count, (vertex_t){-1,112,39}, (vertex_t){1,114,59}, 0x8298A6, 0xFFFFFF);
    const float angle = ((valid_data ? latest.heading_deg : 85.0f) - 35.0f) * 0.0174532925f;
    for (size_t index = 0; index < count; ++index) {
        for (size_t corner = 0; corner < 3; ++corner) {
            vertex_t point = rotate_vertex(faces[index].corner[corner], angle);
            faces[index].corner[corner] = point;
            faces[index].depth -= point.forward * 0.8f + point.height * 0.4f;
        }
    }
    for (size_t index = 0; index < count; ++index) {
        for (size_t other = index + 1; other < count; ++other) {
            if (faces[other].depth > faces[index].depth) {
                face_t swap = faces[index]; faces[index] = faces[other]; faces[other] = swap;
            }
        }
        lv_draw_triangle_dsc_t triangle;
        lv_draw_triangle_dsc_init(&triangle);
        triangle.color = lv_color_hex(faces[index].color);
        triangle.opa = LV_OPA_COVER;
        for (size_t corner = 0; corner < 3; ++corner) triangle.p[corner] = project_vertex(faces[index].corner[corner], &area);
        float twice_area = (triangle.p[1].x - triangle.p[0].x) * (triangle.p[2].y - triangle.p[0].y) -
                   (triangle.p[1].y - triangle.p[0].y) * (triangle.p[2].x - triangle.p[0].x);
        if (fabsf(twice_area) < 1.0f) continue;
        draw_model_triangle(layer, &triangle);
    }
}

/* 创建定位与航行页控件；新增测量字段时与 refresh_values 一起修改。 */
static void build_navigation(lv_obj_t *parent)
{
    text(parent, "定位状态", 24, 10, &ui_font_cn, ink);
    text(parent, "GNSS", 550, 14, &lv_font_montserrat_14, muted);
    surface(parent, 24, 48, 608, 84, 0xEAF2ED);
    text(parent, "卫星数量", 40, 58, &ui_font_cn, muted);
    satellites_label = text(parent, "--", 40, 87, &lv_font_montserrat_28, teal);
    text(parent, "定位精度", 242, 58, &ui_font_cn, muted);
    accuracy_label = text(parent, "--", 242, 87, &lv_font_montserrat_28, ink);
    text(parent, "数据年龄", 444, 58, &ui_font_cn, muted);
    age_label = text(parent, "--", 444, 91, &lv_font_montserrat_20, ink);
    text(parent, "纬度", 24, 150, &ui_font_cn, muted);
    latitude_label = text(parent, "--", 92, 150, &lv_font_montserrat_20, ink);
    text(parent, "经度", 336, 150, &ui_font_cn, muted);
    longitude_label = text(parent, "--", 404, 150, &lv_font_montserrat_20, ink);
    text(parent, "高程", 24, 195, &ui_font_cn, muted);
    altitude_label = text(parent, "--", 92, 195, &lv_font_montserrat_20, ink);
    text(parent, "WGS 84", 524, 199, &lv_font_montserrat_14, muted);
    divider(parent, 24, 226, 608, 1);
    text(parent, "航行数据", 24, 234, &ui_font_cn, ink);
    text(parent, "船速", 24, 265, &ui_font_cn, muted);
    text(parent, "航向", 239, 265, &ui_font_cn, muted);
    text(parent, "船艏向", 450, 265, &ui_font_cn, muted);
    speed_unit_label = text(parent, "kn", 150, 270, &lv_font_montserrat_14, teal);
    text(parent, "COG / deg", 324, 270, &lv_font_montserrat_14, muted);
    text(parent, "HDG / deg", 546, 270, &lv_font_montserrat_14, muted);
    speed_label = text(parent, "--", 24, 294, &lv_font_montserrat_40, teal);
    course_label = text(parent, "--", 239, 294, &lv_font_montserrat_40, ink);
    heading_label = text(parent, "--", 450, 294, &lv_font_montserrat_40, ink);
    divider(parent, 215, 267, 1, 64);
    divider(parent, 427, 267, 1, 64);
    divider(parent, 24, 345, 608, 1);
    text(parent, "横摇", 24, 360, &ui_font_cn, muted);
    roll_label = text(parent, "--", 83, 356, &lv_font_montserrat_28, teal);
    text(parent, "deg", 197, 368, &lv_font_montserrat_14, muted);
    text(parent, "纵摇", 260, 360, &ui_font_cn, muted);
    pitch_label = text(parent, "--", 319, 356, &lv_font_montserrat_28, teal);
    text(parent, "deg", 426, 368, &lv_font_montserrat_14, muted);
    attitude_status_label = text(parent, "姿态未连接", 506, 362, &ui_font_cn, muted);
}

/* 创建船体页及周围读数，并注册航向刻度和模型的绘制回调。 */
static void build_vessel(lv_obj_t *parent)
{
    text(parent, "航向", 24, 8, &ui_font_cn, ink);
    vessel_course_label = text(parent, "COG -- deg", 223, 8, &lv_font_montserrat_20, ink);
    vessel_source_label = text(parent, "", 500, 8, &ui_font_cn, muted);
    vessel_compass = surface(parent, 24, 38, 608, 52, 0xF9FBF8);
    lv_obj_add_event_cb(vessel_compass, draw_course_tape, LV_EVENT_DRAW_MAIN, NULL);
    vessel = surface(parent, 24, 96, 608, 300, 0xF9FBF8);
    lv_obj_add_event_cb(vessel, draw_vessel, LV_EVENT_DRAW_MAIN, NULL);
    text(vessel, "横摇", 12, 18, &ui_font_cn, muted);
    text(vessel, "ROLL", 12, 46, &lv_font_montserrat_14, muted);
    vessel_roll_label = text(vessel, "-- deg", 12, 67, &lv_font_montserrat_20, teal);
    text(vessel, "纵摇", 468, 18, &ui_font_cn, muted);
    text(vessel, "PITCH", 468, 46, &lv_font_montserrat_14, muted);
    vessel_pitch_label = text(vessel, "-- deg", 468, 67, &lv_font_montserrat_20, teal);
    text(vessel, "船艏向", 456, 229, &ui_font_cn, muted);
    text(vessel, "HDG / deg", 456, 257, &lv_font_montserrat_14, muted);
    vessel_heading_label = text(vessel, "--", 456, 276, &lv_font_montserrat_20, teal);
    text(vessel, "内河货船", 12, 269, &ui_font_cn, muted);
}

/* 创建模拟开关和单位选择；协议“待接入”和 3.0 s 提示目前是固定文字。
 * 接入协议或修改超时后同步更新提示，实际通信参数不在此设置。
 */
static void build_settings(lv_obj_t *parent)
{
    text(parent, "信息设置", 24, 10, &ui_font_cn, ink);
    text(parent, "数据源", 24, 68, &ui_font_cn, muted);
    text(parent, "模拟数据", 24, 103, &ui_font_cn, ink);
    simulation_switch = lv_switch_create(parent);
    lv_obj_set_pos(simulation_switch, 547, 97);
    lv_obj_set_size(simulation_switch, 66, 34);
    lv_obj_set_style_bg_color(simulation_switch, lv_color_hex(teal), LV_PART_INDICATOR | LV_STATE_CHECKED);
    lv_obj_add_event_cb(simulation_switch, change_simulation, LV_EVENT_VALUE_CHANGED, NULL);
    divider(parent, 24, 155, 608, 1);
    text(parent, "显示单位", 24, 176, &ui_font_cn, muted);
    text(parent, "船速", 24, 214, &ui_font_cn, ink);
    lv_obj_t *units = lv_dropdown_create(parent);
    lv_obj_set_pos(units, 427, 203);
    lv_obj_set_size(units, 186, 44);
    lv_dropdown_set_options(units, "kn\nkm/h");
    lv_obj_set_style_text_font(units, &lv_font_montserrat_20, 0);
    lv_obj_add_event_cb(units, change_units, LV_EVENT_VALUE_CHANGED, NULL);
    divider(parent, 24, 266, 608, 1);
    text(parent, "通信接口", 24, 288, &ui_font_cn, muted);
    text(parent, "RS485", 427, 288, &lv_font_montserrat_20, ink);
    text(parent, "接收超时", 24, 330, &ui_font_cn, muted);
    text(parent, "3.0 s", 427, 330, &lv_font_montserrat_20, ink);
    text(parent, "协议", 24, 372, &ui_font_cn, muted);
    text(parent, "待接入", 427, 372, &ui_font_cn, 0xA66316);
}

/* 创建统一样式的操作按钮并绑定点击回调。 */
static lv_obj_t *command_button(lv_obj_t *parent, const char *caption, int x, int y, int width,
                                lv_event_cb_t callback)
{
    lv_obj_t *button = lv_button_create(parent);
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
    if (network_auto != NULL) lv_obj_remove_state(network_auto, LV_STATE_CHECKED);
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
    lv_obj_delete_async(input_dialog);
    input_dialog = NULL;
    input_editor = NULL;
    input_target = NULL;
}

/* 打开 LVGL 触摸键盘；真实触摸驱动接好后可复用，无需直接读取触摸芯片。 */
static void open_input(lv_event_t *event)
{
    if (input_dialog != NULL) return;
    input_target = lv_event_get_target_obj(event);
    input_dialog = surface(lv_layer_top(), 0, 0, 800, 480, 0xF9FBF8);
    lv_obj_set_style_bg_color(input_dialog, lv_color_hex(0xE4EEF3), 0);
    lv_obj_set_style_bg_opa(input_dialog, 245, 0);
    text(input_dialog, input_target == wifi_password ? "仿真热点密码" :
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

/* 把适配层结果转为中文提示；未来接真实网络时需扩展错误码并去掉模拟措辞。 */
static const char *network_message(network_result_t result)
{
    switch (result) {
        case NETWORK_OK: return "模拟发送完成";
        case NETWORK_BUSY: return "请先断开或等待操作完成";
        case NETWORK_BAD_AP: return "请先扫描并选择热点";
        case NETWORK_BAD_PASSWORD: return "仿真密码需为 8-63 字节";
        case NETWORK_BAD_IP: return "请输入有效的单播 IPv4";
        case NETWORK_BAD_PORT: return "端口范围为 1-65535";
        case NETWORK_NO_FIELDS: return "请至少选择一个数据字段";
        case NETWORK_NO_LINK: return "请先连接仿真热点";
        case NETWORK_NO_DATA: return "所选数据未就绪或已超时";
        default: return "报文生成失败";
    }
}

/* 发起异步式扫描请求；实际实现位于 network_scan，不能在点击回调里等待。 */
static void scan_wifi(lv_event_t *event)
{
    (void)event;
    network_result_t result = network_scan(lv_tick_get());
    if (result != NETWORK_OK) lv_label_set_text(wifi_status_label, network_message(result));
}

/* 发起连接、取消或断开，停止自动发送并清除输入密码；当前仅仿真。 */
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
    else lv_obj_remove_state(wifi_password, LV_STATE_DISABLED);
}

/* 汇总目标和勾选字段，把有效测量缓存交给 network_send；当前只生成模拟报文。
 * 真实传输应在网络适配层异步完成，不能在这里阻塞界面等待 socket。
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
    lv_label_set_text_fmt(network_count_label, "SIM %lu / %u bytes", (unsigned long)state->packets, (unsigned int)state->last_size);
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
    automatic_send = lv_obj_has_state(lv_event_get_target_obj(event), LV_STATE_CHECKED);
    if (automatic_send) send_packet();
    else lv_label_set_text(network_result_label, "发送已停止");
}

/* 异步销毁报文预览弹窗，避免在事件处理期间立即删除当前控件。 */
static void close_packet(lv_event_t *event)
{
    lv_obj_delete_async(lv_obj_get_parent(lv_event_get_target_obj(event)));
}

/* 显示最近一次模拟成功的目标与 JSON；不代表网络送达或接收方确认。 */
static void show_packet(lv_event_t *event)
{
    (void)event;
    const network_status_t *state = network_status();
    lv_obj_t *dialog = surface(lv_layer_top(), 0, 0, 800, 480, 0xF9FBF8);
    lv_obj_set_style_bg_color(dialog, lv_color_hex(0xE4EEF3), 0);
    lv_obj_set_style_bg_opa(dialog, 245, 0);
    text(dialog, "最近模拟报文", 24, 20, &ui_font_cn, ink);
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
    text(dialog, "仿真模式 · 无网络流量", 24, 441, &ui_font_cn, muted);
}

/* 切换热点连接/数据发送面板，并清除密码输入。 */
static void switch_wifi_panel(lv_event_t *event)
{
    uint32_t selected = lv_buttonmatrix_get_selected_button(lv_event_get_target_obj(event));
    if (selected > 1) return;
    for (uint32_t index = 0; index < 2; ++index) {
        if (index == selected) lv_obj_remove_flag(wifi_panels[index], LV_OBJ_FLAG_HIDDEN);
        else lv_obj_add_flag(wifi_panels[index], LV_OBJ_FLAG_HIDDEN);
    }
    lv_textarea_set_text(wifi_password, "");
}

/* 每 100 ms 推进网络适配层并刷新界面，按所选间隔触发周期发送。
 * 真机接入时读取网络任务事件/快照，不在 LVGL 回调里等待扫描或连接完成。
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
            char options[256] = "";
            size_t used = 0;
            for (size_t index = 0; index < state->ap_count; ++index) {
                const network_ap_t *ap = network_ap(index);
                used += (size_t)snprintf(options + used, sizeof(options) - used, "%s%s   %d dBm   %s",
                    index == 0 ? "" : "\n", ap->ssid, ap->rssi, ap->secured ? "WPA2" : "OPEN");
            }
            lv_dropdown_set_options(wifi_ap_dropdown, state->ap_count != 0 ? options : "请先扫描");
        }
        const bool busy = state->state == NETWORK_SCANNING || state->state == NETWORK_CONNECTING;
        if (state->state != NETWORK_OFFLINE) lv_obj_add_state(wifi_scan_button, LV_STATE_DISABLED);
        else lv_obj_remove_state(wifi_scan_button, LV_STATE_DISABLED);
        if (busy || state->state == NETWORK_CONNECTED || state->ap_count == 0) lv_obj_add_state(wifi_ap_dropdown, LV_STATE_DISABLED);
        else lv_obj_remove_state(wifi_ap_dropdown, LV_STATE_DISABLED);
        if (state->state == NETWORK_SCANNING || state->ap_count == 0) lv_obj_add_state(wifi_connect_button, LV_STATE_DISABLED);
        else lv_obj_remove_state(wifi_connect_button, LV_STATE_DISABLED);
        if (state->state == NETWORK_CONNECTED || busy) lv_obj_add_state(wifi_password, LV_STATE_DISABLED);
        else selected_ap(NULL);
        lv_label_set_text(wifi_connect_label, state->state == NETWORK_CONNECTED ? "断开" :
                          state->state == NETWORK_CONNECTING ? "取消" : "连接");
        if (state->state == NETWORK_CONNECTED) {
            lv_label_set_text_fmt(wifi_status_label, "模拟已连接  %s", network_ap((size_t)state->connected_ap)->ssid);
        } else lv_label_set_text(wifi_status_label, state->state == NETWORK_SCANNING ? "正在模拟扫描..." :
            state->state == NETWORK_CONNECTING ? "正在模拟连接..." : state->ap_count != 0 ? "扫描完成 · 未连接" : "未连接");
        previous = state->state;
        previous_count = state->ap_count;
    }
    if (automatic_send) {
        const uint32_t intervals[] = {1000, 2000, 5000, 10000};
        if (lv_tick_elaps(last_send_at) >= intervals[lv_dropdown_get_selected(network_interval)]) send_packet();
    }
}

/* 创建 Wi-Fi/发送页并初始化模拟后端；只接 RS485 时可保持不变。
 * 真正启用网络前需替换 network.c 后端，并同步本页及提示函数中的仿真标识。
 */
static void build_wifi(lv_obj_t *parent)
{
    network_init();
    text(parent, "Wi-Fi配置", 24, 10, &ui_font_cn, ink);
    text(parent, "仿真模式 · 无网络流量", 380, 12, &ui_font_cn, 0xA66316);
    lv_obj_t *tabs = lv_buttonmatrix_create(parent);
    static const char *tab_names[] = {"热点连接", "数据发送", ""};
    lv_buttonmatrix_set_map(tabs, tab_names);
    lv_buttonmatrix_set_button_ctrl_all(tabs, LV_BUTTONMATRIX_CTRL_CHECKABLE);
    lv_buttonmatrix_set_one_checked(tabs, true);
    lv_buttonmatrix_set_button_ctrl(tabs, 0, LV_BUTTONMATRIX_CTRL_CHECKED);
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
    glass_style(tabs, LV_RADIUS_CIRCLE, LV_PART_ITEMS | LV_STATE_CHECKED);
    lv_obj_set_style_bg_opa(tabs, 235, LV_PART_ITEMS | LV_STATE_CHECKED);
    lv_obj_set_style_text_color(tabs, lv_color_hex(teal), LV_PART_ITEMS | LV_STATE_CHECKED);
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
    text(connection, "仿真密码", 24, 142, &ui_font_cn, muted);
    wifi_password = input_field(connection, "", 144, 132, 296, 63);
    lv_textarea_set_password_mode(wifi_password, true);
    wifi_connect_button = command_button(connection, "连接", 462, 132, 170, connect_wifi);
    wifi_connect_label = lv_obj_get_child(wifi_connect_button, 0);
    divider(connection, 24, 205, 608, 1);
    text(connection, "网络接口", 24, 228, &ui_font_cn, muted);
    text(connection, "SIMULATOR", 424, 231, &lv_font_montserrat_20, ink);
    lv_obj_t *sender = wifi_panels[1];
    text(sender, "IP", 24, 13, &lv_font_montserrat_16, muted);
    network_ip = input_field(sender, "192.168.1.100", 54, 0, 220, 15);
    text(sender, "PORT", 288, 13, &lv_font_montserrat_14, muted);
    network_port = input_field(sender, "9000", 342, 0, 108, 5);
    network_protocol = lv_dropdown_create(sender);
    lv_obj_set_pos(network_protocol, 468, 0);
    lv_obj_set_size(network_protocol, 164, 42);
    lv_dropdown_set_options(network_protocol, "UDP\nTCP");
    const char *names[FIELD_COUNT] = {"卫星", "精度", "纬度", "经度", "高程", "船速", "航向", "船艏向", "横摇", "纵摇"};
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
    command_button(sender, "模拟发送", 450, 154, 182, manual_send);
    network_result_label = text(sender, "尚未发送", 24, 220, &ui_font_cn, muted);
    lv_obj_set_width(network_result_label, 408);
    network_count_label = text(sender, "SIM 0 / 0 bytes", 24, 273, &lv_font_montserrat_16, muted);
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
    lv_obj_t *screen = lv_screen_active();
    lv_obj_set_style_bg_color(screen, lv_color_hex(0xE9F1F8), 0);
    lv_obj_set_style_bg_grad_color(screen, lv_color_hex(0xC7E8E2), 0);
    lv_obj_set_style_bg_grad_dir(screen, LV_GRAD_DIR_VER, 0);
    lv_obj_set_style_text_color(screen, lv_color_hex(ink), 0);
    lv_obj_remove_flag(screen, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_t *wallpaper = lv_image_create(screen);
    lv_image_set_src(wallpaper, &ui_wallpaper);
    lv_image_set_scale(wallpaper, 512);
    lv_obj_center(wallpaper);
    lv_obj_remove_flag(wallpaper, LV_OBJ_FLAG_CLICKABLE);
    surface(screen, 24, 22, 4, 31, teal);
    text(screen, "船舶定位", 40, 14, &ui_font_cn, ink);
    text(screen, "MARINE / NAVIGATION", 40, 43, &lv_font_montserrat_14, muted);
    status_label = text(screen, "未连接", 493, 14, &ui_font_cn, muted);
    source_label = text(screen, "RS485 / NO SIGNAL", 448, 43, &lv_font_montserrat_14, muted);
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
    text(sidebar, "船载终端", 31, 26, &ui_font_cn, ink);
    const char *names[] = {"航行状态", "3D效果", "信息设置", "Wi-Fi配置"};
    const char *icons[] = {LV_SYMBOL_GPS, LV_SYMBOL_IMAGE, LV_SYMBOL_SETTINGS, LV_SYMBOL_WIFI};
    for (unsigned int index = 0; index < 4; ++index) {
        lv_obj_t *button = lv_button_create(sidebar);
        navigation_buttons[index] = button;
        lv_obj_set_pos(button, 8, 100 + (int)index * 100);
        lv_obj_set_size(button, 128, index == 3 ? 72 : 84);
        glass_style(button, 26, 0);
        lv_obj_set_style_shadow_width(button, 0, 0);
        lv_obj_set_style_pad_all(button, 0, 0);
        lv_obj_set_style_bg_opa(button, LV_OPA_TRANSP, 0);
        lv_obj_set_style_border_opa(button, LV_OPA_TRANSP, 0);
        glass_style(button, 26, LV_STATE_CHECKED);
        lv_obj_set_style_bg_opa(button, 200, LV_STATE_CHECKED);
        lv_obj_set_style_bg_grad_color(button, lv_color_hex(0xC0E7F4), LV_STATE_CHECKED);
        lv_obj_set_style_shadow_opa(button, 36, LV_STATE_CHECKED);
        lv_obj_set_style_bg_opa(button, 160, LV_STATE_PRESSED);
        lv_obj_set_style_text_color(button, lv_color_hex(muted), 0);
        lv_obj_set_style_text_color(button, lv_color_hex(0x087AA0), LV_STATE_CHECKED);
        lv_obj_t *icon = lv_label_create(button);
        lv_label_set_text(icon, icons[index]);
        lv_obj_set_style_text_font(icon, &lv_font_montserrat_24, 0);
        lv_obj_align(icon, LV_ALIGN_TOP_MID, 0, 12);
        lv_obj_t *label = lv_label_create(button);
        lv_label_set_text(label, names[index]);
        lv_obj_set_style_text_font(label, &ui_font_cn, 0);
        lv_obj_align(label, LV_ALIGN_BOTTOM_MID, 0, -12);
        lv_obj_add_event_cb(button, change_page, LV_EVENT_CLICKED, (void *)(uintptr_t)index);
    }
    lv_obj_add_state(navigation_buttons[0], LV_STATE_CHECKED);
    style_widgets(screen);
    lv_timer_create(poll_navigation, 200, NULL);
    refresh_values();
}