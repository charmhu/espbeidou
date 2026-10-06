#include <stdbool.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <SDL.h>
#include "lvgl.h"
#include "ui.h"
#include "network.h"

/* 【桌面测试专用】本文件依赖 SDL，不应直接编入 ESP-IDF 固件。
 * 真机入口由厂商板级例程提供；屏幕、触摸和 LVGL 就绪后调用 ui_init。
 */

/* 保存桌面截图，检查分辨率和非空画面；可选计算船体区域像素哈希。 */
static bool capture_frame(lv_display_t *display, const char *path, uint32_t *scene_hash)
{
    SDL_Renderer *renderer = lv_sdl_window_get_renderer(display);
    int width = 0;
    int height = 0;
    if (SDL_GetRendererOutputSize(renderer, &width, &height) != 0 ||
        width != 800 || height != 480) {
        return false;
    }
    SDL_Surface *surface = SDL_CreateRGBSurfaceWithFormat(0, width, height, 32, SDL_PIXELFORMAT_ARGB8888);
    if (surface == NULL) return false;
    bool valid = SDL_RenderReadPixels(renderer, NULL, surface->format->format,
                                     surface->pixels, surface->pitch) == 0;
    if (valid) {
        const uint32_t *pixels = surface->pixels;
        size_t different = 0;
        for (size_t index = 0; index < (size_t)width * (size_t)height; ++index) {
            if (pixels[index] != pixels[0]) ++different;
        }
        if (scene_hash != NULL) {
            *scene_hash = 2166136261u;
            size_t hull_pixels = 0;
            for (int row = 130; row < 407; ++row) {
                const uint32_t *scanline = (const uint32_t *)((const uint8_t *)surface->pixels + row * surface->pitch);
                for (int column = 24; column < 632; ++column) {
                    uint8_t red, green, blue;
                    SDL_GetRGB(scanline[column], surface->format, &red, &green, &blue);
                    if (blue > red + 35 && green > red + 20 && red < 100) ++hull_pixels;
                    *scene_hash = (*scene_hash ^ scanline[column]) * 16777619u;
                }
            }
            valid = hull_pixels > 300;
        }
        valid = valid && different > 10000 && SDL_SaveBMP(surface, path) == 0;
    }
    SDL_FreeSurface(surface);
    return valid;
}

/* 向 SDL 注入鼠标按下/抬起事件，不是硬件触摸驱动。 */
static bool send_click(lv_display_t *display, int x, int y, uint32_t event_type)
{
    SDL_Renderer *renderer = lv_sdl_window_get_renderer(display);
    SDL_Event event = {0};
    event.type = event_type;
    event.button.windowID = SDL_GetWindowID(SDL_RenderGetWindow(renderer));
    event.button.button = SDL_BUTTON_LEFT;
    event.button.state = event_type == SDL_MOUSEBUTTONDOWN ? SDL_PRESSED : SDL_RELEASED;
    event.button.x = x;
    event.button.y = y;
    return SDL_PushEvent(&event) == 1;
}

/* 递归检查可见标签是否超出父控件，供布局回归测试使用。 */
static bool labels_in_bounds(lv_obj_t *parent)
{
    lv_area_t bounds;
    lv_obj_get_coords(parent, &bounds);
    for (uint32_t index = 0; index < lv_obj_get_child_count(parent); ++index) {
        lv_obj_t *child = lv_obj_get_child(parent, (int32_t)index);
        if (lv_obj_has_flag(child, LV_OBJ_FLAG_HIDDEN)) continue;
        if (lv_obj_check_type(child, &lv_label_class)) {
            lv_area_t area;
            lv_obj_get_coords(child, &area);
            if (area.x1 < bounds.x1 || area.x2 > bounds.x2 || area.y1 < bounds.y1 || area.y2 > bounds.y2) {
                fprintf(stderr, "Label outside parent: %s\n", lv_label_get_text(child));
                return false;
            }
        }
        if (!labels_in_bounds(child)) return false;
    }
    return true;
}

/* 查找指定可见文字，验证连接状态及读数是否已刷新。 */
static bool contains_label(lv_obj_t *parent, const char *value)
{
    if (lv_obj_has_flag(parent, LV_OBJ_FLAG_HIDDEN)) return false;
    if (lv_obj_check_type(parent, &lv_label_class) && strcmp(lv_label_get_text(parent), value) == 0) return true;
    for (uint32_t index = 0; index < lv_obj_get_child_count(parent); ++index) {
        if (contains_label(lv_obj_get_child(parent, (int32_t)index), value)) return true;
    }
    return false;
}

/* 查找第一个可见下拉框，供桌面测试选择单位或网络参数。 */
static lv_obj_t *find_dropdown(lv_obj_t *parent)
{
    if (lv_obj_has_flag(parent, LV_OBJ_FLAG_HIDDEN)) return NULL;
    if (lv_obj_check_type(parent, &lv_dropdown_class)) return parent;
    for (uint32_t index = 0; index < lv_obj_get_child_count(parent); ++index) {
        lv_obj_t *found = find_dropdown(lv_obj_get_child(parent, (int32_t)index));
        if (found != NULL) return found;
    }
    return NULL;
}

/* 分阶段测试页面切换、模拟数据、单位换算、非法值拒绝及独立超时。
 * 直接注入结构体只测试 UI 数据入口，不验证 UART、RS485 电气或帧解析。
 */
static bool test_step(lv_display_t *display, unsigned int stage)
{
    static uint32_t first_scene_hash;
    static int option_x;
    static int option_y;
    uint32_t second_scene_hash;
    navigation_data_t sample = {
        .satellites = 18, .latitude_deg = -33.8568, .longitude_deg = 151.2153,
        .accuracy_m = 0.45f, .altitude_m = -2.0f, .speed_knots = 12.5f,
        .course_deg = 359.9f, .heading_deg = 0.0f
    };
    attitude_data_t attitude_sample = {.roll_deg = -12.5f, .pitch_deg = 4.25f};
    switch (stage) {
        case 0:
            return !ui_is_simulation() && ui_get_navigation() == NULL &&
                   labels_in_bounds(lv_screen_active()) &&
                   capture_frame(display, "preview-disconnected.bmp", NULL);
        case 1: return send_click(display, 728, 342, SDL_MOUSEBUTTONDOWN);
        case 2: return send_click(display, 728, 342, SDL_MOUSEBUTTONUP);
        case 3:
            return ui_get_page() == UI_SETTINGS && labels_in_bounds(lv_screen_active()) &&
                   capture_frame(display, "preview-settings.bmp", NULL) &&
                   send_click(display, 580, 193, SDL_MOUSEBUTTONDOWN);
        case 4: return send_click(display, 580, 193, SDL_MOUSEBUTTONUP);
        case 5:
            return ui_is_simulation() && ui_get_navigation() != NULL &&
                   send_click(display, 728, 142, SDL_MOUSEBUTTONDOWN);
        case 6: return send_click(display, 728, 142, SDL_MOUSEBUTTONUP);
        case 7:
            return ui_get_page() == UI_NAVIGATION && ui_get_navigation() != NULL &&
                   ui_get_attitude() != NULL && contains_label(lv_screen_active(), "姿态模拟") &&
                   ui_get_navigation()->satellites == 24 && contains_label(lv_screen_active(), "模拟数据") &&
                   labels_in_bounds(lv_screen_active()) && capture_frame(display, "preview-navigation.bmp", NULL);
        case 8: return send_click(display, 728, 242, SDL_MOUSEBUTTONDOWN);
        case 9: return send_click(display, 728, 242, SDL_MOUSEBUTTONUP);
        case 10:
            return ui_get_page() == UI_VESSEL && labels_in_bounds(lv_screen_active()) &&
                   capture_frame(display, "preview-vessel.bmp", &first_scene_hash);
        case 11: return true;
        case 12:
            return capture_frame(display, "preview-vessel-motion.bmp", &second_scene_hash) &&
                   first_scene_hash != second_scene_hash;
        case 13: return send_click(display, 728, 342, SDL_MOUSEBUTTONDOWN);
        case 14: return send_click(display, 728, 342, SDL_MOUSEBUTTONUP);
        case 15: return send_click(display, 520, 304, SDL_MOUSEBUTTONDOWN);
        case 16: return send_click(display, 520, 304, SDL_MOUSEBUTTONUP);
        case 17: {
            lv_obj_t *dropdown = find_dropdown(lv_screen_active());
            if (dropdown == NULL || !lv_dropdown_is_open(dropdown)) return false;
            lv_obj_t *list = lv_dropdown_get_list(dropdown);
            lv_area_t area;
            lv_obj_get_coords(list, &area);
            option_x = area.x1 + 40;
            option_y = area.y2 - 18;
            return send_click(display, option_x, option_y, SDL_MOUSEBUTTONDOWN);
        }
        case 18: return send_click(display, option_x, option_y, SDL_MOUSEBUTTONUP);
        case 19: return send_click(display, 728, 142, SDL_MOUSEBUTTONDOWN);
        case 20: return send_click(display, 728, 142, SDL_MOUSEBUTTONUP);
        case 21: {
            char expected[32];
            const navigation_data_t *data = ui_get_navigation();
            if (data == NULL) return false;
            snprintf(expected, sizeof(expected), "%.1f", (double)data->speed_knots * 1.852);
            return contains_label(lv_screen_active(), "km/h") && contains_label(lv_screen_active(), expected) &&
                   labels_in_bounds(lv_screen_active()) &&
                   capture_frame(display, "preview-navigation-kmh.bmp", NULL);
        }
        case 22: return send_click(display, 728, 342, SDL_MOUSEBUTTONDOWN);
        case 23: return send_click(display, 728, 342, SDL_MOUSEBUTTONUP);
        case 24: return send_click(display, 580, 193, SDL_MOUSEBUTTONDOWN);
        case 25: return send_click(display, 580, 193, SDL_MOUSEBUTTONUP);
        case 26:
            return !ui_is_simulation() && ui_get_navigation() == NULL && ui_get_attitude() == NULL &&
                   ui_receive_navigation(&sample) && ui_receive_attitude(&attitude_sample);
        case 27:
            sample.latitude_deg = NAN;
            attitude_sample.roll_deg = NAN;
            if (ui_receive_attitude(&attitude_sample)) return false;
            attitude_sample.roll_deg = 181;
            if (ui_receive_attitude(&attitude_sample)) return false;
            attitude_sample.roll_deg = 0;
            attitude_sample.pitch_deg = 91;
            return !ui_receive_attitude(&attitude_sample) && ui_get_attitude()->roll_deg == -12.5f &&
                   !ui_receive_navigation(&sample) && ui_get_navigation() != NULL &&
                   ui_get_navigation()->satellites == 18 &&
                   send_click(display, 728, 142, SDL_MOUSEBUTTONDOWN);
        case 28: return send_click(display, 728, 142, SDL_MOUSEBUTTONUP);
        case 29:
            return ui_get_navigation() != NULL && contains_label(lv_screen_active(), "已连接") &&
                   contains_label(lv_screen_active(), "姿态已连接") && contains_label(lv_screen_active(), "-12.5") &&
                   contains_label(lv_screen_active(), "33.856800 S") &&
                   contains_label(lv_screen_active(), "151.215300 E") &&
                   labels_in_bounds(lv_screen_active()) &&
                   capture_frame(display, "preview-connected.bmp", NULL) && ui_receive_navigation(&sample);
        case 38:
            return ui_get_navigation() != NULL && ui_get_attitude() == NULL &&
                   contains_label(lv_screen_active(), "姿态未连接");
        case 30: case 31: case 32: case 33: case 34: case 35: case 36: case 37: case 39:
            return true;
        case 40:
            return ui_get_navigation() == NULL && contains_label(lv_screen_active(), "未连接") &&
                   contains_label(lv_screen_active(), "--") && capture_frame(display, "preview-timeout.bmp", NULL);
        case 41: {
            SDL_Event quit = {0};
            quit.type = SDL_QUIT;
            return SDL_PushEvent(&quit) == 1;
        }
        default: return true;
    }
}

/* 在给定毫秒数内推进桌面 LVGL 循环；有等待，仅用于测试而非 UI 回调。 */
static void pump_ui(uint32_t duration)
{
    uint32_t started = SDL_GetTicks();
    while (SDL_GetTicks() - started < duration) {
        lv_timer_handler();
        SDL_Delay(5);
    }
}

/* 模拟一次完整点击，并给界面留出处理时间。 */
static bool click_at(lv_display_t *display, int x, int y)
{
    if (!send_click(display, x, y, SDL_MOUSEBUTTONDOWN)) return false;
    pump_ui(100);
    if (!send_click(display, x, y, SDL_MOUSEBUTTONUP)) return false;
    pump_ui(200);
    return true;
}

/* 递归按控件类型和剩余序号查找对象，跳过隐藏分支。 */
static lv_obj_t *find_type(lv_obj_t *parent, const lv_obj_class_t *type, unsigned int *remaining)
{
    if (lv_obj_has_flag(parent, LV_OBJ_FLAG_HIDDEN)) return NULL;
    if (lv_obj_check_type(parent, type)) {
        if (*remaining == 0) return parent;
        --*remaining;
    }
    for (uint32_t index = 0; index < lv_obj_get_child_count(parent); ++index) {
        lv_obj_t *found = find_type(lv_obj_get_child(parent, (int32_t)index), type, remaining);
        if (found != NULL) return found;
    }
    return NULL;
}

/* 返回指定类型的第 index 个可见控件，序号从 0 开始。 */
static lv_obj_t *typed_widget(lv_obj_t *parent, const lv_obj_class_t *type, unsigned int index)
{
    return find_type(parent, type, &index);
}

/* 测试软键盘边界、数字键点击、文本写入和确认关闭。 */
static bool edit_input(lv_display_t *display, int x, int y, const char *value)
{
    if (!click_at(display, x, y)) return false;
    lv_obj_t *editor = typed_widget(lv_layer_top(), &lv_textarea_class, 0);
    lv_obj_t *keyboard = typed_widget(lv_layer_top(), &lv_keyboard_class, 0);
    if (editor == NULL || keyboard == NULL) return false;
    lv_area_t keyboard_area;
    lv_obj_get_coords(keyboard, &keyboard_area);
    if (keyboard_area.x1 < 0 || keyboard_area.x2 >= 800 || keyboard_area.y1 < 110 || keyboard_area.y2 >= 480) return false;
    lv_textarea_set_text(editor, "");
    if (!click_at(display, keyboard_area.x1 + 80, keyboard_area.y1 + 45) ||
        strcmp(lv_textarea_get_text(editor), "1") != 0) return false;
    lv_textarea_set_text(editor, value);
    if (strcmp(lv_textarea_get_text(editor), value) != 0) return false;
    pump_ui(100);
    if (strcmp(value, "192.168.50.8") == 0 && !capture_frame(display, "preview-network-keyboard.bmp", NULL)) return false;
    lv_obj_send_event(keyboard, LV_EVENT_READY, NULL);
    pump_ui(150);
    return typed_widget(lv_layer_top(), &lv_keyboard_class, 0) == NULL;
}

#define NETWORK_CHECK(expression) do { if (!(expression)) { fprintf(stderr, "FAIL: network UI line %d: %s\n", __LINE__, #expression); return false; } } while (0)

/* 验证模拟 Wi-Fi、输入校验和报文预览；不连接真实热点或发送网络流量。 */
static bool test_network_ui(lv_display_t *display)
{
    pump_ui(250);
    NETWORK_CHECK(click_at(display, 728, 342));
    NETWORK_CHECK(click_at(display, 580, 193));
    NETWORK_CHECK(ui_is_simulation() && ui_get_attitude() != NULL);
    NETWORK_CHECK(click_at(display, 728, 436));
    NETWORK_CHECK(ui_get_page() == UI_WIFI && labels_in_bounds(lv_screen_active()));
    NETWORK_CHECK(click_at(display, 90, 198));
    NETWORK_CHECK(network_status()->state == NETWORK_SCANNING);
    pump_ui(600);
    NETWORK_CHECK(network_status()->ap_count == 3);
    NETWORK_CHECK(click_at(display, 300, 263));
    lv_obj_t *dropdown = find_dropdown(lv_screen_active());
    NETWORK_CHECK(dropdown != NULL && lv_dropdown_is_open(dropdown));
    lv_area_t area;
    lv_obj_get_coords(lv_dropdown_get_list(dropdown), &area);
    NETWORK_CHECK(click_at(display, area.x1 + 100, area.y2 - 18));
    NETWORK_CHECK(lv_dropdown_get_selected(dropdown) == 2);
    NETWORK_CHECK(click_at(display, 540, 329));
    NETWORK_CHECK(network_status()->state == NETWORK_CONNECTING);
    pump_ui(850);
    NETWORK_CHECK(network_status()->state == NETWORK_CONNECTED && network_status()->connected_ap == 2);
    NETWORK_CHECK(labels_in_bounds(lv_screen_active()) && capture_frame(display, "preview-wifi-connected.bmp", NULL));
    NETWORK_CHECK(click_at(display, 477, 149));
    NETWORK_CHECK(labels_in_bounds(lv_screen_active()));
    NETWORK_CHECK(edit_input(display, 170, 197, "999.1.1.1"));
    NETWORK_CHECK(click_at(display, 540, 351));
    NETWORK_CHECK(network_status()->packets == 0 && contains_label(lv_screen_active(), "请输入有效的单播 IPv4"));
    NETWORK_CHECK(edit_input(display, 170, 197, "192.168.50.8"));
    NETWORK_CHECK(edit_input(display, 392, 197, "5500"));
    NETWORK_CHECK(click_at(display, 540, 351));
    NETWORK_CHECK(network_status()->packets == 1 && network_status()->last_target.port == 5500 &&
                  strcmp(network_status()->last_target.ip, "192.168.50.8") == 0 &&
                  network_status()->last_target.protocol == NETWORK_UDP &&
                  strstr(network_status()->last_packet, "roll_deg") != NULL &&
                  strstr(network_status()->last_packet, "pitch_deg") != NULL);
    NETWORK_CHECK(labels_in_bounds(lv_screen_active()) && capture_frame(display, "preview-network-udp.bmp", NULL));
    NETWORK_CHECK(click_at(display, 540, 442));
    NETWORK_CHECK(capture_frame(display, "preview-network-packet.bmp", NULL));
    NETWORK_CHECK(click_at(display, 720, 35));
    NETWORK_CHECK(click_at(display, 540, 197));
    dropdown = find_dropdown(lv_screen_active());
    NETWORK_CHECK(dropdown != NULL && lv_dropdown_is_open(dropdown));
    lv_obj_get_coords(lv_dropdown_get_list(dropdown), &area);
    NETWORK_CHECK(click_at(display, area.x1 + 40, area.y2 - 18));
    NETWORK_CHECK(lv_dropdown_get_selected(dropdown) == 1);
    NETWORK_CHECK(click_at(display, 540, 351));
    NETWORK_CHECK(network_status()->packets == 2 && network_status()->last_target.protocol == NETWORK_TCP &&
                  network_status()->last_packet[network_status()->last_size - 1] == '\n');
    for (unsigned int index = 0; index < FIELD_COUNT; ++index) {
        lv_obj_t *checkbox = typed_widget(lv_screen_active(), &lv_checkbox_class, index);
        NETWORK_CHECK(checkbox != NULL);
        if (index != FIELD_ROLL) {
            lv_obj_remove_state(checkbox, LV_STATE_CHECKED);
            lv_obj_send_event(checkbox, LV_EVENT_VALUE_CHANGED, NULL);
        }
    }
    NETWORK_CHECK(click_at(display, 540, 351));
    NETWORK_CHECK(network_status()->packets == 3 && strstr(network_status()->last_packet, "roll_deg") != NULL &&
                  strstr(network_status()->last_packet, "pitch_deg") == NULL && strstr(network_status()->last_packet, "latitude_deg") == NULL);
    NETWORK_CHECK(click_at(display, 115, 352));
    uint32_t packets = network_status()->packets;
    pump_ui(1200);
    NETWORK_CHECK(network_status()->packets > packets);
    NETWORK_CHECK(edit_input(display, 392, 197, "65535"));
    packets = network_status()->packets;
    pump_ui(1300);
    NETWORK_CHECK(network_status()->packets == packets);
    NETWORK_CHECK(click_at(display, 540, 351));
    NETWORK_CHECK(network_status()->last_target.port == 65535);
    NETWORK_CHECK(capture_frame(display, "preview-network-tcp.bmp", NULL));
    NETWORK_CHECK(click_at(display, 170, 197));
    lv_obj_t *editor = typed_widget(lv_layer_top(), &lv_textarea_class, 0);
    lv_obj_t *keyboard = typed_widget(lv_layer_top(), &lv_keyboard_class, 0);
    NETWORK_CHECK(editor != NULL && keyboard != NULL);
    lv_textarea_set_text(editor, "10.0.0.1");
    lv_obj_send_event(keyboard, LV_EVENT_CANCEL, NULL);
    pump_ui(150);
    editor = typed_widget(lv_screen_active(), &lv_textarea_class, 0);
    NETWORK_CHECK(editor != NULL && strcmp(lv_textarea_get_text(editor), "192.168.50.8") == 0);
    NETWORK_CHECK(click_at(display, 175, 149));
    NETWORK_CHECK(click_at(display, 540, 329));
    NETWORK_CHECK(network_status()->state == NETWORK_OFFLINE);
    NETWORK_CHECK(click_at(display, 477, 149));
    packets = network_status()->packets;
    NETWORK_CHECK(click_at(display, 540, 351));
    NETWORK_CHECK(network_status()->packets == packets && contains_label(lv_screen_active(), "请先连接仿真热点"));
    puts("PASS: simulated Wi-Fi scan/connect/disconnect, input keyboard, IPv4/port validation, UDP/TCP, fields, JSON preview, periodic send/stop.");
    return true;
}

/* 读取指定矩形区域像素；成功返回的 SDL_Surface 由调用者释放。 */
static SDL_Surface *capture_region(lv_display_t *display, SDL_Rect region)
{
    SDL_Surface *surface = SDL_CreateRGBSurfaceWithFormat(0, region.w, region.h, 32, SDL_PIXELFORMAT_ARGB8888);
    if (surface == NULL) return NULL;
    if (SDL_RenderReadPixels(lv_sdl_window_get_renderer(display), &region, surface->format->format,
                             surface->pixels, surface->pitch) != 0) {
        SDL_FreeSurface(surface);
        return NULL;
    }
    return surface;
}

/* 计算区域像素哈希，用于判断航向变化是否只影响预期区域。 */
static uint32_t region_hash(lv_display_t *display, SDL_Rect region)
{
    SDL_Surface *surface = capture_region(display, region);
    if (surface == NULL) return 0;
    uint32_t hash = 2166136261u;
    for (int row = 0; row < surface->h; ++row) {
        const uint32_t *pixels = (const uint32_t *)((const uint8_t *)surface->pixels + row * surface->pitch);
        for (int column = 0; column < surface->w; ++column) hash = (hash ^ pixels[column]) * 16777619u;
    }
    SDL_FreeSurface(surface);
    return hash;
}

#define VESSEL_CHECK(expression) do { if (!(expression)) { fprintf(stderr, "FAIL: vessel UI line %d: %s\n", __LINE__, #expression); return false; } } while (0)

/* 验证北向环绕、COG/HDG 独立驱动、四个朝向及姿态/定位独立超时。 */
static bool test_vessel_ui(lv_display_t *display)
{
    pump_ui(250);
    VESSEL_CHECK(click_at(display, 728, 242));
    VESSEL_CHECK(ui_get_page() == UI_VESSEL && contains_label(lv_screen_active(), "COG -- deg") &&
                 contains_label(lv_screen_active(), "-- deg") && labels_in_bounds(lv_screen_active()));
    VESSEL_CHECK(capture_frame(display, "preview-vessel-no-data.bmp", NULL));
    navigation_data_t navigation = {.satellites = 20, .latitude_deg = 31, .longitude_deg = 121,
        .accuracy_m = 0.3f, .altitude_m = 4, .speed_knots = 8, .course_deg = 359.9f, .heading_deg = 85};
    attitude_data_t sample = {.roll_deg = -12.5f, .pitch_deg = 4.25f};
    VESSEL_CHECK(ui_receive_navigation(&navigation) && ui_receive_attitude(&sample));
    pump_ui(250);
    VESSEL_CHECK(contains_label(lv_screen_active(), "COG 359.9 deg") && contains_label(lv_screen_active(), "085.0") &&
                 contains_label(lv_screen_active(), "-12.5 deg") && contains_label(lv_screen_active(), "+4.2 deg"));
    VESSEL_CHECK(capture_frame(display, "preview-vessel-north.bmp", NULL));
    const SDL_Rect model_region = {24, 176, 608, 300};
    const SDL_Rect compass_region = {24, 118, 608, 52};
    uint32_t model_hash = region_hash(display, model_region);
    SDL_Surface *before = capture_region(display, compass_region);
    VESSEL_CHECK(before != NULL && model_hash != 0);
    navigation.course_deg = 0.1f;
    bool updated = ui_receive_navigation(&navigation);
    pump_ui(250);
    SDL_Surface *after = capture_region(display, compass_region);
    size_t differences = 0;
    if (after != NULL) {
        for (int row = 0; row < before->h; ++row) {
            const uint32_t *old_pixels = (const uint32_t *)((const uint8_t *)before->pixels + row * before->pitch);
            const uint32_t *new_pixels = (const uint32_t *)((const uint8_t *)after->pixels + row * after->pitch);
            for (int column = 0; column < before->w; ++column) {
                if (old_pixels[column] != new_pixels[column]) ++differences;
            }
        }
    }
    bool wrap_ok = updated && after != NULL && differences < 6000;
    SDL_FreeSurface(before);
    SDL_FreeSurface(after);
    VESSEL_CHECK(wrap_ok && contains_label(lv_screen_active(), "COG 000.1 deg") &&
                 region_hash(display, model_region) == model_hash);
    VESSEL_CHECK(capture_frame(display, "preview-vessel-north-wrap.bmp", NULL));
    uint32_t compass_hash = region_hash(display, compass_region);
    navigation.heading_deg = 175;
    VESSEL_CHECK(ui_receive_navigation(&navigation));
    pump_ui(250);
    VESSEL_CHECK(region_hash(display, compass_region) == compass_hash &&
                 region_hash(display, model_region) != model_hash && contains_label(lv_screen_active(), "175.0"));
    model_hash = region_hash(display, model_region);
    navigation.course_deg = 30;
    VESSEL_CHECK(ui_receive_navigation(&navigation));
    pump_ui(250);
    VESSEL_CHECK(region_hash(display, compass_region) != compass_hash && region_hash(display, model_region) == model_hash);
    const float courses[] = {0, 90, 180, 270};
    const char *screenshots[] = {"preview-vessel-hdg-north.bmp", "preview-vessel-hdg-east.bmp",
                                "preview-vessel-hdg-south.bmp", "preview-vessel-hdg-west.bmp"};
    for (size_t index = 0; index < 4; ++index) {
        navigation.heading_deg = courses[index];
        navigation.course_deg = courses[index];
        VESSEL_CHECK(ui_receive_navigation(&navigation) && ui_receive_attitude(&sample));
        pump_ui(250);
        VESSEL_CHECK(labels_in_bounds(lv_screen_active()) && capture_frame(display, screenshots[index], NULL));
    }
    pump_ui(2400);
    VESSEL_CHECK(ui_receive_navigation(&navigation));
    pump_ui(600);
    VESSEL_CHECK(ui_get_navigation() != NULL && ui_get_attitude() == NULL &&
                 contains_label(lv_screen_active(), "-- deg") && contains_label(lv_screen_active(), "COG 270.0 deg"));
    VESSEL_CHECK(capture_frame(display, "preview-vessel-attitude-timeout.bmp", NULL));
    pump_ui(2550);
    VESSEL_CHECK(ui_get_navigation() == NULL && contains_label(lv_screen_active(), "COG -- deg") &&
                 contains_label(lv_screen_active(), "--"));
    puts("PASS: river vessel, compass north wrap, independent COG/HDG rendering, four headings, attitude readouts and independent timeouts.");
    return true;
}

/* 【硬件移植：替换入口，不照搬】这是 Windows/SDL 启动和测试分发函数。
 * ESP-IDF 中应使用板级 app_main 初始化显示、触摸、LVGL 及 UART/RS485，
 * 然后按厂商 LVGL 锁约定调用 ui_init；板级移植层负责毫秒时基和任务调度。
 * 不要复制 SDL_GetTicks、鼠标键盘创建或 SDL_Delay；若板级已有 LVGL 任务，
 * 不要再启动第二个 lv_timer_handler 循环，以免并发访问 LVGL。
 */
int main(int argc, char *argv[])
{
    const bool smoke_test = argc == 2 && strcmp(argv[1], "--smoke-test") == 0;
    const bool network_test = argc == 2 && strcmp(argv[1], "--network-test") == 0;
    const bool vessel_test = argc == 2 && strcmp(argv[1], "--vessel-test") == 0;
    if ((smoke_test || network_test) && !network_self_test()) {
        fprintf(stderr, "FAIL: simulated network adapter tests\n");
        return 1;
    }
    if (argc > 1 && !smoke_test && !network_test && !vessel_test) {
        fprintf(stderr, "Usage: lcd7_preview [--smoke-test | --network-test | --vessel-test]\n");
        return 1;
    }
    SDL_SetMainReady();
    lv_init();
    lv_tick_set_cb(SDL_GetTicks);

    lv_display_t *display = lv_sdl_window_create(800, 480);
    if (display == NULL) {
        fprintf(stderr, "Display creation failed: %s\n", SDL_GetError());
        return 1;
    }
    lv_sdl_window_set_title(display, "ESP32-S3-Touch-LCD-7 | LVGL 9.3 | 800 x 480");
    lv_sdl_window_set_resizeable(display, false);

    lv_group_t *group = lv_group_create();
    lv_group_set_default(group);
    lv_indev_t *mouse = lv_sdl_mouse_create();
    lv_indev_set_display(mouse, display);
    lv_indev_t *keyboard = lv_sdl_keyboard_create();
    lv_indev_set_group(keyboard, group);
    lv_indev_t *wheel = lv_sdl_mousewheel_create();
    lv_indev_set_group(wheel, group);

    ui_init();
    if (network_test || vessel_test) {
        bool passed = vessel_test ? test_vessel_ui(display) : test_network_ui(display);
        if (lv_is_initialized()) lv_deinit();
        SDL_Quit();
        return passed ? 0 : 1;
    }
    const uint32_t started = SDL_GetTicks();
    unsigned int test_stage = 0;
    int result = 0;
    while (lv_display_get_next(NULL) != NULL) {
        uint32_t delay = lv_timer_handler();
        if (smoke_test) {
            const uint32_t elapsed = SDL_GetTicks() - started;
            bool passed = true;
            if (test_stage < 42 && elapsed >= (test_stage + 1) * 300) {
                passed = test_step(display, test_stage);
                ++test_stage;
            }
            if (!passed || elapsed > 17000) {
                fprintf(stderr, "FAIL: desktop test stage %u: %s\n", test_stage - 1, SDL_GetError());
                result = 1;
                break;
            }
        }
        SDL_Delay(delay > 10 ? 10 : delay);
    }
    if (smoke_test && result == 0) {
        if (test_stage == 42) puts("PASS: 800x480, navigation, simulation, vessel motion, settings, validation, timeout, window close.");
        else result = 1;
    }
    if (lv_is_initialized()) lv_deinit();
    SDL_Quit();
    return result;
}