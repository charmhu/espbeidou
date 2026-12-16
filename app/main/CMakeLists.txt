idf_component_register(
    SRCS
        "main.c"
        "ui/ui.c"
        "ui/network.c"
        "ui/gnss.c"
        "ui/rs485.c"
        "ui/dr.c"
        "ui/fonts/ui_font_cn.c"
        "ui/images/ui_wallpaper.c"
        "../components/waveshare_rgb_lcd_port.c"
    INCLUDE_DIRS
        "."
        "ui"
        "../components"
    REQUIRES
        esp_wifi
        esp_netif
        nvs_flash
        lwip
        esp_driver_uart)

# 让生成的中文字体和壁纸文件用 #include "lvgl.h" 而不是 "lvgl/lvgl.h"
target_compile_definitions(${COMPONENT_LIB} PRIVATE LV_LVGL_H_INCLUDE_SIMPLE)

idf_build_get_property(build_components BUILD_COMPONENTS)
if("lvgl" IN_LIST build_components)
    idf_component_get_property(lvgl_lib lvgl COMPONENT_LIB)
elseif("lvgl__lvgl" IN_LIST build_components)
    idf_component_get_property(lvgl_lib lvgl__lvgl COMPONENT_LIB)
endif()

if(lvgl_lib)
    target_compile_options(${lvgl_lib} PRIVATE -Wno-format)
endif()
