#include "rs485.h"

#include <math.h>
#include <string.h>

#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include <stdio.h>
#include <time.h>
#include <sys/time.h>

#define RS485_UART_PORT   UART_NUM_1   /* 用 UART1，UART0 留给下载/日志 */
#define RS485_TX_GPIO     16           /* 与厂商 02_RS485_Test 例程一致 */
#define RS485_RX_GPIO     15
#define RS485_BAUD_RATE   9600
#define RS485_RX_BUF_SIZE 1024

/* ====================== Modbus RTU 参数 ======================
 * 从机地址 0x50，功能码 0x03（读保持寄存器）
 * 一次读取 0x34~0x3F 共 12 个寄存器：
 *   0x34~0x36  加速度 AX/AY/AZ    raw/32768 * 16g
 *   0x37~0x39  角速度 GX/GY/GZ    raw/32768 * 2000°/s
 *   0x3A~0x3C  磁场 HX/HY/HZ      （忽略）
 *   0x3D~0x3F  角度 Roll/Pitch/Yaw raw/32768 * 180°
 * 请求帧：50 03 00 34 00 0C CRCL CRCH（8 字节）
 * 响应帧：50 03 18 [24 字节数据] CRCL CRCH（29 字节）
 * =========================================================== */
#define MODBUS_SLAVE_ADDR    0x50
#define MODBUS_FUNC_READ     0x03
#define MODBUS_REG_START     0x0034
#define MODBUS_REG_COUNT     12
#define MODBUS_RESP_LEN      29   /* 1(addr)+1(func)+1(bytecnt)+24(data)+2(crc) */
#define MODBUS_TIMEOUT_MS    200  /* 从机响应超时 */
#define MODBUS_POLL_MS       100  /* 轮询周期，提高角速度求导精度 */

/* 时间寄存器 0x30~0x33：YYMM / DDHH / MMSS / 毫秒
 * 编码（厂商协议）：
 *   0x30 高字节=月，低字节=年份后两位(2000+)
 *   0x31 高字节=时，低字节=日
 *   0x32 高字节=分，低字节=秒
 * 请求帧：50 03 00 30 00 04 CRCL CRCH（8 字节）
 * 响应帧：50 03 08 [8 字节数据] CRCL CRCH（13 字节） */
#define MODBUS_TIME_START    0x0030
#define MODBUS_TIME_COUNT    4
#define MODBUS_TIME_RESP_LEN 13
#define MODBUS_TIME_POLL_DIV 10   /* 每 10 个姿态轮询周期读一次时间（约 1 秒） */

static const char *TAG = "rs485";
static QueueHandle_t s_att_queue;
static QueueHandle_t s_time_queue;  /* 长度 1，xQueueOverwrite 保存最新 RTC 时间 */
static QueueHandle_t s_motion_queue; /* 长度 1，xQueueOverwrite 保存最新 IMU 角速度+姿态 */
static SemaphoreHandle_t s_uart_mutex;   /* 轮询任务与 UI 校准任务串行访问 UART */
static bool s_ready;

/* 杠杆臂：船载终端到船重心的距离（米），由 UI 参数页设置 */
static float s_lever_arm = 0.0f;
static bool  s_comp_enabled = false;

/* 角速度历史（用于求角加速度 α = dω/dt） */
static float s_prev_gx = 0.0f, s_prev_gy = 0.0f, s_prev_gz = 0.0f;
static int64_t s_prev_time = 0;

/* 互补滤波状态 */
static float s_roll = 0.0f, s_pitch = 0.0f;
static bool  s_filter_init = false;

/* Modbus CRC-16（多项式 0xA001，初始 0xFFFF，低字节在前发送） */
static uint16_t modbus_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i];
        for (int j = 0; j < 8; j++) {
            if (crc & 1) crc = (crc >> 1) ^ 0xA001;
            else        crc >>= 1;
        }
    }
    return crc;
}

/* 发送 Modbus 读寄存器请求并等待响应，成功返回 true 并填充 att。
 * 持有 UART 互斥锁，防止与 rs485_send_command 撞串口。 */
static bool modbus_read_attitude_locked(attitude_data_t *att);

static bool modbus_read_attitude(attitude_data_t *att)
{
    if (xSemaphoreTake(s_uart_mutex, pdMS_TO_TICKS(100)) != pdTRUE) return false;
    bool ok = modbus_read_attitude_locked(att);
    xSemaphoreGive(s_uart_mutex);
    return ok;
}

/* 原始 IMU 数据（加速度 g，角速度 rad/s） */
typedef struct {
    float ax, ay, az;      /* 加速度，单位 g */
    float gx, gy, gz;      /* 角速度，单位 rad/s */
    float roll_sensor;     /* 传感器内置横滚角（度） */
    float pitch_sensor;    /* 传感器内置俯仰角（度） */
} imu_raw_t;

/* 实际收发（调用方必须已持有 s_uart_mutex） */
static bool modbus_read_attitude_locked(attitude_data_t *att)
{
    /* 1. 构造请求帧：读 0x34~0x3F 共 12 个寄存器 */
    uint8_t req[8];
    req[0] = MODBUS_SLAVE_ADDR;
    req[1] = MODBUS_FUNC_READ;
    req[2] = (MODBUS_REG_START >> 8) & 0xFF;
    req[3] =  MODBUS_REG_START       & 0xFF;
    req[4] = (MODBUS_REG_COUNT >> 8) & 0xFF;
    req[5] =  MODBUS_REG_COUNT       & 0xFF;
    uint16_t crc = modbus_crc16(req, 6);
    req[6] =  crc        & 0xFF;   /* CRC 低字节在前 */
    req[7] = (crc >> 8) & 0xFF;   /* 高字节在后   */

    /* 2. 清空 RX 缓冲区，发请求 */
    uart_flush(RS485_UART_PORT);
    uart_write_bytes(RS485_UART_PORT, (const char *)req, sizeof(req));

    /* 3. 等待响应（29 字节） */
    uint8_t resp[MODBUS_RESP_LEN];
    int total = 0;
    int64_t deadline = esp_timer_get_time() + (int64_t)MODBUS_TIMEOUT_MS * 1000;
    while (total < MODBUS_RESP_LEN && esp_timer_get_time() < deadline) {
        int n = uart_read_bytes(RS485_UART_PORT, resp + total,
                                MODBUS_RESP_LEN - total, pdMS_TO_TICKS(20));
        if (n > 0) total += n;
    }
    if (total < MODBUS_RESP_LEN) {
        ESP_LOGD(TAG, "timeout: %d/%d bytes", total, MODBUS_RESP_LEN);
        return false;
    }

    /* 4. 校验 */
    if (resp[0] != MODBUS_SLAVE_ADDR)  return false;   /* 从机地址 */
    if (resp[1] != MODBUS_FUNC_READ)   return false;   /* 功能码   */
    if (resp[2] != MODBUS_REG_COUNT * 2) return false; /* 字节计数 */
    uint16_t recv_crc = (resp[MODBUS_RESP_LEN - 1] << 8) | resp[MODBUS_RESP_LEN - 2];
    uint16_t calc_crc = modbus_crc16(resp, MODBUS_RESP_LEN - 2);
    if (recv_crc != calc_crc) {
        ESP_LOGD(TAG, "CRC mismatch: %04X != %04X", recv_crc, calc_crc);
        return false;
    }

    /* 5. 解析加速度（g）、角速度（rad/s）、传感器内置角度（度） */
    imu_raw_t imu;
    imu.ax = (float)((int16_t)((resp[3]  << 8) | resp[4]))  / 32768.0f * 16.0f;
    imu.ay = (float)((int16_t)((resp[5]  << 8) | resp[6]))  / 32768.0f * 16.0f;
    imu.az = (float)((int16_t)((resp[7]  << 8) | resp[8]))  / 32768.0f * 16.0f;
    imu.gx = (float)((int16_t)((resp[9]  << 8) | resp[10])) / 32768.0f * 2000.0f * M_PI / 180.0f;
    imu.gy = (float)((int16_t)((resp[11] << 8) | resp[12])) / 32768.0f * 2000.0f * M_PI / 180.0f;
    imu.gz = (float)((int16_t)((resp[13] << 8) | resp[14])) / 32768.0f * 2000.0f * M_PI / 180.0f;
    imu.roll_sensor  = (float)((int16_t)((resp[21] << 8) | resp[22])) / 32768.0f * 180.0f;
    imu.pitch_sensor = (float)((int16_t)((resp[23] << 8) | resp[24])) / 32768.0f * 180.0f;

    /* 6. 计算姿态 */
    int64_t now = esp_timer_get_time();
    float dt = (s_prev_time > 0) ? (float)(now - s_prev_time) / 1000000.0f : 0.02f;
    if (dt > 0.5f) dt = 0.02f;   /* 异常大间隔钳位 */
    s_prev_time = now;

    if (!s_comp_enabled || s_lever_arm <= 0.01f) {
        /* 未设置杠杆臂：直接用传感器内置角度 */
        att->roll_deg  = imu.roll_sensor;
        att->pitch_deg = -imu.pitch_sensor;   /* 安装方向补偿：取反 */
        s_filter_init = false;
    } else {
        /* 启用杠杆臂补偿：扣除运动加速度，还原重力向量 */
        float L = s_lever_arm;   /* 米 */

        /* 角加速度 α = dω/dt（rad/s²）
         * 注：杠杆臂沿 X 轴，绕 X 轴滚动不产生运动加速度，故 alpha_x 不需要 */
        float alpha_y = (s_prev_time > 0) ? (imu.gy - s_prev_gy) / dt : 0.0f;
        float alpha_z = (s_prev_time > 0) ? (imu.gz - s_prev_gz) / dt : 0.0f;
        s_prev_gx = imu.gx;
        s_prev_gy = imu.gy;
        s_prev_gz = imu.gz;

        /* 运动加速度（g）：a_motion = ω×(ω×r) + α×r，r = (-L, 0, 0)
         *   a_mot_x = L*(ωy² + ωz²)
         *   a_mot_y = -L*(ωx*ωy + αz)
         *   a_mot_z = L*(αy - ωx*ωz)                         */
        float amot_x = L * (imu.gy * imu.gy + imu.gz * imu.gz) / 9.8f;
        float amot_y = -L * (imu.gx * imu.gy + alpha_z) / 9.8f;
        float amot_z = L * (alpha_y - imu.gx * imu.gz) / 9.8f;

        /* 还原重力向量（g） */
        float gx = imu.ax - amot_x;
        float gy = imu.ay - amot_y;
        float gz = imu.az - amot_z;

        /* 从重力向量计算倾角 */
        float roll_acc  = atan2f(gy, gz) * 180.0f / M_PI;
        float pitch_acc = atan2f(-gx, sqrtf(gy * gy + gz * gz)) * 180.0f / M_PI;

        /* 互补滤波：陀螺积分（短期）+ 加速度（长期） */
        float alpha = 0.95f;   /* 陀螺权重 */
        if (!s_filter_init) {
            s_roll  = roll_acc;
            s_pitch = pitch_acc;
            s_filter_init = true;
        } else {
            s_roll  = alpha * (s_roll  + imu.gx * dt * 180.0f / M_PI) + (1.0f - alpha) * roll_acc;
            s_pitch = alpha * (s_pitch + imu.gy * dt * 180.0f / M_PI) + (1.0f - alpha) * pitch_acc;
        }

        att->roll_deg  = s_roll;
        att->pitch_deg = -s_pitch;   /* 安装方向补偿：取反 */
    }

    /* 随姿态帧一并发布 DR 航位推算所需的运动数据：机体角速度（度/秒）+ 姿态角 */
    imu_motion_t motion = {
        .gx_dps = imu.gx * 180.0f / (float)M_PI,
        .gy_dps = imu.gy * 180.0f / (float)M_PI,
        .gz_dps = imu.gz * 180.0f / (float)M_PI,
        .roll_deg = att->roll_deg,
        .pitch_deg = att->pitch_deg,
    };
    xQueueOverwrite(s_motion_queue, &motion);
    return true;
}

/* 读取传感器 RTC 寄存器 0x30~0x33 并解码（调用方无需持锁，内部加锁）。 */
static bool modbus_read_time(rs485_time_t *out)
{
    if (xSemaphoreTake(s_uart_mutex, pdMS_TO_TICKS(100)) != pdTRUE) return false;

    uint8_t req[8];
    req[0] = MODBUS_SLAVE_ADDR;
    req[1] = MODBUS_FUNC_READ;
    req[2] = (MODBUS_TIME_START >> 8) & 0xFF;
    req[3] =  MODBUS_TIME_START       & 0xFF;
    req[4] = (MODBUS_TIME_COUNT >> 8) & 0xFF;
    req[5] =  MODBUS_TIME_COUNT       & 0xFF;
    uint16_t crc = modbus_crc16(req, 6);
    req[6] =  crc        & 0xFF;
    req[7] = (crc >> 8) & 0xFF;

    uart_flush(RS485_UART_PORT);
    uart_write_bytes(RS485_UART_PORT, (const char *)req, sizeof(req));

    uint8_t resp[MODBUS_TIME_RESP_LEN];
    int total = 0;
    int64_t deadline = esp_timer_get_time() + (int64_t)MODBUS_TIMEOUT_MS * 1000;
    while (total < MODBUS_TIME_RESP_LEN && esp_timer_get_time() < deadline) {
        int n = uart_read_bytes(RS485_UART_PORT, resp + total,
                                MODBUS_TIME_RESP_LEN - total, pdMS_TO_TICKS(20));
        if (n > 0) total += n;
    }
    bool ok = false;
    do {
        if (total < MODBUS_TIME_RESP_LEN) break;
        if (resp[0] != MODBUS_SLAVE_ADDR) break;
        if (resp[1] != MODBUS_FUNC_READ)  break;
        if (resp[2] != MODBUS_TIME_COUNT * 2) break;
        uint16_t recv_crc = (resp[MODBUS_TIME_RESP_LEN - 1] << 8) |
                           resp[MODBUS_TIME_RESP_LEN - 2];
        if (recv_crc != modbus_crc16(resp, MODBUS_TIME_RESP_LEN - 2)) break;

        uint16_t yymm = (uint16_t)((resp[3] << 8) | resp[4]);
        uint16_t ddhh = (uint16_t)((resp[5] << 8) | resp[6]);
        uint16_t mmss = (uint16_t)((resp[7] << 8) | resp[8]);

        rs485_time_t t;
        t.month  = (uint8_t)(yymm >> 8);
        t.year   = (uint16_t)(2000 + (yymm & 0xFF));
        t.hour   = (uint8_t)(ddhh >> 8);
        t.day    = (uint8_t)(ddhh & 0xFF);
        t.minute = (uint8_t)(mmss >> 8);
        t.second = (uint8_t)(mmss & 0xFF);

        /* 合理性校验：防止上电未配置的垃圾时间被当真 */
        if (t.month < 1 || t.month > 12 || t.day < 1 || t.day > 31 ||
            t.hour > 23 || t.minute > 59 || t.second > 59 ||
            t.year < 2024 || t.year > 2099) {
            break;
        }
        *out = t;
        ok = true;
    } while (0);

    xSemaphoreGive(s_uart_mutex);
    return ok;
}

/* 轮询任务：周期发送姿态请求；每 MODBUS_TIME_POLL_DIV 个周期读一次 RTC，推入队列 */
static void rs485_poll_task(void *arg)
{
    (void)arg;
    uint8_t time_divider = 0;
    while (1) {
        attitude_data_t att;
        if (modbus_read_attitude(&att)) {
            xQueueOverwrite(s_att_queue, &att);
            ESP_LOGD(TAG, "ATT: roll=%.1f pitch=%.1f",
                     (double)att.roll_deg, (double)att.pitch_deg);
        }
        if (++time_divider >= MODBUS_TIME_POLL_DIV) {
            time_divider = 0;
            rs485_time_t dev_time;
            if (modbus_read_time(&dev_time)) {
                xQueueOverwrite(s_time_queue, &dev_time);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(MODBUS_POLL_MS));
    }
}

esp_err_t rs485_init(void)
{
    if (s_ready) return ESP_OK;

    s_att_queue = xQueueCreate(1, sizeof(attitude_data_t));
    if (s_att_queue == NULL) return ESP_ERR_NO_MEM;

    s_time_queue = xQueueCreate(1, sizeof(rs485_time_t));
    if (s_time_queue == NULL) return ESP_ERR_NO_MEM;

    s_motion_queue = xQueueCreate(1, sizeof(imu_motion_t));
    if (s_motion_queue == NULL) return ESP_ERR_NO_MEM;

    s_uart_mutex = xSemaphoreCreateMutex();
    if (s_uart_mutex == NULL) return ESP_ERR_NO_MEM;

    const uart_config_t config = {
        .baud_rate = RS485_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    /* TX buffer 设 256 以支持发送（原被动接收模式下为 0） */
    esp_err_t result = uart_driver_install(RS485_UART_PORT,
                                            RS485_RX_BUF_SIZE * 2, 256, 0, NULL, 0);
    if (result != ESP_OK) {
        ESP_LOGE(TAG, "uart_driver_install failed: %s", esp_err_to_name(result));
        return result;
    }
    result = uart_param_config(RS485_UART_PORT, &config);
    if (result != ESP_OK) {
        ESP_LOGE(TAG, "uart_param_config failed: %s", esp_err_to_name(result));
        return result;
    }
    result = uart_set_pin(RS485_UART_PORT, RS485_TX_GPIO, RS485_RX_GPIO,
                          UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (result != ESP_OK) {
        ESP_LOGE(TAG, "uart_set_pin failed: %s", esp_err_to_name(result));
        return result;
    }
    /* 本板 485 模块自动收发方向，无需 DE/RE GPIO 控制 */

    if (xTaskCreate(rs485_poll_task, "rs485_poll", 4096, NULL, 5, NULL) != pdPASS) {
        ESP_LOGE(TAG, "create poll task failed");
        return ESP_ERR_NO_MEM;
    }

    s_ready = true;
    ESP_LOGI(TAG, "UART%d ready: RX=GPIO%d TX=GPIO%d %d 8N1 (Modbus RTU 0x%02X)",
             (int)RS485_UART_PORT, RS485_RX_GPIO, RS485_TX_GPIO,
             RS485_BAUD_RATE, MODBUS_SLAVE_ADDR);
    return ESP_OK;
}

/* GNSS 设备未接，保留接口但返回 false */
bool rs485_read_navigation(navigation_data_t *data)
{
    (void)data;
    return false;
}

/* 【姿态置0】向传感器发送原始命令帧（带互斥锁，与轮询串行）。
 * frame 为完整帧（含地址、功能码、数据、CRC），len 为帧长。
 * 写寄存器命令传感器无响应体（或响应短），只清空 RX 并发送，不等响应。 */
void rs485_send_command(const uint8_t *frame, size_t len)
{
    if (!s_ready || frame == NULL || len == 0) return;
    if (xSemaphoreTake(s_uart_mutex, pdMS_TO_TICKS(500)) != pdTRUE) return;
    uart_flush(RS485_UART_PORT);   /* 丢弃可能残留的轮询响应 */
    uart_write_bytes(RS485_UART_PORT, (const char *)frame, len);
    xSemaphoreGive(s_uart_mutex);
}

bool rs485_read_attitude(attitude_data_t *data)
{
    if (!s_ready || data == NULL) return false;
    return xQueueReceive(s_att_queue, data, 0) == pdTRUE;
}

bool rs485_read_time(rs485_time_t *out)
{
    if (!s_ready || out == NULL) return false;
    return xQueuePeek(s_time_queue, out, 0) == pdTRUE;
}

bool rs485_read_motion(imu_motion_t *out)
{
    if (!s_ready || out == NULL) return false;
    return xQueuePeek(s_motion_queue, out, 0) == pdTRUE;
}

/* ---- 时间校准（把终端系统时间写入传感器 RTC） ---- */

#define TIME_REG_YYMM  0x0030
#define TIME_REG_DDHH  0x0031
#define TIME_REG_MMSS  0x0032
#define TIME_REG_MS    0x0033
#define TIME_SYNC_STEP_MS 100   /* 协议要求每条写指令间隔约 100ms */

/* 构造 0x06 单寄存器写帧（8 字节）：50 06 REGH REGL VALH VALL CRCL CRCH */
static void build_write_frame(uint8_t frame[8], uint16_t reg, uint16_t value)
{
    frame[0] = MODBUS_SLAVE_ADDR;
    frame[1] = 0x06;
    frame[2] = (uint8_t)(reg >> 8);
    frame[3] = (uint8_t)(reg & 0xFF);
    frame[4] = (uint8_t)(value >> 8);
    frame[5] = (uint8_t)(value & 0xFF);
    uint16_t crc = modbus_crc16(frame, 6);
    frame[6] = (uint8_t)(crc & 0xFF);
    frame[7] = (uint8_t)(crc >> 8);
}

/* 校准任务：解锁 → 写年月/日时/分秒/毫秒 → 保存。
 * 不阻塞 UI；写完立即把本地时间缓存推给界面，下一轮轮询会被传感器值纠正。 */
static void sync_clock_task(void *arg)
{
    (void)arg;

    /* 取终端当前北京时间（network.c 已设置 TZ=CST-8） */
    time_t now;
    time(&now);
    struct tm tm_local;
    localtime_r(&now, &tm_local);
    int year_full = tm_local.tm_year + 1900;
    if (year_full < 2024) {
        ESP_LOGW(TAG, "time sync skipped: system clock not SNTP-synced (year=%d)", year_full);
        vTaskDelete(NULL);
    }

    uint16_t reg_yymm = (uint16_t)((tm_local.tm_mon + 1) << 8) |
                        (uint16_t)(year_full - 2000);
    uint16_t reg_ddhh = (uint16_t)(tm_local.tm_hour << 8) |
                        (uint16_t)tm_local.tm_mday;
    uint16_t reg_mmss = (uint16_t)(tm_local.tm_min << 8) |
                        (uint16_t)tm_local.tm_sec;
    uint16_t reg_ms   = 0;   /* 毫秒寄存器精度要求不高，写 0 */

    uint8_t frame[8];
    static const uint8_t UNLOCK_FRAME[8] = {0x50, 0x06, 0x00, 0x69, 0xB5, 0x88, 0x22, 0xA1};
    static const uint8_t SAVE_FRAME[8]   = {0x50, 0x06, 0x00, 0x00, 0x00, 0x00, 0x84, 0x4B};

    ESP_LOGI(TAG, "time sync: %04d-%02d-%02d %02d:%02d:%02d",
             year_full, tm_local.tm_mon + 1, tm_local.tm_mday,
             tm_local.tm_hour, tm_local.tm_min, tm_local.tm_sec);

    rs485_send_command(UNLOCK_FRAME, sizeof(UNLOCK_FRAME));
    vTaskDelay(pdMS_TO_TICKS(TIME_SYNC_STEP_MS));

    build_write_frame(frame, TIME_REG_YYMM, reg_yymm);
    rs485_send_command(frame, sizeof(frame));
    vTaskDelay(pdMS_TO_TICKS(TIME_SYNC_STEP_MS));

    build_write_frame(frame, TIME_REG_DDHH, reg_ddhh);
    rs485_send_command(frame, sizeof(frame));
    vTaskDelay(pdMS_TO_TICKS(TIME_SYNC_STEP_MS));

    build_write_frame(frame, TIME_REG_MMSS, reg_mmss);
    rs485_send_command(frame, sizeof(frame));
    vTaskDelay(pdMS_TO_TICKS(TIME_SYNC_STEP_MS));

    build_write_frame(frame, TIME_REG_MS, reg_ms);
    rs485_send_command(frame, sizeof(frame));
    vTaskDelay(pdMS_TO_TICKS(200));

    rs485_send_command(SAVE_FRAME, sizeof(SAVE_FRAME));

    /* 立即刷新本地缓存，界面无需等下一秒轮询 */
    rs485_time_t pushed = {
        .year = (uint16_t)year_full,
        .month = (uint8_t)(tm_local.tm_mon + 1),
        .day = (uint8_t)tm_local.tm_mday,
        .hour = (uint8_t)tm_local.tm_hour,
        .minute = (uint8_t)tm_local.tm_min,
        .second = (uint8_t)tm_local.tm_sec,
    };
    xQueueOverwrite(s_time_queue, &pushed);
    ESP_LOGI(TAG, "time sync done");
    vTaskDelete(NULL);
}

bool rs485_sync_clock(void)
{
    if (!s_ready) return false;

    /* 先在调用侧判断系统时间是否已同步，未同步直接拒绝，避免白跑一趟任务 */
    time_t now;
    time(&now);
    struct tm tm_local;
    localtime_r(&now, &tm_local);
    if (tm_local.tm_year + 1900 < 2024) {
        ESP_LOGW(TAG, "sync clock rejected: system time not synced");
        return false;
    }

    if (xTaskCreate(sync_clock_task, "time_sync", 3072, NULL, 5, NULL) != pdPASS) {
        ESP_LOGE(TAG, "time sync task create failed");
        return false;
    }
    return true;
}

/* 【线加速度补偿】设置杠杆臂距离（米）。
 * L>0 启用补偿，L<=0 退回传感器内置角度。 */
void rs485_set_lever_arm(float meters)
{
    s_lever_arm = (meters > 0.0f) ? meters : 0.0f;
    s_comp_enabled = (meters > 0.01f);
    s_filter_init = false;   /* 重置互补滤波 */
    ESP_LOGI(TAG, "lever arm set to %.2f m, compensation %s",
             (double)s_lever_arm, s_comp_enabled ? "ON" : "OFF");
}
