#include "dr.h"

#include <math.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "gnss.h"   /* dr_is_gnss_fixed */

static const char *TAG = "dr";

/* ---------- 参数 ---------- */
#define DR_MAX_SECONDS     120.0f   /* 最多连续推算 120 秒，超过主动失效 */
#define MIN_FREEZE_SPD_KN  0.5f     /* 低于此船速视为系泊，不进入推算 */
#define BIAS_ALPHA         0.98f    /* 零偏低通系数（越大越稳，收敛越慢） */
#define BIAS_WINDOW_S      2.0f     /* 直行判定窗口：连续 N 秒近似直行才更新零偏 */

/* ---------- 状态 ---------- */
typedef enum {
    DR_STATE_GNSS,    /* GNSS 正常，直通 */
    DR_STATE_DR,      /* GNSS 丢失，正在推算 */
    DR_STATE_DEAD     /* 推算超时/不可用，彻底失效 */
} dr_state_t;

static struct {
    dr_state_t state;
    int64_t    prev_update_us;   /* 上一次 dr_update 的 esp_timer 时间戳 */
    int64_t    dr_start_us;

    /* 冻结值：丢失瞬间快照 */
    double     lat;              /* 推算当前位置（度） */
    double     lon;
    float      spd_knots;        /* 冻结船速（节） */
    float      hdg;              /* 当前推算航向（度） */
    float      cog;              /* 冻结 COG（显示用） */
    float      alt;              /* 冻结高程 */
    uint16_t   sats;             /* 冻结卫星数 */
    bool       fix_was_valid;    /* 丢失前是否曾有有效定位 */

    /* 零偏在线估计 */
    float      gyro_bias_dps;    /* 度/秒 */
    float      bias_straight_s;  /* 连续直行累计秒数 */
    bool       bias_valid;
} s;

/* ---------- 工具 ---------- */
static float wrap360(float a)
{
    while (a >= 360.0f) a -= 360.0f;
    while (a <   0.0f) a += 360.0f;
    return a;
}

/* 机体 Z 轴角速度投影到水平面（横纵摇修正幅值）。
 * roll/pitch 一般 <15°，cos≈0.97；极端姿态下钳制避免符号翻转。 */
static float project_yaw_rate(const imu_motion_t *imu)
{
    float rr = imu->roll_deg  * (float)M_PI / 180.0f;
    float rp = imu->pitch_deg * (float)M_PI / 180.0f;
    float scale = cosf(rr) * cosf(rp);
    if (scale < 0.1f) scale = 0.1f;
    return imu->gz_dps * scale;
}

/* 沿当前航向推进 dt 秒，更新推算位置。
 * 1 纬度 ≈ 111320 m；1 经度 = 111320*cos(lat) m。 */
static void propagate(float dt_s)
{
    float v_ms   = s.spd_knots * 1852.0f / 3600.0f;   /* 节 -> m/s */
    float dist   = v_ms * dt_s;
    float hdg_r  = s.hdg * (float)M_PI / 180.0f;
    s.lat += dist * cosf(hdg_r) / 111320.0;
    s.lon += dist * sinf(hdg_r) / (111320.0 * cos(s.lat * M_PI / 180.0));
}

/* ---------- 初始化 ---------- */
void dr_init(void)
{
    memset(&s, 0, sizeof(s));
    s.state = DR_STATE_GNSS;
    s.bias_valid = false;
    ESP_LOGI(TAG, "DR fusion ready");
}

/* ---------- 零偏在线估计 ----------
 * 判定：GNSS 定位有效、船在动（>0.5kn）、且陀螺读数接近当前零偏
 * （=> 船近似直行，真实转艏≈0），此时陀螺读数≈零偏。 */
static void update_gyro_bias(bool gnss_fixed, const navigation_data_t *gnss,
                             bool imu_valid, const imu_motion_t *imu, float dt)
{
    if (!gnss_fixed || !imu_valid || gnss == NULL || imu == NULL) {
        s.bias_straight_s = 0.0f;
        return;
    }
    if (gnss->speed_knots < MIN_FREEZE_SPD_KN) {
        s.bias_straight_s = 0.0f;
        return;
    }
    float raw = project_yaw_rate(imu);
    if (!s.bias_valid) {
        s.gyro_bias_dps = raw;   /* 首次直接取当前值 */
        s.bias_valid = true;
        s.bias_straight_s = 0.0f;
        return;
    }
    /* 与当前零偏相差 <0.5 dps 视为直行 */
    if (fabsf(raw - s.gyro_bias_dps) < 0.5f) {
        s.bias_straight_s += dt;
        if (s.bias_straight_s >= BIAS_WINDOW_S) {
            s.gyro_bias_dps = BIAS_ALPHA * s.gyro_bias_dps + (1.0f - BIAS_ALPHA) * raw;
        }
    } else {
        s.bias_straight_s = 0.0f;
    }
}

/* ---------- 主更新 ---------- */
bool dr_update(bool gnss_valid, const navigation_data_t *gnss,
               bool imu_valid, const imu_motion_t *imu,
               navigation_data_t *out)
{
    int64_t now_us = esp_timer_get_time();
    float dt = (s.prev_update_us > 0) ? (float)(now_us - s.prev_update_us) / 1000000.0f : 0.2f;
    if (dt <= 0.0f || dt > 2.0f) dt = 0.2f;
    s.prev_update_us = now_us;

    /* GNSS 在线判定：帧龄 + fix_type（权威判定在 gnss.c 尾部） */
    bool gnss_fixed = dr_is_gnss_fixed();

    /* 零偏估计只在 GNSS 正常时进行 */
    update_gyro_bias(gnss_fixed, gnss, imu_valid, imu, dt);

    if (gnss_fixed) {
        /* GNSS 正常：直通真实数据 */
        if (s.state != DR_STATE_GNSS) {
            ESP_LOGI(TAG, "GNSS recovered, DR end");
        }
        s.state = DR_STATE_GNSS;
        s.fix_was_valid = true;
        *out = *gnss;
        out->dr_active = false;
        return true;
    }

    /* ---- GNSS 丢失 ---- */
    if (s.state == DR_STATE_GNSS) {
        /* 刚丢失：能否进入推算？ */
        bool can_dr = gnss_valid && gnss != NULL && s.fix_was_valid &&
                      gnss->speed_knots >= MIN_FREEZE_SPD_KN && imu_valid;
        if (!can_dr) {
            s.state = DR_STATE_DEAD;
            memset(out, 0, sizeof(*out));
            out->dr_active = false;
            return false;
        }
        /* 冻结快照，进入推算 */
        s.lat       = gnss->latitude_deg;
        s.lon       = gnss->longitude_deg;
        s.spd_knots = gnss->speed_knots;
        s.hdg       = gnss->heading_deg;
        s.cog       = gnss->course_deg;
        s.alt       = gnss->altitude_m;
        s.sats      = gnss->satellites;
        s.dr_start_us = now_us;
        s.state = DR_STATE_DR;
        ESP_LOGI(TAG, "GNSS lost, DR start: lat=%.6f lon=%.6f hdg=%.1f spd=%.1fkn bias=%.3fdps",
                 s.lat, s.lon, (double)s.hdg, (double)s.spd_knots, (double)s.gyro_bias_dps);
    }

    if (s.state == DR_STATE_DR) {
        float dr_s = (float)(now_us - s.dr_start_us) / 1000000.0f;
        if (dr_s > DR_MAX_SECONDS) {
            s.state = DR_STATE_DEAD;
            ESP_LOGW(TAG, "DR timeout after %.0f s", (double)dr_s);
            memset(out, 0, sizeof(*out));
            out->dr_active = false;
            return false;
        }

        /* 陀螺积分航向（扣除在线估计的零偏） */
        if (imu_valid && imu != NULL) {
            float yaw_rate = project_yaw_rate(imu) - s.gyro_bias_dps;
            s.hdg = wrap360(s.hdg + yaw_rate * dt);
        }
        /* 无 IMU：航向冻结，仍按冻结船速推进 */

        propagate(dt);

        memset(out, 0, sizeof(*out));
        out->latitude_deg  = s.lat;
        out->longitude_deg = s.lon;
        out->altitude_m    = s.alt;
        out->speed_knots   = s.spd_knots;
        out->course_deg    = s.hdg;   /* 推算期间 COG 与 HDG 一致 */
        out->heading_deg   = s.hdg;
        out->fix_type      = 0;       /* 未定位 */
        out->satellites    = s.sats;
        out->dr_active     = true;
        return true;
    }

    /* DR_STATE_DEAD */
    memset(out, 0, sizeof(*out));
    out->dr_active = false;
    return false;
}

bool dr_is_active(void)
{
    return s.state == DR_STATE_DR;
}

float dr_elapsed_s(void)
{
    if (s.state != DR_STATE_DR) return 0.0f;
    return (float)(esp_timer_get_time() - s.dr_start_us) / 1000000.0f;
}
