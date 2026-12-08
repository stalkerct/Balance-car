/*
 * 速度与位置环接口。
 * 米、米每秒、度和微秒的量纲由字段名注明，状态随每次成功启动清零。
 */

#ifndef CART_SPEED_H
#define CART_SPEED_H

#include <stdint.h>

#define CART_SPEED_TRIM_LIMIT_DEG 1.5f
#define CART_SPEED_WINDOW_SAMPLES 5U
/* 速度误差到 PWM 的系数，单位是占空比百分点每（米每秒）。输出另有幅度限制，默认值为当前固件的调试起点。 */
#define CART_SPEED_FEEDFORWARD_DEFAULT_PER_MPS 250.0f
#define CART_SPEED_FEEDFORWARD_MAX_PER_MPS     500.0f
#define CART_SPEED_FEEDFORWARD_LIMIT_DUTY      6.0f

typedef struct {
    float min_deg;
    float max_deg;
} CartSpeedTrimRange;

typedef struct {
    float speed_mps;
    float position_m;
    float target_mps;
    float trim_deg;
    float integral_deg;
    float feedforward_duty;
    float last_pitch_deg;
    float last_heading_deg;
    float return_still_s;
    float stall_anchor_m;
    int return_assist_direction;
    float window_travel_m[CART_SPEED_WINDOW_SAMPLES];
    float window_dt_s[CART_SPEED_WINDOW_SAMPLES];
    unsigned window_index;
    unsigned window_count;
    uint32_t last_sample_us;
    uint16_t last_left;
    uint16_t last_right;
} CartSpeedPI;

/* 用当时的轮计数、时间和前倾为正的俯仰角设定本轮原点。 */
void cart_speed_reset(CartSpeedPI *pi, uint32_t now, uint16_t left, uint16_t right, float pitch_deg);

/* 航向以本轮起始方向为零。位置投影到起始方向，速度沿当前车头方向。
 * pd_trim 是当帧直立 PD 在 PWM 限幅内可用的倾角修正范围。
 * feedforward_duty 以占空比百分点计，应用层把它与 PD 输出相加。 */
void cart_speed_update(CartSpeedPI *pi, uint32_t now, uint16_t left, uint16_t right,
                       float pitch_deg, float heading_deg, float kp, float ki, CartSpeedTrimRange pd_trim,
                       float feedforward_per_mps, int return_allowed);

#endif
