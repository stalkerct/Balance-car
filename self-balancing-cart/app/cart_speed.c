/*
 * 速度与位置控制。
 * 编码器位移经俯仰补偿后用于测速，并投影到启动方向用于位置回位。
 * 速度 PI 修正倾角，速度前馈直接修正占空比。
 */

#include "cart_speed.h"
#include "cart_drive.h"

#include <math.h>

#define SPEED_SAMPLE_US 20000U
#define SPEED_RESET_GAP_US 100000U
#define SPEED_FILTER_TAU_S 0.05f
#define RETURN_UNWIND_MIN_MPS  0.006f
#define RETURN_UNWIND_RATE_DPS 0.4f
#define WHEEL_CIRCUMFERENCE_M 0.204f
#define WHEEL_TRAVEL_PER_PITCH_DEG (WHEEL_CIRCUMFERENCE_M / 360.0f)
#define LEFT_COUNTS_PER_REV 890.0f
#define RIGHT_COUNTS_PER_REV 902.0f
#define POSITION_KP_PER_S          0.4f
#define POSITION_DEADBAND_M        0.002f
#define POSITION_SPEED_MAX_MPS     0.04f
#define POSITION_ACCEL_MAX_MPS2    0.12f
#define POSITION_BRAKE_LOOKAHEAD_S 0.10f
#define POSITION_BRAKE_MAX_M       0.010f
/* 用一段时间内的位移判定卡滞。按单轮换算，一个计数在 20 ms 内约对应 11.5 mm/s，单帧测速接近回位速度量级。
 * 允许在位置死区外触发助力，以免低速目标不足以克服静摩擦。 */
#define POSITION_ASSIST_MOVED_M    0.002f
#define POSITION_ASSIST_STILL_S    0.40f
#define POSITION_ASSIST_SPEED_MPS  0.030f
#define POSITION_ASSIST_RELEASE_MPS 0.015f
#define DEG_TO_RAD                 0.01745329252f

/* 限制速度环对直立倾角参考的修正。 */
static float clamp_trim(float degrees)
{
    if (degrees > CART_SPEED_TRIM_LIMIT_DEG) {
        return CART_SPEED_TRIM_LIMIT_DEG;
    }
    if (degrees < -CART_SPEED_TRIM_LIMIT_DEG) {
        return -CART_SPEED_TRIM_LIMIT_DEG;
    }
    return degrees;
}

/* 限制直接叠加到 PWM 的速度前馈。 */
static float clamp_feedforward(float duty)
{
    if (duty > CART_SPEED_FEEDFORWARD_LIMIT_DUTY) {
        return CART_SPEED_FEEDFORWARD_LIMIT_DUTY;
    }
    if (duty < -CART_SPEED_FEEDFORWARD_LIMIT_DUTY) {
        return -CART_SPEED_FEEDFORWARD_LIMIT_DUTY;
    }
    return duty;
}

/* 清除位置环卡滞助力及其判定状态。 */
static void clear_return_assist(CartSpeedPI *pi)
{
    pi->return_still_s = 0.0f;
    pi->stall_anchor_m = pi->position_m;
    pi->return_assist_direction = 0;
}

/* 清零测速窗口和窗口累计量。 */
static void clear_speed_window(CartSpeedPI *pi)
{
    pi->window_index = 0U;
    pi->window_count = 0U;
}

/* 用最近五帧的总行程和总耗时计算速度。窗口能减小编码器量化的影响，也带来约 40 ms 的延迟。 */
/* 把新的车轮行程与时间间隔写入滑动窗口。 */
static void push_speed_window(CartSpeedPI *pi, float travel_m, float dt)
{
    pi->window_travel_m[pi->window_index] = travel_m;
    pi->window_dt_s[pi->window_index] = dt;
    pi->window_index = (pi->window_index + 1U) % CART_SPEED_WINDOW_SAMPLES;
    if (pi->window_count < CART_SPEED_WINDOW_SAMPLES) {
        ++pi->window_count;
    }
}

/* 用窗口总行程除以总时间，获得量化噪声较低的车速。 */
static float window_speed_mps(const CartSpeedPI *pi)
{
    float travel_m = 0.0f;
    float time_s = 0.0f;
    unsigned i;

    for (i = 0U; i < pi->window_count; ++i) {
        travel_m += pi->window_travel_m[i];
        time_s += pi->window_dt_s[i];
    }
    return time_s > 0.0f ? travel_m / time_s : 0.0f;
}

/* 根据原点距离及一段时间内的实际位移决定是否启动回位助力。 */
static void update_return_assist(CartSpeedPI *pi, float dt)
{
    int direction = pi->position_m < 0.0f ? -1 : 1;

    if (fabsf(pi->position_m) <= POSITION_DEADBAND_M || pi->return_assist_direction == -direction) {
        clear_return_assist(pi);
        return;
    }
    if (pi->return_assist_direction != 0) {
        /* 车轮一旦达到解除助力的条件，就交还给常规比例回位。 */
        if (fabsf(pi->speed_mps) >= POSITION_ASSIST_RELEASE_MPS) {
            clear_return_assist(pi);
        }
        return;
    }
    pi->return_still_s += dt;
    if (fabsf(pi->position_m - pi->stall_anchor_m) >= POSITION_ASSIST_MOVED_M) {
        pi->stall_anchor_m = pi->position_m;
        pi->return_still_s = 0.0f;
    } else if (pi->return_still_s >= POSITION_ASSIST_STILL_S) {
        pi->return_assist_direction = direction;
    }
}

/* 根据沿启动轴的误差生成低速回位目标，加入提前减速与卡滞补偿。 */
static float position_speed_target(CartSpeedPI *pi, float heading_cos, float dt)
{
    float distance_m = fabsf(pi->position_m) - POSITION_DEADBAND_M;
    float axis_speed_mps = pi->speed_mps * heading_cos;
    float magnitude;

    update_return_assist(pi, dt);

    if (pi->position_m * axis_speed_mps < 0.0f) {
        distance_m -= fminf(fabsf(axis_speed_mps) * POSITION_BRAKE_LOOKAHEAD_S, POSITION_BRAKE_MAX_M);
    }
    if (distance_m <= 0.0f) {
        return 0.0f;
    }
    magnitude = fminf(POSITION_KP_PER_S * distance_m, POSITION_SPEED_MAX_MPS);
    if (pi->return_assist_direction != 0) {
        /* 助力保持到卡滞解除或进入位置死区。接近原点的减速仍由前方行程预测处理。 */
        magnitude = fmaxf(magnitude, POSITION_ASSIST_SPEED_MPS);
    }
    /* 把启动轴上的回位速度投影到当前车头方向，作为速度环目标。 */
    return copysignf(magnitude, -pi->position_m) * heading_cos;
}

/* 处理航向跨 ±180° 的情况，计算这段行程的投影系数。 */
static float midpoint_heading_cos(float previous_deg, float current_deg)
{
    float delta_deg = current_deg - previous_deg;

    if (delta_deg > 180.0f) {
        delta_deg -= 360.0f;
    } else if (delta_deg < -180.0f) {
        delta_deg += 360.0f;
    }
    return cosf((previous_deg + 0.5f * delta_deg) * DEG_TO_RAD);
}

/* 限制目标提速速率，减速或反向时避免保留旧方向请求。 */
static float ramp_return_speed(float current, float desired, float dt)
{
    float step = POSITION_ACCEL_MAX_MPS2 * dt;

    /* 接近原点时允许立即降低目标，反向时从零开始提高速度目标。 */
    if (current * desired <= 0.0f) {
        current = 0.0f;
    }
    if (desired > 0.0f && desired > current + step) {
        return current + step;
    }
    if (desired < 0.0f && desired < current - step) {
        return current - step;
    }
    return desired;
}

/* 用启动时的轮计数、俯仰和时间建立本轮原点。 */
void cart_speed_reset(CartSpeedPI *pi, uint32_t now, uint16_t left, uint16_t right, float pitch_deg)
{
    *pi = (CartSpeedPI){
        .last_sample_us = now,
        .last_left = left,
        .last_right = right,
        .last_pitch_deg = pitch_deg
    };
}

/* 按速度误差更新倾角修正和前馈，并用可用 PWM 余量限制积分。 */
static void update_speed_pi(CartSpeedPI *pi, float kp, float ki, float dt, CartSpeedTrimRange pd_trim,
                            float feedforward_per_mps)
{
    float error_mps = pi->target_mps - pi->speed_mps;
    float proportional_deg = kp * error_mps;
    float integral_step_deg = ki * error_mps * dt;
    float min_trim_deg = fmaxf(pd_trim.min_deg, -CART_SPEED_TRIM_LIMIT_DEG);
    float max_trim_deg = fminf(pd_trim.max_deg, CART_SPEED_TRIM_LIMIT_DEG);
    float target_magnitude = fabsf(pi->target_mps);
    float requested_trim_deg;

    /* 前馈由速度误差直接换算成 PWM 补偿。速度接近目标时补偿趋于零，倾角积分仍负责稳态修正。 */
    pi->feedforward_duty = kp > 0.0f ? clamp_feedforward(feedforward_per_mps * error_mps) : 0.0f;

    if (ki == 0.0f) {
        pi->integral_deg = 0.0f;
    } else if (kp > 0.0f && target_magnitude >= RETURN_UNWIND_MIN_MPS && min_trim_deg <= max_trim_deg) {
        float direction = copysignf(1.0f, pi->target_mps);
        float progress_mps = direction * pi->speed_mps;

        if (progress_mps >= -target_magnitude && progress_mps < 0.5f * target_magnitude) {
            /* 低速回位时，缓慢释放方向相反的既有积分。 */
            float excess_deg = -direction * (pi->integral_deg + integral_step_deg + 0.5f * proportional_deg);
            integral_step_deg += direction * fminf(fmaxf(0.0f, excess_deg), RETURN_UNWIND_RATE_DPS * dt);
        }
    }
    requested_trim_deg = proportional_deg + pi->integral_deg;

    /* 按本次比例项算完后的余量限制积分，仍允许朝解除饱和的方向积分。 */
    if (integral_step_deg > 0.0f) {
        pi->integral_deg += fminf(integral_step_deg, fmaxf(0.0f, max_trim_deg - requested_trim_deg));
    } else if (integral_step_deg < 0.0f) {
        pi->integral_deg += fmaxf(integral_step_deg, fminf(0.0f, min_trim_deg - requested_trim_deg));
    }
    pi->integral_deg = clamp_trim(pi->integral_deg);
    pi->trim_deg = clamp_trim(proportional_deg + pi->integral_deg);
}

/* 按采样周期更新测速窗口、轮式里程和外环输出。 */
void cart_speed_update(CartSpeedPI *pi, uint32_t now, uint16_t left, uint16_t right,
                       float pitch_deg, float heading_deg, float kp, float ki, CartSpeedTrimRange pd_trim,
                       float feedforward_per_mps, int return_allowed)
{
    uint32_t elapsed_us = now - pi->last_sample_us;
    float dt, left_m, right_m, travel_m, measured_mps;

    if (elapsed_us < SPEED_SAMPLE_US) {
        if (!return_allowed) {
            clear_return_assist(pi);
            if (pi->target_mps != 0.0f) {
                pi->target_mps = 0.0f;
                pi->trim_deg = clamp_trim(pi->integral_deg - kp * pi->speed_mps);
                pi->feedforward_duty = 0.0f;
            }
        }
        return;
    }
    /* 左轮向前滚动时，原始计数减小。 */
    left_m = -(float)cart_drive_encoder_delta(left, pi->last_left)
             * (WHEEL_CIRCUMFERENCE_M / LEFT_COUNTS_PER_REV);
    right_m = (float)cart_drive_encoder_delta(right, pi->last_right)
              * (WHEEL_CIRCUMFERENCE_M / RIGHT_COUNTS_PER_REV);
    /* 编码器测得车轮相对车架的转角。加上车架绕轮轴的俯仰变化，换算车轮对地转动。 */
    travel_m = 0.5f * (left_m + right_m) +
               (pitch_deg - pi->last_pitch_deg) * WHEEL_TRAVEL_PER_PITCH_DEG;
    /* 轮组里程沿当前车头方向，位置估计则沿本轮启动方向。 */
    pi->position_m += travel_m * midpoint_heading_cos(pi->last_heading_deg, heading_deg);
    pi->last_heading_deg = heading_deg;
    pi->last_sample_us = now;
    pi->last_left = left;
    pi->last_right = right;
    pi->last_pitch_deg = pitch_deg;

    if (elapsed_us > SPEED_RESET_GAP_US) {
        /* 采样间隔过长时重建测速窗口，保留本轮累计位置和原点。 */
        clear_return_assist(pi);
        clear_speed_window(pi);
        pi->speed_mps = 0.0f;
        pi->target_mps = 0.0f;
        pi->trim_deg = 0.0f;
        pi->integral_deg = 0.0f;
        pi->feedforward_duty = 0.0f;
        return;
    }

    dt = (float)elapsed_us * 0.000001f;
    push_speed_window(pi, travel_m, dt);
    measured_mps = window_speed_mps(pi);
    pi->speed_mps += (measured_mps - pi->speed_mps) * (dt / (SPEED_FILTER_TAU_S + dt));

    if (return_allowed) {
        float desired_mps = position_speed_target(pi, cosf(heading_deg * DEG_TO_RAD), dt);
        pi->target_mps = ramp_return_speed(pi->target_mps, desired_mps, dt);
    } else {
        clear_return_assist(pi);
        pi->target_mps = 0.0f;
    }
    update_speed_pi(pi, kp, ki, dt, pd_trim, feedforward_per_mps);
}
