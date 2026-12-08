/*
 * 平衡小车主程序。
 * 控制链为位置误差、速度 PI、俯仰 PD 和电机输出。
 * 航向闭环通过左右轮差速修正，主循环同时维护采样、菜单、存档和日志。
 */

#include "board.h"
#include "OLED.h"
#include "bsp_hc04.h"
#include "bsp_led.h"
#include "bsp_uart.h"
#include "cart_drive.h"
#include "cart_heading.h"
#include "cart_menu.h"
#include "cart_pd_command.h"
#include "cart_sensors.h"
#include "cart_speed.h"
#include "cart_tf_log.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define IMU_POLL_US       1000U
#define IMU_STALE_US     15000U
#define IMU_STARTUP_US  100000U
#define IMU_RETRY_US    500000U
#define REPORT_US       200000U
#define HC04_STARTUP_US  350000U
#define SPP_HEADER_EVERY    25U
#define MENU_LOG_CAPACITY   32U
#define SERIAL_LINE_CAPACITY 192U
#define STATUS_LED_COUNT     3U
#define LED_SLOW_HALF_US 500000U
#define LED_FAST_HALF_US 125000U
#define LOG_BT                 1U
#define LOG_UART               2U
#define LOG_DEFAULT       (LOG_BT | LOG_UART)
#define SETTINGS_PAGE_SIZE    32U
#define PD_SLOT_BASE      0x0F80U
#define PD_RECORD_SIZE        11U
#define SETTINGS_POLL_US     500U
#define SETTINGS_MAX_POLLS    20U
#define CALIBRATION_SLOT_BASE 0x0F00U
#define CALIBRATION_RECORD_SIZE 13U
#define CALIBRATION_TRIM_OFFSET 5U
#define CALIBRATION_DEADBAND_OFFSET 7U
#define SPEED_SLOT_BASE   0x0F40U
#define SPEED_RECORD_SIZE     14U
#define SPEED_MODE_OFFSET      9U
#define SPEED_FEEDFORWARD_OFFSET 10U
/* EEPROM 暂存区要容纳最大的一种记录，当前为含速度前馈的速度参数。 */
#define SETTINGS_RECORD_MAX SPEED_RECORD_SIZE
#define LOG_SLOT_BASE     0x0FC0U
#define LOG_RECORD_SIZE        8U
#define JOG_US          300000U
#define JOG_DUTY            20
#define METER_HOLD_US  8000000U
#define METER_DUTY          100
#define ADC_AVERAGE_COUNT   16U
#define PITCH_BIAS_FRAMES     400U
#define PITCH_CAL_GAP_US    25000U
#define PITCH_BIAS_LIMIT     1310  /* 20 deg/s at the configured gyro scale. */
#define PITCH_GYRO_CHANGE     130  /* 2 deg/s during the stationary window. */
#define PITCH_ACCEL_CHANGE    410  /* 0.05 g during the stationary window. */
#define GYRO_COUNTS_PER_DPS 65.5f
#define ACC_COUNTS_PER_G   8192.0f
#define PITCH_FILTER_TAU_S 0.5f
/* 加速度模长偏差在 ±3% 内用全权重，超过 ±10% 拒绝。这里的阈值是平方比。 */
#define PITCH_ACCEL_MIN_SQ  0.81f
#define PITCH_ACCEL_LOW_SQ  0.9409f
#define PITCH_ACCEL_HIGH_SQ 1.0609f
#define PITCH_ACCEL_MAX_SQ  1.21f
#define PITCH_ACCEL_FULL_ERROR_DEG 1.0f
#define PITCH_ACCEL_REJECT_ERROR_DEG 5.0f
#define RAD_TO_DEG         57.29578f

#define BALANCE_TRIM_MAX_HUNDREDTHS 500U
#define BALANCE_DEADBAND_MAX_TENTHS 200U
#define BALANCE_DEADBAND_BLEND_TENTHS 30U
#define BALANCE_DEFAULT_KP      5.0f
#define BALANCE_DEFAULT_KD      0.25f
#define BALANCE_DUTY_DEFAULT_TENTHS  250U
#define BALANCE_DUTY_MAX_TENTHS      300U
#define BALANCE_ARM_DUTY_FRACTION   0.8f
#define BALANCE_ARM_DEG         5.0f
#define BALANCE_ARM_RATE_DPS   10.0f
#define BALANCE_FALL_DEG       25.0f
#define BALANCE_SHORT_US    3000000U
#define BALANCE_LONG_US    15000000U
#define BALANCE_SHORT_TRACE_US  9000U
#define BALANCE_LONG_TRACE_US  19000U
#define BALANCE_TRACE_CAPACITY (BALANCE_LONG_US / BALANCE_LONG_TRACE_US)

#define SPEED_DEFAULT_KP           4.0f
#define SPEED_DEFAULT_KI           0.5f
#define SPEED_KP_MAX_HUNDREDTHS   1000U
#define SPEED_KI_MAX_HUNDREDTHS    500U
/* 前馈系数按放大 100 倍的整数保存，原始量纲是占空比百分点每（米每秒）。 */
#define SPEED_FEEDFORWARD_MAX_HUNDREDTHS 50000U
/* 抗积分饱和窗口使用直立 PD 输出的慢速平均，减小瞬时峰值对速度积分的影响。 */
#define PD_TRIM_FILTER_TAU_S      0.50f

#define RETURN_PAUSE_DEG             4.0f
#define RETURN_PAUSE_RATE_DPS       45.0f
#define RETURN_RESUME_DEG            2.0f
#define RETURN_RESUME_RATE_DPS      25.0f
#define RETURN_RESUME_PWM_FRACTION  0.75f
#define RETURN_RESUME_US          200000U

typedef struct {
    uint32_t last_frame;
    unsigned bias_frames;
    int32_t gyro_y_sum;
    int32_t gyro_z_sum;
    int32_t accel_x_sum;
    int32_t accel_z_sum;
    float accel_norm_sq_sum;
    float accel_ref_sq;
    CartImuSample bias_reference;
    float gyro_y_bias;
    float gyro_z_bias;
    float angle_deg;
    float rate_dps;
    int valid;
} PitchMonitor;

typedef struct {
    CartImuSample sample;
    PitchMonitor pitch;
    uint32_t last_frame;
    uint32_t last_poll;
    uint32_t retry_since;
    uint32_t frames;
    uint32_t errors;
    uint8_t whoami;
    uint8_t configured;
    uint8_t valid;
} ImuMonitor;

typedef struct {
    uint32_t us;
    float pitch_deg;
    float accel_deg;
    float rate_dps;
    float requested_duty;
    int16_t duty_tenths;
    int16_t left_delta;
    int16_t right_delta;
} BalanceTraceSample;

typedef struct {
    const char *pages[MENU_LOG_CAPACITY];
    unsigned first;
    unsigned count;
} MenuLog;

typedef struct {
    char input[64];
    char reply[SERIAL_LINE_CAPACITY];
    unsigned used;
    int discard;
    unsigned reply_length;
} CommandPort;

typedef enum {
    SETTINGS_PD,
    SETTINGS_SPEED,
    SETTINGS_CALIBRATION
} SettingsKind;

enum {
    DEADBAND_LEFT_FORWARD,
    DEADBAND_LEFT_REVERSE,
    DEADBAND_RIGHT_FORWARD,
    DEADBAND_RIGHT_REVERSE,
    DEADBAND_COUNT
};

typedef struct {
    int trim_hundredths;
    uint8_t deadband_tenths[DEADBAND_COUNT];
} BalanceCalibration;

static struct {
    CommandPort *port;
    uint32_t last_poll;
    unsigned polls_remaining;
    SettingsKind kind;
    uint16_t address;
    int slot;
    unsigned length;
    uint8_t record[SETTINGS_RECORD_MAX];
} settings_write;

static BalanceTraceSample balance_trace[BALANCE_TRACE_CAPACITY];
static unsigned balance_trace_count;
static unsigned balance_trace_next;
static uint32_t balance_trace_last_us;
static uint32_t balance_trace_step_us;
static uint16_t balance_trace_left;
static uint16_t balance_trace_right;
static const char *balance_trace_stop_reason;

static uint32_t jog_started;
static uint32_t jog_duration;
static int jogging;
static int balance_protection_stop;
static float balance_kp = BALANCE_DEFAULT_KP;
static float balance_kd = BALANCE_DEFAULT_KD;
static unsigned balance_duty_limit_tenths = BALANCE_DUTY_DEFAULT_TENTHS;
static BalanceCalibration calibration;
static uint8_t calibration_sequence;
static int calibration_slot = -1;
static uint8_t pd_sequence;
static int pd_slot = -1;
static uint32_t balance_started;
static uint32_t balance_duration;
static CartBalanceView balance = {.status = "Hold OK to arm"};
static CartSpeedPI balance_speed;
static uint32_t heading_last_frame;
static uint32_t position_last_unstable;
static int position_return_paused;
static float speed_kp = SPEED_DEFAULT_KP;
static float speed_ki = SPEED_DEFAULT_KI;
static float speed_kf = CART_SPEED_FEEDFORWARD_DEFAULT_PER_MPS;
static uint8_t speed_sequence;
static int speed_slot = -1;
static float pd_trim_duty;
static uint32_t pd_trim_last_us;
static uint16_t last_left;
static uint16_t last_right;
static uint8_t log_flags = LOG_DEFAULT;
static uint8_t log_sequence;
static int log_slot = -1;

static const char report_header[] =
    "ms,jog,dl,dr,vbat_mV,whoami,valid,frames,errors,ax,ay,az,gx,gy,gz\r\n";

/* 用 TIM5 建立 1 微秒自由运行计数，供采样调度、保护和日志共用。 */
static void timebase_init(void)
{
    RCC_ClocksTypeDef clocks;
    TIM_TimeBaseInitTypeDef timer;
    uint32_t timer_hz;

    RCC_GetClocksFreq(&clocks);
    timer_hz = clocks.PCLK1_Frequency;
    if (timer_hz != clocks.HCLK_Frequency) {
        timer_hz *= 2U;
    }

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM5, ENABLE);
    TIM_TimeBaseStructInit(&timer);
    timer.TIM_Prescaler = (uint16_t)(timer_hz / 1000000U - 1U);
    timer.TIM_Period = UINT32_MAX;
    TIM_TimeBaseInit(TIM5, &timer);
    TIM_Cmd(TIM5, ENABLE);
}

/* 读取 32 位微秒时钟，调用方用无符号差值处理回绕。 */
static uint32_t micros(void)
{
    return TIM_GetCounter(TIM5);
}

/* 检查 IMU 配置、姿态有效性和距最后一帧的时间。 */
static int pitch_is_fresh(const ImuMonitor *imu, uint32_t now)
{
    return imu->valid && imu->pitch.valid &&
           now - imu->pitch.last_frame < IMU_STALE_US;
}

/* 汇总姿态、电机和 TF 状态，仅在灯态变化时写 GPIO。 */
static void service_status_leds(uint32_t now, const ImuMonitor *imu, CartTfStatus tf_status)
{
    static const unsigned imu_led = 1U << 0;
    static const unsigned motor_led = 1U << 1;
    static const unsigned tf_led = 1U << 2;
    static unsigned shown;
    unsigned next = 0U;
    unsigned changed;
    unsigned i;
    int slow_on = (now / LED_SLOW_HALF_US & 1U) == 0U;
    int fast_on = (now / LED_FAST_HALF_US & 1U) == 0U;

    if (pitch_is_fresh(imu, now) || (imu->valid ? slow_on : fast_on)) {
        next |= imu_led;
    }
    if (balance.active || jogging || (balance_protection_stop && fast_on)) {
        next |= motor_led;
    }
    switch (tf_status) {
    case CART_TF_CHECKING:
    case CART_TF_SAVING:
        next |= tf_led;
        break;
    case CART_TF_ENABLED:
    case CART_TF_SAVED:
        if (slow_on) {
            next |= tf_led;
        }
        break;
    case CART_TF_CARD_ERROR:
    case CART_TF_WRITE_ERROR:
        if (fast_on) {
            next |= tf_led;
        }
        break;
    default:
        break;
    }

    changed = next ^ shown;
    for (i = 0U; i < STATUS_LED_COUNT && changed != 0U; ++i, changed >>= 1U) {
        if ((changed & 1U) != 0U) {
            bsp_led_set((uint8_t)(i + 1U), (next & (1U << i)) != 0U ? LED_ON : LED_OFF);
        }
    }
    shown = next;
}

/* 识别正在保存且会改变速度环开关的 EEPROM 请求。 */
static int speed_mode_change_pending(void)
{
    return settings_write.port != NULL && settings_write.kind == SETTINGS_SPEED &&
           settings_write.record[SPEED_MODE_OFFSET] != balance.speed_pi_enabled;
}

/* 在电机停止且速度环可用时切换位置闭环。 */
static const char *set_position_hold(int enable)
{
    if (jogging || balance.active) {
        return "ERR busy";
    }
    if (enable && speed_mode_change_pending()) {
        return "ERR saving";
    }
    if (enable && !balance.speed_pi_enabled) {
        return "ERR speed off";
    }
    balance.position_hold_enabled = enable;
    return NULL;
}

/* 在电机停止时切换航向保持。 */
static const char *set_heading_hold(int enable)
{
    if (jogging || balance.active) {
        return "ERR busy";
    }
    balance.heading_hold_enabled = enable;
    return NULL;
}

/* 清空本轮记录，采集启动时的编码器、俯仰和航向基准。 */
static void begin_balance_trace(uint32_t now, float pitch_deg, float mechanical_trim_deg)
{
    balance_protection_stop = 0;
    balance_trace_count = 0U;
    balance_trace_next = 0U;
    balance_trace_last_us = now;
    cart_drive_read_encoders(&balance_trace_left, &balance_trace_right);
    cart_speed_reset(&balance_speed, now, balance_trace_left, balance_trace_right, pitch_deg);
    pd_trim_duty = 0.0f;
    pd_trim_last_us = now;
    balance.heading_deg = 0.0f;
    heading_last_frame = now;
    position_return_paused = 1;
    position_last_unstable = now;
    cart_tf_log_begin(balance_trace_left, balance_trace_right, balance_duty_limit_tenths,
                      balance.speed_pi_enabled, balance.position_hold_enabled,
                      mechanical_trim_deg, calibration.deadband_tenths);
}

/* 按串口日志采样间隔存入环形缓冲，编码器增量统一以车头方向为正。 */
static void record_balance_trace(const ImuMonitor *imu, uint32_t now, float requested_duty)
{
    BalanceTraceSample *sample;
    uint16_t left;
    uint16_t right;

    if (now - balance_trace_last_us < balance_trace_step_us) {
        return;
    }
    cart_drive_read_encoders(&left, &right);
    /* 串口记录使用固定容量环形缓冲，连续试验只保留最近数据。 */
    sample = &balance_trace[balance_trace_next];
    balance_trace_next = (balance_trace_next + 1U) % BALANCE_TRACE_CAPACITY;
    if (balance_trace_count < BALANCE_TRACE_CAPACITY) {
        ++balance_trace_count;
    }
    sample->us = now - balance_started;
    sample->pitch_deg = imu->pitch.angle_deg;
    sample->accel_deg = atan2f(imu->sample.ax, imu->sample.az) * RAD_TO_DEG;
    sample->rate_dps = imu->pitch.rate_dps;
    sample->requested_duty = requested_duty;
    sample->duty_tenths = (int16_t)balance.duty_tenths;
    sample->left_delta = (int16_t)(-cart_drive_encoder_delta(left, balance_trace_left));
    sample->right_delta = (int16_t)cart_drive_encoder_delta(right, balance_trace_right);
    balance_trace_left = left;
    balance_trace_right = right;
    balance_trace_last_us = now;
}

/* 按表头、数据行和停轮摘要的顺序格式化串口日志。 */
static int format_balance_trace(char *line, unsigned size, unsigned row)
{
    const BalanceTraceSample *sample;
    int length;

    if (row == 0U) {
        length = snprintf(line, size,
                          "pd_us,pitch_deg,accel_deg,rate_dps,pwm_req,pwm,dl_fwd,dr_fwd\r\n");
    } else if (row <= balance_trace_count) {
        unsigned oldest = (balance_trace_next + BALANCE_TRACE_CAPACITY -
                           balance_trace_count) % BALANCE_TRACE_CAPACITY;
        uint32_t origin = balance_duration == 0U ? balance_trace[oldest].us : 0U;

        sample = &balance_trace[(oldest + row - 1U) % BALANCE_TRACE_CAPACITY];
        length = snprintf(line, size, "%lu,%.2f,%.2f,%.2f,%.2f,%.1f,%d,%d\r\n",
                          (unsigned long)(sample->us - origin), sample->pitch_deg, sample->accel_deg,
                          sample->rate_dps, sample->requested_duty, sample->duty_tenths / 10.0f,
                          (int)sample->left_delta, (int)sample->right_delta);
    } else {
        length = snprintf(line, size, "PD stop: %s (%u samples)\r\n",
                          balance_trace_stop_reason, balance_trace_count);
    }
    return length < 0 || length >= (int)size ? 0 : length;
}

/* 先撤销电机输出，再更新停轮原因并交给日志模块。 */
static void stop_balance(const char *status, const char *reason, int protection_stop)
{
    cart_drive_stop();
    balance.active = 0;
    balance.duty_tenths = 0;
    balance_speed = (CartSpeedPI){0};
    balance.heading_deg = 0.0f;
    heading_last_frame = 0U;
    balance.status = status;
    balance_protection_stop = protection_stop;
    balance_trace_stop_reason = reason;
    cart_tf_log_finish(reason);
}

/* 将俯仰误差和陀螺角速度换算成带符号的 PWM 百分比。 */
static float balance_requested_duty(float angle_error, float rate_dps)
{
    return balance_kp * angle_error + balance_kd * rate_dps;
}

/* 把千分之一占空比单位换算为百分比。 */
static float balance_duty_limit(void)
{
    return (float)balance_duty_limit_tenths * 0.1f;
}

/* 读取存档中的机械平衡角，单位由百分之一度换为度。 */
static float balance_mechanical_trim(void)
{
    return (float)calibration.trim_hundredths * 0.01f;
}

/* 用去零偏后的 GZ 换算航向角速度，单位为度每秒。 */
static float yaw_rate_dps(const ImuMonitor *imu)
{
    return (imu->sample.gz - imu->pitch.gyro_z_bias) / GYRO_COUNTS_PER_DPS;
}

/* 按指定车轮和方向补偿低速死区，保留零点和对应的 PWM 上限。 */
static int compensate_balance_duty(int duty, unsigned forward_index, unsigned reverse_index)
{
    unsigned start_tenths = calibration.deadband_tenths[duty < 0 ? reverse_index : forward_index];
    if (duty == 0 || start_tenths == 0U) {
        return duty;
    }
    unsigned magnitude = (unsigned)(duty < 0 ? -duty : duty);
    unsigned blend = magnitude < BALANCE_DEADBAND_BLEND_TENTHS ? magnitude : BALANCE_DEADBAND_BLEND_TENTHS;
    unsigned scale = balance_duty_limit_tenths * BALANCE_DEADBAND_BLEND_TENTHS;
    /* 低占空比处逐步加入死区补偿，到设定上限时补偿减为零。 */
    unsigned boost = (start_tenths * (balance_duty_limit_tenths - magnitude) * blend + scale / 2U) / scale;

    return duty < 0 ? -(int)(magnitude + boost) : (int)(magnitude + boost);
}

/* 检查姿态是否允许位置或航向外环继续施加修正。 */
static int balance_attitude_stable(float angle_deg, float rate_dps)
{
    return fabsf(angle_deg) < RETURN_PAUSE_DEG && fabsf(rate_dps) < RETURN_PAUSE_RATE_DPS;
}

/* 按倾角、角速度和 PWM 余量暂停回位，满足恢复条件一段时间后再放行。 */
static int position_can_return(uint32_t now, float angle_deg, float rate_dps,
                               float requested_duty, float duty_limit)
{
    if (!balance.position_hold_enabled) {
        return 0;
    }
    if (!balance_attitude_stable(angle_deg, rate_dps) || fabsf(requested_duty) >= duty_limit) {
        position_return_paused = 1;
    }
    if (position_return_paused) {
        if (fabsf(angle_deg) > RETURN_RESUME_DEG || fabsf(rate_dps) > RETURN_RESUME_RATE_DPS ||
            fabsf(requested_duty) > duty_limit * RETURN_RESUME_PWM_FRACTION) {
            position_last_unstable = now;
            return 0;
        }
        if (now - position_last_unstable < RETURN_RESUME_US) {
            return 0;
        }
        position_return_paused = 0;
    }
    return 1;
}

/* 处理停轮保护，并在每个新姿态帧依次更新外环、直立输出和日志。 */
static void service_balance(const ImuMonitor *imu, uint32_t now, int new_frame)
{
    float angle_error;
    float base_duty;
    float yaw_rate = 0.0f;
    float requested_duty;
    float duty;
    float limit;
    uint32_t elapsed;
    uint16_t left;
    uint16_t right;
    int return_allowed;
    int left_duty;
    int right_duty;
    CartSpeedTrimRange pd_trim = {-CART_SPEED_TRIM_LIMIT_DEG, CART_SPEED_TRIM_LIMIT_DEG};

    if (!balance.active) {
        return;
    }
    if (!pitch_is_fresh(imu, now)) {
        stop_balance("IMU fault", "IMU fault", 1);
        return;
    }
    angle_error = imu->pitch.angle_deg - balance_mechanical_trim();
    if (fabsf(angle_error) >= BALANCE_FALL_DEG) {
        stop_balance("Tilt stop", "Tilt stop", 1);
        return;
    }
    elapsed = now - balance_started;
    if (balance_duration != 0U && elapsed >= balance_duration) {
        stop_balance("Trial ended", "Trial ended", 0);
        return;
    }
    if (!new_frame) {
        return;
    }

    if (balance_duration != 0U) {
        balance.seconds_left = (balance_duration - elapsed + 999999U) / 1000000U;
    }
    limit = balance_duty_limit();
    base_duty = balance_requested_duty(angle_error, imu->pitch.rate_dps);
    if (balance_kp > 0.0f) {
        float usable_duty = base_duty + balance_speed.feedforward_duty;
        float dt_s = (float)(now - pd_trim_last_us) * 0.000001f;

        pd_trim_duty += (usable_duty - pd_trim_duty) * (dt_s / (PD_TRIM_FILTER_TAU_S + dt_s));
        pd_trim_last_us = now;
        pd_trim.min_deg = (pd_trim_duty - limit) / balance_kp;
        pd_trim.max_deg = (pd_trim_duty + limit) / balance_kp;
    }
    requested_duty = base_duty - balance_kp * balance_speed.trim_deg + balance_speed.feedforward_duty;
    return_allowed = position_can_return(now, angle_error, imu->pitch.rate_dps, requested_duty, limit);
    if (balance.heading_hold_enabled || balance.position_hold_enabled) {
        uint32_t frame = imu->pitch.last_frame;
        yaw_rate = yaw_rate_dps(imu);
        balance.heading_deg = cart_heading_integrate(balance.heading_deg, yaw_rate, frame - heading_last_frame);
        heading_last_frame = frame;
    }
    cart_drive_read_encoders(&left, &right);
    cart_speed_update(&balance_speed, now, left, right, imu->pitch.angle_deg, balance.heading_deg,
                      balance.speed_pi_enabled ? speed_kp : 0.0f,
                      balance.speed_pi_enabled && balance_kp > 0.0f ? speed_ki : 0.0f, pd_trim,
                      balance.speed_pi_enabled ? speed_kf : 0.0f, return_allowed);
    requested_duty = base_duty - balance_kp * balance_speed.trim_deg + balance_speed.feedforward_duty;
    duty = requested_duty;
    if (duty > limit) {
        duty = limit;
    } else if (duty < -limit) {
        duty = -limit;
    }
    balance.duty_tenths = (int)(duty * 10.0f + (duty >= 0.0f ? 0.5f : -0.5f));
    left_duty = compensate_balance_duty(balance.duty_tenths, DEADBAND_LEFT_FORWARD, DEADBAND_LEFT_REVERSE);
    right_duty = compensate_balance_duty(balance.duty_tenths, DEADBAND_RIGHT_FORWARD, DEADBAND_RIGHT_REVERSE);
    if (balance.heading_hold_enabled) {
        if (balance_attitude_stable(angle_error, imu->pitch.rate_dps)) {
            int turn = cart_heading_turn_tenths(balance.heading_deg, yaw_rate, balance.duty_tenths,
                                                (int)balance_duty_limit_tenths);
            if (turn != 0) {
                int left_with_turn = compensate_balance_duty(balance.duty_tenths + turn,
                                                             DEADBAND_LEFT_FORWARD, DEADBAND_LEFT_REVERSE);
                int right_with_turn = compensate_balance_duty(balance.duty_tenths - turn,
                                                              DEADBAND_RIGHT_FORWARD, DEADBAND_RIGHT_REVERSE);
                turn = cart_heading_compensated_turn(left_duty, right_duty, left_with_turn, right_with_turn,
                                                      (int)balance_duty_limit_tenths);
                left_duty += turn;
                right_duty -= turn;
            }
        }
    }
    /* 当前接线下，左通道正向、右通道反向，都是各自车轮向前。 */
    cart_drive_set_tenths(left_duty, -right_duty);
    record_balance_trace(imu, now, requested_duty);
    cart_tf_log_record(elapsed, &imu->sample, imu->pitch.angle_deg, imu->pitch.rate_dps,
                       requested_duty, balance.duty_tenths, balance_kp, balance_kd,
                       balance_speed.speed_mps, balance_speed.trim_deg, speed_kp, speed_ki,
                       balance_speed.position_m, balance_speed.target_mps);
}

/* 处理实体按键与 USB 单键，统一执行停轮、启动和点动等动作。 */
static void service_motor_test(uint32_t now, const ImuMonitor *imu, int serial)
{
    int local = cart_menu_command(now, jogging || balance.active);
    int command = local != 0 ? local : serial;
    int left = 0;
    int right = 0;
    uint32_t duration = JOG_US;

    if (command == 'X' || serial == 'X' || serial == 'x' ||
        (jogging && now - jog_started >= jog_duration)) {
        if (balance.active) {
            stop_balance("Hold OK to arm", "Manual stop", 0);
        } else if (jogging) {
            cart_drive_stop();
            jogging = 0;
        }
        return;
    }
    if (local == 'P') {
        (void)set_position_hold(!balance.position_hold_enabled);
        return;
    }
    if (local == 'H') {
        (void)set_heading_hold(!balance.heading_hold_enabled);
        return;
    }
    if (local == 'T' && !jogging && !balance.active) {
        cart_tf_log_select();
        return;
    }
    if (jogging || balance.active || balance_trace_stop_reason != NULL || cart_tf_log_pending()) {
        return;
    }

    if (local == 'U' || local == 'V' || local == 'W') {
        float mechanical_trim_deg = balance_mechanical_trim();
        float angle_error = imu->pitch.angle_deg - mechanical_trim_deg;
        float rate_dps = imu->pitch.rate_dps;

        if (!pitch_is_fresh(imu, now)) {
            return;
        }
        /* 会改变启动条件的参数保存完成后才允许开始试验。 */
        if (speed_mode_change_pending() ||
            (settings_write.port != NULL && settings_write.kind == SETTINGS_CALIBRATION)) {
            balance.status = "Saving settings";
            return;
        }
        if (fabsf(angle_error) > BALANCE_ARM_DEG || fabsf(rate_dps) > BALANCE_ARM_RATE_DPS) {
            balance.status = "Hold upright";
        } else if (balance.heading_hold_enabled && fabsf(yaw_rate_dps(imu)) > BALANCE_ARM_RATE_DPS) {
            balance.status = "Hold yaw still";
        } else if (fabsf(balance_requested_duty(angle_error, rate_dps)) >
                   BALANCE_ARM_DUTY_FRACTION * balance_duty_limit()) {
            balance.status = "Need PWM margin";
        } else {
            balance_started = now;
            balance_duration = 0U;
            if (local == 'U') {
                balance_duration = BALANCE_SHORT_US;
            } else if (local == 'V') {
                balance_duration = BALANCE_LONG_US;
            }
            balance_trace_step_us = local == 'U' ? BALANCE_SHORT_TRACE_US : BALANCE_LONG_TRACE_US;
            balance.seconds_left = balance_duration / 1000000U;
            begin_balance_trace(now, imu->pitch.angle_deg, mechanical_trim_deg);
            balance.active = 1;
            balance.status = "SW4 to stop";
        }
        return;
    }

    switch (command) {
    case 'L': left = JOG_DUTY; break;
    case 'l': left = -JOG_DUTY; break;
    case 'R': right = JOG_DUTY; break;
    case 'r': right = -JOG_DUTY; break;
    /* 万用表测量模式下，TIM12 的 100% 占空比让所选 PWM 引脚持续为高。 */
    case 'A': left = METER_DUTY; duration = METER_HOLD_US; break;
    case 'a': left = -METER_DUTY; duration = METER_HOLD_US; break;
    case 'B': right = METER_DUTY; duration = METER_HOLD_US; break;
    case 'b': right = -METER_DUTY; duration = METER_HOLD_US; break;
    default: return;
    }

    cart_drive_set(left, right);
    jog_started = now;
    jog_duration = duration;
    jogging = 1;
}

/* 检测单轴读数与参考样本的差值是否在允许范围内。 */
static int axis_within(int value, int reference, int limit)
{
    int difference = value - reference;
    return difference >= -limit && difference <= limit;
}

/* 用陀螺与加速度的绝对阈值和窗口内变化判断能否继续静止校准。 */
static int pitch_sample_is_stationary(const CartImuSample *sample,
                                      const CartImuSample *reference)
{
    return axis_within(sample->gx, 0, PITCH_BIAS_LIMIT) &&
           axis_within(sample->gy, 0, PITCH_BIAS_LIMIT) &&
           axis_within(sample->gz, 0, PITCH_BIAS_LIMIT) &&
           axis_within(sample->gx, reference->gx, PITCH_GYRO_CHANGE) &&
           axis_within(sample->gy, reference->gy, PITCH_GYRO_CHANGE) &&
           axis_within(sample->gz, reference->gz, PITCH_GYRO_CHANGE) &&
           axis_within(sample->ax, reference->ax, PITCH_ACCEL_CHANGE) &&
           axis_within(sample->ay, reference->ay, PITCH_ACCEL_CHANGE) &&
           axis_within(sample->az, reference->az, PITCH_ACCEL_CHANGE);
}

/* 清空当前姿态校准窗口，等待后续稳定样本。 */
static void reset_pitch_calibration(PitchMonitor *pitch)
{
    pitch->valid = 0;
    pitch->bias_frames = 0U;
    pitch->gyro_y_sum = 0;
    pitch->gyro_z_sum = 0;
    pitch->accel_x_sum = 0;
    pitch->accel_z_sum = 0;
    pitch->accel_norm_sq_sum = 0.0f;
}

/* 按姿态是否已就绪选择允许的帧间隔。 */
static uint32_t pitch_frame_timeout(const PitchMonitor *pitch)
{
    return pitch->valid ? IMU_STALE_US : PITCH_CAL_GAP_US;
}

/* 根据加速度模长与静止参考的比值确定融合权重。 */
static float pitch_accel_weight(float ratio)
{
    if (ratio <= PITCH_ACCEL_MIN_SQ || ratio >= PITCH_ACCEL_MAX_SQ) {
        return 0.0f;
    }
    if (ratio < PITCH_ACCEL_LOW_SQ) {
        return (ratio - PITCH_ACCEL_MIN_SQ) / (PITCH_ACCEL_LOW_SQ - PITCH_ACCEL_MIN_SQ);
    }
    if (ratio > PITCH_ACCEL_HIGH_SQ) {
        return (PITCH_ACCEL_MAX_SQ - ratio) / (PITCH_ACCEL_MAX_SQ - PITCH_ACCEL_HIGH_SQ);
    }
    return 1.0f;
}

/* 校准静止零偏，并用陀螺积分和有条件的加速度校正更新姿态。 */
static void update_pitch(PitchMonitor *pitch, const CartImuSample *sample, uint32_t now, int motor_active)
{
    float ax = sample->ax;
    float ay = sample->ay;
    float az = sample->az;
    float accel_sq = ax * ax + ay * ay + az * az;
    float g_sq = ACC_COUNTS_PER_G * ACC_COUNTS_PER_G;
    uint32_t elapsed = now - pitch->last_frame;
    float dt, predicted, weight;

    pitch->last_frame = now;
    if (elapsed == 0U || elapsed >= pitch_frame_timeout(pitch)) {
        reset_pitch_calibration(pitch);
        return;
    }

    /* 通过校准窗口内的读数变化确认静止，允许存在待估计的固定陀螺零偏。 */
    if (!pitch->valid) {
        if (pitch->bias_frames == 0U) {
            pitch->bias_reference = *sample;
        }
        if (accel_sq < PITCH_ACCEL_MIN_SQ * g_sq || accel_sq > PITCH_ACCEL_MAX_SQ * g_sq ||
            !pitch_sample_is_stationary(sample, &pitch->bias_reference)) {
            reset_pitch_calibration(pitch);
            return;
        }
        pitch->gyro_y_sum += sample->gy;
        pitch->gyro_z_sum += sample->gz;
        pitch->accel_x_sum += sample->ax;
        pitch->accel_z_sum += sample->az;
        pitch->accel_norm_sq_sum += accel_sq;
        if (++pitch->bias_frames < PITCH_BIAS_FRAMES) {
            return;
        }
        pitch->gyro_y_bias = (float)pitch->gyro_y_sum / PITCH_BIAS_FRAMES;
        pitch->gyro_z_bias = (float)pitch->gyro_z_sum / PITCH_BIAS_FRAMES;
        pitch->accel_ref_sq = pitch->accel_norm_sq_sum / PITCH_BIAS_FRAMES;
        pitch->angle_deg = atan2f((float)pitch->accel_x_sum, (float)pitch->accel_z_sum) * RAD_TO_DEG;
        pitch->rate_dps = 0.0f;
        pitch->valid = 1;
        return;
    }

    /* 当前 IMU 安装方向下，车身前倾使原始 GY 减小，换算时取反。 */
    pitch->rate_dps = (pitch->gyro_y_bias - sample->gy) / GYRO_COUNTS_PER_DPS;
    dt = (float)elapsed * 0.000001f;
    predicted = pitch->angle_deg + pitch->rate_dps * dt;
    weight = pitch_accel_weight(accel_sq / pitch->accel_ref_sq);
    if (weight > 0.0f) {
        float error = atan2f(ax, az) * RAD_TO_DEG - predicted;
        float abs_error;
        if (error > 180.0f) {
            error -= 360.0f;
        } else if (error < -180.0f) {
            error += 360.0f;
        }
        abs_error = fabsf(error);
        if (abs_error > PITCH_ACCEL_FULL_ERROR_DEG) {
            if (motor_active) {
                /* 前后加速时加速度模长仍可能接近 1 g，进一步按加速度角与预测角的差异加权。 */
                weight *= fmaxf(0.0f, (PITCH_ACCEL_REJECT_ERROR_DEG - abs_error) /
                                      (PITCH_ACCEL_REJECT_ERROR_DEG - PITCH_ACCEL_FULL_ERROR_DEG));
            } else {
                /* 停轮时可以逐步校正较大的融合角偏差。 */
                error = copysignf(PITCH_ACCEL_FULL_ERROR_DEG, error);
            }
        }
        predicted += weight * dt / (PITCH_FILTER_TAU_S + dt) * error;
    }
    if (predicted > 180.0f) {
        predicted -= 360.0f;
    } else if (predicted < -180.0f) {
        predicted += 360.0f;
    }
    pitch->angle_deg = predicted;
}

/* 负责 IMU 初始化、读帧、出错恢复和姿态更新调度。 */
static void service_imu(ImuMonitor *imu, uint32_t now)
{
    int result;

    if (!imu->configured) {
        if (jogging || balance.active || now - imu->retry_since < IMU_RETRY_US) {
            return;
        }
        imu->retry_since = now;
        if (cart_imu_configure(&imu->whoami) == 1) {
            imu->configured = 1U;
            imu->last_frame = micros();
            imu->last_poll = imu->last_frame;
        } else {
            ++imu->errors;
        }
        return;
    }

    if (now - imu->last_poll < IMU_POLL_US) {
        return;
    }
    imu->last_poll = now;

    result = cart_imu_poll(&imu->sample);
    if (result == 1) {
        imu->last_frame = now;
        ++imu->frames;
        imu->valid = 1U;
        if (jogging && !imu->pitch.valid) {
            reset_pitch_calibration(&imu->pitch);
        } else {
            update_pitch(&imu->pitch, &imu->sample, now, balance.active || jogging);
        }
    } else if (result < 0) {
        ++imu->errors;
    }

    if (micros() - imu->last_frame >= (imu->valid ? pitch_frame_timeout(&imu->pitch) : IMU_STARTUP_US)) {
        imu->valid = 0U;
        reset_pitch_calibration(&imu->pitch);
        imu->configured = 0U;
        imu->retry_since = micros();
    }
}

/* 分轮询累积 ADC 采样并换算电池毫伏值，避免等待转换。 */
static void service_battery(uint32_t now, int *battery_mv)
{
    static uint32_t window_started;
    static uint32_t sum;
    static unsigned remaining;
    uint16_t raw;
    int result;

    if (remaining == 0U) {
        if (now - window_started >= REPORT_US) {
            window_started = now;
            sum = 0U;
            remaining = ADC_AVERAGE_COUNT;
            cart_battery_start();
        }
        return;
    }
    result = cart_battery_poll(&raw);
    if (result < 0) {
        remaining = 0U;
        *battery_mv = -1;
    } else if (result > 0) {
        sum += raw;
        if (--remaining != 0U) {
            cart_battery_start();
        } else {
            /* 按 ADC 参考电压 3300 mV、上臂 100 kΩ 和下臂 22 kΩ 换算电池电压。 */
            sum = (sum + ADC_AVERAGE_COUNT / 2U) / ADC_AVERAGE_COUNT;
            *battery_mv = (int)((sum * 3300U * 122U + (4095U * 22U) / 2U) / (4095U * 22U));
        }
    }
}

/* 格式化普通外设状态行，报告编码器、IMU 和电池数据。 */
static int format_report(char *line, unsigned size, const ImuMonitor *imu,
                         int battery_mv)
{
    uint16_t left;
    uint16_t right;
    int32_t left_delta;
    int32_t right_delta;
    const CartImuSample *sample = &imu->sample;

    cart_drive_read_encoders(&left, &right);
    left_delta = cart_drive_encoder_delta(left, last_left);
    right_delta = cart_drive_encoder_delta(right, last_right);
    last_left = left;
    last_right = right;

    return snprintf(line, size,
                    "%lu,%u,%ld,%ld,%d,%02X,%u,%lu,%lu,%d,%d,%d,%d,%d,%d\r\n",
                    (unsigned long)(micros() / 1000U), (unsigned)jogging,
                    (long)left_delta, (long)right_delta, battery_mv,
                    (unsigned)imu->whoami, (unsigned)imu->valid,
                    (unsigned long)imu->frames, (unsigned long)imu->errors,
                    (int)sample->ax, (int)sample->ay, (int)sample->az,
                    (int)sample->gx, (int)sample->gy, (int)sample->gz);
}

/* 计算同一设置的两个 EEPROM 页地址。 */
static uint16_t settings_slot_address(unsigned base, int slot)
{
    return (uint16_t)(base + (unsigned)slot * SETTINGS_PAGE_SIZE);
}

/* CRC-16/CCITT 覆盖记录序号和参数内容，用于发现写入不完整。 */
/* 计算存档内容的 CRC，供上电加载和写入回读核验。 */
static uint16_t settings_record_crc(const uint8_t *data, unsigned length)
{
    uint16_t crc = 0xFFFFU;
    unsigned i;
    unsigned bit;

    for (i = 0U; i < length; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (bit = 0U; bit < 8U; ++bit) {
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000U) != 0U ? 0x1021U : 0U));
        }
    }
    return crc;
}

/* 比较可回绕的存档序号，选出最新有效副本。 */
static int settings_slot_is_newer(uint8_t sequence, uint8_t current_sequence, int current_slot)
{
    uint8_t distance = (uint8_t)(sequence - current_sequence);

    return current_slot < 0 || (distance != 0U && distance < 128U);
}

/* 从两个小端字节还原参数整数。 */
static unsigned settings_gain(const uint8_t *value)
{
    return (unsigned)value[0] | ((unsigned)value[1] << 8);
}

/* 从有效 EEPROM 副本恢复直立 PD 增益。 */
static void load_pd_settings(void)
{
    int slot;

    for (slot = 0; slot < 2; ++slot) {
        uint8_t record[PD_RECORD_SIZE];
        uint16_t crc;
        unsigned kp;
        unsigned kd;

        if (!oled_eeprom_read(settings_slot_address(PD_SLOT_BASE, slot), record, sizeof(record)) ||
            memcmp(record, "PD1\1", 4U) != 0) {
            continue;
        }
        crc = settings_record_crc(record + 4, 5U);
        kp = settings_gain(record + 5);
        kd = settings_gain(record + 7);
        if (record[9] != (uint8_t)(crc >> 8) || record[10] != (uint8_t)crc ||
            kp > PD_KP_MAX_HUNDREDTHS || kd > PD_KD_MAX_HUNDREDTHS) {
            continue;
        }
        if (settings_slot_is_newer(record[4], pd_sequence, pd_slot)) {
            pd_slot = slot;
            pd_sequence = record[4];
            balance_kp = (float)kp / 100.0f;
            balance_kd = (float)kd / 100.0f;
        }
    }
}

/* 把通过验证的速度参数同步到运行状态。 */
static void apply_speed_settings(const uint8_t *record, int slot)
{
    speed_slot = slot;
    speed_sequence = record[4];
    speed_kp = (float)settings_gain(record + 5) / 100.0f;
    speed_ki = (float)settings_gain(record + 7) / 100.0f;
    speed_kf = (float)settings_gain(record + SPEED_FEEDFORWARD_OFFSET) / 100.0f;
    balance.speed_pi_enabled = record[SPEED_MODE_OFFSET];
    if (!balance.speed_pi_enabled) {
        balance.position_hold_enabled = 0;
    }
}

/* 选择最新有效的速度存档，并处理旧版参数记录。 */
static void load_speed_settings(void)
{
    int slot;

    for (slot = 0; slot < 2; ++slot) {
        uint8_t record[SPEED_RECORD_SIZE];
        uint16_t crc;

        if (!oled_eeprom_read(settings_slot_address(SPEED_SLOT_BASE, slot), record, sizeof(record)) ||
            memcmp(record, "SPD\2", 4U) != 0 ||
            record[SPEED_MODE_OFFSET] > 1U ||
            settings_gain(record + 5) > SPEED_KP_MAX_HUNDREDTHS ||
            settings_gain(record + 7) > SPEED_KI_MAX_HUNDREDTHS ||
            settings_gain(record + SPEED_FEEDFORWARD_OFFSET) > SPEED_FEEDFORWARD_MAX_HUNDREDTHS) {
            continue;
        }
        crc = settings_record_crc(record + 4, sizeof(record) - 6U);
        if (record[12] == (uint8_t)(crc >> 8) && record[13] == (uint8_t)crc &&
            settings_slot_is_newer(record[4], speed_sequence, speed_slot)) {
            apply_speed_settings(record, slot);
        }
    }
}

/* 格式化速度环开关、增益及保存确认。 */
static int format_speed_settings(char *reply, unsigned size, int saved)
{
    return snprintf(reply, size, "%sSPD1 %s kp=%.2f ki=%.2f kf=%.1f%s\r\n", saved ? "OK " : "",
                    balance.speed_pi_enabled ? "ON" : "OFF", speed_kp, speed_ki, speed_kf,
                    saved ? " SAVED" : "");
}

/* 应用已验证的机械平衡角和四路死区补偿。 */
static void apply_balance_calibration(const uint8_t *record, int slot)
{
    calibration_slot = slot;
    calibration_sequence = record[4];
    calibration.trim_hundredths = (int)settings_gain(record + CALIBRATION_TRIM_OFFSET) -
                                  (int)BALANCE_TRIM_MAX_HUNDREDTHS;
    memcpy(calibration.deadband_tenths, record + CALIBRATION_DEADBAND_OFFSET, DEADBAND_COUNT);
}

/* 读取最新有效的机械平衡角及死区存档。 */
static void load_balance_calibration(void)
{
    for (int slot = 0; slot < 2; ++slot) {
        uint8_t record[CALIBRATION_RECORD_SIZE];
        uint16_t crc;
        unsigned i;

        if (!oled_eeprom_read(settings_slot_address(CALIBRATION_SLOT_BASE, slot), record, sizeof(record)) ||
            memcmp(record, "BAL\1", 4U) != 0 ||
            settings_gain(record + CALIBRATION_TRIM_OFFSET) > 2U * BALANCE_TRIM_MAX_HUNDREDTHS) {
            continue;
        }
        for (i = 0U; i < DEADBAND_COUNT; ++i) {
            if (record[CALIBRATION_DEADBAND_OFFSET + i] > BALANCE_DEADBAND_MAX_TENTHS) {
                break;
            }
        }
        crc = settings_record_crc(record + 4, sizeof(record) - 6U);
        if (i == DEADBAND_COUNT && record[sizeof(record) - 2U] == (uint8_t)(crc >> 8) &&
            record[sizeof(record) - 1U] == (uint8_t)crc &&
            settings_slot_is_newer(record[4], calibration_sequence, calibration_slot)) {
            apply_balance_calibration(record, slot);
        }
    }
}

/* 输出机械平衡角及死区补偿的查询或保存结果。 */
static int format_balance_calibration(char *reply, unsigned size, int saved)
{
    return snprintf(reply, size, "%sPD1CAL trim=%.2f lf=%.1f lr=%.1f rf=%.1f rr=%.1f%s\r\n",
                    saved ? "OK " : "", balance_mechanical_trim(),
                    calibration.deadband_tenths[DEADBAND_LEFT_FORWARD] * 0.1f,
                    calibration.deadband_tenths[DEADBAND_LEFT_REVERSE] * 0.1f,
                    calibration.deadband_tenths[DEADBAND_RIGHT_FORWARD] * 0.1f,
                    calibration.deadband_tenths[DEADBAND_RIGHT_REVERSE] * 0.1f,
                    saved ? " SAVED" : "");
}

/* 写入另一页，保留上一份有效记录以便失败时恢复。 */
/* 把设置写入安排到另一页，等待主循环分步处理。 */
static int queue_settings_write(CommandPort *port, SettingsKind kind, unsigned base, int current_slot,
                                uint8_t *record, unsigned size)
{
    uint16_t crc;
    int slot = current_slot == 0 ? 1 : 0;

    if (settings_write.port != NULL) {
        return snprintf(port->reply, sizeof(port->reply), "ERR saving\r\n");
    }
    crc = settings_record_crc(record + 4, size - 6U);
    record[size - 2U] = (uint8_t)(crc >> 8);
    record[size - 1U] = (uint8_t)crc;
    memcpy(settings_write.record, record, size);
    settings_write.kind = kind;
    settings_write.address = settings_slot_address(base, slot);
    settings_write.slot = slot;
    settings_write.length = size;
    settings_write.polls_remaining = 0U;
    settings_write.port = port;
    return 0;
}

/* 校验运行状态，准备保存一组 PD 增益。 */
static int request_pd_settings(CommandPort *port, unsigned kp, unsigned kd)
{
    uint8_t record[PD_RECORD_SIZE] = {
        'P', 'D', '1', 1U, (uint8_t)(pd_sequence + 1U),
        (uint8_t)kp, (uint8_t)(kp >> 8), (uint8_t)kd, (uint8_t)(kd >> 8)
    };

    if (jogging) {
        return snprintf(port->reply, sizeof(port->reply), "ERR busy\r\n");
    }
    return queue_settings_write(port, SETTINGS_PD, PD_SLOT_BASE, pd_slot, record, sizeof(record));
}

/* 准备保存速度环开关及增益。 */
static int request_speed_settings(CommandPort *port, int enabled, unsigned kp, unsigned ki, unsigned kf)
{
    uint8_t record[SPEED_RECORD_SIZE] = {
        'S', 'P', 'D', 2U, (uint8_t)(speed_sequence + 1U),
        (uint8_t)kp, (uint8_t)(kp >> 8), (uint8_t)ki, (uint8_t)(ki >> 8), (uint8_t)enabled,
        (uint8_t)kf, (uint8_t)(kf >> 8)
    };

    if (settings_write.port != NULL) {
        return snprintf(port->reply, sizeof(port->reply), "ERR saving\r\n");
    }
    if (speed_slot >= 0 && enabled == balance.speed_pi_enabled &&
        kp == (unsigned)(speed_kp * 100.0f + 0.5f) && ki == (unsigned)(speed_ki * 100.0f + 0.5f) &&
        kf == (unsigned)(speed_kf * 100.0f + 0.5f)) {
        return format_speed_settings(port->reply, sizeof(port->reply), 1);
    }
    return queue_settings_write(port, SETTINGS_SPEED, SPEED_SLOT_BASE, speed_slot, record, sizeof(record));
}

/* 准备保存机械角和电机死区校准值。 */
static int request_balance_calibration(CommandPort *port, const BalanceCalibration *candidate)
{
    unsigned trim = (unsigned)(candidate->trim_hundredths + (int)BALANCE_TRIM_MAX_HUNDREDTHS);
    uint8_t record[CALIBRATION_RECORD_SIZE] = {
        'B', 'A', 'L', 1U, (uint8_t)(calibration_sequence + 1U), (uint8_t)trim, (uint8_t)(trim >> 8)
    };

    memcpy(record + CALIBRATION_DEADBAND_OFFSET, candidate->deadband_tenths, DEADBAND_COUNT);
    return queue_settings_write(port, SETTINGS_CALIBRATION, CALIBRATION_SLOT_BASE,
                                calibration_slot, record, sizeof(record));
}

/* 返回 1 表示本轮占用了 OLED 与 EEPROM 共用的总线。 */
/* 分步启动 EEPROM 写入和回读，成功后应用新值并回复。 */
static int service_settings_write(uint32_t now)
{
    CommandPort *port = settings_write.port;
    const uint8_t *record = settings_write.record;
    int status = -1;

    if (port == NULL) {
        return 0;
    }
    if (settings_write.polls_remaining == 0U) {
        if (oled_eeprom_begin_write(settings_write.address, record, settings_write.length)) {
            settings_write.last_poll = micros();
            settings_write.polls_remaining = SETTINGS_MAX_POLLS;
            return 1;
        }
    } else {
        if (now - settings_write.last_poll < SETTINGS_POLL_US) {
            return 0;
        }
        settings_write.last_poll = now;
        status = oled_eeprom_check_write(settings_write.address, record, settings_write.length);
        if (status == 0 && --settings_write.polls_remaining != 0U) {
            return 1;
        }
    }

    if (status <= 0) {
        port->reply_length = (unsigned)snprintf(port->reply, sizeof(port->reply), "ERR EEPROM\r\n");
    } else if (settings_write.kind == SETTINGS_SPEED) {
        apply_speed_settings(record, settings_write.slot);
        port->reply_length = (unsigned)format_speed_settings(port->reply, sizeof(port->reply), 1);
    } else if (settings_write.kind == SETTINGS_CALIBRATION) {
        apply_balance_calibration(record, settings_write.slot);
        port->reply_length = (unsigned)format_balance_calibration(port->reply, sizeof(port->reply), 1);
    } else {
        pd_slot = settings_write.slot;
        pd_sequence = record[4];
        balance_kp = (float)settings_gain(record + 5) / 100.0f;
        balance_kd = (float)settings_gain(record + 7) / 100.0f;
        port->reply_length = (unsigned)snprintf(port->reply, sizeof(port->reply),
                                                "OK PD1 kp=%.2f kd=%.2f SAVED\r\n",
                                                balance_kp, balance_kd);
    }
    settings_write.port = NULL;
    return 1;
}

/* 读取蓝牙和 USB2 日志开关的最新有效存档。 */
static void load_log_settings(void)
{
    int slot;

    for (slot = 0; slot < 2; ++slot) {
        uint8_t record[LOG_RECORD_SIZE];
        uint16_t crc;

        if (!oled_eeprom_read(settings_slot_address(LOG_SLOT_BASE, slot), record, sizeof(record)) ||
            memcmp(record, "LOG\1", 4U) != 0 ||
            (record[5] & ~LOG_DEFAULT) != 0U) {
            continue;
        }
        crc = settings_record_crc(record + 4, 2U);
        if (record[6] != (uint8_t)(crc >> 8) || record[7] != (uint8_t)crc) {
            continue;
        }
        if (settings_slot_is_newer(record[4], log_sequence, log_slot)) {
            log_slot = slot;
            log_sequence = record[4];
            log_flags = record[5];
        }
    }
}

/* 轮换 EEPROM 页保存停轮时设置的日志开关。 */
static int save_log_settings(uint8_t flags)
{
    uint8_t sequence = (uint8_t)(log_sequence + 1U);
    uint8_t record[LOG_RECORD_SIZE] = {
        'L', 'O', 'G', 1U, sequence, flags
    };
    uint16_t crc = settings_record_crc(record + 4, 2U);
    int slot = log_slot == 0 ? 1 : 0;

    if (log_slot >= 0 && flags == log_flags) {
        return 1;
    }
    /* 轮换 EEPROM 页，避免部分写入破坏上一份记录。 */
    record[6] = (uint8_t)(crc >> 8);
    record[7] = (uint8_t)crc;
    if (!oled_eeprom_write(settings_slot_address(LOG_SLOT_BASE, slot), record, sizeof(record))) {
        return 0;
    }
    log_slot = slot;
    log_sequence = sequence;
    log_flags = flags;
    return 1;
}

/* 处理 GETLOG 和 SETLOG 查询或保存请求。 */
static int log_command_reply(const char *command, char *reply, unsigned size)
{
    const char *text = pd_command_skip_space(command);
    const char *rest = pd_command_match(text, "GETLOG");
    const char *prefix = "";
    const char *suffix = "";

    if (rest == NULL || *pd_command_skip_space(rest) != '\0') {
        uint8_t mask;
        uint8_t flags;

        rest = pd_command_match(text, "SETLOG");
        if (rest == NULL) {
            return -1;
        }
        if (!pd_command_is_space(*rest)) {
            return snprintf(reply, size, "ERR syntax\r\n");
        }
        text = pd_command_skip_space(rest);
        rest = pd_command_match(text, "BT");
        mask = LOG_BT;
        if (rest == NULL) {
            rest = pd_command_match(text, "UART");
            mask = LOG_UART;
        }
        if (rest == NULL || !pd_command_is_space(*rest)) {
            return snprintf(reply, size, "ERR syntax\r\n");
        }
        text = pd_command_skip_space(rest);
        rest = pd_command_match(text, "ON");
        if (rest != NULL && *pd_command_skip_space(rest) == '\0') {
            flags = log_flags | mask;
        } else {
            rest = pd_command_match(text, "OFF");
            if (rest == NULL || *pd_command_skip_space(rest) != '\0') {
                return snprintf(reply, size, "ERR syntax\r\n");
            }
            flags = log_flags & (uint8_t)~mask;
        }
        if (jogging || balance.active) {
            return snprintf(reply, size, "ERR busy\r\n");
        }
        if (settings_write.port != NULL) {
            return snprintf(reply, size, "ERR saving\r\n");
        }
        if (!save_log_settings(flags)) {
            return snprintf(reply, size, "ERR EEPROM\r\n");
        }
        prefix = "OK ";
        suffix = " SAVED";
    }
    return snprintf(reply, size, "%sLOG BT=%s UART=%s%s\r\n", prefix,
                    (log_flags & LOG_BT) != 0U ? "ON" : "OFF",
                    (log_flags & LOG_UART) != 0U ? "ON" : "OFF", suffix);
}

/* 处理 PWM 限幅查询或停轮设置。 */
static int pd_limit_command_reply(const char *command, char *reply, unsigned size)
{
    const char *rest = pd_command_match(pd_command_skip_space(command), "PD1LIMIT");
    unsigned hundredths;

    if (rest == NULL) {
        return -1;
    }
    if (*rest != '\0' && !pd_command_is_space(*rest)) {
        return snprintf(reply, size, "ERR syntax\r\n");
    }
    rest = pd_command_skip_space(rest);
    if (*rest != '\0') {
        if (jogging || balance.active) {
            return snprintf(reply, size, "ERR busy\r\n");
        }
        rest = pd_command_read_hundredths(rest, BALANCE_DUTY_MAX_TENTHS / 10U, &hundredths);
        if (rest == NULL || *pd_command_skip_space(rest) != '\0' || hundredths % 10U != 0U) {
            return snprintf(reply, size, "ERR syntax\r\n");
        }
        if (hundredths < BALANCE_DUTY_DEFAULT_TENTHS * 10U ||
            hundredths > BALANCE_DUTY_MAX_TENTHS * 10U) {
            return snprintf(reply, size, "ERR range pwm=%u..%u\r\n",
                            BALANCE_DUTY_DEFAULT_TENTHS / 10U, BALANCE_DUTY_MAX_TENTHS / 10U);
        }
        balance_duty_limit_tenths = hundredths / 10U;
    }
    return snprintf(reply, size, "PD1LIMIT pwm=%.1f\r\n", balance_duty_limit());
}

/* 处理机械平衡角及左右电机四向死区命令。 */
static int pd_calibration_command_reply(const char *command, CommandPort *port)
{
    const char *line = pd_command_skip_space(command);
    const char *rest = pd_command_match(line, "PD1TRIM");
    int set_trim = rest != NULL;
    char *reply = port->reply;
    unsigned size = sizeof(port->reply);
    BalanceCalibration candidate = calibration;
    unsigned value;

    if (!set_trim) {
        rest = pd_command_match(line, "PD1DEAD");
    }
    if (rest == NULL) {
        return -1;
    }
    if (*rest != '\0' && !pd_command_is_space(*rest)) {
        return snprintf(reply, size, "ERR syntax\r\n");
    }
    rest = pd_command_skip_space(rest);
    if (*rest == '\0') {
        return format_balance_calibration(reply, size, 0);
    }
    if (jogging || balance.active) {
        return snprintf(reply, size, "ERR busy\r\n");
    }

    if (set_trim) {
        int negative = *rest == '-';
        if (negative || *rest == '+') {
            ++rest;
        }
        rest = pd_command_read_hundredths(rest, BALANCE_TRIM_MAX_HUNDREDTHS / 100U, &value);
        if (rest == NULL || *pd_command_skip_space(rest) != '\0') {
            return snprintf(reply, size, "ERR syntax\r\n");
        }
        if (value > BALANCE_TRIM_MAX_HUNDREDTHS) {
            return snprintf(reply, size, "ERR range trim=-5..5\r\n");
        }
        candidate.trim_hundredths = negative ? -(int)value : (int)value;
    } else {
        for (unsigned i = 0U; i < DEADBAND_COUNT; ++i) {
            rest = pd_command_read_hundredths(rest, BALANCE_DEADBAND_MAX_TENTHS / 10U, &value);
            if (rest == NULL || (i + 1U < DEADBAND_COUNT && !pd_command_is_space(*rest)) ||
                value % 10U != 0U) {
                return snprintf(reply, size, "ERR syntax\r\n");
            }
            if (value > BALANCE_DEADBAND_MAX_TENTHS * 10U) {
                return snprintf(reply, size, "ERR range dead=0..20\r\n");
            }
            candidate.deadband_tenths[i] = (uint8_t)(value / 10U);
            rest = pd_command_skip_space(rest);
        }
        if (*rest != '\0') {
            return snprintf(reply, size, "ERR syntax\r\n");
        }
    }
    return request_balance_calibration(port, &candidate);
}

/* 解析速度环查询、开关和增益设置。 */
static int speed_command_reply(const char *command, CommandPort *port)
{
    const char *action = pd_command_match(pd_command_skip_space(command), "SPD1");
    const char *rest;
    char *reply = port->reply;
    unsigned size = sizeof(port->reply);
    unsigned kp;
    unsigned ki;
    unsigned kf = (unsigned)(speed_kf * 100.0f + 0.5f);
    int turn_on;

    if (action == NULL) {
        return -1;
    }
    if (pd_command_is(action, "GET")) {
        return format_speed_settings(reply, size, 0);
    }

    turn_on = pd_command_is(action, "ON");
    if (turn_on || pd_command_is(action, "OFF")) {
        if (jogging || balance.active) {
            return snprintf(reply, size, "ERR busy\r\n");
        }
        return request_speed_settings(port, turn_on, (unsigned)(speed_kp * 100.0f + 0.5f),
                                      (unsigned)(speed_ki * 100.0f + 0.5f), kf);
    }

    rest = pd_command_match(action, "SET");
    if (rest == NULL || !pd_command_is_space(*rest)) {
        return snprintf(reply, size, "ERR syntax\r\n");
    }
    rest = pd_command_match(pd_command_skip_space(rest), "KP=");
    if (rest != NULL) {
        rest = pd_command_read_hundredths(rest, SPEED_KP_MAX_HUNDREDTHS / 100U, &kp);
    }
    if (rest == NULL || !pd_command_is_space(*rest)) {
        return snprintf(reply, size, "ERR syntax\r\n");
    }
    rest = pd_command_match(pd_command_skip_space(rest), "KI=");
    if (rest != NULL) {
        rest = pd_command_read_hundredths(rest, SPEED_KI_MAX_HUNDREDTHS / 100U, &ki);
    }
    if (rest == NULL) {
        return snprintf(reply, size, "ERR syntax\r\n");
    }
    if (*pd_command_skip_space(rest) != '\0') {
        /* KF 为可选项，兼容只发送 Kp 和 Ki 的旧版命令。 */
        const char *tail = pd_command_match(pd_command_skip_space(rest), "KF=");
        if (tail == NULL) {
            return snprintf(reply, size, "ERR syntax\r\n");
        }
        rest = pd_command_read_hundredths(tail, SPEED_FEEDFORWARD_MAX_HUNDREDTHS / 100U, &kf);
        if (rest == NULL || *pd_command_skip_space(rest) != '\0') {
            return snprintf(reply, size, "ERR syntax\r\n");
        }
    }
    if (kp > SPEED_KP_MAX_HUNDREDTHS || ki > SPEED_KI_MAX_HUNDREDTHS ||
        kf > SPEED_FEEDFORWARD_MAX_HUNDREDTHS) {
        return snprintf(reply, size, "ERR range kp=0..%u ki=0..%u kf=0..%u\r\n",
                        SPEED_KP_MAX_HUNDREDTHS / 100U, SPEED_KI_MAX_HUNDREDTHS / 100U,
                        SPEED_FEEDFORWARD_MAX_HUNDREDTHS / 100U);
    }
    if (jogging) {
        return snprintf(reply, size, "ERR busy\r\n");
    }
    return request_speed_settings(port, balance.speed_pi_enabled, kp, ki, kf);
}

/* 解析位置环查询与开关，并复用菜单的切换条件。 */
static int position_command_reply(const char *command, char *reply, unsigned size)
{
    const char *action = pd_command_match(pd_command_skip_space(command), "POS1");
    int enable;

    if (action == NULL) {
        return -1;
    }
    if (!pd_command_is(action, "GET")) {
        enable = pd_command_is(action, "ON");
        if (!enable && !pd_command_is(action, "OFF")) {
            return snprintf(reply, size, "ERR syntax\r\n");
        }
        const char *error = set_position_hold(enable);
        if (error != NULL) {
            return snprintf(reply, size, "%s\r\n", error);
        }
    }
    return snprintf(reply, size, "POS1 %s\r\n", balance.position_hold_enabled ? "ON" : "OFF");
}

/* 解析航向开关及运行时相对航向查询。 */
static int heading_command_reply(const char *command, char *reply, unsigned size)
{
    const char *action = pd_command_match(pd_command_skip_space(command), "YAW1");
    int enable;

    if (action == NULL) {
        return -1;
    }
    if (!pd_command_is(action, "GET")) {
        enable = pd_command_is(action, "ON");
        if (!enable && !pd_command_is(action, "OFF")) {
            return snprintf(reply, size, "ERR syntax\r\n");
        }
        const char *error = set_heading_hold(enable);
        if (error != NULL) {
            return snprintf(reply, size, "%s\r\n", error);
        }
    }
    if (balance.active && balance.heading_hold_enabled) {
        return snprintf(reply, size, "YAW1 ON heading=%+.2f deg\r\n", balance.heading_deg);
    }
    return snprintf(reply, size, "YAW1 %s\r\n", balance.heading_hold_enabled ? "ON" : "OFF");
}

/* USB2 支持即时单字节电机命令，蓝牙输入按完整文本行处理。 */
/* 逐字节组装命令行，USB 停轮键优先分派。 */
static int service_command_byte(CommandPort *port, int byte, int usb)
{
    if (usb && (byte == 'X' || byte == 'x')) {
        port->discard = port->discard || port->used != 0U;
        port->used = 0U;
        return byte;
    }
    if (byte == -1) {
        return 0;
    }
    if (byte == '\r' || byte == '\n') {
        if (port->discard) {
            port->reply_length = (unsigned)snprintf(port->reply, sizeof(port->reply), "ERR input\r\n");
        } else if (port->used != 0U) {
            port->input[port->used] = '\0';
            int length = log_command_reply(port->input, port->reply, sizeof(port->reply));
            if (length < 0) {
                length = pd_limit_command_reply(port->input, port->reply, sizeof(port->reply));
            }
            if (length < 0) {
                length = pd_calibration_command_reply(port->input, port);
            }
            if (length < 0) {
                length = speed_command_reply(port->input, port);
            }
            if (length < 0) {
                length = position_command_reply(port->input, port->reply, sizeof(port->reply));
            }
            if (length < 0) {
                length = heading_command_reply(port->input, port->reply, sizeof(port->reply));
            }
            if (length < 0) {
                unsigned kp;
                unsigned kd;

                length = cart_pd_command_reply(port->input, balance_kp, balance_kd, &kp, &kd,
                                               port->reply, sizeof(port->reply));
                if (length == PD_COMMAND_SET_REQUEST) {
                    length = request_pd_settings(port, kp, kd);
                }
            }
            if (length > 0 && length < (int)sizeof(port->reply)) {
                port->reply_length = (unsigned)length;
            }
        }
        port->used = 0U;
        port->discard = 0;
        return 0;
    }
    if (port->discard) {
        return 0;
    }
    if (byte < 0 || (byte != '\t' && (byte < ' ' || byte > '~')) ||
        port->used == sizeof(port->input) - 1U) {
        port->discard = 1;
    } else if (usb && port->used == 0U && strchr("LlRrAaBb", byte) != NULL) {
        return byte;
    } else {
        port->input[port->used++] = (char)byte;
    }
    return 0;
}

/* 从串口菜单事件队列移除已发出的一项。 */
static void menu_log_pop(MenuLog *log)
{
    log->first = (log->first + 1U) % MENU_LOG_CAPACITY;
    --log->count;
}

/* 按端口日志开关加入新页面事件，并处理队列满的情况。 */
static void menu_log_update(MenuLog *log, int enabled, const char *page_name)
{
    if (!enabled) {
        log->count = 0U;
    } else if (page_name != NULL) {
        if (log->count == MENU_LOG_CAPACITY) {
            /* 导出占用端口时保留较新的菜单事件。 */
            menu_log_pop(log);
        }
        log->pages[(log->first + log->count) % MENU_LOG_CAPACITY] = page_name;
        ++log->count;
    }
}

/* 将下一条菜单事件写成串口文本行。 */
static int menu_log_format(const MenuLog *log, char *line, unsigned size)
{
    return snprintf(line, size, "->%s\r\n", log->pages[log->first]);
}

/* 初始化外设和存档，循环调度停轮保护、控制、界面与日志传输。 */
int main(void)
{
    ImuMonitor imu = {0};
    static CommandPort usb_command;
    static CommandPort spp_command;
    static MenuLog usb_menu_log;
    static MenuLog spp_menu_log;
    uint32_t last_report;
    uint32_t hc04_started;
    char line[SERIAL_LINE_CAPACITY];
    char spp_trace_line[sizeof(line)];
    uint16_t menu_left;
    uint16_t menu_right;
    int battery_mv = -1;
    int tx_length = 0;
    int tx_index = 0;
    int spp_trace_length = 0;
    unsigned usb_trace_row = 0U;
    unsigned spp_trace_row = 0U;
    unsigned spp_rows_until_header = 0U;
    int hc04_ready = 0;
    int usb_header_pending = 1;

    SystemCoreClockUpdate();
    board_init();
    bsp_led_init_count(STATUS_LED_COUNT);
    cart_drive_init();
    timebase_init();
    cart_sensors_init();
    uart1_init(115200U);
    hc04_init();
    hc04_started = micros();
    cart_menu_init();
    cart_tf_log_init();
    load_log_settings();
    load_pd_settings();
    load_speed_settings();
    load_balance_calibration();

    if ((log_flags & LOG_UART) != 0U) {
        printf("Jog: L/l left, R/r right; X stop\r\n");
        printf("Meter (motors unplugged): A/a left, B/b right; 8 s DC\r\n");
        printf("Serial commands: HELP (send a line ending)\r\n");
    }
    cart_drive_read_encoders(&last_left, &last_right);
    menu_left = last_left;
    menu_right = last_right;
    last_report = micros();
    imu.retry_since = last_report - IMU_RETRY_US;

    for (;;) {
        uint32_t now = micros();

        uint16_t left;
        uint16_t right;
        int serial;
        int new_frame;
        int eeprom_io;

        cart_drive_read_encoders(&left, &right);
        if (left != menu_left || right != menu_right) {
            cart_menu_add_counts(cart_drive_encoder_delta(left, menu_left),
                                 cart_drive_encoder_delta(right, menu_right));
            menu_left = left;
            menu_right = right;
        }
        uint32_t previous_frames = imu.frames;

        int accept_usb_commands = usb_command.reply_length == 0U && settings_write.port != &usb_command;
        serial = service_command_byte(&usb_command, uart1_read_with_stop(accept_usb_commands), 1);
        now = micros();
        service_motor_test(now, &imu, serial);
        service_balance(&imu, now, 0);
        service_imu(&imu, now);
        new_frame = imu.frames != previous_frames;
        now = micros();
        service_balance(&imu, now, new_frame);
        service_battery(now, &battery_mv);
        if (!hc04_ready && now - hc04_started >= HC04_STARTUP_US) {
            hc04_ready = 1;
        }
        if (hc04_ready && spp_command.reply_length == 0U && settings_write.port != &spp_command) {
            (void)service_command_byte(&spp_command, hc04_read_byte(), 0);
        }
        eeprom_io = service_settings_write(micros());
        if (spp_command.reply_length != 0U &&
            hc04_try_write(spp_command.reply, spp_command.reply_length)) {
            spp_command.reply_length = 0U;
        }
        if (tx_index == tx_length && usb_command.reply_length != 0U) {
            memcpy(line, usb_command.reply, usb_command.reply_length);
            tx_index = 0;
            tx_length = (int)usb_command.reply_length;
            usb_command.reply_length = 0U;
        }
        const char *menu_page = cart_menu_take_page_change();
        unsigned final_row = balance_trace_count + 1U;
        int trace_pending = balance_trace_stop_reason != NULL;
        menu_log_update(&usb_menu_log, (log_flags & LOG_UART) != 0U, menu_page);
        menu_log_update(&spp_menu_log, (log_flags & LOG_BT) != 0U, menu_page);

        /* 菜单消息放在试验 CSV 之前或结束标记之后。 */
        if (usb_menu_log.count != 0U && tx_index == tx_length &&
            (!trace_pending || usb_trace_row == 0U || usb_trace_row > final_row)) {
            int length = menu_log_format(&usb_menu_log, line, sizeof(line));
            if (length > 0 && length < (int)sizeof(line)) {
                tx_index = 0;
                tx_length = length;
                menu_log_pop(&usb_menu_log);
            }
        }
       if (spp_menu_log.count != 0U && hc04_ready && spp_command.reply_length == 0U &&
            (!trace_pending || spp_trace_row == 0U || spp_trace_row > final_row)) {
            char menu_line[32];
            int length = menu_log_format(&spp_menu_log, menu_line, sizeof(menu_line));
            if (length > 0 && length < (int)sizeof(menu_line) && hc04_try_write(menu_line, (size_t)length)) {
                menu_log_pop(&spp_menu_log);
           }
        }
        if ((log_flags & LOG_UART) == 0U) {
            usb_header_pending = 1;
        }
        if ((log_flags & LOG_BT) == 0U) {
            spp_rows_until_header = 0U;
        }
        if (trace_pending) {

            if ((log_flags & LOG_UART) == 0U) {
                usb_trace_row = final_row + 1U;
            } else if (tx_index == tx_length && usb_trace_row <= final_row) {
                tx_index = 0;
                tx_length = format_balance_trace(line, sizeof(line), usb_trace_row++);
            }
            if ((log_flags & LOG_BT) == 0U) {
                spp_trace_row = final_row + 1U;
                spp_trace_length = 0;
            } else if (hc04_ready && spp_command.reply_length == 0U && spp_trace_row <= final_row &&
                       (spp_trace_row != 0U || spp_menu_log.count == 0U)) {
                if (spp_trace_length == 0) {
                    spp_trace_length = format_balance_trace(spp_trace_line,
                                                            sizeof(spp_trace_line), spp_trace_row);
                }
                /* 等待 TIM3 发送队列接收整行，再前进到下一条记录。 */
                if (hc04_try_write(spp_trace_line, (size_t)spp_trace_length)) {
                    spp_trace_length = 0;
                    ++spp_trace_row;
                }
            }
            if (usb_trace_row > final_row && tx_index == tx_length && spp_trace_row > final_row) {
                balance_trace_stop_reason = NULL;
                usb_trace_row = 0U;
                spp_trace_row = 0U;
                spp_rows_until_header = 0U;
            }
        } else if (tx_index == tx_length && now - last_report >= REPORT_US) {
            last_report = now;
            if (log_flags != 0U) {
                int length = format_report(line, sizeof(line), &imu, battery_mv);

                if ((log_flags & LOG_BT) != 0U && hc04_ready &&
                    spp_command.reply_length == 0U && length > 0 && length < (int)sizeof(line)) {
                    /* 周期性发送表头，方便上电后才连入的串口助手。 */
                    if (spp_rows_until_header == 0U &&
                        hc04_try_write(report_header, sizeof(report_header) - 1U)) {
                        spp_rows_until_header = SPP_HEADER_EVERY;
                    }
                    if (spp_rows_until_header != 0U && hc04_try_write(line, (size_t)length)) {
                        --spp_rows_until_header;
                    }
                }
                if ((log_flags & LOG_UART) != 0U) {
                    if (usb_header_pending) {
                        memcpy(line, report_header, sizeof(report_header) - 1U);
                        tx_index = 0;
                        tx_length = sizeof(report_header) - 1U;
                        usb_header_pending = 0;
                    } else if (length > 0 && length < (int)sizeof(line)) {
                        tx_index = 0;
                        tx_length = length;
                    }
                }
            } else {
                cart_drive_read_encoders(&last_left, &last_right);
            }
        }
        now = micros();
        /* 开始可能等待介质的卡操作前，先更新 TF 指示状态。 */
        service_status_leds(now, &imu, cart_tf_log_status());
        cart_tf_log_service(now, jogging || balance.active);
        cart_menu_tf_status(cart_tf_log_status(), cart_tf_log_check_detail());
        now = micros();
        /* 直立运行时，在新姿态帧的控制更新后绘制 OLED，共用总线正在写 EEPROM 的轮次跳过绘制。 */
        if (!balance.active || (new_frame && !eeprom_io)) {
            cart_menu_update(now, jogging, battery_mv, &imu.sample,
                             imu.whoami, imu.valid, imu.errors, pitch_is_fresh(&imu, now),
                             imu.pitch.bias_frames * 100U / PITCH_BIAS_FRAMES,
                             imu.pitch.angle_deg, imu.pitch.rate_dps, &balance);
        }
        if (tx_index < tx_length && USART_GetFlagStatus(USART1, USART_FLAG_TXE) == SET) {
            USART_SendData(USART1, (uint8_t)line[tx_index++]);
        }
    }
}
