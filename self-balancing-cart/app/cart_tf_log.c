/*
 * TF 卡试验日志。
 * 运行时记录到 RAM，停轮后经 FatFs 导出 CSV，卡检测和写入状态交给菜单与指示灯。
 */

#include "cart_tf_log.h"
#include "cart_tf_sd.h"
#include "cart_drive.h"
#include "ff.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define INSERT_DEBOUNCE_US 20000U
/* 每两个姿态帧记录一次，2000 个样本约覆盖 20 秒。
 * 这可保留 15 秒试验的完整过程，并控制 RAM 占用。 */
#define TF_LOG_CAPACITY     2000U
#define TF_LOG_DECIMATION      2U
#define TF_LOG_MAX_FILE   999999U
#define CSV_LINE_CAPACITY    272U
#define TF_RAD_TO_DEG    57.29578f

typedef struct {
    uint32_t us;
    float angle;
    float rate;
    float requested;
    int16_t accel[3];
    int16_t gyro[3];
    int16_t duty_tenths;
    int16_t left;
    int16_t right;
    uint16_t kp;
    uint16_t kd;
    int16_t speed_mmps;
    int16_t trim_centideg;
    uint16_t speed_kp;
    uint16_t speed_ki;
    int16_t position_mm;
} TfSample;

static TfSample records[TF_LOG_CAPACITY];
/* 目标速度以单独的字节数组保存，避免每个样本结构体因对齐而膨胀。 */
static int8_t speed_target_mmps[TF_LOG_CAPACITY];
static unsigned record_count, write_index, save_index, record_phase;
static uint16_t last_left, last_right;
static struct {
    unsigned duty_limit_tenths;
    int speed_pi_enabled;
    int position_hold_enabled;
    float mechanical_trim_deg;
    uint8_t deadband_tenths[4];
} capture_config;
static unsigned next_file = 1U;
static uint32_t insert_since;
static int insert_pending, capturing, file_open;
static CartTfStatus status = CART_TF_NO_CARD;
static const char *stop_reason;
static FATFS filesystem;
static FIL file;
static char log_name[16], temp_name[16];
static char check_detail[17];
static char csv_chunk[2048];

static const char csv_header[] =
    "pd_us,pitch_deg,accel_deg,rate_dps,pwm_req,pwm,dl_fwd,dr_fwd,"
    "ax,ay,az,gx,gy,gz,kp,kd,stop_reason,pwm_limit,"
    "speed_mps,trim_deg,speed_pi,speed_kp,speed_ki,position_m,position_hold,speed_target_mps,"
    "mechanical_trim_deg,dead_lf,dead_lr,dead_rf,dead_rr\r\n";

/* 启用 TF 卡检测 GPIO。 */
void cart_tf_log_init(void)
{
    cart_tf_sd_init_gpio();
}

/* 返回当前卡检测、录制或保存状态。 */
CartTfStatus cart_tf_log_status(void)
{
    return status;
}

/* 返回最近一次卡检查失败的简短原因。 */
const char *cart_tf_log_check_detail(void)
{
    return status == CART_TF_CARD_ERROR ? check_detail : "";
}

/* 响应菜单对 TF 检查或记录开关的操作。 */
void cart_tf_log_select(void)
{
    switch (status) {
    case CART_TF_UNCHECKED:
    case CART_TF_CARD_ERROR:
    case CART_TF_WRITE_ERROR:
        status = CART_TF_CHECKING;
        break;
    case CART_TF_READY:
        status = CART_TF_ENABLED;
        break;
    case CART_TF_ENABLED:
    case CART_TF_SAVED:
        status = CART_TF_READY;
        break;
    default:
        break;
    }
}

/* 检查是否有一轮数据尚未保存完毕。 */
int cart_tf_log_pending(void)
{
    return stop_reason != NULL;
}

/* 记录本轮设置并初始化内存环形缓冲。 */
void cart_tf_log_begin(uint16_t left, uint16_t right, unsigned duty_limit_tenths,
                       int speed_pi_enabled, int position_hold_enabled,
                       float mechanical_trim_deg, const uint8_t deadband_tenths[4])
{
    capturing = status == CART_TF_ENABLED || status == CART_TF_SAVED;
    if (capturing) {
        status = CART_TF_ENABLED;
        record_count = 0U;
        write_index = 0U;
        record_phase = 0U;
        last_left = left;
        last_right = right;
        capture_config.duty_limit_tenths = duty_limit_tenths;
        capture_config.speed_pi_enabled = speed_pi_enabled != 0;
        capture_config.position_hold_enabled = position_hold_enabled != 0;
        capture_config.mechanical_trim_deg = mechanical_trim_deg;
        memcpy(capture_config.deadband_tenths, deadband_tenths, sizeof(capture_config.deadband_tenths));
    }
}

/* 按指定比例压缩样本，防止超出有符号 16 位范围。 */
static int16_t quantize_sample(float value, float scale)
{
    float scaled = value * scale;

    if (scaled >= (float)INT16_MAX) {
        return INT16_MAX;
    }
    if (scaled <= (float)INT16_MIN) {
        return INT16_MIN;
    }
    if (isnan(scaled)) {
        return 0;
    }
    return (int16_t)(scaled + (scaled >= 0.0f ? 0.5f : -0.5f));
}

/* 记录姿态、速度和编码器数据，按降采样规则保留有效窗口。 */
void cart_tf_log_record(uint32_t elapsed, const CartImuSample *imu, float angle, float rate,
                        float requested, int duty_tenths, float kp, float kd,
                        float speed_mps, float trim_deg, float speed_kp, float speed_ki,
                        float position_m, float target_mps)
{
    TfSample *sample;
    uint16_t left, right;

    if (!capturing) {
        return;
    }
    /* 不记录的帧保留计数基准，下一个存入的样本包含整个采样间隔内的编码器增量。 */
    if (record_phase++ % TF_LOG_DECIMATION != 0U) {
        return;
    }
    cart_drive_read_encoders(&left, &right);
    sample = &records[write_index];
    sample->us = elapsed;
    sample->angle = angle;
    sample->rate = rate;
    sample->requested = requested;
    sample->accel[0] = imu->ax;
    sample->accel[1] = imu->ay;
    sample->accel[2] = imu->az;
    sample->gyro[0] = imu->gx;
    sample->gyro[1] = imu->gy;
    sample->gyro[2] = imu->gz;
    sample->duty_tenths = (int16_t)duty_tenths;
    sample->left = (int16_t)-cart_drive_encoder_delta(left, last_left);
    sample->right = (int16_t)cart_drive_encoder_delta(right, last_right);
    sample->kp = (uint16_t)(kp * 100.0f + 0.5f);
    sample->kd = (uint16_t)(kd * 100.0f + 0.5f);
    sample->speed_mmps = quantize_sample(speed_mps, 1000.0f);
    sample->trim_centideg = quantize_sample(trim_deg, 100.0f);
    sample->speed_kp = (uint16_t)(speed_kp * 100.0f + 0.5f);
    sample->speed_ki = (uint16_t)(speed_ki * 100.0f + 0.5f);
    sample->position_mm = quantize_sample(position_m, 1000.0f);
    /* 回位目标以每秒毫米数保存，现有限速落在有符号 8 位范围内。 */
    speed_target_mmps[write_index] = (int8_t)quantize_sample(target_mps, 1000.0f);
    last_left = left;
    last_right = right;
    write_index = (write_index + 1U) % TF_LOG_CAPACITY;
    if (record_count < TF_LOG_CAPACITY) {
        ++record_count;
    }
}

/* 停车后登记结束原因，交由保存流程写卡。 */
void cart_tf_log_finish(const char *reason)
{
    if (capturing && record_count != 0U) {
        stop_reason = reason;
        save_index = 0U;
        status = CART_TF_SAVING;
    }
    capturing = 0;
}

/* 检查 FatFs 写入状态和实际字节数，识别短写。 */
static int write_file(const void *data, UINT length)
{
    UINT written;

    return f_write(&file, data, length, &written) == FR_OK && written == length;
}

/* 负数表示允许改用较低的 SDIO 时钟重试一次。 */
/* 记录失败环节与错误码，并判断能否降低 SDIO 时钟重试。 */
static int check_error(const char *step, FRESULT result)
{
    int retry = result == FR_NOT_READY || result == FR_DISK_ERR;

    if (retry) {
        CartTfSdError error = cart_tf_sd_last_error();

        if (error.reason != NULL) {
            if (error.command == CART_TF_SD_NO_COMMAND) {
                (void)snprintf(check_detail, sizeof(check_detail), "%s", error.reason);
            } else {
                (void)snprintf(check_detail, sizeof(check_detail), "CMD%u %s", error.command, error.reason);
            }
            return -1;
        }
    }
    (void)snprintf(check_detail, sizeof(check_detail), "%s F%u", step, (unsigned)result);
    return retry ? -1 : 0;
}

/* 通过挂载、临时文件写入和回读实际验证卡片。 */
static int check_card(void)
{
    static const char marker[] = "TF log write/read test\r\n";
    char marker_read[sizeof(marker)];
    char path[16];
    FRESULT result;
    UINT length;
    unsigned index;
    int verified;

    result = f_mount(&filesystem, "0:", 1U);
    if (result != FR_OK) {
        return check_error("Mount", result);
    }
    for (index = 0U; index < 100U; ++index) {
        (void)snprintf(path, sizeof(path), "0:TFCHK%02u.TMP", index);
        result = f_open(&file, path, FA_CREATE_NEW | FA_WRITE);
        if (result == FR_OK) {
            break;
        }
        if (result != FR_EXIST) {
            return check_error("Create", result);
        }
    }
    if (index == 100U) {
        return check_error("Temp names", FR_EXIST);
    }

    result = f_write(&file, marker, sizeof(marker), &length);
    if (result != FR_OK || length != sizeof(marker)) {
        verified = result != FR_OK ? check_error("Write", result) : check_error("Card full", FR_DENIED);
        if (f_close(&file) == FR_OK) {
            (void)f_unlink(path);
        }
        return verified;
    }
    result = f_close(&file);
    if (result != FR_OK) {
        return check_error("Sync", result);
    }

    result = f_open(&file, path, FA_READ);
    if (result != FR_OK) {
        verified = check_error("Reopen", result);
        (void)f_unlink(path);
        return verified;
    }
    result = f_read(&file, marker_read, sizeof(marker_read), &length);
    if (result != FR_OK) {
        verified = check_error("Read", result);
    } else if (length != sizeof(marker_read) || memcmp(marker_read, marker, length) != 0) {
        (void)snprintf(check_detail, sizeof(check_detail), "Read mismatch");
        verified = 0;
    } else {
        verified = 1;
    }
    result = f_close(&file);
    if (result != FR_OK) {
        return verified > 0 ? check_error("Close", result) : verified;
    }
    result = f_unlink(path);
    return result != FR_OK && verified > 0 ? check_error("Cleanup", result) : verified;
}

/* 释放当前保存状态，并发布成功或失败结果。 */
static void finish_save(CartTfStatus result)
{
    if (file_open) {
        (void)f_close(&file);
        file_open = 0;
    }
    stop_reason = NULL;
    status = result;
}

/* 为本轮分配新的文件名，先打开临时文件写表头。 */
static void open_log_file(void)
{
    FRESULT result;

    if (next_file > TF_LOG_MAX_FILE) {
        finish_save(CART_TF_WRITE_ERROR);
        return;
    }
    (void)snprintf(log_name, sizeof(log_name), "0:PD%06u.CSV", next_file);
    (void)snprintf(temp_name, sizeof(temp_name), "0:PD%06u.TMP", next_file++);
    result = f_stat(log_name, NULL);
    if (result == FR_OK) {
        return;
    }
    if (result == FR_NO_FILE) {
        result = f_open(&file, temp_name, FA_CREATE_NEW | FA_WRITE);
        if (result == FR_EXIST) {
            return;
        }
        if (result == FR_OK) {
            file_open = 1;
            if (write_file(csv_header, sizeof(csv_header) - 1U)) {
                return;
            }
        }
    }
    finish_save(CART_TF_WRITE_ERROR);
}

/* 把环形记录按时间顺序批量写成 CSV，完成后发布正式文件。 */
static void save_log_chunk(void)
{
    unsigned first = (write_index + TF_LOG_CAPACITY - record_count) % TF_LOG_CAPACITY;
    unsigned used = 0U;
    FRESULT result;

    while (save_index < record_count && sizeof(csv_chunk) - used >= CSV_LINE_CAPACITY) {
        unsigned index = (first + save_index) % TF_LOG_CAPACITY;
        const TfSample *sample = &records[index];
        const char *reason = save_index + 1U == record_count ? stop_reason : "";
        float accel = atan2f((float)sample->accel[0], (float)sample->accel[2]) * TF_RAD_TO_DEG;
        /* 日志环形缓冲满时从最早保留的样本起算，使用无符号差值处理时间戳回绕。 */
        uint32_t us = record_count == TF_LOG_CAPACITY ? sample->us - records[first].us : sample->us;
        int length = snprintf(csv_chunk + used, sizeof(csv_chunk) - used,
                              "%lu,%.6f,%.6f,%.6f,%.6f,%.1f,%d,%d,%d,%d,%d,%d,%d,%d,%.2f,%.2f,%s,%.1f,"
                              "%.3f,%.2f,%d,%.2f,%.2f,%.3f,%d,%.3f,%.2f,%.1f,%.1f,%.1f,%.1f\r\n",
                              (unsigned long)us, sample->angle, accel, sample->rate, sample->requested,
                              sample->duty_tenths / 10.0f, (int)sample->left, (int)sample->right,
                              (int)sample->accel[0], (int)sample->accel[1], (int)sample->accel[2],
                              (int)sample->gyro[0], (int)sample->gyro[1], (int)sample->gyro[2],
                              sample->kp / 100.0f, sample->kd / 100.0f, reason,
                              (float)capture_config.duty_limit_tenths / 10.0f,
                              sample->speed_mmps / 1000.0f, sample->trim_centideg / 100.0f,
                              capture_config.speed_pi_enabled, sample->speed_kp / 100.0f, sample->speed_ki / 100.0f,
                              sample->position_mm / 1000.0f, capture_config.position_hold_enabled,
                              speed_target_mmps[index] / 1000.0f, capture_config.mechanical_trim_deg,
                              capture_config.deadband_tenths[0] * 0.1f,
                              capture_config.deadband_tenths[1] * 0.1f,
                              capture_config.deadband_tenths[2] * 0.1f,
                              capture_config.deadband_tenths[3] * 0.1f);
        if (length <= 0 || (unsigned)length >= sizeof(csv_chunk) - used) {
            finish_save(CART_TF_WRITE_ERROR);
            return;
        }
        used += (unsigned)length;
        ++save_index;
    }
    if (!write_file(csv_chunk, used)) {
        finish_save(CART_TF_WRITE_ERROR);
        return;
    }
    if (save_index == record_count) {
        result = f_close(&file);
        file_open = 0;
        if (result == FR_OK && f_rename(temp_name, log_name) == FR_OK) {
            finish_save(CART_TF_SAVED);
        } else {
            finish_save(CART_TF_WRITE_ERROR);
        }
    }
}

/* 处理插拔检测和保存调度，阻塞式卡访问只在电机停止后执行。 */
void cart_tf_log_service(uint32_t now, int motor_active)
{
    if (!cart_tf_sd_present()) {
        /* 卡片拔出时丢弃未保存的试验，避免重新插卡后写入别的卡。 */
        status = CART_TF_NO_CARD;
        capturing = 0;
        insert_pending = 0;
        stop_reason = NULL;
        file_open = 0;
        return;
    }
    if (status == CART_TF_NO_CARD) {
        if (!insert_pending) {
            insert_since = now;
            insert_pending = 1;
        } else if (now - insert_since >= INSERT_DEBOUNCE_US) {
            next_file = 1U;
            status = CART_TF_UNCHECKED;
        }
    }
    if (motor_active) {
        return;
    }
    if (status == CART_TF_CHECKING) {
        int checked;

        cart_tf_sd_set_slow(0);
        checked = check_card();
        if (checked < 0 && cart_tf_sd_present()) {
            cart_tf_sd_set_slow(1);
            checked = check_card();
        }
        status = checked > 0 ? CART_TF_READY : CART_TF_CARD_ERROR;
    }
    if (stop_reason != NULL) {
        if (file_open) {
            save_log_chunk();
        } else {
            open_log_file();
        }
    }
}
