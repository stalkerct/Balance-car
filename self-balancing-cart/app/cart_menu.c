/*
 * V2 按键与 OLED 菜单。
 * SW2 接 PA0，SW3 接 PC1，SW4 接 PC0，均为按下低电平。
 * 按键动作由主循环转成应用命令。
 */

#include "cart_menu.h"
#include "board.h"
#include "OLED.h"

#include <stdio.h>
#include <string.h>

#define KEY_DEBOUNCE_US   20000U
#define SELECT_HOLD_US   600000U
#define DISPLAY_FRAME_US 150000U
#define DISPLAY_STEP_US     500U
#define DISPLAY_ROWS          4U
#define DISPLAY_COLS         16U

typedef enum {
    KEY_NEXT, KEY_OK, KEY_BACK, KEY_COUNT
} KeyIndex;

typedef enum {
    PAGE_IMU, PAGE_PITCH, PAGE_VOLTAGE, PAGE_ENCODERS, PAGE_MOTOR, PAGE_METER,
    PAGE_BALANCE, PAGE_BALANCE_LONG, PAGE_BALANCE_KEEP, PAGE_POSITION, PAGE_HEADING, PAGE_TF_LOG,
    PAGE_COUNT, PAGE_HOME
} MenuPage;

typedef struct {
    uint32_t changed;
    uint8_t raw;
    uint8_t stable;
} MenuKey;

static MenuKey keys[KEY_COUNT];
static MenuPage page = PAGE_HOME;
static MenuPage selection = PAGE_IMU;
static unsigned motor_selection;
static int show_gyro;
static int hold_pending;
static uint32_t hold_started;
static int32_t left_count;
static int32_t right_count;
static int dirty = 1;
static uint32_t last_layout;
static uint32_t last_step;
static unsigned next_cell;
static int displayed_jogging;
static CartTfStatus tf_status = CART_TF_NO_CARD;
static char tf_detail[DISPLAY_COLS + 1U];
static char desired[DISPLAY_ROWS][DISPLAY_COLS + 1U];
static char shown[DISPLAY_ROWS][DISPLAY_COLS][2];

static const char *const entries[PAGE_COUNT] = {
    "IMU", "Pitch", "Battery", "Encoders", "Motor jog", "Meter test",
    "Balance PD", "Balance 15s", "Blance Keep", "Position Hold", "Heading Hold", "TF Log"
};
static const char *const tf_messages[][2] = {
    [CART_TF_NO_CARD]     = {"No TF card", "Insert TF card"},
    [CART_TF_UNCHECKED]   = {"Card inserted", "SW3: Check"},
    [CART_TF_CHECKING]    = {"Checking card", "Please wait"},
    [CART_TF_READY]       = {"Card OK", "SW3: Enable"},
    [CART_TF_ENABLED]     = {"Logging ON", "SW3: Disable"},
    [CART_TF_CARD_ERROR]  = {"Card check fail", "SW3: Retry"},
    [CART_TF_SAVING]      = {"Saving log", "Please wait"},
    [CART_TF_SAVED]       = {"Log saved", "SW3: Disable"},
    [CART_TF_WRITE_ERROR] = {"Write failed", "SW3: Retry"}
};
static const char *const motor_names[] = {"Left +", "Left -", "Right +", "Right -"};
static const char motor_commands[] = {'L', 'l', 'R', 'r'};
static const char meter_commands[] = {'A', 'a', 'B', 'b'};

/* 按 V2 实际脚位读取原始电平，三个按键均为低有效。 */
static unsigned key_is_down(KeyIndex key)
{
    switch (key) {
    case KEY_NEXT: return GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_0) == Bit_RESET;
    case KEY_OK:   return GPIO_ReadInputDataBit(GPIOC, GPIO_Pin_1) == Bit_RESET;
    default:       return GPIO_ReadInputDataBit(GPIOC, GPIO_Pin_0) == Bit_RESET;
    }
}

/* 初始化按键上拉、初始状态和 OLED。 */
void cart_menu_init(void)
{
    GPIO_InitTypeDef gpio;
    unsigned i;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_GPIOC, ENABLE);
    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode = GPIO_Mode_IN;
    gpio.GPIO_PuPd = GPIO_PuPd_UP;
    gpio.GPIO_Pin = GPIO_Pin_0;
    GPIO_Init(GPIOA, &gpio);
    gpio.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;
    GPIO_Init(GPIOC, &gpio);

    /* 复位时已按住的键要先松开，之后才会重新产生按下事件。 */
    for (i = 0; i < KEY_COUNT; ++i) {
        keys[i].raw = keys[i].stable = (uint8_t)key_is_down((KeyIndex)i);
    }
    OLED_Init();
}

/* 状态连续稳定到防抖时长后，产生一次按下事件。 */
static unsigned key_press_events(uint32_t now)
{
    unsigned event = 0U;
    unsigned i;

    for (i = 0; i < KEY_COUNT; ++i) {
        MenuKey *key = &keys[i];
        uint8_t raw = (uint8_t)key_is_down((KeyIndex)i);
        if (raw != key->raw) {
            key->raw = raw;
            key->changed = now;
        }
        if (key->raw != key->stable && now - key->changed >= KEY_DEBOUNCE_US) {
            key->stable = key->raw;
            if (key->stable) {
                event |= 1U << i;
            }
        }
    }
    return event;
}

/* 将短按、长按和返回键转换成应用层动作，SW4 原始低电平可优先请求停轮。 */
int cart_menu_command(uint32_t now, int jogging)
{
    unsigned event = key_press_events(now);
    int next = (event & (1U << KEY_NEXT)) != 0U;
    int ok = (event & (1U << KEY_OK)) != 0U;

    if ((event & (1U << KEY_BACK)) != 0U) {
        page = PAGE_HOME;
        dirty = 1;
    }
    if (keys[KEY_BACK].raw || keys[KEY_BACK].stable) {
        hold_pending = 0;
        return 'X';
    }
    if (jogging || !OLED_IsPresent()) {
        hold_pending = 0;
        return 0;
    }

    if (page == PAGE_HOME) {
        if (next) {
            selection = (MenuPage)(((unsigned)selection + 1U) % PAGE_COUNT);
            dirty = 1;
        } else if (ok) {
            page = selection;
            dirty = 1;
        }
    } else if (page == PAGE_IMU && ok) {
        show_gyro = !show_gyro;
        dirty = 1;
    } else if (page == PAGE_ENCODERS && ok) {
        left_count = 0;
        right_count = 0;
        dirty = 1;
    } else if ((page == PAGE_POSITION || page == PAGE_HEADING) && ok) {
        dirty = 1;
        return page == PAGE_POSITION ? 'P' : 'H';
    } else if (page == PAGE_TF_LOG && ok &&
               tf_status != CART_TF_NO_CARD && tf_status != CART_TF_CHECKING &&
               tf_status != CART_TF_SAVING) {
        return 'T';
    } else if (page == PAGE_MOTOR || page == PAGE_METER ||
               page == PAGE_BALANCE || page == PAGE_BALANCE_LONG || page == PAGE_BALANCE_KEEP) {
        if (next && (page == PAGE_MOTOR || page == PAGE_METER)) {
            motor_selection = (motor_selection + 1U) % (sizeof(motor_commands));
            hold_pending = 0;
            dirty = 1;
        } else if (ok) {
            hold_pending = 1;
            hold_started = now;
        }
        if (!keys[KEY_OK].raw || keys[KEY_NEXT].raw) {
            hold_pending = 0;
        }
        if (hold_pending && now - hold_started >= SELECT_HOLD_US) {
            hold_pending = 0;
            dirty = 1;
            if (page == PAGE_BALANCE_KEEP) {
                return 'W';
            }
            if (page == PAGE_BALANCE || page == PAGE_BALANCE_LONG) {
                return page == PAGE_BALANCE_LONG ? 'V' : 'U';
            }
            return page == PAGE_METER ? meter_commands[motor_selection] :
                                       motor_commands[motor_selection];
        }
    }
    return 0;
}

/* 同步 TF 状态与诊断文字，改变时请求重排显示内容。 */
void cart_menu_tf_status(CartTfStatus status, const char *detail)
{
    if (tf_status != status || strcmp(tf_detail, detail) != 0) {
        tf_status = status;
        (void)snprintf(tf_detail, sizeof(tf_detail), "%s", detail);
        dirty = 1;
    }
}

/* 只在实际切页时交付一次页面名称，供串口日志使用。 */
const char *cart_menu_take_page_change(void)
{
    static MenuPage previous = PAGE_HOME;

    if (page == previous) {
        return NULL;
    }
    previous = page;
    return page == PAGE_HOME ? "Menu" : entries[page];
}

/* 累计有符号轮计数，并避免整数溢出。 */
static int32_t add_delta(int32_t count, int32_t delta)
{
    int64_t total = (int64_t)count + delta;
    if (total > INT32_MAX) {
        return INT32_MAX;
    }
    if (total < INT32_MIN) {
        return INT32_MIN;
    }
    return (int32_t)total;
}

/* 更新菜单编码器页的左右轮累计值。 */
void cart_menu_add_counts(int32_t left_delta, int32_t right_delta)
{
    left_count = add_delta(left_count, left_delta);
    right_count = add_delta(right_count, right_delta);
}

/* 按当前页面生成固定宽度的四行文字。 */
static void compose(int jogging, int battery_mv, const CartImuSample *imu,
                    unsigned imu_id, int imu_valid, uint32_t imu_errors, int pitch_valid,
                    unsigned pitch_cal_pct, float pitch_deg, float pitch_rate_dps,
                    const CartBalanceView *balance)
{
    unsigned i;

    memset(desired, 0, sizeof(desired));
    switch (page) {
    case PAGE_HOME: {
        unsigned top = selection > PAGE_VOLTAGE ? (unsigned)selection - 2U : 0U;
        (void)snprintf(desired[0], sizeof(desired[0]), "CART  OK:Open");
        for (i = 0; i < 3U; ++i) {
            unsigned item = top + i;
            (void)snprintf(desired[i + 1U], sizeof(desired[0]), "%c %s",
                           item == (unsigned)selection ? '>' : ' ', entries[item]);
        }
        break;
    }
    case PAGE_IMU:
        (void)snprintf(desired[0], sizeof(desired[0]), "%s ID:%02X %s",
                       show_gyro ? "GYRO" : "ACC", imu_id, imu_valid ? "OK" : "--");
        if (imu_valid) {
            char prefix = show_gyro ? 'G' : 'A';
            (void)snprintf(desired[1], sizeof(desired[1]), "%cX %+6d",
                           prefix, show_gyro ? (int)imu->gx : (int)imu->ax);
            (void)snprintf(desired[2], sizeof(desired[2]), "%cY %+6d",
                           prefix, show_gyro ? (int)imu->gy : (int)imu->ay);
            (void)snprintf(desired[3], sizeof(desired[3]), "%cZ %+6d",
                           prefix, show_gyro ? (int)imu->gz : (int)imu->az);
        } else {
            (void)snprintf(desired[1], sizeof(desired[1]), "Waiting for IMU");
            (void)snprintf(desired[2], sizeof(desired[2]), "Err:%lu", (unsigned long)imu_errors);
        }
        break;
    case PAGE_PITCH:
        (void)snprintf(desired[0], sizeof(desired[0]), "PITCH  FWD:+");
        if (pitch_valid) {
            (void)snprintf(desired[1], sizeof(desired[1]), "Ang:%+6.1f deg", pitch_deg);
            (void)snprintf(desired[2], sizeof(desired[2]), "Vel:%+6.1f d/s", pitch_rate_dps);
        } else if (imu_valid) {
            (void)snprintf(desired[1], sizeof(desired[1]), "Calibrating %u%%", pitch_cal_pct);
            (void)snprintf(desired[2], sizeof(desired[2]), "Keep still");
        } else {
            (void)snprintf(desired[1], sizeof(desired[1]), "Wait for IMU");
        }
        break;
    case PAGE_VOLTAGE:
        (void)snprintf(desired[0], sizeof(desired[0]), "BATTERY");
        if (battery_mv < 0) {
            (void)snprintf(desired[1], sizeof(desired[1]), "ADC: --");
        } else {
            (void)snprintf(desired[1], sizeof(desired[1]), "%d.%03d V",
                           battery_mv / 1000, battery_mv % 1000);
        }
        (void)snprintf(desired[2], sizeof(desired[2]), "PB0  100k/22k");
        break;
    case PAGE_ENCODERS:
        (void)snprintf(desired[0], sizeof(desired[0]), "ENC  OK:Zero");
        (void)snprintf(desired[1], sizeof(desired[1]), "L: %+ld", (long)left_count);
        (void)snprintf(desired[2], sizeof(desired[2]), "R: %+ld", (long)right_count);
        break;
    case PAGE_BALANCE:
    case PAGE_BALANCE_LONG:
    case PAGE_BALANCE_KEEP: {
        const char *mode = "PD ON";
        const char *suffix = "";

        if (balance->position_hold_enabled) {
            mode = "POS ON";
            suffix = " POS";
        } else if (balance->speed_pi_enabled) {
            mode = "PD+PI";
            suffix = " +PI";
        }

        if (balance->active && page == PAGE_BALANCE_KEEP) {
            (void)snprintf(desired[0], sizeof(desired[0]), "%s   KEEP", mode);
        } else if (balance->active) {
            (void)snprintf(desired[0], sizeof(desired[0]), "%s   %2us", mode, balance->seconds_left);
        } else {
            (void)snprintf(desired[0], sizeof(desired[0]), "%s%s", entries[page],
                           suffix);
        }
        if (pitch_valid) {
            (void)snprintf(desired[1], sizeof(desired[1]), "Ang:%+6.1f deg", pitch_deg);
        } else if (imu_valid) {
            (void)snprintf(desired[1], sizeof(desired[1]), "Calibrating %u%%", pitch_cal_pct);
        } else {
            (void)snprintf(desired[1], sizeof(desired[1]), "Wait for IMU");
        }
        (void)snprintf(desired[2], sizeof(desired[2]), "PWM:%+5.1f %%",
                       balance->duty_tenths / 10.0f);
        if (balance->active && balance->heading_hold_enabled) {
            (void)snprintf(desired[3], sizeof(desired[3]), "Yaw:%+6.1f SW4", balance->heading_deg);
        } else {
            (void)snprintf(desired[3], sizeof(desired[3]), "%s",
                           !pitch_valid && imu_valid && !balance->active ? "Keep still" : balance->status);
        }
        break;
    }
    case PAGE_POSITION:
        (void)snprintf(desired[0], sizeof(desired[0]), "%s", entries[PAGE_POSITION]);
        (void)snprintf(desired[1], sizeof(desired[1]), "State: %s",
                       balance->position_hold_enabled ? "ON" : "OFF");
        if (balance->speed_pi_enabled) {
            (void)snprintf(desired[2], sizeof(desired[2]), "SW3: %s",
                           balance->position_hold_enabled ? "Disable" : "Enable");
            (void)snprintf(desired[3], sizeof(desired[3]), "SW4: Back");
        } else {
            (void)snprintf(desired[2], sizeof(desired[2]), "Speed PI off");
            (void)snprintf(desired[3], sizeof(desired[3]), "Send SPD1ON");
        }
        break;
    case PAGE_HEADING:
        (void)snprintf(desired[0], sizeof(desired[0]), "%s", entries[PAGE_HEADING]);
        (void)snprintf(desired[1], sizeof(desired[1]), "State: %s",
                       balance->heading_hold_enabled ? "ON" : "OFF");
        (void)snprintf(desired[2], sizeof(desired[2]), "SW3: %s",
                       balance->heading_hold_enabled ? "Disable" : "Enable");
        (void)snprintf(desired[3], sizeof(desired[3]), "SW4: Back");
        break;
    case PAGE_TF_LOG:
        (void)snprintf(desired[0], sizeof(desired[0]), "%s", entries[PAGE_TF_LOG]);
        (void)snprintf(desired[1], sizeof(desired[1]), "%s", tf_messages[tf_status][0]);
        (void)snprintf(desired[2], sizeof(desired[2]), "%s", tf_messages[tf_status][1]);
        (void)snprintf(desired[3], sizeof(desired[3]), "%s", tf_detail[0] ? tf_detail : "SW4: Back");
        break;
    case PAGE_MOTOR:
    case PAGE_METER:
        (void)snprintf(desired[0], sizeof(desired[0]), "%s",
                       page == PAGE_METER ? "METER TEST" : "MOTOR JOG");
        (void)snprintf(desired[1], sizeof(desired[1]), "> %s", motor_names[motor_selection]);
        (void)snprintf(desired[2], sizeof(desired[2]), "%s", jogging ? "ON  BACK:Stop" : "Hold OK");
        (void)snprintf(desired[3], sizeof(desired[3]), "%s",
                       page == PAGE_METER ? "UNPLUG MOTORS" : "20%  300 ms");
        break;
    default:
        break;
    }
    for (i = 0; i < DISPLAY_ROWS; ++i) {
        size_t used = strlen(desired[i]);
        memset(&desired[i][used], ' ', DISPLAY_COLS - used);
    }
}

/* 每次只刷新一个发生变化的半字符，减少占用主循环的时间。 */
static void draw_next_cell(void)
{
    const unsigned cell_count = DISPLAY_ROWS * DISPLAY_COLS * 2U;
    unsigned scanned;

    for (scanned = 0; scanned < cell_count; ++scanned) {
        unsigned cell = next_cell++;
        unsigned row = cell / (DISPLAY_COLS * 2U);
        unsigned col = (cell / 2U) % DISPLAY_COLS;
        unsigned half = cell % 2U;
        char value = desired[row][col];

        if (next_cell == cell_count) {
            next_cell = 0U;
        }
        if (shown[row][col][half] != value) {
            OLED_ShowCharHalf((uint8_t)(row + 1U), (uint8_t)(col + 1U),
                              value, (uint8_t)half);
            shown[row][col][half] = value;
            return;
        }
    }
}

/* 分别限制页面内容重排和 OLED 实际绘制的频率。 */
void cart_menu_update(uint32_t now, int jogging, int battery_mv,
                      const CartImuSample *imu, unsigned imu_id, int imu_valid,
                      uint32_t imu_errors, int pitch_valid, unsigned pitch_cal_pct,
                      float pitch_deg, float pitch_rate_dps,
                      const CartBalanceView *balance)
{
    if (!OLED_IsPresent()) {
        return;
    }
    if (dirty || jogging != displayed_jogging || now - last_layout >= DISPLAY_FRAME_US) {
        compose(jogging, battery_mv, imu, imu_id, imu_valid, imu_errors,
                pitch_valid, pitch_cal_pct, pitch_deg, pitch_rate_dps, balance);
        dirty = 0;
        last_layout = now;
        displayed_jogging = jogging;
    }
    if (now - last_step >= DISPLAY_STEP_US) {
        last_step = now;
        draw_next_cell();
    }
}
