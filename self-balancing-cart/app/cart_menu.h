/*
 * 菜单与应用共享的显示状态和命令接口；状态由主控制逻辑维护，OLED 负责呈现。
 */

#ifndef CART_MENU_H
#define CART_MENU_H

#include "cart_sensors.h"

typedef struct {
    int active;
    int duty_tenths;
    unsigned seconds_left;
    const char *status;
    int speed_pi_enabled;
    int position_hold_enabled;
    int heading_hold_enabled;
    float heading_deg;
} CartBalanceView;

typedef enum {
    CART_TF_NO_CARD,
    CART_TF_UNCHECKED,
    CART_TF_CHECKING,
    CART_TF_READY,
    CART_TF_ENABLED,
    CART_TF_CARD_ERROR,
    CART_TF_SAVING,
    CART_TF_SAVED,
    CART_TF_WRITE_ERROR
} CartTfStatus;

void cart_menu_init(void);
/* L/l/R/r: jog, A/a/B/b: meter, U/V/W: local PD, P/H: position/heading, T: TF, X: stop, 0: none. */
int cart_menu_command(uint32_t now_us, int jogging);
void cart_menu_tf_status(CartTfStatus status, const char *detail);
/* Return the new page name once for each page transition. */
const char *cart_menu_take_page_change(void);
void cart_menu_add_counts(int32_t left_delta, int32_t right_delta);
void cart_menu_update(uint32_t now_us, int jogging, int battery_mv,
                      const CartImuSample *imu, unsigned imu_id, int imu_valid,
                      uint32_t imu_errors, int pitch_valid, unsigned pitch_cal_pct,
                      float pitch_deg, float pitch_rate_dps,
                      const CartBalanceView *balance);

#endif
