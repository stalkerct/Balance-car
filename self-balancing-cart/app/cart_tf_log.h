/*
 * TF 记录接口。
 * 一次试验按开始、逐帧记录、结束和停轮后保存的顺序调用。
 */

#ifndef CART_TF_LOG_H
#define CART_TF_LOG_H

#include "cart_menu.h"

void cart_tf_log_init(void);
void cart_tf_log_service(uint32_t now, int motor_active);
void cart_tf_log_select(void);
CartTfStatus cart_tf_log_status(void);
const char *cart_tf_log_check_detail(void);
void cart_tf_log_begin(uint16_t left, uint16_t right, unsigned duty_limit_tenths,
                       int speed_pi_enabled, int position_hold_enabled,
                       float mechanical_trim_deg, const uint8_t deadband_tenths[4]);
void cart_tf_log_record(uint32_t elapsed, const CartImuSample *imu, float angle, float rate,
                        float requested, int duty_tenths, float kp, float kd,
                        float speed_mps, float trim_deg, float speed_kp, float speed_ki,
                        float position_m, float target_mps);
void cart_tf_log_finish(const char *reason);
int cart_tf_log_pending(void);

#endif
