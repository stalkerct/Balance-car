/*
 * 电机与编码器接口。
 * 占空比正负用于电气方向，车头方向的左右符号转换在应用层。
 */

#ifndef CART_DRIVE_H
#define CART_DRIVE_H

#include <stdint.h>

void cart_drive_init(void);
/* Signed duty in percent. Positive drives OUT2 high during the PWM on time.
 * Verify forward direction on each assembled wheel. Use one writer context. */
void cart_drive_set(int left_percent, int right_percent);
/* Signed duty in tenths of a percent, with the same conventions as above. */
void cart_drive_set_tenths(int left_tenths, int right_tenths);
void cart_drive_stop(void);

/* Raw quadrature counters. Determine each forward count sign on the vehicle. */
void cart_drive_read_encoders(uint16_t *left, uint16_t *right);
/* The true movement between reads must be less than half the counter range. */
int32_t cart_drive_encoder_delta(uint16_t now, uint16_t before);

#endif
