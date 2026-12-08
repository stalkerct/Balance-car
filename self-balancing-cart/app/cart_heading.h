/*
 * 航向保持接口，包含航向积分、有符号差速修正和死区补偿后的输出限幅。
 */

#ifndef CART_HEADING_H
#define CART_HEADING_H

#include <stdint.h>

float cart_heading_integrate(float heading_deg, float yaw_rate_dps, uint32_t elapsed_us);

/* Positive turn commands add forward duty on the left and subtract it on the right. */
int cart_heading_turn_tenths(float heading_deg, float yaw_rate_dps,
                            int common_tenths, int limit_tenths);
int cart_heading_compensated_turn(int left_tenths, int right_tenths,
                                  int candidate_left, int candidate_right, int limit_tenths);

#endif
