/*
 * 航向保持控制。
 * 角度以本轮启动方向为零，正差速指令增加左轮前进分量并减少右轮前进分量。
 */

#include "cart_heading.h"

#include <math.h>

#define HEADING_DEADBAND_DEG      0.5f
#define HEADING_KP                0.6f
#define HEADING_KD                0.08f
#define HEADING_MAX_TURN_TENTHS  40
#define HEADING_MAX_DELTA_TENTHS 80

/* 取两个约束中的较小值。 */
static int min_int(int a, int b)
{
    return a < b ? a : b;
}

/* 用去零偏的角速度积分相对航向，并把角度折回 ±180°。 */
float cart_heading_integrate(float heading_deg, float yaw_rate_dps, uint32_t elapsed_us)
{
    heading_deg += yaw_rate_dps * ((float)elapsed_us * 0.000001f);
    if (heading_deg >= 180.0f) {
        heading_deg -= 360.0f;
    } else if (heading_deg < -180.0f) {
        heading_deg += 360.0f;
    }
    return heading_deg;
}

/* 按航向误差和角速度生成差速修正，并按共模输出的剩余空间限幅。 */
int cart_heading_turn_tenths(float heading_deg, float yaw_rate_dps,
                            int common_tenths, int limit_tenths)
{
    int magnitude = common_tenths < 0 ? -common_tenths : common_tenths;
    int room = min_int(limit_tenths - magnitude, HEADING_MAX_TURN_TENTHS);
    float angle = copysignf(fmaxf(0.0f, fabsf(heading_deg) - HEADING_DEADBAND_DEG), heading_deg);
    float turn = (HEADING_KP * angle + HEADING_KD * yaw_rate_dps) * 10.0f;

    return (int)copysignf(fminf(fabsf(turn), (float)room) + 0.5f, turn);
}

/* 在死区补偿之后限制差速量，保持左右轮平均指令。 */
int cart_heading_compensated_turn(int left_tenths, int right_tenths,
                                  int candidate_left, int candidate_right, int limit_tenths)
{
    /* Keep the yaw-off average even when the dead-zone boost differs by wheel. */
    int turn = ((candidate_left - left_tenths) + (right_tenths - candidate_right)) / 2;
    int room = turn < 0 ? min_int(limit_tenths + left_tenths, limit_tenths - right_tenths) :
                          min_int(limit_tenths - left_tenths, limit_tenths + right_tenths);
    room = min_int(room, HEADING_MAX_DELTA_TENTHS);
    if (turn > room) {
        return room;
    }
    if (turn < -room) {
        return -room;
    }
    return turn;
}
