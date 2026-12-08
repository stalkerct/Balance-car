/*
 * IMU 原始帧及电池 ADC 接口。
 * 轮询返回值区分新数据、数据未就绪和错误。
 */

#ifndef CART_SENSORS_H
#define CART_SENSORS_H

#include <stdint.h>

typedef struct {
    int16_t ax, ay, az;
    int16_t gx, gy, gz;
    int16_t temperature;
} CartImuSample;

void cart_sensors_init(void);
/* Returns 1 on success or -1 on communication/identity/configuration failure. */
int cart_imu_configure(uint8_t *whoami);
/* Returns 1 for a new frame, 0 if no frame is ready, or -1 on a bus error. */
int cart_imu_poll(CartImuSample *sample);
void cart_battery_start(void);
/* Returns 1 with a sample, 0 while converting, or -1 on timeout. */
int cart_battery_poll(uint16_t *raw);

#endif
