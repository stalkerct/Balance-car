/*
 * LED 编号和灯态控制接口，指示规则由小车主程序维护。
 */

#ifndef __BSP_LED_H__
#define __BSP_LED_H__

#include "stm32f4xx.h"

/* 板载 LED 数量 */
#define LED_NUM     4

/* LED 亮灭状态 */
typedef enum
{
    LED_OFF = 0,
    LED_ON  = 1
} led_state_t;

/*
 * 外部可调用函数
 * led 取值 1 ~ 4，1 对应原理图上的 LED1，依次类推
 */
/* Initialize only LED1 through LED count, leaving other pins alone. */
void bsp_led_init_count(uint8_t count);
void bsp_led_set(uint8_t led, led_state_t state);

#endif
