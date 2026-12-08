/*
 * 板载低有效 LED 的 GPIO 驱动。
 * 应用层决定每盏灯表示什么状态。
 */

#include "bsp_led.h"

/*
 * 原理图：LED1~LED4 的阳极经 R14~R17(1K) 接 VCC+3.3V，阴极接 PD3~PD6
 * 因此 IO 输出低电平时 LED 点亮，输出高电平时 LED 熄灭
 */
#define LED_GPIO_CLK        RCC_AHB1Periph_GPIOD
#define LED_GPIO_PORT       GPIOD
#define LED_GPIO_PIN_ALL    (GPIO_Pin_3 | GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_6)

/* LED 编号(1~4)与 IO 引脚的对应关系，下标为 编号 - 1 */
static const uint16_t led_pin[LED_NUM] =
{
    GPIO_Pin_3,     /* 1 -> LED1 */
    GPIO_Pin_4,     /* 2 -> LED2 */
    GPIO_Pin_5,     /* 3 -> LED3 */
    GPIO_Pin_6      /* 4 -> LED4 */
};

/* 初始化实际使用数量的指示灯引脚。 */
void bsp_led_init_count(uint8_t count)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    uint16_t pins = 0U;
    uint8_t i;

    for (i = 0U; i < count && i < LED_NUM; ++i) {
        pins |= led_pin[i];
    }
    if (pins == 0U) {
        return;
    }
    RCC_AHB1PeriphClockCmd(LED_GPIO_CLK, ENABLE);
    /* Preload the inactive level before changing the pins to outputs. */
    GPIO_SetBits(LED_GPIO_PORT, pins);

    GPIO_StructInit(&GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin   = pins;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_OUT;      /* 通用推挽输出 */
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    GPIO_Init(LED_GPIO_PORT, &GPIO_InitStructure);
}

/**
 -  @brief  设置指定 LED 的亮灭
 -  @note   None
 -  @param  led:   1 ~ 4，1 对应 LED1
 -  @param  state: LED_ON 点亮，LED_OFF 熄灭
 -  @retval None
*/
/* 根据灯状态设置低有效输出。 */
void bsp_led_set(uint8_t led, led_state_t state)
{
    if (led < 1 || led > LED_NUM)
    {
        return;
    }

    if (state == LED_ON)
    {
        GPIO_ResetBits(LED_GPIO_PORT, led_pin[led - 1]);    /* 低电平点亮 */
    }
    else
    {
        GPIO_SetBits(LED_GPIO_PORT, led_pin[led - 1]);      /* 高电平熄灭 */
    }
}
