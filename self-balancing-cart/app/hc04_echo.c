/*
 * HC04_V2 独立回显测试，使用 TIM3 软件串口验证模块链路。
 * 这是测试目标，PC0 的 KEY 用途与小车主程序的 SW4 不可混用。
 */

#include "board.h"

#define HC04_BAUD           9600U
#define HC04_KEY_ACTIVE_HIGH 1U         /* Set to 0 for a carrier wired to KEY-. */
#define TICKS_PER_BIT       8U
#define ECHO_QUEUE_MASK     255U
#define HC04_TXD_PIN        GPIO_Pin_2   /* PA2 receives from the module. */
#define HC04_RXD_PIN        GPIO_Pin_3   /* PA3 transmits to the module. */
#define HC04_KEY_PIN        GPIO_Pin_0   /* 仅回显测试使用 PC0 控制 KEY，开漏，由上拉释放到高电平。 */
#define READY_LED_PIN       GPIO_Pin_3   /* PD3, active low. */
#define RX_LED_PIN          GPIO_Pin_4   /* PD4, active low. */
#define ERROR_LED_PIN       GPIO_Pin_5   /* PD5, active low. */

/* TIM3 owns both UART state machines and the echo queue. */
static uint8_t rx_previous_high;
static uint8_t rx_ticks;
static uint8_t rx_bit;
static uint8_t rx_byte;
static uint8_t tx_ticks;
static uint8_t tx_bits_left;
static uint16_t tx_frame;
static uint8_t echo_queue[ECHO_QUEUE_MASK + 1U];
static uint8_t echo_read;
static uint8_t echo_write;

/* 把收到的字节排队，以便按原顺序回传。 */
static void queue_echo(uint8_t byte)
{
    uint8_t next = (uint8_t)((echo_write + 1U) & ECHO_QUEUE_MASK);

    if (next == echo_read) {
        GPIO_ResetBits(GPIOD, ERROR_LED_PIN);
        return;
    }

    echo_queue[echo_write] = byte;
    echo_write = next;
    GPIO_ResetBits(GPIOD, RX_LED_PIN);
}

/* 在 TIM3 的过采样节拍中检测起始位并读取各位。 */
static void receive_tick(uint8_t high, uint8_t falling)
{
    if (rx_ticks == 0U) {
        if (falling) {
            rx_ticks = TICKS_PER_BIT / 2U;
            rx_bit = 0U;
            rx_byte = 0U;
        }
        return;
    }

    if (--rx_ticks != 0U) {
        return;
    }

    /* Check the start midpoint, then sample each data bit and the stop bit. */
    if (rx_bit == 0U) {
        if (high) {
            return;
        }
    } else if (rx_bit <= 8U) {
        rx_byte |= (uint8_t)(high << (rx_bit - 1U));
    } else {
        if (high) {
            queue_echo(rx_byte);
        } else {
            GPIO_ResetBits(GPIOD, ERROR_LED_PIN);
        }
        return;
    }

    ++rx_bit;
    rx_ticks = TICKS_PER_BIT;
}

/* 将队列中的字节按 UART 帧格式逐位发出。 */
static void transmit_tick(void)
{
    if (tx_ticks != 0U && --tx_ticks != 0U) {
        return;
    }

    if (tx_bits_left == 0U) {
        if (echo_read == echo_write) {
            return;
        }

        /* Start low, eight bits LSB first, stop high. */
        tx_frame = (uint16_t)((1U << 9) | ((uint16_t)echo_queue[echo_read] << 1));
        echo_read = (uint8_t)((echo_read + 1U) & ECHO_QUEUE_MASK);
        tx_bits_left = 10U;
    }

    if ((tx_frame & 1U) != 0U) {
        GPIO_SetBits(GPIOA, HC04_RXD_PIN);
    } else {
        GPIO_ResetBits(GPIOA, HC04_RXD_PIN);
    }

    tx_frame >>= 1;
    --tx_bits_left;
    tx_ticks = TICKS_PER_BIT;
}

/* 推进独立回显程序的收发状态机。 */
void TIM3_IRQHandler(void)
{
    uint8_t high;

    TIM_ClearITPendingBit(TIM3, TIM_IT_Update);
    high = (GPIOA->IDR & HC04_TXD_PIN) != 0U;
    receive_tick(high, rx_previous_high && !high);
    rx_previous_high = high;
    transmit_tick();
}

/* 配置回显测试所用的串口引脚与模块控制脚。 */
static void hc04_gpio_init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_GPIOC |
                          RCC_AHB1Periph_GPIOD, ENABLE);

    /* Preload idle levels before enabling the outputs. */
    GPIO_SetBits(GPIOA, HC04_RXD_PIN);
    if (HC04_KEY_ACTIVE_HIGH) {
        GPIO_ResetBits(GPIOC, HC04_KEY_PIN);
    } else {
        GPIO_SetBits(GPIOC, HC04_KEY_PIN);
    }
    GPIO_SetBits(GPIOD, READY_LED_PIN | RX_LED_PIN | ERROR_LED_PIN);
    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode = GPIO_Mode_OUT;
    gpio.GPIO_Pin = HC04_RXD_PIN;
    GPIO_Init(GPIOA, &gpio);
    gpio.GPIO_Pin = READY_LED_PIN | RX_LED_PIN | ERROR_LED_PIN;
    GPIO_Init(GPIOD, &gpio);

    /* 释放开漏 KEY，保持回显测试的默认通信模式。 */
    gpio.GPIO_Pin = HC04_KEY_PIN;
    gpio.GPIO_OType = GPIO_OType_OD;
    GPIO_Init(GPIOC, &gpio);

    gpio.GPIO_Mode = GPIO_Mode_IN;
    gpio.GPIO_PuPd = GPIO_PuPd_UP;
    gpio.GPIO_Pin = HC04_TXD_PIN;
    GPIO_Init(GPIOA, &gpio);
}

/* 为软件串口生成过采样节拍。 */
static void hc04_timer_init(void)
{
    const uint32_t sample_rate = HC04_BAUD * TICKS_PER_BIT;
    RCC_ClocksTypeDef clocks;
    TIM_TimeBaseInitTypeDef timer;
    uint32_t timer_clock;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
    RCC_GetClocksFreq(&clocks);
    timer_clock = clocks.PCLK1_Frequency;
    if (timer_clock != clocks.HCLK_Frequency) {
        timer_clock *= 2U;
    }

    TIM_TimeBaseStructInit(&timer);
    timer.TIM_Period = (timer_clock + sample_rate / 2U) / sample_rate - 1U;
    TIM_TimeBaseInit(TIM3, &timer);
    rx_previous_high = (GPIOA->IDR & HC04_TXD_PIN) != 0U;
    TIM_ClearITPendingBit(TIM3, TIM_IT_Update);
    TIM_ITConfig(TIM3, TIM_IT_Update, ENABLE);
    NVIC_EnableIRQ(TIM3_IRQn);
    TIM_Cmd(TIM3, ENABLE);
}

/* 启动独立的 HC04_V2 回显目标，串口收发由中断执行。 */
int main(void)
{
    SystemCoreClockUpdate();
    board_init();
    hc04_gpio_init();
    delay_ms(350U);
    hc04_timer_init();
    GPIO_ResetBits(GPIOD, READY_LED_PIN);

    for (;;) {
        __WFI();
    }
}
