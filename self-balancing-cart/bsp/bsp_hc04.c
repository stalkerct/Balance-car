/*
 * 主工程 HC-04 软件串口，TIM3 中断负责位时序，主循环通过环形队列读写。
 * PA3 为 MCU 发送，PA2 为 MCU 接收。
 */

#include "bsp_hc04.h"
#include "board.h"

#define HC04_BAUD       9600U
#define TICKS_PER_BIT      8U
#define HC04_TXD_PIN    GPIO_Pin_2  /* V2 TX2 / PA2 receives from the module. */
#define HC04_RXD_PIN    GPIO_Pin_3  /* V2 RX2 / PA3 drives the module's RXD. */
#define QUEUE_CAPACITY  256U

/* Single-producer queues with uint8_t indices that wrap at QUEUE_CAPACITY. */
static uint8_t tx_queue[QUEUE_CAPACITY];
static volatile uint8_t tx_write;
static volatile uint8_t tx_read;
static uint16_t tx_frame;
static uint8_t tx_bits_left;
static uint8_t tx_ticks;
static uint8_t rx_queue[QUEUE_CAPACITY];
static volatile uint8_t rx_write;
static volatile uint8_t rx_read;
static volatile uint8_t rx_error;
static uint8_t rx_previous_high;
static uint8_t rx_ticks;
static uint8_t rx_bit;
static uint8_t rx_byte;

/* 配置 HC-04 引脚、队列和 TIM3 软件串口。 */
void hc04_init(void)
{
    const uint32_t sample_rate = HC04_BAUD * TICKS_PER_BIT;
    GPIO_InitTypeDef gpio;
    RCC_ClocksTypeDef clocks;
    TIM_TimeBaseInitTypeDef timer;
    uint32_t timer_hz;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin = HC04_TXD_PIN;
    gpio.GPIO_Mode = GPIO_Mode_IN;
    gpio.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOA, &gpio);
    GPIO_SetBits(GPIOA, HC04_RXD_PIN);
    gpio.GPIO_Pin = HC04_RXD_PIN;
    gpio.GPIO_Mode = GPIO_Mode_OUT;
    gpio.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOA, &gpio);

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
    RCC_GetClocksFreq(&clocks);
    timer_hz = clocks.PCLK1_Frequency;
    if (timer_hz != clocks.HCLK_Frequency) {
        timer_hz *= 2U;
    }

    TIM_TimeBaseStructInit(&timer);
    timer.TIM_Period = (timer_hz + sample_rate / 2U) / sample_rate - 1U;
    TIM_TimeBaseInit(TIM3, &timer);
    rx_previous_high = (GPIOA->IDR & HC04_TXD_PIN) != 0U;
    TIM_ClearITPendingBit(TIM3, TIM_IT_Update);
    TIM_ITConfig(TIM3, TIM_IT_Update, ENABLE);
    NVIC_ClearPendingIRQ(TIM3_IRQn);
    NVIC_SetPriority(TIM3_IRQn, 1U);
    NVIC_EnableIRQ(TIM3_IRQn);
    TIM_Cmd(TIM3, ENABLE);
}

/* 发送队列空间足够时一次接收整段数据，否则由上层重试。 */
int hc04_try_write(const char *data, size_t length)
{
    uint8_t head = tx_write;
    uint8_t available = (uint8_t)(tx_read - head - 1U);

    if (length > available) {
        return 0;
    }
    while (length-- != 0U) {
        tx_queue[head++] = (uint8_t)*data++;
    }
    __DMB();
    tx_write = head;
    return 1;
}

/* 从接收队列取出一字节，没有可读数据时立即返回。 */
int hc04_read_byte(void)
{
    int result = -1;
    uint32_t irq_state = __get_PRIMASK();

    __disable_irq();
    if (rx_error) {
        rx_read = rx_write;
        rx_error = 0U;
        result = -2;
    } else if (rx_read != rx_write) {
        result = rx_queue[rx_read++];
    }
    __set_PRIMASK(irq_state);
    return result;
}

/* 检测起始位并在每一位的中心附近采样。 */
static void receive_tick(uint8_t high)
{
    uint8_t falling = rx_previous_high && !high;
    rx_previous_high = high;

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
        uint8_t new_write = (uint8_t)(rx_write + 1U);
        if (!high || new_write == rx_read) {
            rx_error = 1U;
        } else {
            rx_queue[rx_write] = rx_byte;
            rx_write = new_write;
        }
        return;
    }
    ++rx_bit;
    rx_ticks = TICKS_PER_BIT;
}

/* 按起始位、低位优先数据和停止位的顺序发送。 */
static void transmit_tick(void)
{
    if (tx_ticks != 0U && --tx_ticks != 0U) {
        return;
    }

    if (tx_bits_left == 0U) {
        if (tx_read == tx_write) {
            return;
        }
        /* Start low, eight bits LSB first, stop high. */
        tx_frame = (uint16_t)((1U << 9) | ((uint16_t)tx_queue[tx_read++] << 1));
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

/* 清除定时器中断标志并推进软件串口收发。 */
void TIM3_IRQHandler(void)
{
    TIM3->SR = (uint16_t)~TIM_IT_Update;
    receive_tick((GPIOA->IDR & HC04_TXD_PIN) != 0U);
    transmit_tick();
}
