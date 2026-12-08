/*
 * TB6612 电机和编码器驱动。
 * PWM 用 TIM12，左、右编码器分别用 TIM4、TIM8。
 * 方向脚与待机控制均在此层。
 */

#include "cart_drive.h"
#include "stm32f4xx.h"

#define MOTOR_PWM_HZ 20000U
#define MOTOR_STANDBY_PIN GPIO_Pin_7
#define LEFT_IN1_PIN GPIO_Pin_10
#define LEFT_IN2_PIN GPIO_Pin_11
#define RIGHT_IN1_PIN GPIO_Pin_4
#define RIGHT_IN2_PIN GPIO_Pin_14

static uint32_t pwm_period;
static int left_direction;
static int right_direction;

/* 配置定时器双相编码器输入，读取 16 位循环计数。 */
static void encoder_init(TIM_TypeDef *timer, GPIO_TypeDef *port,
                         uint8_t a_source, uint8_t b_source, uint8_t af)
{
    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef base;
    TIM_ICInitTypeDef input;

    GPIO_PinAFConfig(port, a_source, af);
    GPIO_PinAFConfig(port, b_source, af);
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin = (1U << a_source) | (1U << b_source);
    gpio.GPIO_Mode = GPIO_Mode_AF;
    gpio.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(port, &gpio);

    TIM_DeInit(timer);
    TIM_TimeBaseStructInit(&base);
    base.TIM_Period = 0xFFFFU;
    TIM_TimeBaseInit(timer, &base);

    TIM_ICStructInit(&input);
    input.TIM_ICFilter = 8U;
    input.TIM_Channel = TIM_Channel_1;
    TIM_ICInit(timer, &input);
    input.TIM_Channel = TIM_Channel_2;
    TIM_ICInit(timer, &input);
    TIM_EncoderInterfaceConfig(timer, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);
    TIM_SetCounter(timer, 0U);
    TIM_Cmd(timer, ENABLE);
}

/* 配置 TIM12 双通道 PWM 及输出脚。 */
static void pwm_init(void)
{
    GPIO_InitTypeDef gpio;
    RCC_ClocksTypeDef clocks;
    TIM_TimeBaseInitTypeDef base;
    TIM_OCInitTypeDef output;
    uint32_t timer_clock;

    RCC_GetClocksFreq(&clocks);
    timer_clock = clocks.PCLK1_Frequency;
    if (clocks.PCLK1_Frequency != clocks.HCLK_Frequency) {
        timer_clock *= 2U;
    }
    pwm_period = timer_clock / MOTOR_PWM_HZ;

    TIM_DeInit(TIM12);
    TIM_TimeBaseStructInit(&base);
    base.TIM_Period = pwm_period - 1U;
    TIM_TimeBaseInit(TIM12, &base);
    TIM_OCStructInit(&output);
    output.TIM_OCMode = TIM_OCMode_PWM1;
    output.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OC1Init(TIM12, &output);
    TIM_OC2Init(TIM12, &output);
    TIM_OC1PreloadConfig(TIM12, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(TIM12, TIM_OCPreload_Enable);
    TIM_Cmd(TIM12, ENABLE);

    GPIO_PinAFConfig(GPIOB, GPIO_PinSource14, GPIO_AF_TIM12);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource15, GPIO_AF_TIM12);
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin = GPIO_Pin_14 | GPIO_Pin_15;
    gpio.GPIO_Mode = GPIO_Mode_AF;
    gpio.GPIO_Speed = GPIO_Speed_25MHz;
    GPIO_Init(GPIOB, &gpio);
}

/* 建立驱动器待机、方向输出、PWM 与两轮编码器的初始状态。 */
void cart_drive_init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB | RCC_AHB1Periph_GPIOC |
                          RCC_AHB1Periph_GPIOD | RCC_AHB1Periph_GPIOE, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4 | RCC_APB1Periph_TIM12, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM8, ENABLE);

    GPIO_ResetBits(GPIOE, MOTOR_STANDBY_PIN);
    GPIO_ResetBits(GPIOD, LEFT_IN1_PIN | LEFT_IN2_PIN | RIGHT_IN2_PIN);
    GPIO_ResetBits(GPIOC, RIGHT_IN1_PIN);
    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode = GPIO_Mode_OUT;
    gpio.GPIO_Speed = GPIO_Speed_25MHz;
    gpio.GPIO_Pin = MOTOR_STANDBY_PIN;
    GPIO_Init(GPIOE, &gpio);
    gpio.GPIO_Pin = LEFT_IN1_PIN | LEFT_IN2_PIN | RIGHT_IN2_PIN;
    GPIO_Init(GPIOD, &gpio);
    gpio.GPIO_Pin = RIGHT_IN1_PIN;
    GPIO_Init(GPIOC, &gpio);

    pwm_init();
    cart_drive_stop();
    encoder_init(TIM4, GPIOD, GPIO_PinSource12, GPIO_PinSource13, GPIO_AF_TIM4);
    encoder_init(TIM8, GPIOC, GPIO_PinSource6, GPIO_PinSource7, GPIO_AF_TIM8);
}

/* 关闭驱动器并清零两个 PWM 比较值。 */
void cart_drive_stop(void)
{
    GPIO_ResetBits(GPIOE, MOTOR_STANDBY_PIN);
    TIM_SetCompare1(TIM12, 0U);
    TIM_SetCompare2(TIM12, 0U);
    TIM_GenerateEvent(TIM12, TIM_EventSource_Update);
    GPIO_ResetBits(GPIOD, LEFT_IN1_PIN | LEFT_IN2_PIN | RIGHT_IN2_PIN);
    GPIO_ResetBits(GPIOC, RIGHT_IN1_PIN);
    left_direction = 0;
    right_direction = 0;
}

/* 把带方向的占空比幅值换成定时器比较值。 */
static uint32_t duty_compare(int duty, unsigned full_scale)
{
    int limit = (int)full_scale;

    if (duty > limit || duty < -limit) {
        return pwm_period;
    }
    if (duty < 0) {
        duty = -duty;
    }
    return (pwm_period * (uint32_t)duty) / full_scale;
}

/* 统一处理百分比和千分比接口，换向时先关闭驱动。 */
static void drive_set(int left, int right, unsigned full_scale)
{
    int next_left = (left > 0) - (left < 0);
    int next_right = (right > 0) - (right < 0);

    if (next_left == 0 && next_right == 0) {
        cart_drive_stop();
        return;
    }

    if (next_left != left_direction || next_right != right_direction) {
        /* Disable the bridge during direction changes and load the new
         * PWM values before re-enabling, so stale duty cannot be applied. */
        GPIO_ResetBits(GPIOE, MOTOR_STANDBY_PIN);
        GPIO_WriteBit(GPIOD, LEFT_IN1_PIN, next_left < 0 ? Bit_SET : Bit_RESET);
        GPIO_WriteBit(GPIOD, LEFT_IN2_PIN, next_left > 0 ? Bit_SET : Bit_RESET);
        GPIO_WriteBit(GPIOC, RIGHT_IN1_PIN, next_right < 0 ? Bit_SET : Bit_RESET);
        GPIO_WriteBit(GPIOD, RIGHT_IN2_PIN, next_right > 0 ? Bit_SET : Bit_RESET);
        TIM_SetCompare1(TIM12, duty_compare(left, full_scale));
        TIM_SetCompare2(TIM12, duty_compare(right, full_scale));
        TIM_GenerateEvent(TIM12, TIM_EventSource_Update);
        GPIO_SetBits(GPIOE, MOTOR_STANDBY_PIN);
        left_direction = next_left;
        right_direction = next_right;
        return;
    }

    TIM_SetCompare1(TIM12, duty_compare(left, full_scale));
    TIM_SetCompare2(TIM12, duty_compare(right, full_scale));
}

/* 给旧接口提供百分比占空比和方向。 */
void cart_drive_set(int left_percent, int right_percent)
{
    drive_set(left_percent, right_percent, 100U);
}

/* 给直立环提供千分比占空比和方向。 */
void cart_drive_set_tenths(int left_tenths, int right_tenths)
{
    drive_set(left_tenths, right_tenths, 1000U);
}

/* 取出左右两路硬件计数器当前值。 */
void cart_drive_read_encoders(uint16_t *left, uint16_t *right)
{
    *left = (uint16_t)TIM_GetCounter(TIM4);
    *right = (uint16_t)TIM_GetCounter(TIM8);
}

/* 按 16 位模运算求有符号增量，处理跨零回绕。 */
int32_t cart_drive_encoder_delta(uint16_t now, uint16_t before)
{
    uint16_t delta = (uint16_t)(now - before);

    if (delta >= 0x8000U) {
        return (int32_t)delta - 65536;
    }
    return delta;
}
