/*
 * 传感器驱动。
 * I2C2 读取 MPU6050/6500，ADC1 读取电池分压，应用层负责姿态融合与电压换算。
 */

#include "cart_sensors.h"
#include "stm32f4xx_adc.h"
#include "stm32f4xx_gpio.h"
#include "stm32f4xx_i2c.h"
#include "stm32f4xx_rcc.h"
#include "system_stm32f4xx.h"

#define MPU6050_ADDRESS            (0x68U << 1)
#define MPU6050_WHO_AM_I           0x75U
#define MPU6050_DEVICE_ID          0x68U
#define MPU6500_DEVICE_ID          0x70U
#define MPU6500_ACCEL_CONFIG2      0x1DU
#define MPU6500_ACCEL_DLPF_41HZ    0x03U
#define MPU6050_INT_STATUS         0x3AU
#define MPU6050_ACCEL_XOUT_H       0x3BU
#define MPU6050_FRAME_SIZE         14U
#define I2C_BUS_HZ                 100000U
#define I2C_ERROR_MASK             (I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_AF | I2C_SR1_OVR)

static uint32_t timeout_cycles;
static uint32_t battery_started_cycles;

/* 重新配置 I2C2 外设。 */
static void imu_bus_reset(void)
{
    I2C_InitTypeDef config;

    I2C_DeInit(I2C2);
    I2C_StructInit(&config);
    config.I2C_ClockSpeed = I2C_BUS_HZ;
    config.I2C_DutyCycle = I2C_DutyCycle_2;
    config.I2C_Ack = I2C_Ack_Enable;
    I2C_Init(I2C2, &config);
    I2C_Cmd(I2C2, ENABLE);
}


/* 产生恢复 I2C 总线时所需的短时序间隔。 */
static void imu_bus_clear_delay(void)
{
    uint32_t started = DWT->CYCCNT;
    uint32_t cycles = SystemCoreClock / 200000U;  /* 5 us minimum on each clock level. */

    while ((uint32_t)(DWT->CYCCNT - started) < cycles) {
    }
}

/* 等待时钟线释放为高，超时则结束恢复。 */
static int imu_bus_wait_scl(void)
{
    uint32_t started = DWT->CYCCNT;

    while (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_10) == Bit_RESET) {
        if ((uint32_t)(DWT->CYCCNT - started) >= timeout_cycles) {
            return 0;
        }
    }
    return 1;
}

/* 必要时以 GPIO 产生恢复时钟和停止条件，再交回硬件 I2C。 */
static int imu_bus_clear(void)
{
    const uint16_t scl = GPIO_Pin_10;
    const uint16_t sda = GPIO_Pin_11;
    GPIO_InitTypeDef gpio;
    unsigned pulse;

    if ((GPIO_ReadInputData(GPIOB) & (scl | sda)) == (scl | sda)) {
        return 1;
    }

    /* After an MCU-only reset, the still-powered sensor may be partway through a byte. */
    I2C_Cmd(I2C2, DISABLE);
    GPIO_SetBits(GPIOB, scl | sda);
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin = scl | sda;
    gpio.GPIO_Mode = GPIO_Mode_OUT;
    gpio.GPIO_Speed = GPIO_Speed_25MHz;
    gpio.GPIO_OType = GPIO_OType_OD;
    GPIO_Init(GPIOB, &gpio);

    if (imu_bus_wait_scl()) {
        for (pulse = 0U; pulse < 9U && GPIO_ReadInputDataBit(GPIOB, sda) == Bit_RESET; ++pulse) {
            GPIO_ResetBits(GPIOB, scl);
            imu_bus_clear_delay();
            GPIO_SetBits(GPIOB, scl);
            if (!imu_bus_wait_scl()) {
                break;
            }
            imu_bus_clear_delay();
        }
        if ((GPIO_ReadInputData(GPIOB) & (scl | sda)) == (scl | sda)) {
            /* Issue STOP with SDA rising while SCL is high. */
            GPIO_ResetBits(GPIOB, scl);
            GPIO_ResetBits(GPIOB, sda);
            imu_bus_clear_delay();
            GPIO_SetBits(GPIOB, scl);
            if (imu_bus_wait_scl()) {
                imu_bus_clear_delay();
            }
            GPIO_SetBits(GPIOB, sda);
            imu_bus_clear_delay();
        }
    }

    GPIO_SetBits(GPIOB, scl | sda);
    gpio.GPIO_Mode = GPIO_Mode_AF;
    GPIO_Init(GPIOB, &gpio);
    imu_bus_reset();
    return (GPIO_ReadInputData(GPIOB) & (scl | sda)) == (scl | sda);
}

/* 等待硬件标志，检查错误和超时。 */
static int imu_wait(uint16_t flag, uint32_t started)
{
    uint16_t status;

    do {
        status = I2C2->SR1;
        if ((status & I2C_ERROR_MASK) != 0U) {
            return 0;
        }
        if ((status & flag) != 0U) {
            return 1;
        }
    } while ((uint32_t)(DWT->CYCCNT - started) < timeout_cycles);
    return 0;
}

/* 按 STM32F4 的寄存器读取顺序清除地址阶段标志。 */
static void imu_clear_addr(void)
{
    (void)I2C2->SR1;
    (void)I2C2->SR2;
}

/* 写寄存器地址并准备后续读写事务。 */
static int imu_start_register(uint8_t reg, uint32_t started)
{
    while ((I2C2->SR2 & I2C_SR2_BUSY) != 0U) {
        if ((uint32_t)(DWT->CYCCNT - started) >= timeout_cycles) {
            return 0;
        }
    }

    I2C_GenerateSTART(I2C2, ENABLE);
    if (!imu_wait(I2C_SR1_SB, started)) {
        return 0;
    }
    I2C_Send7bitAddress(I2C2, MPU6050_ADDRESS, I2C_Direction_Transmitter);
    if (!imu_wait(I2C_SR1_ADDR, started)) {
        return 0;
    }
    imu_clear_addr();
    I2C_SendData(I2C2, reg);
    return imu_wait(I2C_SR1_BTF, started);
}

/* 向指定 IMU 寄存器写一个字节。 */
static int imu_write(uint8_t reg, uint8_t value)
{
    uint32_t started = DWT->CYCCNT;

    if (!imu_start_register(reg, started)) {
        imu_bus_reset();
        return 0;
    }
    I2C_SendData(I2C2, value);
    if (!imu_wait(I2C_SR1_BTF, started)) {
        imu_bus_reset();
        return 0;
    }
    I2C_GenerateSTOP(I2C2, ENABLE);
    return 1;
}

/* 读取一个寄存器或连续数据，处理接收末尾的 ACK 和 STOP。 */
static int imu_read(uint8_t reg, uint8_t *data, unsigned count)
{
    uint32_t started = DWT->CYCCNT;
    uint32_t irq_state;

    if (!imu_start_register(reg, started)) {
        goto bus_error;
    }
    I2C_GenerateSTART(I2C2, ENABLE);
    if (!imu_wait(I2C_SR1_SB, started)) {
        goto bus_error;
    }
    I2C_Send7bitAddress(I2C2, MPU6050_ADDRESS, I2C_Direction_Receiver);
    if (!imu_wait(I2C_SR1_ADDR, started)) {
        goto bus_error;
    }

    if (count == 1U) {
        /* Single-byte receive: NACK and request STOP before RXNE. */
        irq_state = __get_PRIMASK();
        __disable_irq();
        I2C_AcknowledgeConfig(I2C2, DISABLE);
        imu_clear_addr();
        I2C_GenerateSTOP(I2C2, ENABLE);
        __set_PRIMASK(irq_state);
        if (!imu_wait(I2C_SR1_RXNE, started)) {
            goto bus_error;
        }
        *data = I2C_ReceiveData(I2C2);
    } else {
        /* The only burst caller reads a full frame, so at least 3 bytes
         * are outstanding when executing the STM32F4 end sequence. */
        imu_clear_addr();
        while (count > 3U) {
            if (!imu_wait(I2C_SR1_BTF, started)) {
                goto bus_error;
            }
            *data++ = I2C_ReceiveData(I2C2);
            --count;
        }
        if (!imu_wait(I2C_SR1_BTF, started)) {
            goto bus_error;
        }
        I2C_AcknowledgeConfig(I2C2, DISABLE);
        *data++ = I2C_ReceiveData(I2C2);
        if (!imu_wait(I2C_SR1_BTF, started)) {
            goto bus_error;
        }
        I2C_GenerateSTOP(I2C2, ENABLE);
        *data++ = I2C_ReceiveData(I2C2);
        *data = I2C_ReceiveData(I2C2);
    }
    I2C_AcknowledgeConfig(I2C2, ENABLE);
    return 1;

bus_error:
    imu_bus_reset();
    return 0;
}

/* 初始化 IMU 总线及电池分压 ADC。 */
void cart_sensors_init(void)
{
    GPIO_InitTypeDef gpio;
    ADC_CommonInitTypeDef adc_common;
    ADC_InitTypeDef adc;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    timeout_cycles = SystemCoreClock / 500U;  /* 2 ms per transaction. */

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C2, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1, ENABLE);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11;
    gpio.GPIO_Mode = GPIO_Mode_AF;
    gpio.GPIO_Speed = GPIO_Speed_25MHz;
    gpio.GPIO_OType = GPIO_OType_OD;
    gpio.GPIO_PuPd = GPIO_PuPd_NOPULL;  /* V2 board has external pull-ups. */
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource10, GPIO_AF_I2C2);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource11, GPIO_AF_I2C2);
    GPIO_Init(GPIOB, &gpio);
    imu_bus_reset();

    gpio.GPIO_Pin = GPIO_Pin_0;
    gpio.GPIO_Mode = GPIO_Mode_AN;
    GPIO_Init(GPIOB, &gpio);

    ADC_CommonStructInit(&adc_common);
    adc_common.ADC_Prescaler = ADC_Prescaler_Div4;
    ADC_CommonInit(&adc_common);
    ADC_StructInit(&adc);
    ADC_Init(ADC1, &adc);
    ADC_RegularChannelConfig(ADC1, ADC_Channel_8, 1, ADC_SampleTime_480Cycles);
    ADC_Cmd(ADC1, ENABLE);
}

/* 写配置寄存器并回读核对。 */
static int imu_configure_register(uint8_t reg, uint8_t value)
{
    uint8_t readback;

    return imu_write(reg, value) && imu_read(reg, &readback, 1U) && readback == value;
}

/* 识别器件并配置采样速率、量程和滤波。 */
int cart_imu_configure(uint8_t *whoami)
{
    static const struct {
        uint8_t reg;
        uint8_t value;
    } settings[] = {
        {0x6BU, 0x01U},  /* Awake, use PLL clock when available. */
        {0x6CU, 0x00U},  /* All axes active. */
        {0x1AU, 0x03U},  /* Gyro 42/41 Hz, also accel 44 Hz on MPU6050. */
        {0x19U, 0x04U},  /* 1 kHz / (4 + 1) = 200 Hz. */
        {0x1BU, 0x08U},  /* Gyro +/-500 dps, 65.5 LSB/dps. */
        {0x1CU, 0x08U},  /* Accel +/-4 g, 8192 LSB/g. */
        {0x37U, 0x00U},  /* INT_STATUS clears on reading INT_STATUS. */
        {0x38U, 0x01U}   /* Enable DATA_RDY status bit. */
    };
    unsigned i;

    *whoami = 0U;
    if (!imu_bus_clear() || !imu_read(MPU6050_WHO_AM_I, whoami, 1U) ||
        (*whoami != MPU6050_DEVICE_ID && *whoami != MPU6500_DEVICE_ID)) {
        return -1;
    }
    for (i = 0; i < sizeof(settings) / sizeof(settings[0]); ++i) {
        if (!imu_configure_register(settings[i].reg, settings[i].value)) {
            return -1;
        }
    }
    if (*whoami == MPU6500_DEVICE_ID &&
        !imu_configure_register(MPU6500_ACCEL_CONFIG2, MPU6500_ACCEL_DLPF_41HZ)) {
        return -1;
    }
    return 1;
}

/* 把两个高字节在前的原始字节合为有符号计数。 */
static int16_t imu_word(const uint8_t *data)
{
    uint32_t value = ((uint32_t)data[0] << 8) | data[1];

    /* Sign-extend a big-endian two's complement value. */
    return (int16_t)((value >= 0x8000U) ? (int32_t)value - 65536 : (int32_t)value);
}

/* 检测数据就绪并取出一帧六轴和温度原始值。 */
int cart_imu_poll(CartImuSample *sample)
{
    uint8_t status;
    uint8_t data[MPU6050_FRAME_SIZE];

    if (!imu_read(MPU6050_INT_STATUS, &status, 1U)) {
        return -1;
    }
    if ((status & 1U) == 0U) {
        return 0;
    }
    if (!imu_read(MPU6050_ACCEL_XOUT_H, data, sizeof(data))) {
        return -1;
    }
    sample->ax = imu_word(&data[0]);
    sample->ay = imu_word(&data[2]);
    sample->az = imu_word(&data[4]);
    sample->temperature = imu_word(&data[6]);
    sample->gx = imu_word(&data[8]);
    sample->gy = imu_word(&data[10]);
    sample->gz = imu_word(&data[12]);
    return 1;
}

/* 触发电池电压通道的一次 ADC 转换。 */
void cart_battery_start(void)
{
    ADC_ClearFlag(ADC1, ADC_FLAG_EOC | ADC_FLAG_OVR);
    battery_started_cycles = DWT->CYCCNT;
    ADC_SoftwareStartConv(ADC1);
}

/* 查询转换结果或处理超时，避免阻塞等待。 */
int cart_battery_poll(uint16_t *raw)
{
    if (ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC) != RESET) {
        *raw = ADC_GetConversionValue(ADC1);
        return 1;
    }
    if ((uint32_t)(DWT->CYCCNT - battery_started_cycles) >= timeout_cycles) {
        /* Abort the conversion before the next averaging window. */
        ADC_Cmd(ADC1, DISABLE);
        ADC_Cmd(ADC1, ENABLE);
        return -1;
    }
    return 0;
}
