/*
 * SSD1306 与 AT24C32 共用的 PB6/PB7 软件 I2C 驱动。
 * 本文件处理显示字模、总线检测和 EEPROM 事务。
 */

#include "stm32f4xx.h"
#include "board.h"
#include "OLED.h"
#include "OLED_Font.h"

#include <string.h>

/*
 * 硬件连接（立创 STM32F407VET6 核心板）：
 *   OLED SCL -> PB6  (I2C1_SCL)
 *   OLED SDA -> PB7  (I2C1_SDA)
 * 这里使用软件模拟 I2C，PB6/PB7 当作普通 GPIO 开漏输出，
 * 模块（或板载）的 4.7K 上拉电阻必须保留；内部上拉只作兜底。
 * 注意：同一条 I2C1 总线上还挂着板载 AT24C32 EEPROM（7 位地址 0x50），
 * 与 OLED 的 0x3C 不冲突，可以共存。
 */
#define OLED_GPIO_CLK       RCC_AHB1Periph_GPIOB
#define OLED_GPIO_PORT      GPIOB
#define OLED_SCL_PIN        GPIO_Pin_6
#define OLED_SDA_PIN        GPIO_Pin_7

static uint8_t oled_address = 0x78U;
static uint8_t oled_present;
#define OLED_SLAVE_ADDR     oled_address        /* 从机地址，即 7 位地址 0x3C 左移一位 */

/*
 * 软件 I2C 半周期延时，单位 us。STM32F407 主频 168MHz，不加延时时 SCL
 * 会跑到几 MHz，超出 SSD1306 的 400kHz 上限；延时 1us 后约 300kHz。
 * 若实测通信不稳可加大，若嫌刷新慢可改小或改 0。
 */
#define OLED_I2C_DELAY_US   1
#define OLED_I2C_DELAY()    do { if (OLED_I2C_DELAY_US) { delay_us(OLED_I2C_DELAY_US); } } while (0)

/*引脚配置*/
#define OLED_W_SCL(x)       do { GPIO_WriteBit(OLED_GPIO_PORT, OLED_SCL_PIN, (BitAction)(x)); OLED_I2C_DELAY(); } while (0)
#define OLED_W_SDA(x)       do { GPIO_WriteBit(OLED_GPIO_PORT, OLED_SDA_PIN, (BitAction)(x)); OLED_I2C_DELAY(); } while (0)

/*把某根线切成输入(带上拉)，用于读取从机应答*/
/* 释放或读取软件 I2C 使用的 GPIO。 */
static void OLED_PinModeIn(uint16_t Pin)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    GPIO_StructInit(&GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin  = Pin;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(OLED_GPIO_PORT, &GPIO_InitStructure);
}

/*把某根线切回开漏输出。ODR 在切模式时不会丢，切回来后电平保持不变*/
/* 将软件 I2C 引脚配置为可拉低总线的开漏输出。 */
static void OLED_PinModeOut(uint16_t Pin)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    GPIO_StructInit(&GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin   = Pin;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_OUT;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_OD;      /*开漏输出，靠上拉电阻拉高*/
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;       /*内部上拉*/
    GPIO_Init(OLED_GPIO_PORT, &GPIO_InitStructure);
}

/*引脚初始化*/
/* 初始化 OLED 和板载 EEPROM 共用的软件 I2C 总线。 */
static void OLED_I2C_Init(void)
{
    RCC_AHB1PeriphClockCmd(OLED_GPIO_CLK, ENABLE);

    OLED_PinModeOut(OLED_SCL_PIN);
    OLED_PinModeOut(OLED_SDA_PIN);

    OLED_W_SCL(1);
    OLED_W_SDA(1);
}

/**
  * @brief  读回 SCL/SDA 的空闲电平
  * @note   这里开了内部上拉，所以只能判断有没有被拽低，不能判断引脚是否悬空
  * @param  无
  * @retval bit1 = SCL，bit0 = SDA，两根都为高时返回 0x03
  */
/* 读取 SCL 和 SDA 当前的电平组合。 */
static uint8_t OLED_I2C_BusLevel(void)
{
    uint8_t Level;

    OLED_PinModeIn(OLED_SCL_PIN);
    OLED_PinModeIn(OLED_SDA_PIN);
    OLED_I2C_DELAY();

    Level = 0;
    if (GPIO_ReadInputDataBit(OLED_GPIO_PORT, OLED_SCL_PIN) != 0)
    {
        Level |= 0x02;
    }
    if (GPIO_ReadInputDataBit(OLED_GPIO_PORT, OLED_SDA_PIN) != 0)
    {
        Level |= 0x01;
    }

    OLED_PinModeOut(OLED_SCL_PIN);
    OLED_PinModeOut(OLED_SDA_PIN);
    OLED_W_SCL(1);
    OLED_W_SDA(1);

    return Level;
}

/**
  * @brief  I2C开始
  * @param  无
  * @retval 无
  */
/* 在时钟为高时拉低数据线，发出起始条件。 */
static void OLED_I2C_Start(void)
{
    OLED_W_SDA(1);
    OLED_W_SCL(1);
    OLED_W_SDA(0);
    OLED_W_SCL(0);
}

/**
  * @brief  I2C停止
  * @param  无
  * @retval 无
  */
/* 在时钟为高时释放数据线，发出停止条件。 */
static void OLED_I2C_Stop(void)
{
    OLED_W_SDA(0);
    OLED_W_SCL(1);
    OLED_W_SDA(1);
}

/**
  * @brief  I2C发送一个字节
  * @param  Byte 要发送的一个字节
  * @retval 0 表示从机应答(ACK)，1 表示非应答(NACK)
  */
/* 逐位发送一个字节，并采样第九拍的应答。 */
static uint8_t OLED_I2C_SendByte(uint8_t Byte)
{
    uint8_t i;
    uint8_t Ack;

    for (i = 0; i < 8; i++)
    {
        OLED_W_SDA(!!(Byte & (0x80 >> i)));
        OLED_W_SCL(1);
        OLED_W_SCL(0);
    }

    OLED_W_SDA(1);                      /*释放SDA，这一位交给从机*/
    OLED_PinModeIn(OLED_SDA_PIN);       /*要读应答电平，必须先切成输入*/
    OLED_W_SCL(1);
    Ack = (uint8_t)GPIO_ReadInputDataBit(OLED_GPIO_PORT, OLED_SDA_PIN);
    OLED_W_SCL(0);
    OLED_PinModeOut(OLED_SDA_PIN);      /*切回开漏输出，否则后面的停止条件发不出去*/

    return Ack;
}

/**
  * @brief  探测 I2C 总线上某个 7 位地址是否有从机应答
  * @note   用来定位"屏幕不亮"：OLED 在 0x3C，板载 AT24C32 在 0x50
  * @param  Addr7 7 位从机地址
  * @retval 1 表示收到应答，0 表示没有
  */
/* 通过地址应答判断器件是否在线。 */
static uint8_t OLED_I2C_Probe(uint8_t Addr7)
{
    uint8_t Ack;

    OLED_I2C_Start();
    Ack = OLED_I2C_SendByte((uint8_t)(Addr7 << 1));     /*写方向*/
    OLED_I2C_Stop();

    return (Ack == 0) ? 1 : 0;
}

#define EEPROM_ADDRESS7  0x50U
#define EEPROM_BYTES     4096U
#define EEPROM_PAGE_SIZE   32U

/* All EEPROM transactions use the OLED's open-drain GPIO bus in the main loop. */
/* 检查 EEPROM 事务开始前的总线状态。 */
static int eeprom_bus_idle(void)
{
    const uint16_t pins = OLED_SCL_PIN | OLED_SDA_PIN;
    return (GPIO_ReadInputData(OLED_GPIO_PORT) & pins) == pins;
}

/* 发送 EEPROM 写地址和两个存储器地址字节。 */
static int eeprom_send_address(uint16_t address)
{
    return OLED_I2C_SendByte(EEPROM_ADDRESS7 << 1) == 0U &&
           OLED_I2C_SendByte((uint8_t)(address >> 8)) == 0U &&
           OLED_I2C_SendByte((uint8_t)address) == 0U;
}

/* 读一个 EEPROM 字节，根据是否最后一字节应答。 */
static uint8_t eeprom_receive_byte(int last)
{
    uint8_t data = 0U;
    unsigned bit;

    OLED_W_SDA(1);
    OLED_PinModeIn(OLED_SDA_PIN);
    for (bit = 0U; bit < 8U; ++bit) {
        OLED_W_SCL(1);
        data = (uint8_t)((data << 1) |
                         (GPIO_ReadInputDataBit(OLED_GPIO_PORT, OLED_SDA_PIN) != 0U));
        OLED_W_SCL(0);
    }
    OLED_PinModeOut(OLED_SDA_PIN);
    OLED_W_SDA(last);
    OLED_W_SCL(1);
    OLED_W_SCL(0);
    OLED_W_SDA(1);
    return data;
}

/* 随机读 AT24C32 的一段数据。 */
int oled_eeprom_read(uint16_t address, uint8_t *data, unsigned length)
{
    unsigned i;

    if (address >= EEPROM_BYTES || length == 0U || length > EEPROM_BYTES - address ||
        !eeprom_bus_idle()) {
        return 0;
    }
    OLED_I2C_Start();
    if (!eeprom_send_address(address)) {
        OLED_I2C_Stop();
        return 0;
    }
    OLED_I2C_Start();
    if (OLED_I2C_SendByte((EEPROM_ADDRESS7 << 1) | 1U) != 0U) {
        OLED_I2C_Stop();
        return 0;
    }
    for (i = 0U; i < length; ++i) {
        data[i] = eeprom_receive_byte(i + 1U == length);
    }
    OLED_I2C_Stop();
    return 1;
}

/* Page writes wrap inside the current page. */
/* 检查写入是否完全位于同一个 EEPROM 页内。 */
static int eeprom_valid_page(uint16_t address, const uint8_t *data, unsigned length)
{
    return address < EEPROM_BYTES && data != NULL && length != 0U &&
           length <= EEPROM_PAGE_SIZE - (address % EEPROM_PAGE_SIZE);
}

/* 发出页写事务，把内部写周期留给调用方轮询。 */
int oled_eeprom_begin_write(uint16_t address, const uint8_t *data, unsigned length)
{
    unsigned i;

    if (!eeprom_valid_page(address, data, length) || !eeprom_bus_idle()) {
        return 0;
    }
    OLED_I2C_Start();
    if (!eeprom_send_address(address)) {
        OLED_I2C_Stop();
        return 0;
    }
    for (i = 0U; i < length; ++i) {
        if (OLED_I2C_SendByte(data[i]) != 0U) {
            OLED_I2C_Stop();
            return 0;
        }
    }
    OLED_I2C_Stop();
    return eeprom_bus_idle();
}

/* 探测 EEPROM 完成状态，并回读核对。 */
int oled_eeprom_check_write(uint16_t address, const uint8_t *data, unsigned length)
{
    uint8_t actual[EEPROM_PAGE_SIZE];

    if (!eeprom_valid_page(address, data, length) || !eeprom_bus_idle()) {
        return -1;
    }
    if (!OLED_I2C_Probe(EEPROM_ADDRESS7)) {
        return eeprom_bus_idle() ? 0 : -1;
    }
    if (!oled_eeprom_read(address, actual, length) || !eeprom_bus_idle()) {
        return -1;
    }
    return memcmp(actual, data, length) == 0 ? 1 : -1;
}

/* 同步完成 EEPROM 写入与校验，供允许等待的场景使用。 */
int oled_eeprom_write(uint16_t address, const uint8_t *data, unsigned length)
{
    unsigned attempt;

    if (!oled_eeprom_begin_write(address, data, length)) {
        return 0;
    }

    /* Poll the EEPROM's write cycle, with room for its maximum write time. */
    for (attempt = 0U; attempt < 20U; ++attempt) {
        int result;

        delay_us(500);
        result = oled_eeprom_check_write(address, data, length);
        if (result != 0) {
            return result > 0;
        }
    }
    return 0;
}


/**
  * @brief  OLED写命令
  * @param  Command 要写入的命令
  * @retval 无
  */
/* 向 SSD1306 发送一个命令字节。 */
static void OLED_WriteCommand(uint8_t Command)
{
    OLED_I2C_Start();
    OLED_I2C_SendByte(OLED_SLAVE_ADDR);	//从机地址
    OLED_I2C_SendByte(0x00);		//写命令
    OLED_I2C_SendByte(Command);
    OLED_I2C_Stop();
}

/**
  * @brief  OLED写数据
  * @param  Data 要写入的数据
  * @retval 无
  */
/* 向当前 SSD1306 地址写一个显示数据字节。 */
static void OLED_WriteData(uint8_t Data)
{
    OLED_I2C_Start();
    OLED_I2C_SendByte(OLED_SLAVE_ADDR);	//从机地址
    OLED_I2C_SendByte(0x40);		//写数据
    OLED_I2C_SendByte(Data);
    OLED_I2C_Stop();
}

/**
  * @brief  OLED设置光标位置
  * @param  Y 以左上角为原点，向下方向的坐标，范围：0~7
  * @param  X 以左上角为原点，向右方向的坐标，范围：0~127
  * @retval 无
  */
/* 用连续事务设置显示页及列地址。 */
static void OLED_SetCursor(uint8_t Y, uint8_t X)
{
    /* Co=0 and D/C#=0 allow successive command bytes in one transaction. */
    OLED_I2C_Start();
    OLED_I2C_SendByte(OLED_SLAVE_ADDR);
    OLED_I2C_SendByte(0x00);
    OLED_I2C_SendByte((uint8_t)(0xB0U | Y));
    OLED_I2C_SendByte((uint8_t)(0x10U | (X >> 4)));
    OLED_I2C_SendByte((uint8_t)(X & 0x0FU));
    OLED_I2C_Stop();
}

/**
  * @brief  OLED清屏
  * @param  无
  * @retval 无
  */
/* 清空显示区。 */
static void OLED_Clear(void)
{
    uint8_t i, j;
    for (j = 0; j < 8; j++)
    {
        OLED_SetCursor(j, 0);
        for (i = 0; i < 128; i++)
        {
            OLED_WriteData(0x00);
        }
    }
}

/**
  * @brief  OLED初始化
  * @param  无
  * @retval 无
  */
/* 返回 OLED 探测结果。 */
uint8_t OLED_IsPresent(void)
{
    return oled_present;
}

/* 只更新一个字符的一半，供菜单分步刷新。 */
void OLED_ShowCharHalf(uint8_t line, uint8_t column, char ch, uint8_t half)
{
    const uint8_t *pixels = &OLED_F8x16[(unsigned char)ch - (unsigned char)' '][half * 8U];
    unsigned i;

    OLED_SetCursor((uint8_t)((line - 1U) * 2U + half), (uint8_t)((column - 1U) * 8U));
    OLED_I2C_Start();
    OLED_I2C_SendByte(OLED_SLAVE_ADDR);
    OLED_I2C_SendByte(0x40);
    for (i = 0U; i < 8U; ++i) {
        OLED_I2C_SendByte(pixels[i]);
    }
    OLED_I2C_Stop();
}

/* 初始化总线、探测地址，并在屏幕在线时完成显示配置。 */
void OLED_Init(void)
{
    delay_ms(100);				//上电延时

    OLED_I2C_Init();			//端口初始化

    oled_present = 0U;
    if (OLED_I2C_BusLevel() != 3U) {
        return;
    }
    if (OLED_I2C_Probe(0x3CU)) {
        oled_address = 0x78U;
    } else if (OLED_I2C_Probe(0x3DU)) {
        oled_address = 0x7AU;
    } else {
        return;
    }
    oled_present = 1U;

    OLED_WriteCommand(0xAE);	//关闭显示

    OLED_WriteCommand(0xD5);	//设置显示时钟分频比/振荡器频率
    OLED_WriteCommand(0x80);

    OLED_WriteCommand(0xA8);	//设置多路复用率
    OLED_WriteCommand(0x3F);

    OLED_WriteCommand(0xD3);	//设置显示偏移
    OLED_WriteCommand(0x00);

    OLED_WriteCommand(0x40);	//设置显示开始行

    OLED_WriteCommand(0xA1);	//设置左右方向，0xA1正常 0xA0左右反置

    OLED_WriteCommand(0xC8);	//设置上下方向，0xC8正常 0xC0上下反置

    OLED_WriteCommand(0xDA);	//设置COM引脚硬件配置
    OLED_WriteCommand(0x12);

    OLED_WriteCommand(0x81);	//设置对比度控制
    OLED_WriteCommand(0xCF);

    OLED_WriteCommand(0xD9);	//设置预充电周期
    OLED_WriteCommand(0xF1);

    OLED_WriteCommand(0xDB);	//设置VCOMH取消选择级别
    OLED_WriteCommand(0x30);

    OLED_WriteCommand(0xA4);	//设置整个显示打开/关闭

    OLED_WriteCommand(0xA6);	//设置正常/倒转显示

    OLED_WriteCommand(0x8D);	//设置充电泵
    OLED_WriteCommand(0x14);

    OLED_WriteCommand(0xAF);	//开启显示

    OLED_Clear();				//OLED清屏
}
