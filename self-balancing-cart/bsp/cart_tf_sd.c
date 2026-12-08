/*
 * TF 卡硬件 SDIO 驱动，包含卡检测、协议初始化、单扇区传输和错误诊断。
 */

#include "cart_tf_sd.h"

#include <stdio.h>
#include <string.h>

#include "stm32f4xx.h"
#include "stm32f4xx_gpio.h"
#include "stm32f4xx_rcc.h"
#include "stm32f4xx_sdio.h"

/* PLLQ supplies 48 MHz on this board. SDIO_CLK = 48 MHz / (CLKDIV + 2). */
#define SD_INIT_CLKDIV      158U  /* 300 kHz for card identification. */
#define SD_TRANSFER_CLKDIV    6U  /* 6 MHz, single-bit polling. */
#define SD_SLOW_CLKDIV       46U  /* 1 MHz recovery speed. */
#define SD_CMD_TIMEOUT_US  5000U
#define SD_INIT_TIMEOUT_US 1500000U
#define SD_DATA_TIMEOUT_US 250000U
#define SD_WRITE_TIMEOUT_US 1000000U
#define SD_DATA_TIMEOUT_CLOCKS 1500000U

#define SD_COMMAND_FLAGS (SDIO_STA_CCRCFAIL | SDIO_STA_CTIMEOUT | SDIO_STA_CMDREND | SDIO_STA_CMDSENT)
#define SD_DATA_ERRORS (SDIO_STA_DCRCFAIL | SDIO_STA_DTIMEOUT | SDIO_STA_RXOVERR | \
                        SDIO_STA_TXUNDERR | SDIO_STA_STBITERR)
#define SD_DATA_FLAGS (SD_DATA_ERRORS | SDIO_STA_DATAEND | SDIO_STA_DBCKEND)

#define SD_VOLTAGE_WINDOW 0x00FF8000U
#define SD_OCR_READY      (1UL << 31)
#define SD_OCR_CCS        (1UL << 30)
#define SD_R1_ERRORS      0xFDFFE008U
#define SD_R1_READY       (1UL << 8)
#define SD_R1_STATE_MASK  (15UL << 9)
#define SD_R1_STATE_TRAN  (4UL << 9)
#define SD_R6_ERRORS      0x0000E000U

typedef enum {
    RESPONSE_NONE, RESPONSE_SHORT, RESPONSE_LONG, RESPONSE_OCR
} SdResponse;

typedef enum {
    COMMAND_FAILED, COMMAND_OK, COMMAND_TIMEOUT
} SdCommandResult;

static uint32_t sector_count;
static uint32_t card_address;
static int block_addressed;
static int slow_clock;
static char cmd0_detail[17];
static CartTfSdError last_error = {CART_TF_SD_NO_COMMAND, NULL};

/* 选择初始化后是否使用降速传输。 */
void cart_tf_sd_set_slow(int slow)
{
    slow_clock = slow;
    last_error = (CartTfSdError){CART_TF_SD_NO_COMMAND, NULL};
}

/* 返回最近的 SDIO 命令号与失败原因。 */
CartTfSdError cart_tf_sd_last_error(void)
{
    return last_error;
}

/* 保存错误现场供上层界面输出。 */
static void set_error(unsigned command, const char *reason)
{
    last_error = (CartTfSdError){command, reason};
}

/* 将微秒超时换算为系统时钟周期。 */
static uint32_t timeout_cycles(uint32_t usec)
{
    return (SystemCoreClock / 1000000U) * usec;
}

/* 按周期计数执行 SD 协议所需的延时。 */
static void sd_wait_us(uint32_t usec)
{
    uint32_t started = DWT->CYCCNT;
    uint32_t ticks = timeout_cycles(usec);

    while ((uint32_t)(DWT->CYCCNT - started) < ticks) {
    }
}

/* 更新 SDIO 分频并等待时钟配置生效。 */
static int sd_enable_clock(uint32_t divider)
{
    const uint32_t mask = SDIO_CLKCR_CLKDIV | SDIO_CLKCR_CLKEN;
    unsigned attempt;

    for (attempt = 0U; attempt < 3U; ++attempt) {
        SDIO->CLKCR = divider | (SDIO->CLKCR & SDIO_CLKCR_CLKEN);
        /* RM0090 requires spacing between writes to CLKCR. */
        sd_wait_us(20U);
        SDIO_ClockCmd(ENABLE);
        sd_wait_us(20U);
        if ((SDIO->CLKCR & mask) == (divider | SDIO_CLKCR_CLKEN)) {
            return 1;
        }
    }
    set_error(CART_TF_SD_NO_COMMAND, "SDIO CLK fail");
    return 0;
}

/* 初始化卡片插拔检测脚。 */
void cart_tf_sd_init_gpio(void)
{
    GPIO_InitTypeDef gpio;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin = GPIO_Pin_13;
    gpio.GPIO_Mode = GPIO_Mode_IN;
    gpio.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOC, &gpio);
}

/* 读取卡座机械检测电平。 */
int cart_tf_sd_present(void)
{
    /* 卡座机械开关在插卡时将 PC13 拉低。 */
    if ((GPIOC->IDR & GPIO_Pin_13) != 0U) {
        sector_count = 0U;
        return 0;
    }
    return 1;
}

/* 配置 SDIO 引脚、时钟和初始化频率。 */
static int sd_bus_init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC | RCC_AHB1Periph_GPIOD, ENABLE);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource8, GPIO_AF_SDIO);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource12, GPIO_AF_SDIO);
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource2, GPIO_AF_SDIO);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode = GPIO_Mode_AF;
    gpio.GPIO_Speed = GPIO_Speed_25MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd = GPIO_PuPd_UP;
    gpio.GPIO_Pin = GPIO_Pin_8;
    GPIO_Init(GPIOC, &gpio);
    gpio.GPIO_Pin = GPIO_Pin_2;
    GPIO_Init(GPIOD, &gpio);
    gpio.GPIO_Pin = GPIO_Pin_12;
    gpio.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOC, &gpio);

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_SDIO, ENABLE);
    RCC_APB2PeriphResetCmd(RCC_APB2Periph_SDIO, ENABLE);
    RCC_APB2PeriphResetCmd(RCC_APB2Periph_SDIO, DISABLE);
    SDIO->POWER = SDIO_POWER_PWRCTRL;
    sd_wait_us(20U);
    if ((SDIO->POWER & SDIO_POWER_PWRCTRL) != SDIO_POWER_PWRCTRL) {
        set_error(CART_TF_SD_NO_COMMAND, "SDIO Power fail");
        return 0;
    }
    return sd_enable_clock(SD_INIT_CLKDIV);
}

/* 发送命令，按响应类型等待并检查结果。 */
static SdCommandResult sd_command(unsigned cmd, uint32_t arg, SdResponse response)
{
    uint32_t mode = 0U;
    uint32_t started = DWT->CYCCNT;
    uint32_t ticks = timeout_cycles(SD_CMD_TIMEOUT_US);
    uint32_t flags;

    if (response == RESPONSE_LONG) {
        mode = SDIO_CMD_WAITRESP;
    } else if (response != RESPONSE_NONE) {
        mode = SDIO_CMD_WAITRESP_0;
    }

    SDIO->ICR = SD_COMMAND_FLAGS;
    SDIO->ARG = arg;
    SDIO->CMD = cmd | mode | SDIO_CMD_CPSMEN;

    do {
        flags = SDIO->STA & SD_COMMAND_FLAGS;
        if ((uint32_t)(DWT->CYCCNT - started) >= ticks) {
            if (cmd == 0U) {
                (void)snprintf(cmd0_detail, sizeof(cmd0_detail), "C0 S%03X P%u K%u",
                               (unsigned)(SDIO->STA & 0xFFFU),
                               (unsigned)(SDIO->POWER & SDIO_POWER_PWRCTRL),
                               (unsigned)((SDIO->CLKCR & SDIO_CLKCR_CLKEN) != 0U));
                set_error(CART_TF_SD_NO_COMMAND, cmd0_detail);
            } else {
                set_error(cmd, "Timeout");
            }
            SDIO->CMD = 0U;
            return COMMAND_TIMEOUT;
        }
    } while (flags == 0U);
    SDIO->ICR = flags;

    if ((flags & SDIO_STA_CTIMEOUT) != 0U) {
        set_error(cmd, "Timeout");
        return COMMAND_TIMEOUT;
    }
    if (response == RESPONSE_NONE) {
        return (flags & SDIO_STA_CMDSENT) != 0U ? COMMAND_OK : COMMAND_FAILED;
    }
    /* R3 carries no CRC or command index. */
    if (response == RESPONSE_OCR) {
        return (flags & (SDIO_STA_CMDREND | SDIO_STA_CCRCFAIL)) != 0U ? COMMAND_OK : COMMAND_FAILED;
    }
    if ((flags & (SDIO_STA_CMDREND | SDIO_STA_CCRCFAIL)) != SDIO_STA_CMDREND) {
        set_error(cmd, "CRC");
        return COMMAND_FAILED;
    }
    if (response == RESPONSE_SHORT && (SDIO->RESPCMD & SDIO_RESPCMD_RESPCMD) != cmd) {
        set_error(cmd, "Reply");
        return COMMAND_FAILED;
    }
    return COMMAND_OK;
}

/* 发送带 R1 的命令并检查卡片状态位。 */
static int sd_r1(unsigned cmd, uint32_t arg)
{
    if (sd_command(cmd, arg, RESPONSE_SHORT) != COMMAND_OK) {
        return 0;
    }
    if ((SDIO->RESP1 & SD_R1_ERRORS) != 0U) {
        set_error(cmd, "R1");
        return 0;
    }
    return 1;
}

/* 轮询卡片状态，等待数据操作真正完成。 */
static int sd_wait_ready(void)
{
    uint32_t started = DWT->CYCCNT;
    uint32_t ticks = timeout_cycles(SD_WRITE_TIMEOUT_US);

    do {
        if (!cart_tf_sd_present() || !sd_r1(13U, card_address)) {
            return 0;
        }
        if ((SDIO->RESP1 & (SD_R1_READY | SD_R1_STATE_MASK)) == (SD_R1_READY | SD_R1_STATE_TRAN)) {
            return 1;
        }
    } while ((uint32_t)(DWT->CYCCNT - started) < ticks);
    set_error(13U, "Busy");
    return 0;
}

/* 按照 CSD 版本解析卡容量，并统一成逻辑扇区数。 */
static uint32_t sd_read_capacity(void)
{
    uint32_t csd1 = SDIO->RESP1;
    uint32_t csd2 = SDIO->RESP2;
    uint32_t csd3 = SDIO->RESP3;
    uint64_t blocks;

    switch (csd1 >> 30) {
    case 0U: {
        uint32_t size = ((csd2 & 0x3FFU) << 2) | (csd3 >> 30);
        unsigned multiplier = (csd3 >> 15) & 7U;
        unsigned read_block = (csd2 >> 16) & 15U;
        blocks = ((uint64_t)(size + 1U) << (multiplier + 2U + read_block)) / CART_TF_SD_SECTOR_SIZE;
        break;
    }
    case 1U: {
        uint32_t size = ((csd2 & 0x3FU) << 16) | (csd3 >> 16);
        blocks = (uint64_t)(size + 1U) * 1024U;
        break;
    }
    default:
        return 0U;
    }
    return blocks <= UINT32_MAX ? (uint32_t)blocks : 0U;
}

/* 按上电、协商、选卡和配置总线的流程初始化。 */
int cart_tf_sd_initialize(void)
{
    uint32_t started;
    uint32_t ticks;
    uint32_t ocr;
    uint32_t requested_ocr = SD_VOLTAGE_WINDOW;
    uint32_t capacity;
    SdCommandResult result;

    sector_count = 0U;
    set_error(CART_TF_SD_NO_COMMAND, NULL);
    if (!cart_tf_sd_present()) {
        set_error(CART_TF_SD_NO_COMMAND, "No card");
        return 0;
    }
    if ((RCC->CR & RCC_CR_PLLRDY) == 0U) {
        set_error(CART_TF_SD_NO_COMMAND, "No PLL");
        return 0;
    }
    if (!sd_bus_init()) {
        return 0;
    }
    /* Count the startup delay only after the SD clock is enabled. */
    sd_wait_us(1000U);
    if ((SDIO->CLKCR & SDIO_CLKCR_CLKEN) == 0U) {
        set_error(CART_TF_SD_NO_COMMAND, "SDIO CLK lost");
        return 0;
    }

    if (sd_command(0U, 0U, RESPONSE_NONE) != COMMAND_OK) {
        return 0;
    }
    result = sd_command(8U, 0x1AAU, RESPONSE_SHORT);
    if (result == COMMAND_OK && (SDIO->RESP1 & 0xFFFU) == 0x1AAU) {
        requested_ocr |= SD_OCR_CCS;
    } else if (result != COMMAND_TIMEOUT) {
        if (result == COMMAND_OK) {
            set_error(8U, "Pattern");
        }
        return 0;
    }
    /* A legacy SDSC card can legitimately time out on CMD8. */
    set_error(CART_TF_SD_NO_COMMAND, NULL);

    started = DWT->CYCCNT;
    ticks = timeout_cycles(SD_INIT_TIMEOUT_US);
    do {
        if (!cart_tf_sd_present() || !sd_r1(55U, 0U) ||
            sd_command(41U, requested_ocr, RESPONSE_OCR) != COMMAND_OK) {
            return 0;
        }
        ocr = SDIO->RESP1;
    } while ((ocr & SD_OCR_READY) == 0U && (uint32_t)(DWT->CYCCNT - started) < ticks);

    if ((ocr & SD_OCR_READY) == 0U || (ocr & SD_VOLTAGE_WINDOW) == 0U) {
        set_error(41U, (ocr & SD_OCR_READY) == 0U ? "Busy" : "Voltage");
        return 0;
    }
    if (sd_command(2U, 0U, RESPONSE_LONG) != COMMAND_OK ||
        sd_command(3U, 0U, RESPONSE_SHORT) != COMMAND_OK) {
        return 0;
    }
    if ((SDIO->RESP1 & SD_R6_ERRORS) != 0U || (SDIO->RESP1 & 0xFFFF0000U) == 0U) {
        set_error(3U, "RCA");
        return 0;
    }
    card_address = SDIO->RESP1 & 0xFFFF0000U;
    block_addressed = (ocr & SD_OCR_CCS) != 0U;

    if (sd_command(9U, card_address, RESPONSE_LONG) != COMMAND_OK) {
        return 0;
    }
    capacity = sd_read_capacity();
    if (capacity == 0U) {
        set_error(9U, "Capacity");
        return 0;
    }
    if (!sd_r1(7U, card_address) || !sd_wait_ready() ||
        (!block_addressed && !sd_r1(16U, CART_TF_SD_SECTOR_SIZE))) {
        return 0;
    }

    if (!sd_enable_clock(slow_clock ? SD_SLOW_CLKDIV : SD_TRANSFER_CLKDIV)) {
        return 0;
    }
    sector_count = capacity;
    return 1;
}

/* 兼容按字节和按扇区寻址的两类卡。 */
static uint32_t sd_sector_address(uint32_t sector)
{
    return block_addressed ? sector : sector * CART_TF_SD_SECTOR_SIZE;
}

/* 配置一次 512 字节的 SDIO 数据传输。 */
static void sd_prepare_data(uint32_t direction)
{
    SDIO->DTIMER = SD_DATA_TIMEOUT_CLOCKS;
    SDIO->DLEN = CART_TF_SD_SECTOR_SIZE;
    SDIO->DCTRL = SDIO_DCTRL_DBLOCKSIZE_3 | SDIO_DCTRL_DBLOCKSIZE_0 | direction | SDIO_DCTRL_DTEN;
}

/* 诊断数据阶段错误并清理传输状态。 */
static int data_failure(unsigned command, uint32_t flags)
{
    if ((flags & SDIO_STA_DCRCFAIL) != 0U) {
        set_error(command, "CRC");
    } else if ((flags & (SDIO_STA_TXUNDERR | SDIO_STA_RXOVERR)) != 0U) {
        set_error(command, "FIFO");
    } else if ((flags & SDIO_STA_STBITERR) != 0U) {
        set_error(command, "Start");
    } else {
        set_error(command, "Timeout");
    }
    return 0;
}

/* 结束数据路径并处理失败后的恢复。 */
static int sd_finish_data(int success)
{
    SDIO->DCTRL = 0U;
    SDIO->ICR = SD_DATA_FLAGS;
    if (!success) {
        /* A failed transfer may leave the card out of TRAN state. */
        sector_count = 0U;
    }
    return success;
}

/* 执行单扇区读取并在 FIFO 与缓冲区间搬运数据。 */
int cart_tf_sd_read(uint32_t sector, uint8_t *buffer)
{
    unsigned bytes = 0U;
    uint32_t started;
    uint32_t ticks = timeout_cycles(SD_DATA_TIMEOUT_US);

    if (!cart_tf_sd_present() || sector >= sector_count) {
        return 0;
    }
    SDIO->ICR = SD_DATA_FLAGS;
    sd_prepare_data(SDIO_DCTRL_DTDIR);
    if (!sd_r1(17U, sd_sector_address(sector))) {
        return sd_finish_data(0);
    }
    started = DWT->CYCCNT;
    do {
        uint32_t status = SDIO->STA;

        if ((status & SD_DATA_ERRORS) != 0U) {
            return sd_finish_data(data_failure(17U, status));
        }
        if (bytes < CART_TF_SD_SECTOR_SIZE && (status & SDIO_STA_RXDAVL) != 0U) {
            uint32_t word = SDIO->FIFO;
            memcpy(buffer + bytes, &word, sizeof(word));
            bytes += sizeof(word);
        }
        if ((status & SDIO_STA_DBCKEND) != 0U && bytes == CART_TF_SD_SECTOR_SIZE) {
            return sd_finish_data(1);
        }
    } while ((uint32_t)(DWT->CYCCNT - started) < ticks);
    return sd_finish_data(data_failure(17U, 0U));
}

/* 执行单扇区写入并等待卡片就绪。 */
int cart_tf_sd_write(uint32_t sector, const uint8_t *buffer)
{
    unsigned bytes = 0U;
    uint32_t started;
    uint32_t ticks = timeout_cycles(SD_DATA_TIMEOUT_US);

    if (!cart_tf_sd_present() || sector >= sector_count) {
        return 0;
    }
    SDIO->ICR = SD_DATA_FLAGS;
    if (!sd_r1(24U, sd_sector_address(sector))) {
        return sd_finish_data(0);
    }
    sd_prepare_data(0U);
    started = DWT->CYCCNT;
    do {
        uint32_t status = SDIO->STA;

        if ((status & SD_DATA_ERRORS) != 0U) {
            return sd_finish_data(data_failure(24U, status));
        }
        if (bytes < CART_TF_SD_SECTOR_SIZE && (status & SDIO_STA_TXFIFOHE) != 0U) {
            unsigned i;
            for (i = 0U; i < 8U; ++i) {
                uint32_t word;
                memcpy(&word, buffer + bytes, sizeof(word));
                SDIO->FIFO = word;
                bytes += sizeof(word);
            }
        }
        if ((status & SDIO_STA_DBCKEND) != 0U && bytes == CART_TF_SD_SECTOR_SIZE) {
            return sd_finish_data(sd_wait_ready());
        }
    } while ((uint32_t)(DWT->CYCCNT - started) < ticks);
    return sd_finish_data(data_failure(24U, 0U));
}

/* 等待卡片完成尚未结束的写入。 */
int cart_tf_sd_sync(void)
{
    if (sector_count == 0U) {
        return 0;
    }
    if (!sd_wait_ready()) {
        sector_count = 0U;
        return 0;
    }
    return 1;
}

/* 返回初始化时识别到的逻辑扇区数。 */
uint32_t cart_tf_sd_sector_count(void)
{
    return sector_count;
}
