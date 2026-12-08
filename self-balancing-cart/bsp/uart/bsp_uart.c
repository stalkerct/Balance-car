/*
 * USB2 对应 USART1 的驱动。
 * 中断接收字节，主循环处理命令。
 * 停轮请求可越过普通接收队列。
 */

/*
 * 立创开发板软硬件资料与相关扩展板软硬件资料官网全部开源
 * 开发板官网：www.lckfb.com
 * 技术支持常驻论坛，任何技术问题欢迎随时交流学习
 * 立创论坛：https://oshwhub.com/forum
 * 关注bilibili账号：【立创开发板】，掌握我们的最新动态！
 * 不靠卖板赚钱，以培养中国工程师为己任
 * 

 Change Logs:
 * Date           Author       Notes
 * 2024-03-07     LCKFB-LP    first version
 */
 
#include "bsp_uart.h" 
#include "stdio.h"

/* 配置 USB2 对应的 USART1、引脚及接收中断。 */
void uart1_init(uint32_t __Baud)
{
	GPIO_InitTypeDef GPIO_InitStructure;	

	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA,ENABLE);	

	GPIO_PinAFConfig(GPIOA,GPIO_PinSource9,GPIO_AF_USART1);//IO口用作串口引脚要配置复用模式
	GPIO_PinAFConfig(GPIOA,GPIO_PinSource10,GPIO_AF_USART1);

	GPIO_StructInit(&GPIO_InitStructure);
	GPIO_InitStructure.GPIO_Pin           = GPIO_Pin_9;//TX引脚
	GPIO_InitStructure.GPIO_Mode          = GPIO_Mode_AF;//IO口用作串口引脚要配置复用模式
	GPIO_InitStructure.GPIO_Speed         = GPIO_Speed_100MHz;
	GPIO_InitStructure.GPIO_OType         = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_PuPd          = GPIO_PuPd_UP;
	GPIO_Init(GPIOA,&GPIO_InitStructure);

	GPIO_StructInit(&GPIO_InitStructure);
	GPIO_InitStructure.GPIO_Pin           = GPIO_Pin_10;//RX引脚
	GPIO_InitStructure.GPIO_Mode          = GPIO_Mode_AF;
	GPIO_InitStructure.GPIO_Speed         = GPIO_Speed_100MHz;
	GPIO_InitStructure.GPIO_OType         = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_PuPd          = GPIO_PuPd_UP;
	GPIO_Init(GPIOA,&GPIO_InitStructure);
  
	USART_InitTypeDef USART_InitStructure;//定义配置串口的结构体变量

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);//开启串口1的时钟

	USART_DeInit(USART1);//大概意思是解除此串口的其他配置

	USART_StructInit(&USART_InitStructure);
	USART_InitStructure.USART_BaudRate              = __Baud;//设置波特率
	USART_InitStructure.USART_WordLength            = USART_WordLength_8b;//字节长度为8bit
	USART_InitStructure.USART_StopBits              = USART_StopBits_1;//1个停止位
	USART_InitStructure.USART_Parity                = USART_Parity_No ;//没有校验位
	USART_InitStructure.USART_Mode                  = USART_Mode_Rx | USART_Mode_Tx;//将串口配置为收发模式
	USART_InitStructure.USART_HardwareFlowControl   = USART_HardwareFlowControl_None; //不提供流控 
	USART_Init(USART1,&USART_InitStructure);//将相关参数初始化给串口1
	
	USART_ClearFlag(USART1,USART_FLAG_RXNE);//初始配置时清除接受置位

	USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);//初始配置接受中断

	USART_Cmd(USART1,ENABLE);//开启串口1
	
	NVIC_InitTypeDef NVIC_InitStructure;//中断控制结构体变量定义

	NVIC_InitStructure.NVIC_IRQChannel                    = USART1_IRQn;//中断通道指定为USART1
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority  = 0;//主优先级为0
	NVIC_InitStructure.NVIC_IRQChannelSubPriority         = 1;//次优先级为1
	NVIC_InitStructure.NVIC_IRQChannelCmd                 = ENABLE;//确定使能
	NVIC_Init(&NVIC_InitStructure);//初始化配置此中断通道
		
}

#if !defined(__MICROLIB)
//不使用微库的话就需要添加下面的函数
#if (__ARMCLIB_VERSION <= 6000000)
//如果编译器是AC5  就定义下面这个结构体
struct __FILE
{
	int handle;
};
#endif

FILE __stdout;

//定义_sys_exit()以避免使用半主机模式
/* 为非微库版本提供 C 运行库所需的退出钩子。 */
void _sys_exit(int x)
{
	x = x;
}
#endif

/* retarget the C library printf function to the USART */
/* 把标准输出字符重定向到 USART1。 */
int fputc(int ch, FILE *f)
{
    USART_SendData(USART1, (uint8_t)ch);
	
	while( RESET == USART_GetFlagStatus(USART1, USART_FLAG_TXE) ){}
	
    return ch;
}



/******** 串口1 中断服务函数 ***********/
/* Single producer (USART interrupt), single application consumer. */
#define RX_BUFFER_SIZE 128U
static volatile uint8_t rx_buffer[RX_BUFFER_SIZE];
static volatile uint8_t rx_read;
static volatile uint8_t rx_write;
static volatile uint8_t rx_error;
static volatile uint8_t rx_stop_pending;

/* 在短临界区优先处理停轮请求，其余字节按参数从队列读取。 */
int uart1_read_with_stop(int accept_input)
{
    int value = -1;
    uint32_t irq_state = __get_PRIMASK();

    __disable_irq();
    if (rx_stop_pending) {
        /* Discard queued input so an earlier jog cannot execute after a stop. */
        rx_read = rx_write;
        rx_error = 0U;
        rx_stop_pending = 0U;
        value = 'X';
    } else if (accept_input && rx_error) {
        rx_read = rx_write;
        rx_error = 0U;
        value = -2;
    } else if (accept_input && rx_read != rx_write) {
        value = rx_buffer[rx_read];
        rx_read = (uint8_t)((rx_read + 1U) % RX_BUFFER_SIZE);
    }
    __set_PRIMASK(irq_state);
    return value;
}

/* 接收字节入队，单独锁存停轮请求并记录接收错误。 */
void USART1_IRQHandler(void)
{
    uint32_t flags = USART1->SR;

    if ((flags & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE)) != 0U) {
        uint8_t value = (uint8_t)USART1->DR;
        uint8_t next = (uint8_t)((rx_write + 1U) % RX_BUFFER_SIZE);

        if ((flags & (USART_SR_ORE | USART_SR_FE | USART_SR_NE)) != 0U) {
            rx_error = 1U;
        } else if ((flags & USART_SR_RXNE) != 0U) {
            if (value == 'X' || value == 'x') {
                rx_stop_pending = 1U;
            }
            if (next == rx_read) {
                rx_error = 1U;
            } else {
                rx_buffer[rx_write] = value;
                rx_write = next;
            }
        }
    }
}
