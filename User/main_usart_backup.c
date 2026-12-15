#include "stm32f10x.h"

/**
  * @brief  野火指南者：USART1 单字符收发实验
  *
  *  硬件连接（依据《野火_指南者原理图》）：
  *     USART1_TX = PA9  -> CH340G 的 RXD
  *     USART1_RX = PA10 <- CH340G 的 TXD
  *     USB-MINI（J11）插电脑，115200 / 8 数据位 / 无校验 / 1 停止位
  *
  *  功能要求：
  *     1) 接收的数据类型是 char（一个字节），不是字符串数组
  *     2) 输入一个字符，输出一个字符（原样回显）
  *     3) 一次输入多个字符，只输出最后一个字符
  *
  *  实现思路：
  *     接收中断里每来一个字节就覆盖保存到 s_rx_char，所以一串字符只留下最后一个；
  *     主循环等总线安静 20ms（说明这一串输入已经结束），再把这最后一个字符发回去。
  */

#define RX_IDLE_MS        20u       /* 连续 20ms 没有新字符，即认为一段输入结束 */

#define USART_BRR_115200  0x271u    /* 72MHz / 115200 = 625 = 0x271 */

/* ---------------- 全局状态 ---------------- */

/* SysTick 中断每 1ms 加 1，用来判断“这一串输入结束没有” */
volatile uint32_t g_tick_ms = 0;

static volatile char     s_rx_char = 0;     /* 最近收到的那个字符（覆盖式保存） */
static volatile uint8_t  s_rx_flag = 0;     /* 1 = 有字符等着回显 */
static volatile uint32_t s_rx_tick = 0;     /* 收到最后一个字符的时刻 */

/**
  * @brief  SysTick 中断，1ms 一次，只加计数
  */
void SysTick_Handler(void)
{
	g_tick_ms++;
}

/**
  * @brief  USART1 初始化：PA9 发送、PA10 接收，115200 8N1，开接收中断
  */
static void USART1_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

	/* PA9 = USART1_TX，复用推挽输出 */
	GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_9;
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);

	/* PA10 = USART1_RX，上拉输入（CH340G 空闲时输出高电平） */
	GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_10;
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IPU;
	GPIO_Init(GPIOA, &GPIO_InitStructure);

	/* 波特率 115200，直接用寄存器写，不用库函数 */
	USART1->BRR = USART_BRR_115200;

	/* 使能串口 + 发送 + 接收 + 接收非空中断 */
	USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;

	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

	NVIC_InitStructure.NVIC_IRQChannel                   = USART1_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0;
	NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
	NVIC_Init(&NVIC_InitStructure);
}

/**
  * @brief  串口发一个字符，等发送寄存器空再写，保证不丢字节
  */
static void USART1_SendChar(char ch)
{
	while ((USART1->SR & USART_SR_TXE) == 0u)
	{
	}

	USART1->DR = (uint16_t)(uint8_t)ch;
}

/**
  * @brief  串口接收中断：一个字节进来就存一次，后来的覆盖先来的
  */
void USART1_IRQHandler(void)
{
	if (USART1->SR & USART_SR_RXNE)
	{
		char ch = (char)(USART1->DR & 0xFFu);   /* 读 DR 自动清 RXNE 标志 */

		/* 串口助手勾了“发送新行”会多送 \r\n，直接忽略，
		   否则回显的是看不见的换行，看起来像没反应 */
		if (ch != '\r' && ch != '\n')
		{
			s_rx_char = ch;                     /* 多个字符只留最后一个 */
			s_rx_tick = g_tick_ms;
			s_rx_flag = 1;
		}
	}
}

int main(void)
{
	/* 1ms SysTick，用来判断一段输入是否结束 */
	SysTick_Config(SystemCoreClock / 1000u);

	USART1_Init();

	while (1)
	{
		if (s_rx_flag)
		{
			/* 20ms 没有新字符进来，说明这一段输入结束，只回显最后一个 */
			if ((g_tick_ms - s_rx_tick) >= RX_IDLE_MS)
			{
				char ch;

				s_rx_flag = 0;
				ch = s_rx_char;
				USART1_SendChar(ch);
			}
		}
	}
}

/*********************************************END OF FILE**********************/
