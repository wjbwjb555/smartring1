#include "stm32f10x.h"

/**
  * @brief  野火指南者：SysTick 计时 + 上位机串口控制灯和蜂鸣器
  *
  *  硬件连接（依据《野火_指南者原理图》）：
  *     RGB 灯：PB5=R、PB0=G、PB1=B，共阳极，低电平点亮
  *             R 用普通推挽 IO，G/B 用 TIM3_CH3/CH4 硬件 PWM，方便配出七色
  *     蜂鸣器：PA8 -> 1K -> NPN 三极管，高电平导通发声
  *     串口  ：PA9=USART1_TX、PA10=USART1_RX 接 CH340G，115200 / 8N1
  *
  *  上位机命令（串口助手发一个字符，板子回显同一个字符）：
  *     '0' 灯灭
  *     '1' 灯亮（白光常亮）
  *     '2' 七色灯循环，每种颜色精准 500ms
  *     '3' 蜂鸣器响
  *     '4' 蜂鸣器停
  *
  *  计时方案：
  *     SysTick 配成 1ms 中断，只做 g_tick_ms++；
  *     七色灯换色用 (g_tick_ms - s_color_tick) >= 500 判断，
  *     计数基准是 1ms 硬件中断，所以每个颜色就是 500ms，不会因为主循环里
  *     其他事情耽误而变慢；换色时 s_color_tick += 500，节拍不累积误差。
  */

/* ---------------- RGB 灯 ---------------- */
#define RGB_PORT        GPIOB
#define RGB_R_PIN       GPIO_Pin_5
#define RGB_G_PIN       GPIO_Pin_0
#define RGB_B_PIN       GPIO_Pin_1

#define RGB_TIM         TIM3
#define RGB_ARR         999u        /* 1MHz 计数，PWM 频率 1kHz */
#define RGB_PRESCALER   71u         /* 72MHz / (71+1) = 1MHz */

/* ---------------- 蜂鸣器 ---------------- */
#define BEEP_PORT       GPIOA
#define BEEP_PIN        GPIO_Pin_8

/* ---------------- 时间参数 ---------------- */
#define COLOR_MS        500u        /* 七色灯每种颜色停留 500ms */
#define USART_BRR_115200 0x271u     /* 72MHz / 115200 = 625 = 0x271 */

typedef struct
{
	uint8_t r;
	uint8_t g;
	uint8_t b;
} RGB_Color;

/* 七色：红、橙、黄、绿、青、蓝、紫 */
static const RGB_Color s_rainbow[7] =
{
	{255u,   0u,   0u},
	{255u,  96u,   0u},
	{255u, 255u,   0u},
	{  0u, 255u,   0u},
	{  0u, 180u, 255u},
	{  0u,   0u, 255u},
	{255u,   0u, 255u},
};

/* ---------------- 全局状态 ---------------- */

/* SysTick 1ms 中断累加的毫秒计数 */
volatile uint32_t g_tick_ms = 0;

static volatile char    s_cmd      = 0;     /* 上位机刚发来的命令字符 */
static volatile uint8_t s_cmd_flag = 0;     /* 1 = 有未处理的命令 */

static uint8_t  s_mode       = 0;           /* 0=灯灭 1=白光常亮 2=七色循环 */
static uint8_t  s_color      = 0;           /* 当前颜色序号 */
static uint32_t s_color_tick = 0;           /* 上次换色的毫秒时刻 */

/**
  * @brief  SysTick 中断，1ms 一次，只累加毫秒计数
  */
void SysTick_Handler(void)
{
	g_tick_ms++;
}

/**
  * @brief  RGB 初始化：R 普通推挽，G/B 走 TIM3_CH3/CH4 PWM
  */
static void RGB_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

	/* PB5 红灯：普通推挽，高电平熄灭 */
	GPIO_InitStructure.GPIO_Pin   = RGB_R_PIN;
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(RGB_PORT, &GPIO_InitStructure);
	GPIO_SetBits(RGB_PORT, RGB_R_PIN);

	/* PB0 绿灯、PB1 蓝灯：复用推挽，接 TIM3 CH3/CH4 */
	GPIO_InitStructure.GPIO_Pin   = RGB_G_PIN | RGB_B_PIN;
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
	GPIO_Init(RGB_PORT, &GPIO_InitStructure);

	/* 72MHz / 72 = 1MHz，计 1000 个数为 1kHz */
	RGB_TIM->PSC = RGB_PRESCALER;
	RGB_TIM->ARR = RGB_ARR;

	/* CH3、CH4 设为 PWM1 模式，并使能预装载 */
	RGB_TIM->CCMR2 = (6u << 4)  | (1u << 3)
	               | (6u << 12) | (1u << 11);

	/* 使能 CH3、CH4 输出，高电平有效（低电平点亮灯） */
	RGB_TIM->CCER = TIM_CCER_CC3E | TIM_CCER_CC4E;

	/* 占空比为 0 就是一直输出高电平 -> 灯全灭 */
	RGB_TIM->CCR3 = RGB_ARR + 1u;
	RGB_TIM->CCR4 = RGB_ARR + 1u;

	/* 自动重装 + 使能计数 */
	RGB_TIM->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
	RGB_TIM->EGR = TIM_EGR_UG;
}

/**
  * @brief  设置 RGB 颜色（0~255，红只做开/关，绿蓝走 PWM）
  */
static void RGB_SetColor(uint8_t r, uint8_t g, uint8_t b)
{
	if (r)
	{
		GPIO_ResetBits(RGB_PORT, RGB_R_PIN);    /* 低电平点亮红灯 */
	}
	else
	{
		GPIO_SetBits(RGB_PORT, RGB_R_PIN);
	}

	RGB_TIM->CCR3 = (RGB_ARR + 1u) - ((uint32_t)g * (RGB_ARR + 1u)) / 255u;
	RGB_TIM->CCR4 = (RGB_ARR + 1u) - ((uint32_t)b * (RGB_ARR + 1u)) / 255u;
}

/**
  * @brief  灯全灭
  */
static void RGB_Off(void)
{
	GPIO_SetBits(RGB_PORT, RGB_R_PIN);
	RGB_TIM->CCR3 = RGB_ARR + 1u;
	RGB_TIM->CCR4 = RGB_ARR + 1u;
}

/**
  * @brief  蜂鸣器初始化，默认不响
  */
static void BEEP_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

	GPIO_InitStructure.GPIO_Pin   = BEEP_PIN;
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(BEEP_PORT, &GPIO_InitStructure);

	GPIO_ResetBits(BEEP_PORT, BEEP_PIN);
}

/**
  * @brief  蜂鸣器开关：高电平 -> 三极管导通 -> 响
  */
static void BEEP_Set(uint8_t on)
{
	if (on)
	{
		GPIO_SetBits(BEEP_PORT, BEEP_PIN);
	}
	else
	{
		GPIO_ResetBits(BEEP_PORT, BEEP_PIN);
	}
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

	/* PA10 = USART1_RX，上拉输入 */
	GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_10;
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IPU;
	GPIO_Init(GPIOA, &GPIO_InitStructure);

	USART1->BRR = USART_BRR_115200;
	USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;

	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

	NVIC_InitStructure.NVIC_IRQChannel                   = USART1_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0;
	NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
	NVIC_Init(&NVIC_InitStructure);
}

/**
  * @brief  串口发一个字符，等发送寄存器空再写
  */
static void USART1_SendChar(char ch)
{
	while ((USART1->SR & USART_SR_TXE) == 0u)
	{
	}

	USART1->DR = (uint16_t)(uint8_t)ch;
}

/**
  * @brief  串口接收中断：只收一个字符，回车换行丢掉
  */
void USART1_IRQHandler(void)
{
	if (USART1->SR & USART_SR_RXNE)
	{
		char ch = (char)(USART1->DR & 0xFFu);   /* 读 DR 自动清 RXNE */

		if (ch != '\r' && ch != '\n')
		{
			s_cmd      = ch;
			s_cmd_flag = 1;
		}
	}
}

/**
  * @brief  执行上位机命令
  */
static void CMD_Apply(char ch)
{
	switch (ch)
	{
		case '0':                       /* 灯灭 */
			s_mode = 0;
			RGB_Off();
			break;

		case '1':                       /* 灯亮：白光常亮 */
			s_mode = 1;
			RGB_SetColor(255u, 255u, 255u);
			break;

		case '2':                       /* 七色循环，每色 500ms */
			s_mode       = 2;
			s_color      = 0;
			s_color_tick = g_tick_ms;
			RGB_SetColor(s_rainbow[0].r, s_rainbow[0].g, s_rainbow[0].b);
			break;

		case '3':                       /* 蜂鸣器响 */
			BEEP_Set(1);
			break;

		case '4':                       /* 蜂鸣器停 */
			BEEP_Set(0);
			break;

		default:                        /* 其他字符不理 */
			break;
	}
}

int main(void)
{
	/* SysTick 1ms 中断，七色灯的 500ms 和串口节拍都用它 */
	SysTick_Config(SystemCoreClock / 1000u);

	RGB_Init();
	BEEP_Init();
	USART1_Init();

	RGB_Off();
	BEEP_Set(0);

	while (1)
	{
		/* ---- 上位机命令 ---- */
		if (s_cmd_flag)
		{
			char ch;

			s_cmd_flag = 0;
			ch = s_cmd;
			USART1_SendChar(ch);        /* 回显，确认命令收到 */
			CMD_Apply(ch);
		}

		/* ---- 七色灯：每 500ms 换一色 ---- */
		if (s_mode == 2)
		{
			if ((g_tick_ms - s_color_tick) >= COLOR_MS)
			{
				s_color_tick += COLOR_MS;       /* 按 500ms 整数倍推进，不累积误差 */
				s_color = (uint8_t)((s_color + 1u) % 7u);
				RGB_SetColor(s_rainbow[s_color].r, s_rainbow[s_color].g, s_rainbow[s_color].b);
			}
		}
	}
}

/*********************************************END OF FILE**********************/
