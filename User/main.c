#include "stm32f10x.h"

/**
  * @brief  野火指南者：DHT11 采温湿度 + USART1 上传串口助手
  *
  *  硬件连接（依据《野火_指南者原理图》）：
  *     温湿度：DHT11 DATA = PE6（U16 座，10K 上拉）
  *     串口  ：PA9=USART1_TX、PA10=USART1_RX 接 CH340G，115200 / 8N1
  *     RGB 灯：PB5=R、PB0=G、PB1=B，共阳极，低电平点亮
  *     蜂鸣器：PA8 -> 1K -> NPN 三极管，高电平导通发声
  *
  *  上位机串口助手（115200，8 位数据，无校验，1 停止位）每秒收到一行：
  *     Temp: 25.0 C  Humi: 60.0 %RH
  *  传感器未接或读失败时输出：
  *     DHT11 read error, code=N
  *
  *  保留原串口控制命令（发一个字符，板子回显同一个字符）：
  *     '0' 灯灭   '1' 白光常亮   '2' 七色循环   '3' 蜂鸣器响   '4' 蜂鸣器停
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

/* ---------------- DHT11 温湿度 ---------------- */
#define DHT11_PORT      GPIOE
#define DHT11_PIN       GPIO_Pin_6
#define DHT11_READ_MS   1000u       /* 每秒采样并上报一次（DHT11 两次采样间隔 >= 1s） */

/* ---------------- 时间参数 ---------------- */
#define COLOR_MS        500u        /* 七色灯每种颜色停 500ms */
#define USART_BRR_115200 0x271u     /* 72MHz / 115200 = 625 = 0x271 */

/* 内核 DWT 周期计数器（旧版 CMSIS 头文件未定义，直接按地址访问） */
#define DWT_CTRL        (*(volatile uint32_t *)0xE0001000u)
#define DWT_CYCCNT      (*(volatile uint32_t *)0xE0001004u)
#define DEMCR           (*(volatile uint32_t *)0xE000EDFCu)

typedef struct
{
	uint8_t r;
	uint8_t g;
	uint8_t b;
} RGB_Color;

/* 颜色表：红、橙、黄、绿、青、蓝、紫 */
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

/* SysTick 1ms 中断累加的系统毫秒数 */
volatile uint32_t g_tick_ms = 0;

static volatile char    s_cmd      = 0;     /* 串口收到的控制字符 */
static volatile uint8_t s_cmd_flag = 0;     /* 1 = 尚未处理的命令 */

static uint8_t  s_mode       = 0;           /* 0=熄灭 1=白光常亮 2=七色循环 */
static uint8_t  s_color      = 0;           /* 当前颜色序号 */
static uint32_t s_color_tick = 0;           /* 上次换色的毫秒时间 */

/**
  * @brief  SysTick 中断，1ms 一次，只累加毫秒计数
  */
void SysTick_Handler(void)
{
	g_tick_ms++;
}

/* ==================== 微秒延时（DWT 周期计数器） ==================== */

/**
  * @brief  使能 DWT 周期计数器，作为微秒级延时基准
  */
static void Delay_Init(void)
{
	DEMCR |= (1u << 24);        /* TRCENA：开启 DWT */
	DWT_CYCCNT = 0u;
	DWT_CTRL |= 1u;             /* CYCCNTENA：开始计数 */
}

/**
  * @brief  微秒级延时（72MHz 时 1us = 72 个周期）
  */
static void Delay_us(uint32_t us)
{
	uint32_t start = DWT_CYCCNT;
	uint32_t ticks = us * (SystemCoreClock / 1000000u);

	while ((DWT_CYCCNT - start) < ticks)
	{
	}
}

/**
  * @brief  毫秒级延时
  */
static void Delay_ms(uint32_t ms)
{
	while (ms--)
	{
		Delay_us(1000u);
	}
}

/* ==================== DHT11 驱动（PE6） ==================== */

/**
  * @brief  PE6 切为推挽输出，用于主机拉低启动
  */
static void DHT11_IO_Out(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;

	GPIO_InitStructure.GPIO_Pin   = DHT11_PIN;
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(DHT11_PORT, &GPIO_InitStructure);
}

/**
  * @brief  PE6 切为上拉输入，释放总线并读取传感器
  */
static void DHT11_IO_In(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;

	GPIO_InitStructure.GPIO_Pin   = DHT11_PIN;
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(DHT11_PORT, &GPIO_InitStructure);
}

/**
  * @brief  DHT11 初始化：开 GPIOE 时钟，总线空闲为上拉输入
  */
static void DHT11_Init(void)
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOE, ENABLE);

	GPIO_SetBits(DHT11_PORT, DHT11_PIN);
	DHT11_IO_In();

	Delay_ms(1000u);            /* 等传感器上电稳定，约 1s */
}

/**
  * @brief  等引脚变成指定电平，超时返回 1
  * @param  level      : 希望等待“离开”的电平（0 低 / 1 高）
  * @param  timeout_us : 超时时间（微秒）
  */
static uint8_t DHT11_WaitLevel(uint8_t level, uint32_t timeout_us)
{
	uint32_t start = DWT_CYCCNT;
	uint32_t ticks = timeout_us * (SystemCoreClock / 1000000u);

	while (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == level)
	{
		if ((DWT_CYCCNT - start) > ticks)
		{
			return 1u;
		}
	}

	return 0u;
}

/**
  * @brief  读一次 DHT11 的 40 位数据
  * @param  humi_int / humi_dec : 湿度整数、小数
  * @param  temp_int / temp_dec : 温度整数、小数
  * @retval 0 成功；非 0 失败（1 无响应，2/3 响应异常，4/5 数据位超时，6 校验错）
  */
static uint8_t DHT11_Read(uint8_t *humi_int, uint8_t *humi_dec,
                          uint8_t *temp_int, uint8_t *temp_dec)
{
	uint8_t buf[5] = {0};
	uint8_t i;
	uint8_t err = 0;

	/* 1. 主机拉低 20ms 再释放，唤醒 DHT11 */
	DHT11_IO_Out();
	GPIO_ResetBits(DHT11_PORT, DHT11_PIN);
	Delay_ms(20u);
	GPIO_SetBits(DHT11_PORT, DHT11_PIN);
	DHT11_IO_In();

	/* 读位时序约 4ms，期间关中断避免 SysTick/串口中断打乱采样 */
	__disable_irq();

	/* 2. 等传感器响应：先低 80us，再高 80us */
	if (DHT11_WaitLevel(1u, 100u))
	{
		err = 1u;
	}
	if ((err == 0u) && DHT11_WaitLevel(0u, 200u))
	{
		err = 2u;
	}
	if ((err == 0u) && DHT11_WaitLevel(1u, 200u))
	{
		err = 3u;
	}

	/* 3. 连续读 40 位：每 bit 先低 50us，再高 26~28us(0) 或 70us(1) */
	if (err == 0u)
	{
		for (i = 0u; i < 40u; i++)
		{
			buf[i / 8u] <<= 1;

			if (DHT11_WaitLevel(0u, 200u))      /* 等 50us 低电平结束 */
			{
				err = 4u;
				break;
			}

			Delay_us(40u);                      /* 40us 处采样：高为 1，低为 0 */
			if (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == 1u)
			{
				buf[i / 8u] |= 1u;

				if (DHT11_WaitLevel(1u, 150u))  /* 等 70us 高电平结束 */
				{
					err = 5u;
					break;
				}
			}
		}
	}

	__enable_irq();

	if (err != 0u)
	{
		return err;
	}

	/* 4. 校验：前 4 字节之和的低 8 位等于第 5 字节 */
	if ((uint8_t)(buf[0] + buf[1] + buf[2] + buf[3]) != buf[4])
	{
		return 6u;
	}

	*humi_int = buf[0];
	*humi_dec = buf[1];
	*temp_int = buf[2];
	*temp_dec = buf[3];

	return 0u;
}

/* ==================== RGB 灯 ==================== */

/**
  * @brief  RGB 灯初始化：R 走普通 IO，G/B 走 TIM3_CH3/CH4 PWM
  */
static void RGB_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

	/* PB5 红灯，普通推挽，高电平熄灭 */
	GPIO_InitStructure.GPIO_Pin   = RGB_R_PIN;
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(RGB_PORT, &GPIO_InitStructure);
	GPIO_SetBits(RGB_PORT, RGB_R_PIN);

	/* PB0 绿灯、PB1 蓝灯，共阳极，走 TIM3 CH3/CH4 */
	GPIO_InitStructure.GPIO_Pin   = RGB_G_PIN | RGB_B_PIN;
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
	GPIO_Init(RGB_PORT, &GPIO_InitStructure);

	/* 72MHz / 72 = 1MHz，计 1000 个数为 1kHz */
	RGB_TIM->PSC = RGB_PRESCALER;
	RGB_TIM->ARR = RGB_ARR;

	/* CH3、CH4 设为 PWM1 模式，并使能预装载 */
	RGB_TIM->CCMR2 = (6u << 4)  | (1u << 3)
	               | (6u << 12) | (1u << 11);

	/* 使能 CH3、CH4 输出，高电平有效（低电平点亮） */
	RGB_TIM->CCER = TIM_CCER_CC3E | TIM_CCER_CC4E;

	/* 占空比为 0，输出一直高电平 -> 全灭 */
	RGB_TIM->CCR3 = RGB_ARR + 1u;
	RGB_TIM->CCR4 = RGB_ARR + 1u;

	/* 自动重装 + 使能计数 */
	RGB_TIM->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
	RGB_TIM->EGR = TIM_EGR_UG;
}

/**
  * @brief  设置 RGB 颜色（0~255），红灯只做亮/灭，绿蓝用 PWM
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
  * @brief  全灭
  */
static void RGB_Off(void)
{
	GPIO_SetBits(RGB_PORT, RGB_R_PIN);
	RGB_TIM->CCR3 = RGB_ARR + 1u;
	RGB_TIM->CCR4 = RGB_ARR + 1u;
}

/* ==================== 蜂鸣器 ==================== */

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

/* ==================== USART1（115200 8N1） ==================== */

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
  * @brief  串口发一个字符，等发送寄存器空再写入
  */
static void USART1_SendChar(char ch)
{
	while ((USART1->SR & USART_SR_TXE) == 0u)
	{
	}

	USART1->DR = (uint16_t)(uint8_t)ch;
}

/**
  * @brief  串口发字符串
  */
static void USART1_SendString(const char *str)
{
	while (*str != '\0')
	{
		USART1_SendChar(*str++);
	}
}

/**
  * @brief  串口发 0~255 的无符号十进制整数（不补前导 0）
  */
static void USART1_SendUInt(uint8_t val)
{
	if (val >= 100u)
	{
		USART1_SendChar((char)('0' + val / 100u));
	}

	if (val >= 10u)
	{
		USART1_SendChar((char)('0' + (val / 10u) % 10u));
	}

	USART1_SendChar((char)('0' + val % 10u));
}

/**
  * @brief  向串口助手输出一行温湿度
  */
static void DHT11_Report(uint8_t humi_int, uint8_t humi_dec,
                         uint8_t temp_int, uint8_t temp_dec)
{
	USART1_SendString("Temp: ");
	USART1_SendUInt(temp_int);
	USART1_SendChar('.');
	USART1_SendChar((char)('0' + temp_dec % 10u));
	USART1_SendString(" C  Humi: ");
	USART1_SendUInt(humi_int);
	USART1_SendChar('.');
	USART1_SendChar((char)('0' + humi_dec % 10u));
	USART1_SendString(" %RH\r\n");
}

/**
  * @brief  串口接收中断：只存一个字符，忽略回车换行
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
  * @brief  执行上位机控制命令
  */
static void CMD_Apply(char ch)
{
	switch (ch)
	{
		case '0':                       /* 灯灭 */
			s_mode = 0;
			RGB_Off();
			break;

		case '1':                       /* 灯亮（白光常亮） */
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

		default:                        /* 其它字符忽略 */
			break;
	}
}

int main(void)
{
	uint8_t  humi_int = 0u, humi_dec = 0u;
	uint8_t  temp_int = 0u, temp_dec = 0u;
	uint8_t  ret;
	uint32_t dht_tick;

	/* SysTick 1ms 中断，供七色灯计时和串口命令去抖 */
	SysTick_Config(SystemCoreClock / 1000u);

	Delay_Init();

	RGB_Init();
	BEEP_Init();
	USART1_Init();
	DHT11_Init();               /* 内含 1s 上电稳定等待 */

	RGB_Off();
	BEEP_Set(0);

	dht_tick = g_tick_ms;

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

		/* ---- 七色灯，每 500ms 换一色 ---- */
		if (s_mode == 2)
		{
			if ((g_tick_ms - s_color_tick) >= COLOR_MS)
			{
				s_color_tick += COLOR_MS;
				s_color = (uint8_t)((s_color + 1u) % 7u);
				RGB_SetColor(s_rainbow[s_color].r, s_rainbow[s_color].g, s_rainbow[s_color].b);
			}
		}

		/* ---- 每秒读一次 DHT11，通过串口助手显示 ---- */
		if ((g_tick_ms - dht_tick) >= DHT11_READ_MS)
		{
			dht_tick += DHT11_READ_MS;

			ret = DHT11_Read(&humi_int, &humi_dec, &temp_int, &temp_dec);
			if (ret == 0u)
			{
				DHT11_Report(humi_int, humi_dec, temp_int, temp_dec);
			}
			else
			{
				USART1_SendString("DHT11 read error, code=");
				USART1_SendUInt(ret);
				USART1_SendString("\r\n");
			}
		}
	}
}

/*********************************************END OF FILE**********************/
