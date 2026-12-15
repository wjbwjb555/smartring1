#include "stm32f10x.h"

/**
  * @brief  野火指南者：K1 外部中断播放 SOS 摩尔斯码，K2 外部中断开关七彩灯
  *
  *  硬件连接（依据《野火_指南者原理图》）
  *     RGB 灯：PB5=R、PB0=G、PB1=B，共阳极低电平点亮
  *     K1    ：PA0，1K 串联 + 4.7K 下拉 + 104 滤波，按下为高电平
  *     K2    ：PC13，1K 串联 + 4.7K 下拉 + 104 滤波，按下为高电平
  *     蜂鸣器：PA8 -> 1K -> NPN 三极管，高电平导通
  *
  *  中断配置
  *     SysTick         1ms  中断    -> g_tick_ms 毫秒计数，只用于按键消抖
  *     PA0  -> EXTI0   上升沿触发   -> EXTI0_IRQHandler
  *     PC13 -> EXTI13  上升沿触发   -> EXTI15_10_IRQHandler（13 号线共用 10~15 通道）
  *     TIM2 更新中断   10ms 一次    -> TIM2_IRQHandler，负责 SOS 节拍和七彩灯换色
  *
  *  TIM2 计 7200 * 100 个时钟 = 10ms 进一次中断；中断里推进 SOS 一步，
  *  累计 100 次（100 * 10ms = 1s）换一种颜色。主循环因此不再需要任何延时，
  *  只剩“看按键事件标志”，所有节拍都由硬件定时器中断提供。
  *
  *  SOS 时间：摩尔斯标准单位 100ms
  *     短音 · = 1 单位（100ms）
  *     长音 － = 3 单位（300ms）
  *     同一字母内符号间隔 = 1 单位
  *     字母之间间隔 = 3 单位
  */

/* ---------------- RGB 灯 ---------------- */
#define RGB_PORT        GPIOB
#define RGB_R_PIN       GPIO_Pin_5
#define RGB_G_PIN       GPIO_Pin_0
#define RGB_B_PIN       GPIO_Pin_1

#define RGB_TIM         TIM3
#define RGB_ARR         999u        /* 1MHz 计数，PWM 频率 1kHz */
#define RGB_PRESCALER   71u         /* 72MHz / (71+1) = 1MHz */

/* ---------------- 按键（外部中断输入） ---------------- */
#define KEY1_PORT       GPIOA
#define KEY1_PIN        GPIO_Pin_0
#define KEY1_LINE       EXTI_Line0

#define KEY2_PORT       GPIOC
#define KEY2_PIN        GPIO_Pin_13
#define KEY2_LINE       EXTI_Line13

/* ---------------- 蜂鸣器 ---------------- */
#define BEEP_PORT       GPIOA
#define BEEP_PIN        GPIO_Pin_8

/* ---------------- 时间参数 ---------------- */
#define TICK_MS         10u         /* TIM2 中断周期 10ms */
#define KEY_DEBOUNCE_MS 20u         /* 按键消抖窗口 20ms，窗口内的重复边沿忽略 */
#define COLOR_TICKS     (1000u / TICK_MS)   /* 100 次 * 10ms = 1s 换一色 */

#define SOS_UNIT_MS     100u        /* 摩尔斯码标准单位 */
#define SOS_SHORT_MS    (1u * SOS_UNIT_MS)              /* 短音 · 100ms */
#define SOS_LONG_MS     (3u * SOS_UNIT_MS)              /* 长音 － 300ms */
#define SOS_GAP_MS      (1u * SOS_UNIT_MS)              /* 符号间隔 100ms */
#define SOS_LETTER_MS   (3u * SOS_UNIT_MS)              /* 字母间隔 300ms */

typedef struct
{
	uint8_t r;
	uint8_t g;
	uint8_t b;
} RGB_Color;

/* 七彩循环颜色：红、橙、黄、绿、青、蓝、紫 */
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

/* SOS 播放表：on = 1 响、0 停，ms = 持续时长 */
typedef struct
{
	uint8_t  on;
	uint16_t ms;
} Morse_Step;

/*  S  ···   O  －－－   S  ···   共 17 步 */
static const Morse_Step s_sos[17] =
{
	{1u, SOS_SHORT_MS}, {0u, SOS_GAP_MS}, {1u, SOS_SHORT_MS}, {0u, SOS_GAP_MS},
	{1u, SOS_SHORT_MS}, {0u, SOS_LETTER_MS},                                   /* S 三个点 */
	{1u, SOS_LONG_MS},  {0u, SOS_GAP_MS},  {1u, SOS_LONG_MS},  {0u, SOS_GAP_MS},
	{1u, SOS_LONG_MS},  {0u, SOS_LETTER_MS},                                   /* O 三横 */
	{1u, SOS_SHORT_MS}, {0u, SOS_GAP_MS},  {1u, SOS_SHORT_MS}, {0u, SOS_GAP_MS},
	{1u, SOS_SHORT_MS}                                                         /* S 三个点 */
};

/* ---------------- 全局状态 ---------------- */

/* SysTick 中断每 1ms 加 1，volatile 防止编译器优化掉中断里的修改 */
volatile uint32_t g_tick_ms = 0;

/* 中断与主循环之间的按键事件标志 */
static volatile uint8_t s_key1_flag = 0;
static volatile uint8_t s_key2_flag = 0;

/* 上一次有效按键的时间，用于消抖 */
static volatile uint32_t s_key1_last = 0;
static volatile uint32_t s_key2_last = 0;

static volatile uint8_t  s_led_on      = 0; /* 灯是否点亮 */
static volatile uint8_t  s_color       = 0; /* 当前颜色编号 */
static volatile uint8_t  s_color_dirty = 0; /* 1 = 需要立刻刷新一次当前颜色 */
static volatile uint16_t s_color_cnt   = 0; /* 换色计数，在 TIM2 中断里累加 */
static volatile uint8_t  s_sos_req     = 0; /* 1 = 主循环请求播放 SOS */

static uint8_t  s_sos_playing = 0;          /* 是否正在播放 SOS */
static uint8_t  s_sos_index   = 0;          /* 当前播放到第几步 */
static uint16_t s_sos_left    = 0;          /* 当前步剩余时间 */

/**
  * @brief  SysTick 中断：1ms 一次，只累加毫秒计数，给按键消抖当时间基准
  */
void SysTick_Handler(void)
{
	g_tick_ms++;
}

/**
  * @brief  RGB 灯初始化：R 走普通 IO，G/B 走 TIM3_CH3/CH4 硬件 PWM
  */
static void RGB_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

	/* PB5 红灯，推挽输出，高电平熄灭（共阳极） */
	GPIO_InitStructure.GPIO_Pin   = RGB_R_PIN;
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(RGB_PORT, &GPIO_InitStructure);
	GPIO_SetBits(RGB_PORT, RGB_R_PIN);

	/* PB0 绿灯、PB1 蓝灯，复用推挽，由 TIM3 CH3/CH4 输出 */
	GPIO_InitStructure.GPIO_Pin   = RGB_G_PIN | RGB_B_PIN;
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
	GPIO_Init(RGB_PORT, &GPIO_InitStructure);

	/* 72MHz / 72 = 1MHz，计 1000 个数为 1kHz */
	RGB_TIM->PSC = RGB_PRESCALER;
	RGB_TIM->ARR = RGB_ARR;

	/* CH3、CH4 设为 PWM1 模式，并开启预装载 */
	RGB_TIM->CCMR2 = (6u << 4)  | (1u << 3)
	               | (6u << 12) | (1u << 11);

	/* 使能 CH3、CH4，高电平有效（低电平点亮） */
	RGB_TIM->CCER = TIM_CCER_CC3E | TIM_CCER_CC4E;

	/* 占空比为 0，输出常高 -> 全灭 */
	RGB_TIM->CCR3 = RGB_ARR + 1u;
	RGB_TIM->CCR4 = RGB_ARR + 1u;

	/* 自动重装 + 使能计数 */
	RGB_TIM->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
	RGB_TIM->EGR = TIM_EGR_UG;
}

/**
  * @brief  设置 RGB 颜色（0~255），红灯只有开/关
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

/**
  * @brief  蜂鸣器初始化：PA8 推挽输出，默认低电平（不响）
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
  * @brief  开始一次 SOS 播放，播放中按键不重复触发
  */
static void SOS_Start(void)
{
	if (s_sos_playing)
	{
		return;
	}

	s_sos_playing = 1;
	s_sos_index   = 0;
	s_sos_left    = 0;
}

/**
  * @brief  SOS 播放推进，每 tick_ms（10ms）调用一次，由 TIM2 中断驱动
  */
static void SOS_Tick(uint16_t tick_ms)
{
	if (s_sos_playing == 0)
	{
		return;
	}

	/* 上一步播完，取下一步 */
	if (s_sos_left == 0)
	{
		if (s_sos_index >= 17u)
		{
			BEEP_Set(0);
			s_sos_playing = 0;
			return;
		}

		BEEP_Set(s_sos[s_sos_index].on);
		s_sos_left = s_sos[s_sos_index].ms;
		s_sos_index++;
	}

	/* 倒计时递减 */
	if (s_sos_left > tick_ms)
	{
		s_sos_left -= tick_ms;
	}
	else
	{
		s_sos_left = 0;
	}
}

/**
  * @brief  按键外部中断初始化：PA0->EXTI0，PC13->EXTI13，上升沿触发
  *         原理图上按键按下时经 1K 电阻接到高电平，并有 4.7K 下拉保证松开为低
  */
static void KEY_EXTI_Init(void)
{
	GPIO_InitTypeDef  GPIO_InitStructure;
	EXTI_InitTypeDef  EXTI_InitStructure;
	NVIC_InitTypeDef  NVIC_InitStructure;

	/* 外部中断必须开 AFIO 时钟，EXTI 线要经 AFIO 映射到具体端口 */
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOC | RCC_APB2Periph_AFIO, ENABLE);

	/* 按键引脚配成下拉输入，松开时稳定为低电平 */
	GPIO_InitStructure.GPIO_Pin   = KEY1_PIN;
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IPD;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
	GPIO_Init(KEY1_PORT, &GPIO_InitStructure);

	GPIO_InitStructure.GPIO_Pin   = KEY2_PIN;
	GPIO_Init(KEY2_PORT, &GPIO_InitStructure);

	/* ---- PA0 映射到 EXTI0 ---- */
	GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource0);

	EXTI_InitStructure.EXTI_Line    = KEY1_LINE;
	EXTI_InitStructure.EXTI_Mode    = EXTI_Mode_Interrupt;
	EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising;      /* 按下为高电平，用上升沿 */
	EXTI_InitStructure.EXTI_LineCmd = ENABLE;
	EXTI_Init(&EXTI_InitStructure);

	/* ---- PC13 映射到 EXTI13 ---- */
	GPIO_EXTILineConfig(GPIO_PortSourceGPIOC, GPIO_PinSource13);

	EXTI_InitStructure.EXTI_Line = KEY2_LINE;
	EXTI_Init(&EXTI_InitStructure);

	/* 中断优先级分组：2 位抢占 + 2 位子优先级 */
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

	NVIC_InitStructure.NVIC_IRQChannel                   = EXTI0_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0;
	NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
	NVIC_Init(&NVIC_InitStructure);

	NVIC_InitStructure.NVIC_IRQChannel                   = EXTI15_10_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0;
	NVIC_Init(&NVIC_InitStructure);
}

/**
  * @brief  TIM2 初始化：10ms 一次更新中断，作为 SOS 和换色的节拍
  *         72MHz / 7200 = 10kHz，再计 100 个数 -> 100Hz -> 10ms
  */
static void TIM2_Init(void)
{
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

	TIM2->PSC  = 7199u;
	TIM2->ARR  = 99u;
	TIM2->EGR  = TIM_EGR_UG;        /* 立即把 PSC/ARR 装入，从第一个周期就对 */
	TIM2->SR   = (uint16_t)~TIM_SR_UIF;
	TIM2->DIER = TIM_DIER_UIE;      /* 允许更新中断 */
	TIM2->CR1  = TIM_CR1_CEN;

	{
		NVIC_InitTypeDef NVIC_InitStructure;

		NVIC_InitStructure.NVIC_IRQChannel                   = TIM2_IRQn;
		NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 3;
		NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0;
		NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
		NVIC_Init(&NVIC_InitStructure);
	}
}

/**
  * @brief  EXTI0 中断服务函数：K1（PA0）按下
  *         只清标志 + 置事件，耗时动作交给主循环
  */
void EXTI0_IRQHandler(void)
{
	if (EXTI_GetITStatus(KEY1_LINE) != RESET)
	{
		EXTI_ClearITPendingBit(KEY1_LINE);      /* 必须清标志，否则会反复进中断 */

		/* 20ms 消抖窗口：机械抖动产生的多个上升沿只算一次 */
		if ((g_tick_ms - s_key1_last) >= KEY_DEBOUNCE_MS)
		{
			s_key1_last = g_tick_ms;
			s_key1_flag = 1;
		}
	}
}

/**
  * @brief  EXTI10~15 共用中断服务函数：K2（PC13）按下
  *         13 号线没有独立入口，统一走这个函数，进去后判断具体是哪条线
  */
void EXTI15_10_IRQHandler(void)
{
	if (EXTI_GetITStatus(KEY2_LINE) != RESET)
	{
		EXTI_ClearITPendingBit(KEY2_LINE);

		if ((g_tick_ms - s_key2_last) >= KEY_DEBOUNCE_MS)
		{
			s_key2_last = g_tick_ms;
			s_key2_flag = 1;
		}
	}
}

/**
  * @brief  TIM2 更新中断：10ms 一次
  *         推进 SOS 一个节拍，并每 100 次（1s）换一种颜色
  */
void TIM2_IRQHandler(void)
{
	if (TIM2->SR & TIM_SR_UIF)
	{
		TIM2->SR = (uint16_t)~TIM_SR_UIF;       /* 清更新中断标志 */

		/* ---- 主循环来的 SOS 请求，在这里真正开始播放 ---- */
		if (s_sos_req)
		{
			s_sos_req = 0;
			SOS_Start();
		}

		/* ---- SOS 节拍推进 ---- */
		SOS_Tick(TICK_MS);

		/* ---- 七彩灯：先处理“刚点亮”的立即刷新，再按 1s 换色 ---- */
		if (s_led_on)
		{
			if (s_color_dirty)
			{
				s_color_dirty = 0;
				s_color_cnt   = 0;
				RGB_SetColor(s_rainbow[s_color].r, s_rainbow[s_color].g, s_rainbow[s_color].b);
			}
			else if (++s_color_cnt >= COLOR_TICKS)
			{
				s_color_cnt = 0;
				s_color = (uint8_t)((s_color + 1u) % 7u);
				RGB_SetColor(s_rainbow[s_color].r, s_rainbow[s_color].g, s_rainbow[s_color].b);
			}
		}
		else
		{
			s_color_cnt = 0;
		}
	}
}

int main(void)
{
	/* 先启动 1ms SysTick 时基，后面的中断才能用上 g_tick_ms */
	SysTick_Config(SystemCoreClock / 1000u);

	RGB_Init();
	KEY_EXTI_Init();
	BEEP_Init();
	TIM2_Init();            /* 10ms 节拍中断，最后开，避免初始化期间进中断 */

	RGB_Off();              /* 上电先熄灭、蜂鸣器不响 */
	BEEP_Set(0);

	while (1)
	{
		/* ---- K1 事件：请求播放一次 SOS，节拍由 TIM2 中断推进 ---- */
		if (s_key1_flag)
		{
			s_key1_flag = 0;
			s_sos_req   = 1;
		}

		/* ---- K2 事件：开/关七彩灯 ---- */
		if (s_key2_flag)
		{
			s_key2_flag = 0;
			s_led_on = (uint8_t)!s_led_on;

			if (s_led_on)
			{
				s_color_dirty = 1;      /* 让 TIM2 中断立刻刷出当前颜色 */
			}
			else
			{
				RGB_Off();
			}
		}
	}
}

/*********************************************END OF FILE**********************/
