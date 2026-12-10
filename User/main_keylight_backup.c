#include "stm32f10x.h"

/**
  * @brief  野火指南者 —— K1/K2 按键控制灯与蜂鸣器
  *
  *   硬件连接（依据《野火_指南者原理图》）：
  *     RGB 灯 ：共阳接 3V3，PB5=R、PB0=G、PB1=B，输出低电平点亮
  *     K1     ：PA0，外部 4.7K 下拉，按下读到高电平
  *     K2     ：PC13，外部 4.7K 下拉，按下读到高电平
  *     蜂鸣器 ：PA8 -> 1K -> NPN 三极管基极，集电极接蜂鸣器，高电平导通发声
  *
  *   功能：
  *     K1 按一下 -> 灯亮（七彩循环），再按一下 -> 灯灭
  *     K2 按一下 -> 蜂鸣器响，再按一下 -> 不响
  */

/* ---------------- RGB 灯 ---------------- */
#define RGB_PORT        GPIOB
#define RGB_R_PIN       GPIO_Pin_5
#define RGB_G_PIN       GPIO_Pin_0
#define RGB_B_PIN       GPIO_Pin_1

#define RGB_TIM         TIM3
#define RGB_ARR         999u        /* 1MHz 计数，PWM 频率 1kHz */
#define RGB_PRESCALER   71u         /* 72MHz / (71+1) = 1MHz */

/* ---------------- 按键 ---------------- */
#define KEY1_PORT       GPIOA
#define KEY1_PIN        GPIO_Pin_0
#define KEY2_PORT       GPIOC
#define KEY2_PIN        GPIO_Pin_13

/* ---------------- 蜂鸣器 ---------------- */
#define BEEP_PORT       GPIOA
#define BEEP_PIN        GPIO_Pin_8

#define SCAN_TIME_MS    10u         /* 按键扫描周期 10ms */
#define DEBOUNCE_CNT    2u          /* 连续 2 次读到按下 = 20ms 消抖 */
#define COLOR_TIME_MS   1000u       /* 彩虹换色间隔 */

typedef struct
{
	uint8_t r;
	uint8_t g;
	uint8_t b;
} RGB_Color;

/* 七彩虹颜色：红、橙、黄、绿、青、蓝、紫 */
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

static uint8_t  s_led_on  = 0;          /* 灯是否点亮 */
static uint8_t  s_beep_on = 0;          /* 蜂鸣器是否发声 */
static uint8_t  s_color   = 0;          /* 当前颜色序号 */
static uint16_t s_color_ms = 0;         /* 颜色已持续时间 */

/**
  * @brief  SysTick 查询延时
  */
static void Delay_ms(uint32_t ms)
{
	SysTick->LOAD = SystemCoreClock / 1000 - 1;
	SysTick->VAL  = 0;
	SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;

	while (ms--)
	{
		while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0);
	}

	SysTick->CTRL = 0;
}

/**
  * @brief  RGB 灯初始化：R 用普通推挽，G/B 用 TIM3_CH3/CH4 硬件 PWM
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

	/* CH3(CH3 在 CCMR2 低 8 位)、CH4 设为 PWM1 模式，并使能预装载 */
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
  * @brief  设置 RGB 颜色（0~255，绿蓝走 PWM，红只做开/关）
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
  * @brief  按键初始化：PA0、PC13 都配成下拉输入，按下为高电平
  */
static void KEY_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOC, ENABLE);

	GPIO_InitStructure.GPIO_Pin   = KEY1_PIN;
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IPD;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
	GPIO_Init(KEY1_PORT, &GPIO_InitStructure);

	GPIO_InitStructure.GPIO_Pin   = KEY2_PIN;
	GPIO_Init(KEY2_PORT, &GPIO_InitStructure);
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
  * @brief  按键扫描：每 10ms 调用一次，消抖后按一下切换一次状态
  */
static void KEY_Scan(void)
{
	static uint8_t k1_cnt = 0, k1_lock = 0;
	static uint8_t k2_cnt = 0, k2_lock = 0;

	/* ---- K1：控制灯 ---- */
	if (GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN) == Bit_SET)
	{
		if (k1_cnt < DEBOUNCE_CNT)
		{
			k1_cnt++;
		}

		if ((k1_cnt >= DEBOUNCE_CNT) && (k1_lock == 0))
		{
			k1_lock = 1;                    /* 按住期间只触发一次 */
			s_led_on = !s_led_on;

			if (s_led_on)
			{
				s_color_ms = 0;
				RGB_SetColor(s_rainbow[s_color].r, s_rainbow[s_color].g, s_rainbow[s_color].b);
			}
			else
			{
				RGB_Off();
			}
		}
	}
	else
	{
		k1_cnt  = 0;
		k1_lock = 0;                        /* 松开后允许下一次触发 */
	}

	/* ---- K2：控制蜂鸣器 ---- */
	if (GPIO_ReadInputDataBit(KEY2_PORT, KEY2_PIN) == Bit_SET)
	{
		if (k2_cnt < DEBOUNCE_CNT)
		{
			k2_cnt++;
		}

		if ((k2_cnt >= DEBOUNCE_CNT) && (k2_lock == 0))
		{
			k2_lock    = 1;
			s_beep_on  = !s_beep_on;
			BEEP_Set(s_beep_on);
		}
	}
	else
	{
		k2_cnt  = 0;
		k2_lock = 0;
	}
}

int main(void)
{
	RGB_Init();
	KEY_Init();
	BEEP_Init();

	RGB_Off();          /* 上电灯灭、蜂鸣器不响 */
	BEEP_Set(0);

	while (1)
	{
		KEY_Scan();

		/* 灯亮着的时候才做七彩循环 */
		if (s_led_on)
		{
			s_color_ms += SCAN_TIME_MS;

			if (s_color_ms >= COLOR_TIME_MS)
			{
				s_color_ms = 0;
				s_color    = (uint8_t)((s_color + 1u) % 7u);
				RGB_SetColor(s_rainbow[s_color].r, s_rainbow[s_color].g, s_rainbow[s_color].b);
			}
		}
		else
		{
			s_color_ms = 0;
		}

		Delay_ms(SCAN_TIME_MS);
	}
}

/*********************************************END OF FILE**********************/
