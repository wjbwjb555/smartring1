#include "stm32f10x.h"

/**
  * @brief  野火指南者 RGB 七色彩虹灯
  *         共阳 RGB：3V3 接公共阳极，阴极经限流电阻接 MCU，低电平点亮
  *         PB5 -> R -> 普通推挽输出（不走 TIM3_CH2，避开重映射问题）
  *         PB0 -> G -> TIM3_CH3
  *         PB1 -> B -> TIM3_CH4
  */

#define RGB_PORT        GPIOB
#define RGB_R_PIN       GPIO_Pin_5
#define RGB_G_PIN       GPIO_Pin_0
#define RGB_B_PIN       GPIO_Pin_1

#define RGB_TIM         TIM3
#define RGB_ARR         999u        /* 1MHz 计数，PWM 频率 1kHz */
#define RGB_PRESCALER   71u         /* 72MHz / (71+1) = 1MHz */
#define RGB_STEP_MS     1000u       /* 每种颜色停留时间 */

typedef struct
{
	uint8_t r;
	uint8_t g;
	uint8_t b;
} RGB_Color;

/* 彩虹七色：红、橙、黄、绿、青、蓝、紫 */
static const RGB_Color s_rainbow[7] =
{
	{255u,   0u,   0u},   /* 红 */
	{255u,  96u,   0u},   /* 橙 */
	{255u, 255u,   0u},   /* 黄 */
	{  0u, 255u,   0u},   /* 绿 */
	{  0u, 180u, 255u},   /* 青 */
	{  0u,   0u, 255u},   /* 蓝 */
	{255u,   0u, 255u},   /* 紫 */
};

/**
  * @brief  RGB 灯初始化
  * @note   红灯用普通 GPIO，绿/蓝用 TIM3 硬件 PWM
  */
static void RGB_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;

	/* 打开 GPIOB 与 TIM3 时钟 */
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

	/* 红灯 PB5：普通推挽输出，低电平点亮 */
	GPIO_InitStructure.GPIO_Pin   = RGB_R_PIN;
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(RGB_PORT, &GPIO_InitStructure);
	GPIO_SetBits(RGB_PORT, RGB_R_PIN);          /* 先熄灭 */

	/* 绿灯 PB0、蓝灯 PB1：复用推挽，接 TIM3 CH3/CH4 */
	GPIO_InitStructure.GPIO_Pin   = RGB_G_PIN | RGB_B_PIN;
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
	GPIO_Init(RGB_PORT, &GPIO_InitStructure);

	/* 时基：72MHz / 72 = 1MHz，计满 1000 个数为 1kHz */
	RGB_TIM->PSC = RGB_PRESCALER;
	RGB_TIM->ARR = RGB_ARR;

	/* CH3、CH4 配置为 PWM1 模式并使能预装载 */
	RGB_TIM->CCMR1 = (6u << 4)  | (1u << 3);    /* OC3M = PWM1, OC3PE */
	RGB_TIM->CCMR2 = (6u << 12) | (1u << 11);   /* OC4M = PWM1, OC4PE */

	/* 使能 CH3/CH4 输出，高电平有效 */
	RGB_TIM->CCER = TIM_CCER_CC3E | TIM_CCER_CC4E;

	/* 初始占空比为 0，灯全灭 */
	RGB_TIM->CCR3 = RGB_ARR + 1u;
	RGB_TIM->CCR4 = RGB_ARR + 1u;

	/* 自动重装载预装载，启动计数器 */
	RGB_TIM->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
	RGB_TIM->EGR = TIM_EGR_UG;                  /* 产生更新事件，装载参数 */
}

/**
  * @brief  设置 RGB 颜色（0~255）
  * @note   红灯只有开/关；绿、蓝用 PWM 调亮度
  */
static void RGB_SetColor(uint8_t r, uint8_t g, uint8_t b)
{
	if (r)
	{
		GPIO_ResetBits(RGB_PORT, RGB_R_PIN);    /* 红亮 */
	}
	else
	{
		GPIO_SetBits(RGB_PORT, RGB_R_PIN);      /* 红灭 */
	}

	RGB_TIM->CCR3 = (RGB_ARR + 1u) - ((uint32_t)g * (RGB_ARR + 1u)) / 255u;
	RGB_TIM->CCR4 = (RGB_ARR + 1u) - ((uint32_t)b * (RGB_ARR + 1u)) / 255u;
}

/**
  * @brief  SysTick 查询延时
  * @param  ms 延时长度，单位 ms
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

int main(void)
{
	uint8_t index = 0;

	RGB_Init();

	/* 红、橙、黄、绿、青、蓝、紫依次点亮 */
	while (1)
	{
		RGB_SetColor(s_rainbow[index].r,
		             s_rainbow[index].g,
		             s_rainbow[index].b);

		Delay_ms(RGB_STEP_MS);

		index++;
		if (index >= 7u)
		{
			index = 0;
		}
	}
}

/*********************************************END OF FILE**********************/
