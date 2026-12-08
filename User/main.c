#include "stm32f10x.h"

/**
  * @brief  蜂鸣器：指南者底板 BEEP 接 PA8
  *         PA8 输出高电平 -> NPN 三极管导通 -> 蜂鸣器响
  */

#define BEEP_PORT   GPIOA
#define BEEP_PIN    GPIO_Pin_8
#define BEEP_CLK    RCC_APB2Periph_GPIOA

#define BEEP_ON()   GPIO_SetBits(BEEP_PORT, BEEP_PIN)
#define BEEP_OFF()  GPIO_ResetBits(BEEP_PORT, BEEP_PIN)

/**
  * @brief  蜂鸣器引脚初始化 PA8 推挽输出
  */
static void BEEP_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;

	RCC_APB2PeriphClockCmd(BEEP_CLK, ENABLE);

	GPIO_InitStructure.GPIO_Pin   = BEEP_PIN;
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(BEEP_PORT, &GPIO_InitStructure);

	BEEP_OFF();
}

/**
  * @brief  毫秒级延时（SysTick 轮询方式，不占用中断）
  * @param  ms：延时长度，单位 ms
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
	uint8_t i;

	BEEP_Init();

	/* 响三声：响 200ms，停 300ms，循环三次 */
	for (i = 0; i < 3; i++)
	{
		BEEP_ON();
		Delay_ms(200);
		BEEP_OFF();
		Delay_ms(300);
	}

	while (1)
	{
	}
}

/*********************************************END OF FILE**********************/