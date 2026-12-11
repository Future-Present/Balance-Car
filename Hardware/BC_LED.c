#include "stm32f10x.h"                  // Device header
#include "SystemTick.h"

void BC_LED_Init()
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);
	
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_13;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOC, &GPIO_InitStructure);
	
	// 默认给高电平，不亮
	GPIO_WriteBit(GPIOC, GPIO_Pin_13, Bit_SET);
}

void BC_LED_Toggle()
{
	if(GPIO_ReadOutputDataBit(GPIOC, GPIO_Pin_13) == Bit_RESET) GPIO_WriteBit(GPIOC, GPIO_Pin_13, Bit_SET);
	else GPIO_WriteBit(GPIOC, GPIO_Pin_13, Bit_RESET);
}

/**
* @brief 主程序中 LED PC13 每500ms闪烁的切片函数
* @param 
* @retval 
*/
void BC_LED_Blink_Proc()
{
	static uint32_t last_time = 0;
	// 获取当前时间
	uint32_t now_time = SystemTick_GetMs();	
	// 判断当前时间是否达到500ms
	if (now_time >= last_time + 500)
	{
		last_time = now_time;
		BC_LED_Toggle();
	}
}
