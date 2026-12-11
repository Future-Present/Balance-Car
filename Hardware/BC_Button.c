#include "stm32f10x.h"                  // Device header
#include "SystemTick.h"

void BC_Button_Init()
{
	// 初始化PA11
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
	
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
}

// 检测到按键单击后的回调函数，要求实现此函数时内部的程序尽量短。
__weak void BC_Button_Click_Callback(){}

// 主程序中按键的切片函数，检测是否单击并松手，松手后调用回调函数
void BC_Button_Proc()
{
	static uint32_t last_time = 0;
	// 获取当前时间
	uint32_t now_time = SystemTick_GetMs();	
	
	// 按键电平状态
	static uint8_t stage = 1;
	
	// 每20ms检测一次按键，这样自带消抖
	if (now_time >= last_time + 20)
	{
		last_time = now_time;
		if (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_11) == Bit_RESET)
		{
			stage = 0;
		}
		if (stage == 0 && GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_11) == Bit_SET)
		{
			stage = 1;
			BC_Button_Click_Callback();
		}
	}
}
