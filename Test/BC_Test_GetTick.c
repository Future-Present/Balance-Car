#include "stm32f10x.h"                  // Device header
#include "BC_LED.h"
#include "BC_BAT.h"
#include "BC_UART.h"
#include "SystemTick.h"

// 测试利用SystemTick获取当前时间的代码
void BC_Test_GetTick()
{
	SystemTick_Init();
	BC_LED_Init();
	
	uint32_t last_time = 0;
	while(1)
	{
		// 获取当前时间
		uint32_t now_time = SystemTick_GetMs();	
		// 判断当前时间是否达到100ms
		if (now_time >= last_time + 100)
		{
			last_time = now_time;
			BC_LED_Toggle();
		}
	}
}
