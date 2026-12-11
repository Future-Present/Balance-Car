#include "stm32f10x.h"                  // Device header
#include "BC_BAT.h"
#include "SystemTick.h"
#include "BC_LED.h"
#include "BC_UART.h"
#include <stdio.h>

void BC_Test_BAT()
{
	SystemTick_Init();
	BC_LED_Init();
	BC_BAT_Init();
	BC_UART_Init();
	
	while(1)
	{
		BC_BAT_Proc();
		float b = BC_BAT_GetBat();
		
		// 转换为串口格式
		char str[16] = {'\0'};
		snprintf(str, 16, "%.3f\n", b);
		// 发送
		BC_UART_SendString_DMA(str);
		
		SystemTick_Delay_ms(100);
	}
}
