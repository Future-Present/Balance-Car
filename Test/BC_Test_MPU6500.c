#include "stm32f10x.h"                  // Device header
#include "BC_LED.h"
#include "SystemTick.h"
#include "BC_MPU6500.h"
#include "BC_UART.h"
#include <stdio.h>

// 测试MPU6500和解算欧拉角的程序
void BC_Test_MPU6500()
{
	SystemTick_Init();
	BC_LED_Init();
	BC_UART_Init();
	
	// 首次访问MPU6500需要先等待100ms
	SystemTick_Delay_ms(100);
	BC_MPU6500_Init();
	
	BC_MPU6500_Calibrate();
	
	BC_LED_Toggle();
	
	while(1)
	{
		BC_MPU6500_Euler_Proc();
				
		static uint32_t last_time = 0;
		// 获取当前时间
		uint32_t now_time = SystemTick_GetMs();	
		if (now_time >= last_time + 4)
		{
			last_time = now_time;
			char str[32] = {'\0'};
			sprintf(str, "%f, %f\n", BC_MPU6500_Structure.yaw, BC_MPU6500_Structure.gz);
			BC_UART_SendString_DMA(str);
		}
	}
}
