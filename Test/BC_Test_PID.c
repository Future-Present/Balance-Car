#include "stm32f10x.h"                  // Device header
#include "SystemTick.h"
#include "BC_LED.h"
#include "BC_BAT.h"
#include "BC_UART.h"
#include "BC_Button.h"
#include "BC_Control.h"
#include "BC_Encoder.h"
#include <stdio.h>

void BC_Test_PID()
{
	SystemTick_Init();
	BC_LED_Init();
	BC_BAT_Init();
	BC_UART_Init();
	BC_Button_Init();
	// BC_Control_Init 中的初始化包含了 TB6612 和 Encoder
	BC_Control_Init();
	
	BC_LED_Toggle();
		
	SystemTick_Delay_ms(1000);
		
	while(1)
	{
		BC_BAT_Proc();
		BC_Button_Proc();
		
		static uint32_t last_time1 = 0;
		static uint32_t last_time2 = 0;
		// 获取当前时间
		uint32_t now_time = SystemTick_GetMs();
		
		// 改变车轮角速度
		static uint16_t speed = 0;		
		if (now_time >= last_time1 + 1000)
		{
			last_time1 = now_time;
			
			speed += 3;
			if (speed >= 18) speed = 0;
			
			BC_Control_Wheel_SetLOmega(speed);
			BC_Control_Wheel_SetROmega(speed);
		}
		
		float w_l, w_r;
		int16_t out_l, out_r;
		BC_Control_Wheel_Proc_GetDetail(&w_l, &w_r, &out_l, &out_r);
		
		// 获取当前时间
		now_time = SystemTick_GetMs();
		// 串口发送数据
		if (now_time >= last_time2 + 4)
		{
			last_time2 = now_time;

			// 转换为串口格式
			char str[48] = {'\0'};
			sprintf(str, "%.3f, %.3f, %d, %d, %d\n", w_l, w_r, speed, out_l, out_r);
			// 发送
			BC_UART_SendString_DMA(str);
		}
	}
}
