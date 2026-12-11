#include "stm32f10x.h"                  // Device header
#include "BC_LED.h"
#include "BC_UART.h"
#include "SystemTick.h"
#include "BC_Encoder.h"
#include "BC_TB6612.h"
#include "BC_Button.h"
#include <stdio.h>

// 测试编码器能否正常计数自增自减
void BC_Test_Encoder()
{
	SystemTick_Init();	
	BC_LED_Init();
	BC_UART_Init();
	BC_Encoder_Init();
	
	BC_LED_Toggle();	
	
	uint32_t last_time = 0;
	
	while(1)
	{		
		// 获取当前时间
		uint32_t now_time = SystemTick_GetMs();	
		// 判断当前时间是否达到100ms
		if (now_time >= last_time + 100)
		{
			last_time = now_time;

			// 获取计数值
			int32_t cnt_l = BC_Encoder_GetLCnt();
			int32_t cnt_r = BC_Encoder_GetRCnt();
			// 转换为串口格式
			char str[16] = {'\0'};
			sprintf(str, "%d, %d\n", cnt_l, cnt_r);
			// 发送
			BC_UART_SendString_DMA(str);
		}	
	}
}

// 测试编码器的M法测速，实际使用T法测速
void BC_Test_Encoder_M()
{
	SystemTick_Init();	
	BC_LED_Init();
	BC_UART_Init();
	BC_Encoder_Init();
	
	BC_LED_Toggle();	
	
	int32_t last_cnt_l = 0;
	int32_t last_cnt_r = 0;
	
	while(1)
	{		
		// 延时值若为1ms，串口绘图软件的分辨率达不到
		SystemTick_Delay_ms(2);
		// 获取计数值
		int32_t cnt_l = BC_Encoder_GetLCnt();
		int32_t cnt_r = BC_Encoder_GetRCnt();
		
		// 角速度 = 计数差值 / 时间间隔 / （2 * 磁环对极数 * 减速比 / 360）
		float w_l = (cnt_l - last_cnt_l) * 1000 / (22 * 20.4 / 360.0);
		float w_r = (cnt_r - last_cnt_r) * 1000 / (22 * 20.4 / 360.0);
		
		last_cnt_l = cnt_l;
		last_cnt_r = cnt_r;
		
		// 转换为串口格式
		char str[32] = {'\0'};
		sprintf(str, "%f, %f\r\n", w_l, w_r);
		// 发送
		BC_UART_SendString_DMA(str);		
	}
}

// 测试编码器的T法测速
void BC_Test_Encoder_T()
{
	SystemTick_Init();
	BC_Button_Init();	
	BC_LED_Init();
	BC_UART_Init();
	BC_Encoder_Init();
	BC_TB6612_Init();	
	
	BC_LED_Toggle();
	
//	volatile uint32_t i = 50000;
//	while(i > 0) i--;
	
	BC_TB6612_SetLPWMDuty(800);
	
	while(1)
	{		
		BC_Button_Proc();
		
		static uint32_t last_time = 0;
		// 获取当前时间
		uint32_t now_time = SystemTick_GetMs();	
		if (now_time >= last_time + 5)
		{
			last_time = now_time;
			
			// 获取速度值
			float w_l = BC_Encoder_GetLSpeed();
			float w_r = BC_Encoder_GetRSpeed();
			
			extern uint64_t t0_l;
			extern uint64_t t1_l;
			
			// 转换为串口格式
			char str[32] = {'\0'};
//			sprintf(str, "%f, %d\n", w_l, (uint32_t)(t1_l - t0_l));
			sprintf(str, "%f, %f\n", w_l, w_r);
			// 发送
			BC_UART_SendString_DMA(str);
		}
	}
}
