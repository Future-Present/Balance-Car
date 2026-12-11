#include "stm32f10x.h"                  // Device header
#include "SystemTick.h"
#include "BC_LED.h"
#include "BC_BAT.h"
#include "BC_UART.h"
#include "BC_Button.h"
#include "BC_Control.h"
#include "BC_Encoder.h"
#include "BC_MPU6500.h"
#include "BC_Test_Encoder.h"
#include "BC_Test_GetTick.h"
#include "BC_Test_MPU6500.h"
#include "BC_Test_BAT.h"
#include "BC_Test_PID.h"
#include "BC_Test_BLE.h"
#include <stdio.h>

int main(void)
{
	// 配置NVIC分组，1位抢占优先级，3位响应优先级
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_1);
	
//	BC_Test_BLE();
//	BC_Test_MPU6500();
//	BC_Test_Encoder_T();
	
	SystemTick_Init();
	BC_LED_Init();
	BC_BAT_Init();
	BC_UART_Init();
	BC_Button_Init();
	
	// 首次访问MPU6500需要先等待100ms
	SystemTick_Delay_ms(100);
	BC_MPU6500_Init();
	
	// BC_Control_Init 中的初始化包含了 TB6612 和 Encoder
	BC_Control_Init();
	
	BC_Control_Velocity_Set(0);	
	
	SystemTick_Delay_ms(1000);
	
	// gz 校准
	BC_MPU6500_Calibrate();
	
	// 蓝灯亮起表示初始化完成
	BC_LED_Toggle();
	
	while(1)
	{		
		BC_BAT_Proc();
		BC_Button_Proc();
		BC_MPU6500_Euler_Proc();
		BC_Control_Pitch_Proc();
		BC_Control_Wheel_Proc();
	}
}
