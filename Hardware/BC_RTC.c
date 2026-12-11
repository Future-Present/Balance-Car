#include "stm32f10x.h"                  // Device header

void BC_RTC_Init()
{
	// 开启备份与电源管理的时钟，使能备份区域
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_PWR | RCC_APB1Periph_BKP, ENABLE);
	PWR_BackupAccessCmd(ENABLE);
	
	// 开启LSE和RTC的时钟
	RCC_LSEConfig(RCC_LSE_ON);
	while(RCC_GetFlagStatus(RCC_FLAG_LSERDY) == RESET);
	RCC_RTCCLKConfig(RCC_RTCCLKSource_LSE);
	RCC_RTCCLKCmd(ENABLE);
	
	// 等待时钟同步
	RTC_WaitForSynchro();
	
	// 设置预分频值，使得预分频后的时钟为1Hz
	RTC_SetPrescaler(32767);
	// 等待写入完成
	RTC_WaitForLastTask();
	// 设置初始时间。因为这个RTC用于获取整个程序运行时的相对时间，为了减小存储值，初始时间设为0
	RTC_SetCounter(0);	
	// 等待写入完成
	RTC_WaitForLastTask();
}

/**
* @brief 获取当前（相对程序开始的）毫秒时间，程序只能连续上电运行18.2个小时，除非sec改为u32类型
* @param 
* @retval 当前（相对程序开始的）毫秒时间
*/
uint32_t BC_RTC_GetTick_ms()
{
	uint16_t sec = RTC_GetCounter();
	uint16_t ms = (32767 - RTC_GetDivider()) * 1000 / 32768;
	return sec * 1000 + ms;
}

/**
* @brief 获取当前（相对程序开始的）秒时间，程序只能连续上电运行18.2个小时，除非返回值改为u32类型
* @param 
* @retval 当前（相对程序开始的）秒时间
*/
uint16_t BC_RTC_GetTick_s()
{
	return RTC_GetCounter();
}
