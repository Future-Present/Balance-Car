#include "stm32f10x.h"                  // Device header
#include "SystemTick.h"

// 电池电压经电阻分压给到ADC，分压系数为 0.392857
// 总电池电压最大8.4V，最小5.6V
// 8.4V 分压为 3.3V 转换后的数据为 4096，5.6V 分压为 2.2V 转换后的数据为 2731，这个范围就是 Bat 的取值范围
uint16_t Bat = 0;

/**
* @brief 初始化电源监测的ADC通道和电源指示灯
* @param 
* @retval 
*/
void BC_BAT_Init()
{
	/* 配置三个电源指示灯 */
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
	
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_6;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	// 默认给低电平，不亮
	GPIO_ResetBits(GPIOA, GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_6);
	
	/* 配置ADC通道8的输入引脚PB0 */
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AIN;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	
	/* 配置ADC的通道8 */
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1, ENABLE);
	// ADC频率为12MHz
	RCC_ADCCLKConfig(RCC_PCLK2_Div6);
	
	ADC_InitTypeDef ADC_InitStructure;
	// 使用注入通道，而 ADC_InitTypeDef 中大部分是对规则通道的配置。只需修改某些通用配置即可，其余的规则通道的配置给默认值
	ADC_StructInit(&ADC_InitStructure);
	ADC_InitStructure.ADC_ContinuousConvMode = DISABLE; // 连续转换
	ADC_InitStructure.ADC_ScanConvMode = DISABLE; // 非扫描，因为只有1个需要转换的通道
	ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Right;// 右对齐
	ADC_InitStructure.ADC_Mode = ADC_Mode_Independent;
	
	ADC_Init(ADC1, &ADC_InitStructure);
	
	// 使用注入通道，使用TIM2的TRGO更新信号触发
	ADC_ExternalTrigInjectedConvConfig(ADC1, ADC_ExternalTrigInjecConv_T2_TRGO);
	// 配置注入通道的序列
	ADC_InjectedChannelConfig(ADC1, ADC_Channel_8, 1, ADC_SampleTime_7Cycles5);
	// 配置注入通道的序列内的通道数
	ADC_InjectedSequencerLengthConfig(ADC1, 1);
	// 注入通道外部触发的使能
	ADC_ExternalTrigInjectedConvCmd(ADC1, ENABLE);
	
	// 配置ADC中断：注入通道转换完成
	ADC_ITConfig(ADC1, ADC_IT_JEOC, ENABLE);
	
	/* 配置NVIC，1位抢占优先级，3位响应优先级，优先级数字越小优先级越高！ */
	NVIC_InitTypeDef NVIC_InitStructure;
	NVIC_InitStructure.NVIC_IRQChannel = ADC1_2_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 7;
	NVIC_Init(&NVIC_InitStructure);
	
	ADC_Cmd(ADC1, ENABLE);
	
	/* ADC校准 */
	ADC_ResetCalibration(ADC1);
	while(ADC_GetResetCalibrationStatus(ADC1) == SET);
	ADC_StartCalibration(ADC1);
	while(ADC_GetCalibrationStatus(ADC1) == SET);
	
	/* 配置TIM2产生每20ms的更新事件TRGO */
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
	// 选择内部时钟
	TIM_InternalClockConfig(TIM2);
	// 配置时基单元：72000KHz / 7200 / 200 = 50Hz
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStruct;
	TIM_TimeBaseInitStruct.TIM_ClockDivision = TIM_CKD_DIV4;
	TIM_TimeBaseInitStruct.TIM_CounterMode = TIM_CounterMode_Up;
	TIM_TimeBaseInitStruct.TIM_Period = 7200 - 1;
	TIM_TimeBaseInitStruct.TIM_Prescaler = 200 - 1;
	TIM_TimeBaseInit(TIM2, &TIM_TimeBaseInitStruct);
	// 配置主模式为更新时产生TRGO信号
	TIM_SelectOutputTrigger(TIM2, TIM_TRGOSource_Update);
	
	TIM_Cmd(TIM2, ENABLE);
}

/**
* @brief 主程序中展示电源指示灯的任务切片函数
* @param 
* @retval 
*/
void BC_BAT_Proc()
{
	static uint32_t last_time = 0;
	// 获取当前时间
	uint32_t now_time = SystemTick_GetMs();
	
	if (now_time >= last_time + 500)
	{
		last_time = now_time;
		// 分 2731 ~ 4096 为5段：
		if (Bat < 3004) // 电量在 0~20% 间，全闪烁
		{
			if (GPIO_ReadOutputDataBit(GPIOA, GPIO_Pin_4) == Bit_RESET) GPIO_SetBits(GPIOA, GPIO_Pin_4);
			else GPIO_ResetBits(GPIOA, GPIO_Pin_4);
			if (GPIO_ReadOutputDataBit(GPIOA, GPIO_Pin_5) == Bit_RESET) GPIO_SetBits(GPIOA, GPIO_Pin_5);
			else GPIO_ResetBits(GPIOA, GPIO_Pin_5);
			if (GPIO_ReadOutputDataBit(GPIOA, GPIO_Pin_6) == Bit_RESET) GPIO_SetBits(GPIOA, GPIO_Pin_6);
			else GPIO_ResetBits(GPIOA, GPIO_Pin_6);
		}
		else if (Bat < 3277) GPIO_ResetBits(GPIOA, GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_6); // 电量在 20%~40% 间，全不亮
		else if (Bat < 3550) {GPIO_ResetBits(GPIOA, GPIO_Pin_4 | GPIO_Pin_5);GPIO_SetBits(GPIOA, GPIO_Pin_6);} // 电量在 40%~60% 间，亮一个
		else if (Bat < 3823) {GPIO_ResetBits(GPIOA, GPIO_Pin_4);GPIO_SetBits(GPIOA, GPIO_Pin_5 | GPIO_Pin_6);} // 电量在 60%~80% 间，亮两个
		else GPIO_SetBits(GPIOA, GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_6); // 电量在 80%~100% 间，全亮
	}	
}

// 获取电池电压，单位V。电压 = Bat * 8.4 / 4096 = Bat * 0.0020507812
float BC_BAT_GetBat()
{
	return Bat * 2.0508e-3f;
}

void ADC1_2_IRQHandler()
{
	if (ADC_GetITStatus(ADC1, ADC_IT_JEOC) == SET)
	{
		ADC_ClearITPendingBit(ADC1, ADC_IT_JEOC);			
		Bat = ADC_GetInjectedConversionValue(ADC1, ADC_InjectedChannel_1);
	}
}
