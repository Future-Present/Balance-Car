#include "stm32f10x.h"                  // Device header
#include "BC_Button.h"

void BC_TB6612_Init()
{
	/* 初始化STBY引脚 */
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
	
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_1;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	// 默认给低电平，待机模式
	GPIO_ResetBits(GPIOA, GPIO_Pin_1);
	
	/* 初始化 L_IN1 - PA9、L_IN2 - PA10、R_IN1 - PB5、R_IN2 - PB7 */
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9 | GPIO_Pin_10;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5 | GPIO_Pin_7;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	
	/* 初始化 L_PWM - TIM1 CH1 - PA8 生成分辨率为 0.1% 频率 72KHz 的PWM波*/
	// PA8
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);
	// 时基单元
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStruct;
	TIM_TimeBaseInitStruct.TIM_ClockDivision = TIM_CKD_DIV4;
	TIM_TimeBaseInitStruct.TIM_CounterMode = TIM_CounterMode_Up;
	TIM_TimeBaseInitStruct.TIM_Period = 1000 - 1;
	TIM_TimeBaseInitStruct.TIM_Prescaler = 0;
	TIM_TimeBaseInitStruct.TIM_RepetitionCounter = 0; // 高级定时器的重复计数器，不用则给0
	TIM_TimeBaseInit(TIM1, &TIM_TimeBaseInitStruct);
	// 选择为内部时钟
	TIM_InternalClockConfig(TIM1);
	// 初始化通道1
	TIM_OCInitTypeDef TIM_OCInitStruct;
	TIM_OCStructInit(&TIM_OCInitStruct);
	TIM_OCInitStruct.TIM_OCMode = TIM_OCMode_PWM1; 						 // PWM模式1
	TIM_OCInitStruct.TIM_OutputState = TIM_OutputState_Enable; // 输出使能	
	TIM_OC1Init(TIM1, &TIM_OCInitStruct);
	
	/* 初始化 R_PWM - TIM4 CH1 - PB6 生成分辨率为 0.1% 频率 72KHz 的PWM波*/
	// PB6
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);
	// 时基单元，参数同上
	TIM_TimeBaseInit(TIM4, &TIM_TimeBaseInitStruct);
	// 选择为内部时钟
	TIM_InternalClockConfig(TIM4);
	// 初始化通道1，参数同上
	TIM_OC1Init(TIM4, &TIM_OCInitStruct);
	
	TIM_Cmd(TIM1, ENABLE);	
	TIM_Cmd(TIM4, ENABLE);
	
	// 高级定时器的主输出使能
	TIM_CtrlPWMOutputs(TIM1, ENABLE);
}

// TB6612的待机控制，STBY低电平时芯片进入待机。传入参数为ENABLE则待机
void BC_TB6612_STBYCmd(FunctionalState NewState)
{
	GPIO_WriteBit(GPIOA, GPIO_Pin_1, (BitAction)!NewState);
}

// 获取STBY的状态。返回SET表示待机
FlagStatus BC_TB6612_GetSTBY()
{
	return (FlagStatus)!GPIO_ReadOutputDataBit(GPIOA, GPIO_Pin_1);
}

// 重写按键单击的回调函数，实现按键控制STBY引脚的功能
void BC_Button_Click_Callback(void)
{
	BC_TB6612_STBYCmd((FunctionalState)!BC_TB6612_GetSTBY());
}

// 设置左轮的PWM占空比，dutyValue -800 ~ 800，单位为千分号
void BC_TB6612_SetLPWMDuty(int16_t dutyValue)
{
	uint16_t dutyValue_abs;
	if (dutyValue < 0)
	{
		dutyValue_abs = -dutyValue;
		GPIO_SetBits(GPIOA, GPIO_Pin_9);
		GPIO_ResetBits(GPIOA, GPIO_Pin_10);
	}
	else 
	{
		dutyValue_abs = dutyValue;
		GPIO_SetBits(GPIOA, GPIO_Pin_10);
		GPIO_ResetBits(GPIOA, GPIO_Pin_9);
	}
	TIM_SetCompare1(TIM1, dutyValue_abs);
}

// 设置右轮的PWM占空比，dutyValue -999 ~ 999，单位为千分号
void BC_TB6612_SetRPWMDuty(int16_t dutyValue)
{
	uint16_t dutyValue_abs;
	if (dutyValue < 0)
	{
		dutyValue_abs = -dutyValue;
		GPIO_SetBits(GPIOB, GPIO_Pin_7);
		GPIO_ResetBits(GPIOB, GPIO_Pin_5);
	}
	else 
	{
		dutyValue_abs = dutyValue;
		GPIO_SetBits(GPIOB, GPIO_Pin_5);
		GPIO_ResetBits(GPIOB, GPIO_Pin_7);		
	}
	TIM_SetCompare1(TIM4, dutyValue_abs);
}
