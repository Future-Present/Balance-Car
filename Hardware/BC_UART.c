#include "stm32f10x.h"                  // Device header
#include <string.h>

void BC_UART_Init()
{
	/* 初始化USART2的GPIO口 */
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;
	// GPIO速度2MHz即可，GPIO的速度就是波特率，115200 的波特率只需要2MHz的输出速度
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	/* 初始化USART2外设 */
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);
	
	// 初始化USART2，波特率 115200
	USART_InitTypeDef USART_InitStructure;
	USART_InitStructure.USART_BaudRate = 115200;
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Tx;
	USART_InitStructure.USART_Parity = USART_Parity_No;
	USART_InitStructure.USART_StopBits = USART_StopBits_1;
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;
	USART_Init(USART2, &USART_InitStructure);
	
	USART_Cmd(USART2, ENABLE);
	
	/* 初始化DMA用于发送，通道7，先不使能USART2的DMA信号 */
	RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);
	
	DMA_InitTypeDef DMA_InitStructure;
	DMA_InitStructure.DMA_Priority = DMA_Priority_High;
	DMA_InitStructure.DMA_M2M = DMA_M2M_Disable; // 硬件触发
	DMA_InitStructure.DMA_Mode = DMA_Mode_Normal; // 正常模式不循环
	DMA_InitStructure.DMA_BufferSize = 0; // 传输计数器先给0
	DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralDST; // 外设为目标
	// 存储器：地址自增，地址先随便给
	DMA_InitStructure.DMA_MemoryBaseAddr = 0x30000000;
	DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
	DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
	// 外设：地址不自增
	DMA_InitStructure.DMA_PeripheralBaseAddr = (uint32_t)&(USART2->DR);
	DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
	DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
	
	DMA_Init(DMA1_Channel7, &DMA_InitStructure);
	
	/* 使能事件/中断 */
	USART_ITConfig(USART2, USART_IT_TC, ENABLE);
	
	NVIC_InitTypeDef NVIC_InitStructure;
	NVIC_InitStructure.NVIC_IRQChannel = USART2_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;
	NVIC_Init(&NVIC_InitStructure);
}

void BC_UART_SendString_DMA(char* str)
{
	// 修改DMA参数前要失能DMA通道！
	DMA_Cmd(DMA1_Channel7, DISABLE);
	// 设置传输计数器的值
	DMA_SetCurrDataCounter(DMA1_Channel7, strlen(str));
	// 设置源地址
	DMA1_Channel7->CMAR = (uint32_t)str;
	
	DMA_Cmd(DMA1_Channel7, ENABLE);
	USART_DMACmd(USART2, USART_DMAReq_Tx, ENABLE);
}

void USART2_IRQHandler()
{
	if (USART_GetITStatus(USART2, USART_IT_TC) == SET)
	{
		USART_ClearITPendingBit(USART2, USART_IT_TC);
		// 发送完毕，关闭DMA请求
		USART_DMACmd(USART2, USART_DMAReq_Tx, DISABLE);
	}
}
