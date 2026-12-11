#include "stm32f10x.h"                  // Device header
#include "string.h"
#include "BC_LED.h"

static volatile char ReceiveString[32];

void BC_BLE_Init()
{
	/* 初始化USART3的GPIO口 */
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
	// GPIO速度2MHz即可，GPIO的速度就是波特率，115200 的波特率只需要2MHz的输出速度
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	
	/* 初始化USART3外设 */
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);
	
	// 初始化USART3，波特率 115200
	USART_InitTypeDef USART_InitStructure;
	USART_InitStructure.USART_BaudRate = 115200;
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Rx;
	USART_InitStructure.USART_Parity = USART_Parity_No;
	USART_InitStructure.USART_StopBits = USART_StopBits_1;
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;
	USART_Init(USART3, &USART_InitStructure);
	
	USART_Cmd(USART3, ENABLE);
	
	/* 初始化DMA用于接收，通道3，先不使能USART3的DMA信号 */
	RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);
	
	DMA_InitTypeDef DMA_InitStructure;
	DMA_InitStructure.DMA_Priority = DMA_Priority_High;
	DMA_InitStructure.DMA_M2M = DMA_M2M_Disable; // 硬件触发
	DMA_InitStructure.DMA_Mode = DMA_Mode_Normal; // 正常模式不循环
	DMA_InitStructure.DMA_BufferSize = 32; // 传输计数器给32，保证传输完
	DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralSRC; // 外设为源
	// 存储器：地址自增，地址先随便给
	DMA_InitStructure.DMA_MemoryBaseAddr = (uint32_t)ReceiveString;
	DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
	DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
	// 外设：地址不自增
	DMA_InitStructure.DMA_PeripheralBaseAddr = (uint32_t)&(USART3->DR);
	DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
	DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
	
	DMA_Init(DMA1_Channel3, &DMA_InitStructure);
	DMA_Cmd(DMA1_Channel3, ENABLE);
	
	/* 使能事件/中断 */
//	USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);
	DMA_ITConfig(DMA1_Channel3, DMA_IT_TC, ENABLE);
	
	NVIC_InitTypeDef NVIC_InitStructure;
	NVIC_InitStructure.NVIC_IRQChannel = DMA1_Channel3_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;
	NVIC_Init(&NVIC_InitStructure);
	
	// 使能USART3对DMA的请求
	USART_DMACmd(USART3, USART_DMAReq_Rx, ENABLE);
}

void DMA1_Channel3_IRQHandler()
{
	if (DMA_GetITStatus(DMA1_IT_TC3) == SET)
	{
		DMA_ClearITPendingBit(DMA1_IT_TC3);
		
		// 接收完毕，先关闭DMA请求
		USART_DMACmd(USART3, USART_DMAReq_Rx, DISABLE);
		
		// 处理收到的字符串
		BC_LED_Toggle();
		
		// 再打开DMA请求
		USART_DMACmd(USART3, USART_DMAReq_Rx, ENABLE);
	}
}
