#include "stm32f10x.h"                  // Device header
#include "BC_LED.h"
#include "SystemTick.h"

static volatile int32_t cnt_l = 0;
static volatile int32_t cnt_r = 0;
// T法测速用的获取计数值变化间的间隔的时间
volatile uint64_t t0_l = 0;
volatile uint64_t t1_l = 0;
volatile uint64_t t0_r = 0;
volatile uint64_t t1_r = 0;
// T法测速用的指示旋转的方向
static volatile int8_t direction_l = 1;
static volatile int8_t direction_r = 1;

// 由于定时器资源有限，使用外部中断来判断编码器旋转方向
void BC_Encoder_Init()
{	
	/* 初始化EXTI的输入端口 PB3 4 14 15 */
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	// PB3 4 接在了JTAG的调试端口上，需要先关闭JTAG调试
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);
	GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);
	// PB3 4 14 15
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_14 | GPIO_Pin_15 | GPIO_Pin_4 | GPIO_Pin_3;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	
	/* 初始化EXTI，下降沿触发， PB14 和 PB3 下降沿时，判断另外 PB15 和 PB4 的电平来计数和判断正反转 */
	EXTI_InitTypeDef EXTI_InitStruct;
	EXTI_InitStruct.EXTI_Line = EXTI_Line14 | EXTI_Line3;
	EXTI_InitStruct.EXTI_LineCmd = ENABLE;
	EXTI_InitStruct.EXTI_Mode = EXTI_Mode_Interrupt;
	EXTI_InitStruct.EXTI_Trigger = EXTI_Trigger_Falling;
	EXTI_Init(&EXTI_InitStruct);
	
	/* 选择中断线的端口 */	
	// L
	GPIO_EXTILineConfig(GPIO_PortSourceGPIOB, GPIO_PinSource14);
	// R
	GPIO_EXTILineConfig(GPIO_PortSourceGPIOB, GPIO_PinSource3);	
	
	/* 初始化NVIC，优先级数字越小优先级越高！ */
	NVIC_InitTypeDef NVIC_InitStructure;
	NVIC_InitStructure.NVIC_IRQChannel = EXTI15_10_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
	NVIC_Init(&NVIC_InitStructure);
	NVIC_InitStructure.NVIC_IRQChannel = EXTI3_IRQn;
	NVIC_Init(&NVIC_InitStructure);	
}

int32_t BC_Encoder_GetLCnt()
{
	return cnt_l;
}

int32_t BC_Encoder_GetRCnt()
{
	return cnt_r;
}

// 获取电机角速度，单位 rad/s
// 30613.0f / 1500.0f 减速比，电机内转 (30613.0f / 1500.0f) 圈，电机外转 1 圈
// 11.0f 这里的T法测速，编码器连接到了电机内转轴，电机内转轴每转1圈，编码器A相产生11个下降沿，将计11个数
// 1 / (11.0f * (30613.0f / 1500.0f)) 计一个数对应电机外转的圈数
// 1 / (11.0f * (30613.0f / 1500.0f)) * (2*3.1415926) 计一个数对应电机外转的弧度。这个弧度除以时间(s)就是计一个数期间的角速度(rad/s)
// 除以 1e-6 即乘 1e6 因为获取的时间间隔是微秒 ，转换成秒
// 27988.044 = 1e6 * 1 / (11.0f * (30613.0f / 1500.0f)) * (2*3.1415926)
float BC_Encoder_GetLSpeed()
{
	static float speed_last = 0;
	float speed;
	
	uint64_t now = SystemTick_GetUs();
	
	// 解决大毛刺问题，避免运算过程中被中断打断导致原本用于运算的值被修改
	__disable_irq();	
	uint64_t t1_l_cpy = t1_l;
	uint64_t t0_l_cpy = t0_l;
  int8_t direction_l_cpy = direction_l;
	__enable_irq();
	
	// 解决速度不归零的问题
	if (now - t1_l_cpy > t1_l_cpy - t0_l_cpy) speed = direction_l_cpy * 27988.044f / (float)(now - t1_l_cpy);
	else speed = direction_l_cpy * 27988.044f / (float)(t1_l_cpy - t0_l_cpy);
	
	// 接近0时直接给0
	if (speed < 0.05 && speed > -0.05) speed = 0;	
	
	// 均值滤波
	speed = (speed + speed_last) * 0.5f;

	speed_last = speed;

	return speed;
}

float BC_Encoder_GetRSpeed()
{	
//	static float speed_last = 0;
	float speed;
	
	uint64_t now = SystemTick_GetUs();
	
	// 解决大毛刺问题，避免运算过程中被中断打断导致原本用于运算的值被修改
	__disable_irq();	
	uint64_t t1_r_cpy = t1_r;
	uint64_t t0_r_cpy = t0_r;
  int8_t direction_r_cpy = direction_r;
	__enable_irq();
	
	// 解决速度不归零的问题
	if (now - t1_r_cpy > t1_r_cpy - t0_r_cpy) speed = direction_r_cpy * 27988.044f / (float)(now - t1_r_cpy);
	else speed = direction_r_cpy * 27988.044f / (float)(t1_r_cpy - t0_r_cpy);
	
	// 接近0时直接给0
	if (speed < 0.05 && speed > -0.05) speed = 0;
	
	// 均值滤波
//	speed = (speed + speed_last) * 0.5f;

//	speed_last = speed;

	return speed;
}

void EXTI15_10_IRQHandler()
{		
	if (EXTI_GetITStatus(EXTI_Line14) == SET)
	{
		EXTI_ClearITPendingBit(EXTI_Line14);	
		
		// 锁存当前AB相的电平
		uint8_t A = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_14);
		uint8_t B = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_15);
		
		// 获取计数值的时间间隔
		t0_l = t1_l;
		t1_l = SystemTick_GetUs();
		
		// 反转（A下降沿B高电平）
		if (A == Bit_RESET && B == Bit_SET) 
		{
			cnt_l--;	
			if (direction_l > 0) direction_l = 0; // 上一次 direction_l 若为正，说明此时换向，要强制角速度为0
			else direction_l = -1;	
		}
		// 正转
		else
		{
			cnt_l++;	
			if (direction_l < 0) direction_l = 0; // 上一次 direction_l 若为负，说明此时换向，要强制角速度为0
			else direction_l = 1;			
		}
	}
}

void EXTI3_IRQHandler()
{	
	if (EXTI_GetITStatus(EXTI_Line3) == SET)
	{
		EXTI_ClearITPendingBit(EXTI_Line3);
		
		// 锁存当前AB相的电平
		uint8_t A = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_3);
		uint8_t B = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_4);
		
		// 获取计数值的时间间隔
		t0_r = t1_r;
		t1_r = SystemTick_GetUs();	
		
		// 反转（A下降沿B低电平）
		if (A == Bit_RESET && B == Bit_RESET)
		{
			cnt_r--;	
			if (direction_r > 0) direction_r = 0; // 上一次 direction_r 若为正，说明此时换向，要强制角速度为0
			else direction_r = -1;	
		}	
		// 正转
		else
		{
			cnt_r++;	
			if (direction_r < 0) direction_r = 0; // 上一次 direction_r 若为负，说明此时换向，要强制角速度为0
			else direction_r = 1;			
		}
	}
}
