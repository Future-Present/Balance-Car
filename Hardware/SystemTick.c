#include "stm32f10x.h"                  // Device header

/**
* @brief 初始化SysTick，用于获取当前时间。时钟源选择在CTRL寄存器倒数第三位。SysTick向下计数！
* @brief SysTick->VAL 用于计微秒，毫秒在其中断函数中，每1000微妙产生中断即可让毫秒加1
* @brief 若时钟源为HCLK，则1计数值对应0.0139us，计完一轮的时间为 233.017 ms；
* @brief 若时钟源为HCLK / 8，则1计数值对应0.1111us，计完一轮的时间为 1864.135 ms
* @param 
* @retval 
*/
void SystemTick_Init()
{
	// 为SysTick的中断设置最高优先级，不能用NVIC_Init设置！因为SysTick是内核的中断不是外设的中断
	NVIC_SetPriority(SysTick_IRQn, 0);
	
	SysTick->LOAD = 0x00002328; // 设置定时器重装值为9000，使用时钟源为HCLK / 8，9个计数值就是1us
	SysTick->VAL = 0x00; // 计数值清零
	SysTick->CTRL = 0x00000003; // 设置时钟源为HCLK / 8，开启定时，开启中断
}

// 记录ms值，记到最大值需要1100多小时，这样只需要用SysTick记录微秒即可
static volatile uint32_t System_msTick = 0;

/**
* @brief 获取当前微秒。注意是向下计数！
* @param 
* @retval 当前微秒
*/
uint64_t SystemTick_GetUs()
{
	return System_msTick * 1000 + (9000 - SysTick->VAL) / 9;
}

/**
* @brief 获取当前毫秒
* @param 
* @retval 当前毫秒
*/
uint32_t SystemTick_GetMs()
{
	return System_msTick;
}

/**
* @brief 延时毫秒
* @param 
* @retval 
*/
void SystemTick_Delay_ms(uint16_t ms)
{
	uint32_t now = System_msTick;
	while(System_msTick < now + ms);
}

/**
  * @brief  This function handles SysTick Handler.
  * @param  None
  * @retval None
  */
void SysTick_Handler(void)
{
	System_msTick++;
}
