#ifndef __SYSTEM_TICK_H__
#define __SYSTEM_TICK_H__

void SystemTick_Init(void);
uint64_t SystemTick_GetUs(void);
uint16_t SystemTick_GetMs(void);
void SystemTick_Delay_ms(uint16_t ms);

#endif
