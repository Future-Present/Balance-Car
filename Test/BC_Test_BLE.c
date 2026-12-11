#include "stm32f10x.h"                  // Device header
#include "BC_BLE.h"
#include "BC_LED.h"

void BC_Test_BLE()
{
	BC_LED_Init();
	BC_BLE_Init();
	
	BC_LED_Toggle();
	
	while(1){}
}
