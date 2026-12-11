#ifndef __BC_TB6612_H__
#define __BC_TB6612_H__

void BC_TB6612_Init(void);
void BC_TB6612_STBYCmd(FunctionalState NewState);
FlagStatus BC_TB6612_GetSTBY(void);
void BC_TB6612_SetLPWMDuty(int16_t dutyValue);
void BC_TB6612_SetRPWMDuty(int16_t dutyValue);

#endif
