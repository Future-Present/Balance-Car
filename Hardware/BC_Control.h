#ifndef __BC_MOTOR_H__
#define __BC_MOTOR_H__

void BC_Control_Init(void);
void BC_Control_Wheel_Proc_GetDetail(float* w_l, float* w_r, int16_t* out_l, int16_t* out_r);
void BC_Control_Wheel_Proc(void);
void BC_Control_Wheel_SetLOmega(float speed);
void BC_Control_Wheel_SetROmega(float speed);
void BC_Control_Pitch_SetOmega(float PitchOmega);
void BC_Control_Pitch_Set(float pitch);
void BC_Control_Pitch_Proc(void);
void BC_Control_Velocity_Set(float v);

#endif
