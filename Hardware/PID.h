#ifndef __PID_H__
#define __PID_H__

typedef struct
{
	float Kp;
	float Ki;
	float Kd;
	float Target; // 目标角速度 rad/s
	
	// 本次误差、上次误差和误差积分。一个电机有自己的误差！若将误差写成PID调控函数的静态变量，多个电机的误差就会互相干扰！
	float Err_last;
	float Err_now;
	float Err_int;
	
	// 调控的间隔时间也是如上，这里存储各自的上次调控时的时间
	uint64_t t_last;
	
} PID_TypeDef;

void PID_Init(PID_TypeDef* PID_Structure, float Kp, float Ki, float Kd);
float PID_Control(PID_TypeDef* PID_Structure, float Actual, float up_lim, float low_lim);
void PID_Reset(PID_TypeDef* PID_Structure, uint8_t target_reset);

#endif
