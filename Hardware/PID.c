#include "stm32f10x.h"                  // Device header
#include "PID.h"
#include "SystemTick.h"
#include "BC_BAT.h"

void PID_Init(PID_TypeDef* PID_Structure, float Kp, float Ki, float Kd)
{
	PID_Structure->Kp = Kp;
	PID_Structure->Ki = Ki;
	PID_Structure->Kd = Kd;
	PID_Structure->Target = 0;
	
	PID_Structure->Err_last = 0;
	PID_Structure->Err_now = 0;
	PID_Structure->Err_int = 0;
	
	// 将上次时间重置为0，有助于判断当前是否为第一次PID调控
	PID_Structure->t_last = 0;
}

// PID调控的代码，输入实际值，输出控制量
float PID_Control(PID_TypeDef* PID_Structure, float Actual, float up_lim, float low_lim)
{
	// 获取当前间隔时间
	uint64_t t_now = SystemTick_GetUs();
	float DeltaT = t_now - PID_Structure->t_last;
	
	// 获取本次误差、上次误差、误差积分
	PID_Structure->Err_last = PID_Structure->Err_now;
	PID_Structure->Err_now = PID_Structure->Target - Actual;
	
	// 计算PID各项及总和
	float PID_Output = 0;
	
	float P = PID_Structure->Kp * PID_Structure->Err_now;
	
	// PID_Structure->t_last == 0 表示当前为第一次PID调控，此时不应该有积分项和微分项，因为它们都依赖于上一次的误差
	if (PID_Structure->t_last == 0) PID_Output = P;
	else
	{
		float D = PID_Structure->Kd * (PID_Structure->Err_now - PID_Structure->Err_last) / DeltaT * 1e6f;
		
		PID_Structure->Err_int += PID_Structure->Err_now * DeltaT * 1e-6f;
		float I = PID_Structure->Ki * PID_Structure->Err_int;
		// 积分限幅，对误差积分限幅
//	if (PID_Structure->Err_int > 15) PID_Structure->Err_int = 15;
//	else if (PID_Structure->Err_int < -15) PID_Structure->Err_int = -15;
		
		PID_Output = P + I + D;
	}
	
	// 输出限幅
	if (PID_Output > up_lim) PID_Output = up_lim;
	else if (PID_Output < low_lim) PID_Output = low_lim;
	
	// 更新“上一次时间”
	PID_Structure->t_last = t_now;
	
	return PID_Output;
}

// 重置PID结构体中的误差值和上次时间值
void PID_Reset(PID_TypeDef* PID_Structure, uint8_t target_reset)
{
	PID_Structure->Err_last = 0;
	PID_Structure->Err_now = 0;
	PID_Structure->Err_int = 0;
	
	// target_reset 为1时表示清除目标值
	if (target_reset)	PID_Structure->Target = 0;

	// 将上次时间重置为0，有助于判断当前是否为第一次PID调控
	PID_Structure->t_last = 0;
}
