#include "stm32f10x.h"                  // Device header
#include "PID.h"
#include "BC_Encoder.h"
#include "BC_TB6612.h"
#include "BC_BAT.h"
#include "SystemTick.h"
#include "BC_MPU6500.h"
#include <math.h>

// 车辆速度控制的 PID 结构体
PID_TypeDef PID_Velocity;
// 车轮角速度控制的 PID 结构体
PID_TypeDef PID_Wheel_L;
PID_TypeDef PID_Wheel_R;
// 车身俯仰角速度控制的 PID 结构体
PID_TypeDef PID_PitchOmega;
// 车身俯仰角控制的 PID 结构体
PID_TypeDef PID_Pitch;
// 车辆偏航角速度控制的 PID 结构体
PID_TypeDef PID_YawOmega;
// 车身偏航角控制的 PID 结构体
PID_TypeDef PID_Yaw;

// 初始化车轮及其控制，包括 PID、TB6612、Encoder
void BC_Control_Init()
{
	PID_Init(&PID_Wheel_L, 0.5, 7, 0);
	PID_Init(&PID_Wheel_R, 0.5, 7, 0);
	PID_Init(&PID_PitchOmega, 10, 10, 0);
	PID_Init(&PID_Pitch, 4, 0, 0);
	PID_Init(&PID_Velocity, 10, 1, 0);
	PID_Init(&PID_YawOmega, 1, 0, 0);
	PID_Init(&PID_Yaw, 0, 0, 0);
	
	BC_Encoder_Init();
	BC_TB6612_Init();
}

// 车轮角速度的目标设置 rad/s，-25 ~ 25
void BC_Control_Wheel_SetLOmega(float speed)
{
	if (speed > 25) speed = 25;
	else if (speed < -25) speed = -25;
	PID_Wheel_L.Target = speed;
}

void BC_Control_Wheel_SetROmega(float speed)
{
	if (speed > 25) speed = 25;
	else if (speed < -25) speed = -25;
	PID_Wheel_R.Target = speed;
}

// 车轮角速度的PID闭环控制
void BC_Control_Wheel_Proc_GetDetail(float* w_l, float* w_r, int16_t* out_l, int16_t* out_r)
{
	static uint32_t last_time = 0;
	// 获取当前时间
	uint32_t now_time = SystemTick_GetMs();	
	// 判断当前时间是否达到1ms
	if (now_time >= last_time + 1)
	{
		last_time = now_time;
		
		// 如果电机未启动，就不进行PID调控！
		if (BC_TB6612_GetSTBY() == SET)
		{
			*w_l = 0;
			*w_r = 0;
			*out_l = 0;
			*out_r = 0;
			// 电机未启动，需要复位PID结构体内的误差等数据
			PID_Reset(&PID_Wheel_L, 1);
			PID_Reset(&PID_Wheel_R, 1);
			// 停止输出PWM波
			BC_TB6612_SetLPWMDuty(0);
			BC_TB6612_SetRPWMDuty(0);
			return;
		}
		
		// 获取实际值
		*w_l = BC_Encoder_GetLSpeed();
		*w_r = BC_Encoder_GetRSpeed();
		
		// PID 运算，输入实际值（角速度 rad/s），输出控制量（PWM等效的电压值，最高 BC_BAT_GetBat）。输出限幅 ±5.04V，约为 600 占空比
		float v_l = PID_Control(&PID_Wheel_L, *w_l, 5.04, -5.04);
		float v_r = PID_Control(&PID_Wheel_R, *w_r, 5.04, -5.04);
		
		// 将等效电压值转换为占空比
		*out_l = (int16_t)(v_l / BC_BAT_GetBat() * 1000.0f);
		*out_r = (int16_t)(v_r / BC_BAT_GetBat() * 1000.0f);
		
		// 更新电机占空比
		BC_TB6612_SetLPWMDuty(*out_l);
		BC_TB6612_SetRPWMDuty(*out_r);
	}
}

void BC_Control_Wheel_Proc()
{	
	static uint32_t last_time = 0;
	// 获取当前时间
	uint32_t now_time = SystemTick_GetMs();	
	// 判断当前时间是否达到1ms
	if (now_time >= last_time + 1)
	{
		last_time = now_time;
		
		// 如果电机未启动，就不进行PID调控！
		if (BC_TB6612_GetSTBY() == SET)
		{
			// 电机未启动，需要复位PID结构体内的误差等数据
			PID_Reset(&PID_Wheel_L, 1);
			PID_Reset(&PID_Wheel_R, 1);
			// 停止输出PWM波
			BC_TB6612_SetLPWMDuty(0);
			BC_TB6612_SetRPWMDuty(0);
			return;
		}
		
		// 获取实际值
		float w_l = BC_Encoder_GetLSpeed();
		float w_r = BC_Encoder_GetRSpeed();
		
		// PID 运算，输入实际值（角速度 rad/s），输出控制量（PWM等效的电压值，最高 BC_BAT_GetBat）。输出限幅 ±5.04V，约为 600 占空比
		float v_l = PID_Control(&PID_Wheel_L, w_l, 5.04, -5.04);
		float v_r = PID_Control(&PID_Wheel_R, w_r, 5.04, -5.04);
		
		// 将等效电压值转换为占空比
		int16_t out_l = (int16_t)(v_l / BC_BAT_GetBat() * 1000.0f);
		int16_t out_r = (int16_t)(v_r / BC_BAT_GetBat() * 1000.0f);
		
		// 更新电机占空比
		BC_TB6612_SetLPWMDuty(out_l);
		BC_TB6612_SetRPWMDuty(out_r);
	}
}

// 车身俯仰角速度的目标设置 rad/s，-4pi ~ 4pi ，即最大俯仰角速度不超过每秒车身旋转两圈的速度
void BC_Control_Pitch_SetOmega(float PitchOmega)
{
	if (PitchOmega > 12) PitchOmega = 12;
	else if (PitchOmega < -12) PitchOmega = -12;
	PID_PitchOmega.Target = PitchOmega;
}

// 车身俯仰角的目标设置 rad，-20°~20°
void BC_Control_Pitch_Set(float pitch)
{
	if (pitch > 0.34) pitch = 0.34;
	else if (pitch < -0.34) pitch = -0.34;
	PID_Pitch.Target = pitch;
}

// 车辆速度的目标设置 m/s
void BC_Control_Velocity_Set(float v)
{
	if (v > 0.7) v = 0.7;
	else if (v < -0.7) v = -0.7;
	PID_Velocity.Target = v;
}

// 车辆偏航角速度的目标控制 rad/s
void BC_Control_Yaw_SetOmega(float YawOmega)
{
	if (YawOmega > 15) YawOmega = 15;
	else if (YawOmega < -15) YawOmega = -15;
	PID_YawOmega.Target = YawOmega;
}

// 车辆速度、车身俯仰角、车身俯仰角速度的PID闭环控制，每5ms执行一次，因为 MPU6500 采集速度最大为 5ms。三个环写在同一个函数，因为其数据来源都是 MPU6500
void BC_Control_Pitch_Proc()
{
	static uint32_t last_time = 0;
	static uint64_t t0 = 0;
	static float wheel_omega_target = 0;
	// 获取当前时间
	uint32_t now_time = SystemTick_GetMs();	
	if (now_time >= last_time + 5)
	{
		last_time = now_time;
		
		// 如果电机未启动，就不进行PID调控！
		if (BC_TB6612_GetSTBY() == SET)
		{
			// 电机未启动，需要复位PID结构体内的误差等数据
			PID_Reset(&PID_PitchOmega, 1);
			PID_Reset(&PID_Pitch, 1);
			PID_Reset(&PID_Velocity, 0);
			PID_Reset(&PID_YawOmega, 1);
			PID_Reset(&PID_Yaw, 1);
			// 复位其它静态变量
			t0 = SystemTick_GetUs();
			wheel_omega_target = 0;
			// 停止输出PWM波
			BC_TB6612_SetLPWMDuty(0);
			BC_TB6612_SetRPWMDuty(0);
			return;
		}
		
		/* 1. 车辆速度环 */
		// 获取车轮角速度平均值
		float w_l = BC_Encoder_GetLSpeed();
		float w_r = BC_Encoder_GetLSpeed();
		float w = (w_l + w_r) * 0.5f;
		
		// 获取车身俯仰角速度实际值
		float pitch_omega_actual = BC_MPU6500_Structure.gx;
		
		// 加上（减去负值）为产生俯仰角的车轮角速度，再乘以车轮半径就是车辆实际的前进速度
		float v_actual = (w + 2.94f * pitch_omega_actual) * 0.032f;
		
		// PID 运算，输入实际值（车辆前进速度 m/s），输出控制量（车辆前进加速度 m/s^2），输出限幅 ±0.2g
		float accel_target = PID_Control(&PID_Velocity, v_actual, 1.96, -1.96);
		
		// 逆解算，得到目标俯仰角
		float pitch_target = atanf(accel_target * 0.102);
		
		/* 2. 车身俯仰角度环 */
		// 更改车身俯仰角目标值
		BC_Control_Pitch_Set(pitch_target);
		
		// 获取车身俯仰角度实际值
		float pitch_actual = BC_MPU6500_Structure.pitch;
		
		// PID 运算，输入实际值（车身俯仰角度 rad），输出控制量（车身俯仰角速度 rad/s），输出限幅 ±12 rad/s
		float pitch_omega_target = PID_Control(&PID_Pitch, pitch_actual, 12, -12);
		
		/* 3. 车身俯仰角速度环 */
		// 更改车身俯仰角速度目标值
		BC_Control_Pitch_SetOmega(pitch_omega_target);	
		
		// PID 运算，输入实际值（车身俯仰角速度 rad/s），输出控制量（车身俯仰角加速度 rad/s^2），输出限幅 ±120 rad/s^2
		float pitch_omega_accel_target = PID_Control(&PID_PitchOmega, pitch_omega_actual, 120, -120);
		
		// 倒立摆逆解算，由车身俯仰角加速度得到车加速度
		float accel = (9.8f * sinf(pitch_actual) - 0.062f * pitch_omega_accel_target) / cosf(pitch_actual);
		
		// 由车加速度得到目标车轮角速度：对车加速度积分后除以车轮半径 wheel_omega_target += accel_sum * dt / 0.032f;
		uint64_t t1 = SystemTick_GetUs();
		float dt = (t1 - t0) * 1e-6f;
		wheel_omega_target += accel * dt * 31.25f;
		// 防止积分饱和
		if (wheel_omega_target > 25) wheel_omega_target = 25;
		else if (wheel_omega_target < -25) wheel_omega_target = -25;
		t0 = t1;
		
		/* 4. 车轮角速度环 */
		BC_Control_Wheel_SetLOmega(wheel_omega_target);
		BC_Control_Wheel_SetROmega(wheel_omega_target);
	}
}
