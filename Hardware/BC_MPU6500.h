#ifndef __BC_MPU6500_H__
#define __BC_MPU6500_H__

typedef struct
{
	// 加速度 m/s^2 和角速度 rad/s 数据
	float ax;
	float ay;
	float az;
	float gx;
	float gy;
	float gz;
	
	int16_t gz_origin;

	// 欧拉角，正向为右手螺旋，单位 rad
	float pitch; // 绕x轴的俯仰角
	float roll; // 绕y轴的翻滚角（朝向为y轴）
	float yaw; // 绕z轴的偏航角
} BC_MPU6500_TypeDef;

extern BC_MPU6500_TypeDef BC_MPU6500_Structure;

void BC_MPU6500_Init(void);
void BC_MPU6500_SendByte(uint8_t ADDR, uint8_t Byte);
uint8_t BC_MPU6500_GetByte(uint8_t ADDR);
void BC_MPU6500_UpdateData(void);
void BC_MPU6500_Euler_Proc(void);
void BC_MPU6500_Calibrate(void);

#endif
