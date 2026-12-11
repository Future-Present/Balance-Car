#include "stm32f10x.h"                  // Device header
#include "SystemTick.h"
#include "BC_MPU6500.h"
#include <math.h>

#define BC_MPU6500_ADDR_W (0xD0)
#define BC_MPU6500_ADDR_R (BC_MPU6500_ADDR_W | 0x01)
// 解算欧拉角的时间间隔
#define BC_MPU6500_Angle_DeltaT 0.005f
// 解算欧拉角的互补滤波系数
#define BC_MPU6500_Angle_Altha 0.98f

BC_MPU6500_TypeDef BC_MPU6500_Structure;

// 指定地址 ADDR 写一个字节
void BC_MPU6500_SendByte(uint8_t ADDR, uint8_t Byte)
{
	// 等待总线空闲
	while(I2C_GetFlagStatus(I2C1, I2C_FLAG_BUSY) == SET);
	// 生成起始条件，并等待STM32变为I2C主模式的事件完成
	I2C_GenerateSTART(I2C1, ENABLE);
	while(I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_MODE_SELECT) == ERROR);
	// 发送从机地址，并等待地址发送完成的事件完成（包含等待应答）
	I2C_Send7bitAddress(I2C1, BC_MPU6500_ADDR_W, I2C_Direction_Transmitter);
	while(I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED) == ERROR);
	// 发送MPU6500寄存器地址，并等待数据寄存器空
	I2C_SendData(I2C1, ADDR);
	while(I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_BYTE_TRANSMITTING) == ERROR);
	// 发送一字节数据，并等待数据和移位寄存器均空
	I2C_SendData(I2C1, Byte);
	while(I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_BYTE_TRANSMITTED) == ERROR);
	// 发送终止条件
	I2C_GenerateSTOP(I2C1, ENABLE);
}

// 指定地址 ADDR 读一个字节，用于调试
uint8_t BC_MPU6500_GetByte(uint8_t ADDR)
{
	// 等待总线空闲
	while(I2C_GetFlagStatus(I2C1, I2C_FLAG_BUSY) == SET);
	// 生成起始条件，并等待STM32变为I2C主模式的事件完成
	I2C_GenerateSTART(I2C1, ENABLE);
	while(I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_MODE_SELECT) == ERROR);
	// 发送从机地址，并等待地址发送完成的事件完成（包含等待应答）
	I2C_Send7bitAddress(I2C1, BC_MPU6500_ADDR_W, I2C_Direction_Transmitter);
	while(I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED) == ERROR);
	// 发送MPU6500寄存器地址，并等待数据和移位寄存器均空
	I2C_SendData(I2C1, ADDR);
	while(I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_BYTE_TRANSMITTED) == ERROR);
	
	// 重新生成起始条件，并等待STM32变为I2C主模式的事件完成
	I2C_GenerateSTART(I2C1, ENABLE);
	while(I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_MODE_SELECT) == ERROR);
	// 发送从机地址，并等待地址发送完成的事件完成（包含等待应答）
	I2C_Send7bitAddress(I2C1, BC_MPU6500_ADDR_R, I2C_Direction_Receiver);
	while(I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED) == ERROR);
	// 等待数据和移位寄存器均空，给非应答，接收一字节数据
	while(I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_BYTE_RECEIVED) == ERROR);
	I2C_AcknowledgeConfig(I2C1, DISABLE);
	uint8_t Byte;
	Byte = I2C_ReceiveData(I2C1);
	
	// 发送终止条件
	I2C_GenerateSTOP(I2C1, ENABLE);
	
	return Byte;
}

// MPU6500初始化
void BC_MPU6500_Init()
{	
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);

	GPIO_PinRemapConfig(GPIO_Remap_I2C1, ENABLE);
	
	/* 初始化I2C1引脚 */
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_OD;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9 | GPIO_Pin_8;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C1, ENABLE);
	
	I2C1->CR1 |= 0x8000; // 由于STM32的bug，可能需要手动复位I2C，清除BUSY信号
	I2C1->CR1 &= ~0x8000; // 清除复位信号
	
	/* 初始化I2C1 */
	I2C_InitTypeDef I2C_InitStructure;
	I2C_StructInit(&I2C_InitStructure);
	I2C_InitStructure.I2C_ClockSpeed = 400000; // 400KHz 快速模式
	I2C_InitStructure.I2C_DutyCycle = I2C_DutyCycle_2; // 快速模式占空比 2:1
	I2C_InitStructure.I2C_Mode = I2C_Mode_I2C;
	I2C_InitStructure.I2C_Ack = I2C_Ack_Enable;
	I2C_Init(I2C1, &I2C_InitStructure);
	
	I2C_Cmd(I2C1, ENABLE);
	
	/* 初始化MPU6500设备 */
	// 设备复位
	BC_MPU6500_SendByte(0x6B, 0x80);
	SystemTick_Delay_ms(10);
	// 解除休眠，使用X轴陀螺仪作时钟
	BC_MPU6500_SendByte(0x6B, 0x01);
	// 不使用待机模式
	BC_MPU6500_SendByte(0x6C, 0x00);
	// 低通滤波器 DLPF_CFG = 0：陀螺仪带宽 250Hz，延迟约 0.97ms。若 DLPF_CFG = 6 ，则只有 5Hz 带宽，延迟约 33.48ms，会给后面 5ms 周期的姿态内环引入过大相位滞后。
	BC_MPU6500_SendByte(0x1A, 0x00);
	// 不对内部采样率分频，主控仍每 5ms 读取一次。
	BC_MPU6500_SendByte(0x19, 0x00);
	// 加速度量程2g
	BC_MPU6500_SendByte(0x1C, 0x00);
	// 角速度量程1000°/s
	BC_MPU6500_SendByte(0x1B, 0x10);
	
	/* 初始化时更新一次数据，因为会有初始俯仰角，而用角速度计解算无法得到初始角 */
	BC_MPU6500_UpdateData();
	BC_MPU6500_Structure.pitch = atan2f(BC_MPU6500_Structure.ay, BC_MPU6500_Structure.az);
}

// 更新加速度和角速度数据
void BC_MPU6500_UpdateData()
{
	uint8_t data[14];
	// 等待总线空闲
	while(I2C_GetFlagStatus(I2C1, I2C_FLAG_BUSY) == SET);
	// 生成起始条件，并等待STM32变为I2C主模式的事件完成
	I2C_GenerateSTART(I2C1, ENABLE);
	while(I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_MODE_SELECT) == ERROR);
	// 发送从机地址，并等待地址发送完成的事件完成（包含等待应答）
	I2C_Send7bitAddress(I2C1, BC_MPU6500_ADDR_W, I2C_Direction_Transmitter);
	while(I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED) == ERROR);
	// 发送MPU6500第一个加速度寄存器地址，并等待数据和移位寄存器均空
	I2C_SendData(I2C1, 0x3B);
	while(I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_BYTE_TRANSMITTED) == ERROR);
	
	// 重新生成起始条件，并等待STM32变为I2C主模式的事件完成
	I2C_GenerateSTART(I2C1, ENABLE);
	while(I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_MODE_SELECT) == ERROR);
	// 先准备给应答
	I2C_AcknowledgeConfig(I2C1, ENABLE);
	// 发送从机地址，并等待地址发送完成的事件完成（包含等待应答）
	I2C_Send7bitAddress(I2C1, BC_MPU6500_ADDR_R, I2C_Direction_Receiver);
	while(I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED) == ERROR);
	// 重复接收13个字节数据
	for (uint8_t i = 0;i < 13;i++)
	{
		// 等待数据和移位寄存器均空
		while(I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_BYTE_RECEIVED) == ERROR);
		data[i] = I2C_ReceiveData(I2C1);
	}
	// 接收最后一字节前准备给非应答
	I2C_AcknowledgeConfig(I2C1, DISABLE);
	// 等待数据和移位寄存器均空
	while(I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_BYTE_RECEIVED) == ERROR);
	data[13] = I2C_ReceiveData(I2C1);	
	
	// 发送终止条件
	I2C_GenerateSTOP(I2C1, ENABLE);
	
	// 换算，32768 ~ 2g = 19.6 m/s^2 ，32768 ~ 1000°/s ~ 17.453 rad/s
	BC_MPU6500_Structure.ax = (int16_t)((data[0] << 8) | data[1]) * 5.98e-4f;
	BC_MPU6500_Structure.ay = (int16_t)((data[2] << 8) | data[3]) * 5.98e-4f;
	BC_MPU6500_Structure.az = (int16_t)((data[4] << 8) | data[5]) * 5.98e-4f;
	BC_MPU6500_Structure.gx = (int16_t)((data[8] << 8) | data[9]) * 5.32e-4f;
	BC_MPU6500_Structure.gy = (int16_t)((data[10] << 8) | data[11]) * 5.32e-4f;
	// 存储量程转换前的gz，用于校准数据
	BC_MPU6500_Structure.gz_origin = (int16_t)((data[12] << 8) | data[13]);
	BC_MPU6500_Structure.gz = BC_MPU6500_Structure.gz_origin * 5.32e-4f;
}

// 解算欧拉角，每5ms执行一次，单位为弧度
void BC_MPU6500_Euler_Proc()
{
	static uint32_t last_time = 0;
	// 获取当前时间
	uint32_t now_time = SystemTick_GetMs();	
	// 判断当前时间是否达到5ms
	if (now_time >= last_time + 5)
	{
		last_time = now_time;
		
		// 更新数据
		BC_MPU6500_UpdateData();
		// 翻滚角对平衡车来说没有用处，不解算
		// 利用角速度计解算
		float pitch_g = BC_MPU6500_Structure.pitch + BC_MPU6500_Structure.gx * BC_MPU6500_Angle_DeltaT;
		BC_MPU6500_Structure.yaw += BC_MPU6500_Structure.gz * BC_MPU6500_Angle_DeltaT;
		// 利用加速度计解算，atan2得到的结果是弧度
		float pitch_a = atan2f(BC_MPU6500_Structure.ay, BC_MPU6500_Structure.az);
		// 互补滤波
		BC_MPU6500_Structure.pitch = BC_MPU6500_Angle_Altha * pitch_g + (1-BC_MPU6500_Angle_Altha) * pitch_a;
	}
}

void BC_MPU6500_Calibrate()
{
	int32_t gz_sum = 0;
	for(uint16_t i = 0;i < 1000;i++)
	{
		// 更新数据
		BC_MPU6500_UpdateData();
		
		gz_sum += BC_MPU6500_Structure.gz_origin;
		
		SystemTick_Delay_ms(10);
	}
	
	// z轴角速度平均值
	int16_t gz_ave = -(gz_sum / 1000);
		
	// 高8位
	BC_MPU6500_SendByte(0x17, (uint8_t)(gz_ave >> 8));
	// 低8位
	BC_MPU6500_SendByte(0x18, (uint8_t)(gz_ave & 0x00FF));
}
