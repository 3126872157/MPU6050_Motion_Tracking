#include "stm32f10x.h"                  // Device header

//BSP Driver
#include "Delay.h"
#include "OLED.h"
#include "MPU6050.h"
#include "Serial.h"
#include "Timer.h"

//project
#include "Attitude_solver.h"

uint8_t ID;								//定义用于存放ID号的变量
int16_t AX, AY, AZ, GX, GY, GZ;			//定义用于存放各个数据的变量

float roll, pitch, yaw;

int main(void)
{
	/*模块初始化*/
	Serial_Init();		//串口初始化
	OLED_Init();		//OLED初始化
	MPU6050_Init();		//MPU6050初始化
	
	/*显示ID号*/
	OLED_ShowString(1, 1, "ID:");		//显示静态字符串
	ID = MPU6050_GetID();				//获取MPU6050的ID号
	OLED_ShowHexNum(1, 4, ID, 2);		//OLED显示ID号

	Timer_Init();
	AttitudeSolverInit();
	
	while (1)
	{
		// MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);		//获取MPU6050的数据
		// OLED_ShowSignedNum(2, 1, AX, 5);					//OLED显示数据
		// OLED_ShowSignedNum(3, 1, AY, 5);
		// OLED_ShowSignedNum(4, 1, AZ, 5);
		// OLED_ShowSignedNum(2, 8, GX, 5);
		// OLED_ShowSignedNum(3, 8, GY, 5);
		// OLED_ShowSignedNum(4, 8, GZ, 5);
		// float accel_x = (float)AX * ACCEL_K;
		// float accel_y = (float)AY * ACCEL_K;
		// float accel_z = (float)AZ * ACCEL_K;

		printf("%f,%f,%f\n", roll, pitch, yaw);
	}
}

void TIM2_IRQHandler(void)
{
	if (TIM_GetITStatus(TIM2, TIM_IT_Update) == SET)
	{
		AttitudeUpdate(&roll, &pitch, &yaw);

		TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
	}
}