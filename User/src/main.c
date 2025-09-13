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

float roll, pitch, yaw;
volatile uint8_t tick_ms = 0;

extern uint8_t cali_past;
extern float x, y, z;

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
		if (tick_ms >= 20)
		{
			float dt = tick_ms * 0.001f;
			if (Calibrate(dt))
			{
				AttitudeUpdate(&roll, &pitch, &yaw, dt);
				PositionUpdate(roll, pitch, yaw, dt);
			}
			tick_ms = 0;
			printf("%f,%f,%f,%f,%f,%f\n", roll, pitch, yaw, x, y, z);
		}
	}
}

void TIM2_IRQHandler(void)
{
	if (TIM_GetITStatus(TIM2, TIM_IT_Update) == SET)
	{
		//中断 1ms 进一次
		tick_ms ++;
		TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
	}
}