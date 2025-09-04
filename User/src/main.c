#include "stm32f10x.h"                  // Device header

//BSP Driver
#include "Delay.h"
#include "OLED.h"

int main(void)
{
	OLED_Init();

	OLED_ShowChar(1, 1, 'A');
	OLED_ShowString(1, 3, "Hello World!");
	while (1)
	{
		Delay_ms(500);
		OLED_ShowChar(1, 1, 'B');
		Delay_ms(500);
		OLED_ShowChar(1, 1, ' ');
	}
}
