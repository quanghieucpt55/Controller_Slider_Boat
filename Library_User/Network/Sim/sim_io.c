#include "stm32f4xx_hal.h"
#include "main.h"

/*
 * Mach moi: PD15 = EN AP64352 (active-HIGH) -> 3V9 cho EC800M.
 * PWRKEY module da noi GND tren PCB. Code SIM cu pulse PWRKEY_Off/On —
 * tren board nay KHONG keo LOW (cat 3V9). Luon giu EN = HIGH.
 */
void PWRKEY_Write(uint8_t v)
{
	(void)v;
	HAL_GPIO_WritePin(PWR_KEY_GPIO_Port, PWR_KEY_Pin, GPIO_PIN_SET);
}
