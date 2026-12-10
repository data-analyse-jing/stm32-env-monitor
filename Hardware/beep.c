#include "beep.h"

/* 有源蜂鸣器：低电平触发（0 响 / 1 停），PB12 */
void Beep_On(void)
{
  HAL_GPIO_WritePin(BEEP_GPIO_Port, BEEP_Pin, GPIO_PIN_RESET);
}

void Beep_Off(void)
{
  HAL_GPIO_WritePin(BEEP_GPIO_Port, BEEP_Pin, GPIO_PIN_SET);
}
