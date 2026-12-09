#include "led.h"

void Led_On(void)
{
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);  /* 共阳：低电平亮 */
}

void Led_Off(void)
{
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
}

void Led_Toggle(void)
{
  HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
}
