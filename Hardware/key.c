#include "key.h"

static uint32_t press_tick = 0;
static uint8_t  key_state  = 0;   /* 0=IDLE  1=CONFIRM  2=RELEASE */

uint8_t Key_Scan(void)
{
  uint8_t pressed = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_RESET);
  uint8_t ret = KEY_NONE;

  switch (key_state)
  {
    case 0:   /* IDLE 空闲 */
      if (pressed) { press_tick = HAL_GetTick(); key_state = 1; }
      break;

    case 1:   /* CONFIRM 确认 */
      if (HAL_GetTick() - press_tick >= 20)
      {
        if (pressed) { ret = KEY_PRESSED; key_state = 2; }
        else         { key_state = 0; }
      }
      break;

    default:  /* RELEASE 松手 */
      if (!pressed) key_state = 0;
      break;
  }
  return ret;
}
