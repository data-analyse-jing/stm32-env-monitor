#ifndef __OLED_H
#define __OLED_H

#include "main.h"

/* 初始化 OLED（上电延时 + 命令序列 + 清屏） */
void OLED_Init(void);
/* 全屏清屏 */
void OLED_Clear(void);
/* 在第 Line 行（1~4）、第 Column 列（1~16）显示一个字符 */
void OLED_ShowChar(uint8_t Line, uint8_t Column, char Char);
/* 从指定行列开始显示字符串 */
void OLED_ShowString(uint8_t Line, uint8_t Column, char *String);
/* 显示无符号十进制数，Length 为位数 */
void OLED_ShowNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);
/* 显示带小数的浮点数（非负）：IntDigits 整数位数，DecDigits 小数位数 */
void OLED_ShowFloat(uint8_t Line, uint8_t Column, float Num,
                    uint8_t IntDigits, uint8_t DecDigits);

#endif
