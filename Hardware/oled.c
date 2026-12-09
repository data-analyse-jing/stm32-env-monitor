#include "main.h"
#include "oled.h"
#include "oled_font.h"

/* main.c 中定义的硬件 I2C1 句柄 */
extern I2C_HandleTypeDef hi2c1;

/* OLED 写地址：7 位地址 0x3C 左移一位补读写位 0（写）= 0x78 */
#define OLED_ADDR  0x78

/* 写命令：控制字节 0x00 表示后面跟的是命令 */
static void OLED_WriteCommand(uint8_t Command)
{
    uint8_t buf[2] = {0x00, Command};
    HAL_I2C_Master_Transmit(&hi2c1, OLED_ADDR, buf, 2, 100);
}

/* 写数据：控制字节 0x40 表示后面跟的是显存点阵数据 */
static void OLED_WriteData(uint8_t Data)
{
    uint8_t buf[2] = {0x40, Data};
    HAL_I2C_Master_Transmit(&hi2c1, OLED_ADDR, buf, 2, 100);
}

/* 设置光标位置：Y 为页地址 0~7，X 为列地址 0~127 */
static void OLED_SetCursor(uint8_t Y, uint8_t X)
{
    OLED_WriteCommand(0xB0 | Y);                        // 设置页地址
    OLED_WriteCommand(0x10 | ((X & 0xF0) >> 4));        // 列地址高 4 位
    OLED_WriteCommand(0x00 | (X & 0x0F));             // 列地址低 4 位
}

/* 全屏清屏：8 页 × 128 列全部写 0 */
void OLED_Clear(void)
{
    uint8_t i, j;
    for (j = 0; j < 8; j++)
    {
        OLED_SetCursor(j, 0);
        for (i = 0; i < 128; i++)
        {
            OLED_WriteData(0x00);
        }
    }
}

/* 在第 Line 行（1~4）、第 Column 列（1~16）显示一个 ASCII 字符 */
void OLED_ShowChar(uint8_t Line, uint8_t Column, char Char)
{
    uint8_t i;
    /* 上半部分（字符高 16 像素，分上下各 8 像素两行） */
    OLED_SetCursor((Line - 1) * 2, (Column - 1) * 8);
    for (i = 0; i < 8; i++)
    {
        OLED_WriteData(OLED_F8x16[Char - ' '][i]);
    }
    /* 下半部分 */
    OLED_SetCursor((Line - 1) * 2 + 1, (Column - 1) * 8);
    for (i = 0; i < 8; i++)
    {
        OLED_WriteData(OLED_F8x16[Char - ' '][i + 8]);
    }
}

/* 从指定行列开始显示字符串，遇到 '\0' 结束 */
void OLED_ShowString(uint8_t Line, uint8_t Column, char *String)
{
    uint8_t i;
    for (i = 0; String[i] != '\0'; i++)
    {
        OLED_ShowChar(Line, Column + i, String[i]);
    }
}

/* 10 的 Y 次方，用于拆数字各位 */
static uint32_t OLED_Pow(uint32_t X, uint32_t Y)
{
    uint32_t Result = 1;
    while (Y--)
    {
        Result *= X;
    }
    return Result;
}

/* 显示无符号十进制数，Length 为位数（不足前补 0） */
void OLED_ShowNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length)
{
    uint8_t i;
    for (i = 0; i < Length; i++)
    {
        OLED_ShowChar(Line, Column + i,
                      Number / OLED_Pow(10, Length - i - 1) % 10 + '0');
    }
}

/* 显示带小数的浮点数（非负）
 * Line/Column：起点行、列；Num：数值
 * IntDigits：整数部分位数；DecDigits：小数部分位数
 * 思路：放大成整数再拆位，小数点单独画 '.'
 */
void OLED_ShowFloat(uint8_t Line, uint8_t Column, float Num,
                    uint8_t IntDigits, uint8_t DecDigits)
{
    uint32_t scale;          /* 10 的小数次方，如 1 位小数 = 10 */
    uint32_t scaled;          /* 放大四舍五入后的整数 */
    uint32_t intPart;        /* 整数部分 */
    uint32_t decPart;        /* 小数部分（按 DecDigits 位） */
    uint8_t i;

    scale = OLED_Pow(10, DecDigits);                 /* 计算放大倍数 */
    scaled = (uint32_t)(Num * scale + 0.5f);          /* 乘倍数后四舍五入 */
    intPart = scaled / scale;                         /* 整数部分 = 商 */
    decPart = scaled % scale;                          /* 小数部分 = 余数 */

    /* 整数部分：从高位到低位逐位画 */
    for (i = 0; i < IntDigits; i++)
    {
        OLED_ShowChar(Line, Column + i,
                      intPart / OLED_Pow(10, IntDigits - i - 1) % 10 + '0');
    }
    /* 小数点：紧跟整数部分 */
    OLED_ShowChar(Line, Column + IntDigits, '.');
    /* 小数部分：不足 DecDigits 位时前面补 0 */
    for (i = 0; i < DecDigits; i++)
    {
        OLED_ShowChar(Line, Column + IntDigits + 1 + i,
                      decPart / OLED_Pow(10, DecDigits - i - 1) % 10 + '0');
    }
}

/* OLED 初始化：上电等待 + 命令序列 + 清屏 */
void OLED_Init(void)
{
    HAL_Delay(100);                 // 等待屏幕上电稳定

    OLED_WriteCommand(0xAE);         // 关闭显示
    OLED_WriteCommand(0xD5);         // 时钟分频/振荡频率
    OLED_WriteCommand(0x80);
    OLED_WriteCommand(0xA8);         // 多路复用率（64 行）
    OLED_WriteCommand(0x3F);
    OLED_WriteCommand(0xD3);         // 显示偏移
    OLED_WriteCommand(0x00);
    OLED_WriteCommand(0x40);         // 起始行
    OLED_WriteCommand(0xA1);         // 段重映射（左右方向）
    OLED_WriteCommand(0xC8);         // COM 扫描方向（上下方向）
    OLED_WriteCommand(0xDA);         // COM 引脚硬件配置
    OLED_WriteCommand(0x12);
    OLED_WriteCommand(0x81);         // 对比度
    OLED_WriteCommand(0xCF);
    OLED_WriteCommand(0xD9);         // 预充电周期
    OLED_WriteCommand(0xF1);
    OLED_WriteCommand(0xDB);         // VCOMH 电平
    OLED_WriteCommand(0x30);
    OLED_WriteCommand(0xA4);         // 显存跟随显示
    OLED_WriteCommand(0xA6);         // 正常显示（非反色）
    OLED_WriteCommand(0x8D);         // 充电泵使能
    OLED_WriteCommand(0x14);
    OLED_WriteCommand(0xAF);         // 开启显示

    OLED_Clear();
}
