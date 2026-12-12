#include "sht30.h"

/* main.c 中定义的硬件 I2C1 句柄（与 OLED 共用同一组总线 PB8/PB9） */
extern I2C_HandleTypeDef hi2c1;

/* 7 位地址 0x44（ADDR 引脚接地）；HAL 用 8 位地址：左移一位补读写位
 * 写地址 = 0x44<<1 = 0x88；读地址 = 0x89 */
#define SHT30_ADDR_W   0x88u
#define SHT30_ADDR_R   0x89u

/* 单次测量命令：高重复性、时钟拉伸使能 = 0x2C 0x06 */
#define SHT30_CMD_HI_MSB   0x2Cu
#define SHT30_CMD_HI_LSB   0x06u

/* CRC-8：多项式 0x31，初值 0xFF，不反转，最终异或 0x00（SHT3x datasheet 4.12） */
static uint8_t SHT30_CRC8(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0xFF;
    for (uint8_t i = 0; i < len; i++)
    {
        crc ^= data[i];                 /* 先把字节异或进 CRC */
        for (uint8_t b = 0; b < 8; b++) /* 逐位处理 8 次 */
        {
            if (crc & 0x80)             /* 最高位为 1：左移后异或多项式 */
            {
                crc = (uint8_t)((crc << 1) ^ 0x31u);
            }
            else
            {
                crc = (uint8_t)(crc << 1);  /* 最高位为 0：只左移 */
            }
        }
    }
    return crc;
}

uint8_t SHT30_Read(float *temp, float *humi)
{
    uint8_t cmd[2] = {SHT30_CMD_HI_MSB, SHT30_CMD_HI_LSB};
    uint8_t raw[6] = {0};
    uint16_t st, srh;

    /* 1) 发测量命令，触发一次采集 */
    if (HAL_I2C_Master_Transmit(&hi2c1, SHT30_ADDR_W, cmd, 2, 100) != HAL_OK)
    {
        return 0;                       /* 总线通信失败 */
    }

    /* 2) 等待测量完成（高重复性单次约 15ms，留足时间） */
    HAL_Delay(15);

    /* 3) 读回 6 字节：T_MSB T_LSB T_CRC | RH_MSB RH_LSB RH_CRC */
    if (HAL_I2C_Master_Receive(&hi2c1, SHT30_ADDR_R, raw, 6, 100) != HAL_OK)
    {
        return 0;
    }

    /* 4) 分别校验温度、湿度两个数据字的 CRC */
    if (SHT30_CRC8(&raw[0], 2) != raw[2]) { return 0; }
    if (SHT30_CRC8(&raw[3], 2) != raw[5]) { return 0; }

    /* 5) 拼 16 位原始值（高字节在前） */
    st  = (uint16_t)((raw[0] << 8) | raw[1]);
    srh = (uint16_t)((raw[3] << 8) | raw[4]);

    /* 6) 换算成物理量（datasheet 4.13）
     * 温度：T[℃]  = -45 + 175 × S_T/65535
     * 湿度：RH[%]  = 100 × S_RH/65535 */
    *temp = -45.0f + 175.0f * (float)st  / 65535.0f;
    *humi = 100.0f          * (float)srh / 65535.0f;

    return 1;
}
