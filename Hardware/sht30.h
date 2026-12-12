#ifndef __SHT30_H
#define __SHT30_H

#include "main.h"

/* 读取 SHT30 温湿度。
 * temp：输出温度（℃）；humi：输出湿度（%RH）
 * 返回：1=读取成功且 CRC 校验通过；0=通信失败或校验错误
 */
uint8_t SHT30_Read(float *temp, float *humi);

#endif
