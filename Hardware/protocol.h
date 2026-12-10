#ifndef __PROTOCOL_H
#define __PROTOCOL_H

#include "main.h"

/* ===================== 串口二进制帧协议 =====================
 * 帧格式：
 * | 帧头1 | 帧头2 | LEN | CMD | DATA[LEN] | SUM |
 * | 0xAA  | 0x55  | 长度 | 命令 |  数据域   | 校验和 |
 *
 * - 帧头 0xAA 0x55：用来在一串字节流里定位一帧的起点
 * - LEN：数据域 DATA 的字节数（不含帧头/长度/命令/校验和）
 * - CMD：命令字，区分这帧是干什么的
 * - DATA：载荷，温湿度用 int16 放大 10 倍传输，小端（低字节在前）
 * - SUM：前面所有帧字节（不含校验和本身）按字节累加，取低 8 位
 * ========================================================== */

#define PROTO_HEAD1        0xAAu   /* 帧头第一字节 */
#define PROTO_HEAD2        0x55u   /* 帧头第二字节 */
#define PROTO_MAX_DATA     16u     /* 数据域最大字节数，防越界 */

/* 命令字定义 */
#define PROTO_CMD_TH       0x01u   /* 0x01：温湿度上报帧 */

/* 解包结果返回值 */
#define PROTO_PARSE_NONE      0u    /* 还没收齐一帧 */
#define PROTO_PARSE_OK        1u    /* 成帧且校验通过 */
#define PROTO_PARSE_BAD_SUM   2u    /* 成帧但校验失败 */

/* 解析出来的一帧 */
typedef struct {
    uint8_t cmd;                          /* 命令字 */
    uint8_t len;                          /* 数据域长度 */
    uint8_t data[PROTO_MAX_DATA];         /* 数据域内容 */
} ProtoFrame_t;

/* 打包：把温湿度填成二进制帧到 buf，返回整帧字节数 */
uint16_t Protocol_PackTempHumi(uint8_t *buf, float temp, float humi);

/* 解包：状态机逐字节喂入 b，解析结果写进 out，返回 PARSE_NONE/OK/BAD_SUM */
uint8_t Protocol_ParseByte(uint8_t b, ProtoFrame_t *out);

#endif
