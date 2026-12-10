#include "protocol.h"

/* 解包状态机的各个阶段 */
typedef enum {
    PS_WAIT_HEAD1 = 0,   /* 等帧头第一字节 0xAA */
    PS_WAIT_HEAD2,       /* 等帧头第二字节 0x55 */
    PS_WAIT_LEN,         /* 等长度字节 LEN */
    PS_WAIT_CMD,         /* 等命令字 CMD */
    PS_WAIT_DATA,        /* 收数据域 DATA */
    PS_WAIT_SUM          /* 等校验和字节 */
} ProtoState_t;

/* 状态机内部变量（static：只在本文件内可见，不暴露给 main） */
static ProtoState_t s_state = PS_WAIT_HEAD1;
static uint8_t  s_len  = 0;                       /* 本帧数据域长度 */
static uint8_t  s_cmd  = 0;                       /* 本帧命令字 */
static uint8_t  s_idx  = 0;                       /* DATA 已收第几字节 */
static uint8_t  s_data[PROTO_MAX_DATA];            /* 暂存数据域 */
static uint8_t  s_sum  = 0;                        /* 累加和（低 8 位） */

/* 累加和校验：把 bytes 前 n 个字节逐个相加，只留低 8 位 */
static uint8_t Proto_Checksum(const uint8_t *bytes, uint16_t n)
{
    uint16_t sum = 0;
    for (uint16_t i = 0; i < n; i++)
    {
        sum += bytes[i];
    }
    return (uint8_t)(sum & 0xFF);
}

/* 打包温湿度上报帧。
 * temp/humi 是摄氏度/百分比；放大 10 倍取整传（25.3℃ → 253），避免传 float。
 * 返回整帧长度（本帧固定 9 字节）。 */
uint16_t Protocol_PackTempHumi(uint8_t *buf, float temp, float humi)
{
    /* 四舍五入乘 10，转成 int16：温度 25.3 → 253，湿度 56.0 → 560 */
    int16_t t10 = (int16_t)(temp * 10.0f + (temp >= 0 ? 0.5f : -0.5f));
    int16_t h10 = (int16_t)(humi * 10.0f + (humi >= 0 ? 0.5f : -0.5f));

    buf[0] = PROTO_HEAD1;                 /* 帧头 0xAA */
    buf[1] = PROTO_HEAD2;                 /* 帧头 0x55 */
    buf[2] = 4;                           /* LEN：温度 2 字节 + 湿度 2 字节 = 4 */
    buf[3] = PROTO_CMD_TH;                /* CMD：0x01 温湿度上报 */

    /* 温度 int16，小端：低字节在前，高字节在后 */
    buf[4] = (uint8_t)(t10 & 0xFF);
    buf[5] = (uint8_t)((t10 >> 8) & 0xFF);
    /* 湿度 int16，小端 */
    buf[6] = (uint8_t)(h10 & 0xFF);
    buf[7] = (uint8_t)((h10 >> 8) & 0xFF);

    /* 校验和：前 8 个字节（帧头/长度/命令/数据）累加低 8 位 */
    buf[8] = Proto_Checksum(buf, 8);

    return 9;                             /* 2 帧头 + 1 长度 + 1 命令 + 4 数据 + 1 校验 */
}

/* 解包：喂进来一个字节 b，状态机推进一步。
 * 返回：NONE=没成帧；OK=成帧且校验通过（结果在 out）；BAD_SUM=校验失败。 */
uint8_t Protocol_ParseByte(uint8_t b, ProtoFrame_t *out)
{
    switch (s_state)
    {
    case PS_WAIT_HEAD1:
        if (b == PROTO_HEAD1)
        {
            s_state = PS_WAIT_HEAD2;      /* 见到 0xAA，等下一个 0x55 */
        }
        return PROTO_PARSE_NONE;

    case PS_WAIT_HEAD2:
        if (b == PROTO_HEAD2)
        {
            s_state = PS_WAIT_LEN;         /* 帧头配对成功，去读长度 */
        }
        else if (b == PROTO_HEAD1)
        {
            /* 又来一个 0xAA：留在 HEAD2，把它当帧头第一字节重新等 */
        }
        else
        {
            s_state = PS_WAIT_HEAD1;       /* 都不是，帧头没对上，重新找 */
        }
        return PROTO_PARSE_NONE;

    case PS_WAIT_LEN:
        if (b > PROTO_MAX_DATA)
        {
            s_state = PS_WAIT_HEAD1;       /* 长度异常，直接丢帧重新找 */
            return PROTO_PARSE_NONE;
        }
        s_len = b;
        s_sum = PROTO_HEAD1 + PROTO_HEAD2 + b;  /* 累加帧头和长度字节 */
        s_state = PS_WAIT_CMD;
        return PROTO_PARSE_NONE;

    case PS_WAIT_CMD:
        s_cmd = b;
        s_sum += b;                        /* 累加命令字 */
        s_idx = 0;
        /* 数据域长度为 0 时没有数据字节，直接去等校验和 */
        s_state = (s_len == 0) ? PS_WAIT_SUM : PS_WAIT_DATA;
        return PROTO_PARSE_NONE;

    case PS_WAIT_DATA:
        s_data[s_idx++] = b;
        s_sum += b;                        /* 累加每个数据字节 */
        if (s_idx < s_len)
        {
            return PROTO_PARSE_NONE;       /* 数据还没收够，继续等 */
        }
        s_state = PS_WAIT_SUM;            /* 收齐，去等校验和 */
        return PROTO_PARSE_NONE;

    case PS_WAIT_SUM:
        s_state = PS_WAIT_HEAD1;           /* 无论对错，这一帧结束，回到找帧头 */
        if (b != s_sum)
        {
            return PROTO_PARSE_BAD_SUM;    /* 收到的校验和算不上来，判失败 */
        }
        /* 校验通过：把结果搬到 out 结构体 */
        out->cmd = s_cmd;
        out->len = s_len;
        for (uint8_t i = 0; i < s_len; i++)
        {
            out->data[i] = s_data[i];
        }
        return PROTO_PARSE_OK;

    default:
        s_state = PS_WAIT_HEAD1;
        return PROTO_PARSE_NONE;
    }
}
