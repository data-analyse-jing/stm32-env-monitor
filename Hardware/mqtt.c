#include "mqtt.h"
#include "esp8266.h"    /* 离线维护需要 WiFi 就绪门控与重新关联接口 */
#include <string.h>
#include <stdio.h>

/* main.c 中定义的 USART2 句柄：与 ESP8266 共用同一条串口链路（PA2=TX, PA3=RX） */
extern UART_HandleTypeDef huart2;

/* ====================== 接收缓冲 ====================== */
/* 存模组回上来的原始字节（含 0x00）。二进制应答（CONNACK/SUBACK）按字节比对，
 * 文本应答（OK / CONNECT / SEND OK）在缓冲前段的 ASCII 提示里找。 */
#define MQTT_RX_BUF_SIZE   512
static uint8_t  mqtt_rx_buf[MQTT_RX_BUF_SIZE];
static volatile uint16_t mqtt_rx_len = 0;

/* 发送报文临时缓冲：CONNECT/SUBSCRIBE/PUBLISH 组好的字节先放这里再发出 */
#define MQTT_TX_PKT_SIZE   256

/* 连接状态与心跳计时 */
static volatile uint8_t  mqtt_connected = 0;   /* 1=握手成功、在线；0=离线/待重连 */
static uint32_t last_ping_tick = 0;            /* 最近一次发 PINGREQ 的时刻（HAL_GetTick） */
static uint8_t  publish_fail_cnt = 0;          /* 连续发布失败次数，达阈值主动判离线 */

/* 前置声明：清缓冲前要先榨出已到达的下行帧，解析函数实现在文件后半段 */
static void Mqtt_ParseDownFrame(void);

/* ====================== 底层收发辅助 ====================== */

/* 纯复位：只清长度与首字节，不做任何解析 */
static void Mqtt_BufReset(void)
{
    mqtt_rx_len = 0;
    mqtt_rx_buf[0] = 0;
}

/* 清空接收缓冲（发新命令前调用，避免上一条旧应答干扰判断）。
 * 必须同时清 buf[0]：Mqtt_BufHasText 用 strstr 按 '\0' 结尾搜索，
 * 只清长度不清内容时，上一轮的 OK/ERROR/busy 会被当成本轮应答命中（实测 rx_len=0 却 busy=1）。
 * 清之前先解析掉已到达的下行 PUBLISH：Mqtt_Task 挂进主循环后，下行 +IPD 与 AT 应答共用这一块缓冲，
 * 直接清会把云端刚下发、还没来得及解析的命令吞掉。
 * 仅在已握手在线时解析：建连/重连途中没有订阅关系，缓冲里不该有合法下行帧，不解析可避免误触发动作。 */
static void Mqtt_BufClear(void)
{
    if (mqtt_connected) Mqtt_ParseDownFrame();
    Mqtt_BufReset();
}

/* 阻塞发送一串文本（不含结尾换行），超时 100ms */
static void Mqtt_SendStr(const char *s)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)s, (uint16_t)strlen(s), 100);
}

/* 发送一条 AT 命令：命令体 + 回车换行（CRLF = 0x0D 0x0A） */
static void Mqtt_SendCmd(const char *cmd)
{
    Mqtt_SendStr(cmd);
    Mqtt_SendStr("\r\n");
}

/* 判断缓冲里是否出现指定文本子串（如 "OK"、"CONNECT"、"SEND OK"） */
static uint8_t Mqtt_BufHasText(const char *sub)
{
    return (strstr((const char *)mqtt_rx_buf, sub) != NULL) ? 1 : 0;
}

/* 判断缓冲里是否出现指定二进制字节串（用于 CONNACK / SUBACK） */
static uint8_t Mqtt_BufHasBin(const uint8_t *pat, uint16_t patlen)
{
    if (patlen == 0) return 1;
    if (mqtt_rx_len < patlen) return 0;
    for (uint16_t i = 0; i <= (uint16_t)(mqtt_rx_len - patlen); i++)
    {
        if (memcmp(&mqtt_rx_buf[i], pat, patlen) == 0) return 1;
    }
    return 0;
}

/* 等待文本应答：timeout_ms 内出现 expect 判成功；出现 ERROR/FAIL/CLOSED 判失败；超时判失败。
 * 返回：1=等到期望应答；0=失败或超时
 */
static uint8_t Mqtt_WaitText(const char *expect, uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < timeout_ms)
    {
        if (Mqtt_BufHasText(expect)) return 1;
        if (Mqtt_BufHasText("ERROR") || Mqtt_BufHasText("FAIL") || Mqtt_BufHasText("CLOSED")) return 0;
    }
    return 0;
}

/* 统一封装：避让延时 → 清缓冲 → 发命令 → 等待指定应答。
 * 返回：1=等到 expect；0=超时/ERROR/FAIL/CLOSED */
static uint8_t Mqtt_CmdWait(const char *cmd, const char *expect, uint32_t timeout_ms)
{
    HAL_Delay(300);                 /* 避让 busy：模组刚联网协议栈忙，命令间隔留足 */
    Mqtt_BufClear();
    Mqtt_SendCmd(cmd);
    return Mqtt_WaitText(expect, timeout_ms);
}

/* 带重试的命令封装：模组 join WiFi 后有一小段 busy 窗口（实测 Mqtt_Connect 首条 AT / ATE0
 * 单次 1s 会失败，而 ESP_Init 里 6 次重试的 AT 从未失败过），因此启动阶段关键命令都走这里。
 * 依据（官方 FAQ）：AT 命令线性处理，前一条未处理完不响应新命令，只能退避重试。 */
static uint8_t Mqtt_CmdRetry(const char *cmd, const char *expect, uint32_t timeout_ms, uint8_t times)
{
    for (uint8_t i = 0; i < times; i++)
    {
        if (Mqtt_CmdWait(cmd, expect, timeout_ms) == 1) return 1;
        HAL_Delay(500);
    }
    return 0;
}

/* 等待二进制应答：timeout_ms 内匹配到 pat 判成功；出现 FAIL/CLOSED 判失败；超时判失败 */
static uint8_t Mqtt_WaitBin(const uint8_t *pat, uint16_t patlen, uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < timeout_ms)
    {
        if (Mqtt_BufHasBin(pat, patlen)) return 1;
        if (Mqtt_BufHasText("FAIL") || Mqtt_BufHasText("CLOSED")) return 0;
    }
    return 0;
}

/* ====================== MQTT 报文组包辅助 ====================== */

/* 把 16 位整数按大端（高字节在前）写入 p 指向的两字节 */
static void PutU16BE(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)((v >> 8) & 0xFF);
    p[1] = (uint8_t)(v & 0xFF);
}

/* 组 CONNECT 报文，返回报文总字节数。
 * 结构：固定头 | 可变头(协议名 MQTT + 级别 4 + 标志 CleanSession + KeepAlive 60s) | 载荷(ClientID)
 */
static uint16_t Mqtt_BuildConnect(uint8_t *pkt)
{
    const char  *cid     = MQTT_CLIENT_ID;
    uint16_t     cid_len = (uint16_t)strlen(cid);
    uint16_t     idx     = 0;

    /* 可变头 10 字节：00 04 "MQTT" | 04(级别3.1.1) | 02(CleanSession) | 00 3C(心跳60s) */
    uint8_t var_hdr[] = {
        0x00, 0x04, 'M', 'Q', 'T', 'T', 0x04, 0x02, 0x00, 0x3C
    };
    uint16_t var_len = sizeof(var_hdr);
    uint16_t remain  = var_len + 2 + cid_len;   /* 剩余长度 = 可变头 + ClientID长度前缀(2B) + ID */

    pkt[idx++] = 0x10;          /* 报文类型：CONNECT */
    pkt[idx++] = (uint8_t)remain;
    memcpy(&pkt[idx], var_hdr, var_len); idx += var_len;
    PutU16BE(&pkt[idx], cid_len);        idx += 2;
    memcpy(&pkt[idx], cid, cid_len);     idx += cid_len;
    return idx;
}

/* 组 SUBSCRIBE 报文，返回报文总字节数。
 * 结构：固定头 | 报文ID(2B) | 主题长度(2B)+主题 | QoS
 */
static uint16_t Mqtt_BuildSubscribe(uint8_t *pkt, const char *topic, uint8_t qos)
{
    uint16_t tlen   = (uint16_t)strlen(topic);
    uint16_t remain = 2 + 2 + tlen + 1;        /* 报文ID + 主题长度前缀 + 主题 + QoS */
    uint16_t idx    = 0;

    pkt[idx++] = 0x82;                          /* 报文类型：SUBSCRIBE，QoS=1 */
    pkt[idx++] = (uint8_t)remain;
    PutU16BE(&pkt[idx], 0x0001); idx += 2;      /* 报文 ID（订阅报文标识，固定 1） */
    PutU16BE(&pkt[idx], tlen);   idx += 2;
    memcpy(&pkt[idx], topic, tlen); idx += tlen;
    pkt[idx++] = qos;                           /* 订阅 QoS 等级 */
    return idx;
}

/* 组 PUBLISH 报文，返回报文总字节数。
 * 结构：固定头 | 主题长度(2B)+主题 | 载荷(JSON)；QoS0 无报文 ID */
static uint16_t Mqtt_BuildPublish(uint8_t *pkt, const char *topic, const char *payload)
{
    uint16_t tlen   = (uint16_t)strlen(topic);
    uint16_t plen    = (uint16_t)strlen(payload);
    uint16_t remain  = 2 + tlen + plen;
    uint16_t idx    = 0;

    pkt[idx++] = 0x30;                          /* 报文类型：PUBLISH，QoS0 */
    pkt[idx++] = (uint8_t)remain;
    PutU16BE(&pkt[idx], tlen); idx += 2;
    memcpy(&pkt[idx], topic, tlen); idx += tlen;
    memcpy(&pkt[idx], payload, plen); idx += plen;
    return idx;
}

/* ====================== TCP 发送（CIPSEND 两步） ====================== */

/* 通过 CIPSEND 把 len 字节原始报文发给 Broker。
 * 流程：AT+CIPSEND=<len> 等提示符 ">" → 紧接着发原始报文 → 等 "SEND OK"。
 * 返回：1=发送成功；0=失败
 */
static uint8_t Mqtt_TcpSendData(const uint8_t *data, uint16_t len)
{
    char cmd[64];
    HAL_StatusTypeDef st;

    /* 1) 通知模组本次要发 len 字节 */
    Mqtt_BufClear();
    snprintf(cmd, sizeof(cmd), "AT+CIPSEND=%d", len);
    Mqtt_SendCmd(cmd);
    if (Mqtt_WaitText(">", 3000) == 0)
    {
        printf("[MQTT] wait '>' FAIL (len=%d)\r\n", len);
        return 0;
    }
    HAL_Delay(10);   /* 依据：官方 CIPSEND 回 OK> 后 AT 才准备好接收；老固件 UART 缓冲就绪留余量，避免首字节丢 */

    /* 2) 出现 ">" 后紧接着发原始报文（不带 CRLF，二进制原样发出）；检查发送返回值 */
    st = HAL_UART_Transmit(&huart2, (uint8_t *)data, len, 200);
    if (st != HAL_OK)
    {
        printf("[MQTT] TX ERR st=%d len=%d\r\n", st, len);
        return 0;
    }

    /* 3) 等发送完成应答 SEND OK */
    if (Mqtt_WaitText("SEND OK", 5000) == 0)
    {
        printf("[MQTT] SEND OK FAIL\r\n");
        return 0;
    }
    return 1;
}

/* ====================== 对外接口 ====================== */

uint8_t Mqtt_Connect(void)
{
    char     cmd[96];
    uint8_t  pkt[MQTT_TX_PKT_SIZE];
    uint16_t pkt_len;
    uint8_t  retry;

    /* 0) 探活：AT 等 OK，确认模组 AT 接口在线。重试 6 次（与 ESP_Init 同规格）：
     * 实测 join WiFi 刚结束后模组协议栈忙，单次 1s 探活会失败并直接放弃整轮连接。 */
    if (Mqtt_CmdRetry("AT", "OK", 1000, 6) == 0)
    {
        printf("[MQTT] AT FAIL\r\n");
        return 0;
    }
    HAL_Delay(100);

    /* 0.1) 关闭命令回显（ATE0）：老固件默认回显，回显串含 "CONNECT" 等关键字会污染匹配。
     * 同样需要重试（实测出现 ATE0 FAIL 直接断掉整轮连接）。 */
    if (Mqtt_CmdRetry("ATE0", "OK", 1000, 3) == 0)
    {
        printf("[MQTT] ATE0 FAIL\r\n");
        return 0;
    }

    /* 0.2) 清掉上次可能残留的 TCP 连接，避免 ALREADY CONNECTED */
    Mqtt_CmdWait("AT+CIPCLOSE", "OK", 2000);
    HAL_Delay(200);

    /* 1) 切单连接模式（CIPMUX=0），重试 3 次 */
    if (Mqtt_CmdRetry("AT+CIPMUX=0", "OK", 3000, 3) == 0)
    {
        printf("[MQTT] CIPMUX FAIL\r\n");
        return 0;
    }

    /* 2) IP 直连 Broker。
     * 依据（ESP-AT 官方行为）：AT 命令串行执行，连发会回 busy P...；CIPSTART 成功回 CONNECT 后跟 OK，
     * 失败回 ERROR/CLOSED，已存在回 ALREADY CONNECTED。建连判据 = 拿到 OK 终态 + CIPSTATUS 确认 STATUS:3
     * （STATUS:3 是官方唯一「已建 TCP/SSL 传输」状态码，查不到即否决，避免无连接被误判）。 */
    /* 两个备用 IP 轮换：第一 IP 路由偶发不通时，重试换第二 IP（公开 broker 多 A 记录，单 IP 不可达属常见现象） */
    static const char *broker_ip[] = { MQTT_HOST_IP, MQTT_HOST_IP2 };
    /* 失败退避递增（ms）：busy/无线抖动后给模组与协议栈恢复时间；取值为工程经验值，可按实测调整 */
    static const uint16_t backoff_ms[] = { 1500, 2500, 3500, 4500 };
    for (retry = 0; retry < 4; retry++)
    {
        const char *ip = broker_ip[retry % 2];
        snprintf(cmd, sizeof(cmd), "AT+CIPSTART=\"TCP\",\"%s\",%d", ip, MQTT_PORT);

        /* 建连前先探活：模组 busy 时连 AT 都回 busy，此时发 CIPSTART 必然作废还白占一次重试机会。
         * 依据（官方 FAQ）：AT 命令线性处理，前一条没处理完不响应新命令。
         * 实测：join WiFi 后前两次 CIPSTART 都撞 busy 失败、第三次才成功，故探活失败只退避、不消耗本轮 CIPSTART。 */
        if (Mqtt_CmdWait("AT", "OK", 1000) == 0)
        {
            HAL_Delay(backoff_ms[retry]);
            continue;
        }

        Mqtt_BufClear();
        Mqtt_SendCmd(cmd);

        /* 等 CIPSTART 走完自己的终态再判断。
         * 依据（ESP-AT 官方应答序列）：CIPSTART 是阻塞命令，回 "CONNECT" 只代表「开始握手」，
         *           真正建成会再回 "OK"；失败则回 CONNECT FAIL / CLOSED / ERROR。
         * 旧逻辑只等 CONNECT、500ms 后就查 CIPSTATUS，实测拿到 STATUS:2（握手还没完成），
         * 随后发 CIPCLOSE 把进行中的握手掐断，模组内部状态残留，导致下一轮 CIPSTART 直接回 ERROR。
         * 因此此处等 OK（终态），拿不到终态才判失败。 */
        uint8_t got_ok = Mqtt_WaitText("OK", 10000);
        if (got_ok)
        {
            /* 权威确认：官方状态码仅 STATUS:3 = 已建 TCP/SSL 传输；轮询 4 次（每次 400ms 间隔），
             * 仍非 STATUS:3 才否决本次建连 */
            uint8_t established = 0;
            for (uint8_t k = 0; k < 4; k++)
            {
                if (Mqtt_CmdWait("AT+CIPSTATUS", "STATUS:3", 2500) == 1) { established = 1; break; }
                HAL_Delay(400);
            }
            if (established) break;
        }
        Mqtt_CmdWait("AT+CIPCLOSE", "OK", 2000);              /* 清残留连接后重试 */
        HAL_Delay(backoff_ms[retry]);
    }
    if (retry == 4)
    {
        printf("[MQTT] TCP CONNECT FAIL\r\n");
        return 0;
    }
    HAL_Delay(500);   /* 等 TCP 连接完全稳定，再发握手报文，避免空置/竞态 */

    /* 3) 组并发 MQTT CONNECT 报文 */
    pkt_len = Mqtt_BuildConnect(pkt);
    if (Mqtt_TcpSendData(pkt, pkt_len) == 0) return 0;

    /* 4) 等 CONNACK：20 02 00 00（最后一字节 00 = 连接被接受） */
    uint8_t connack[] = { 0x20, 0x02, 0x00, 0x00 };
    if (Mqtt_WaitBin(connack, sizeof(connack), 5000) == 0)
    {
        printf("[MQTT] CONNACK FAIL\r\n");
        mqtt_connected = 0;
        return 0;
    }

    mqtt_connected = 1;   /* 握手被接受，标记在线 */
    last_ping_tick = HAL_GetTick();
    return 1;
}

uint8_t Mqtt_Subscribe(void)
{
    uint8_t  pkt[MQTT_TX_PKT_SIZE];
    uint16_t pkt_len;

    /* 组并发 SUBSCRIBE 报文（订阅下行主题，QoS0） */
    pkt_len = Mqtt_BuildSubscribe(pkt, MQTT_TOPIC_DOWN, 0);
    if (Mqtt_TcpSendData(pkt, pkt_len) == 0) return 0;

    /* 清掉上一包 CIPSEND 的 OK> 残留文本，再等 SUBACK 二进制下行，避免文本污染匹配 */
    Mqtt_BufClear();
    /* 等 SUBACK：90 03 00 01 00（最后一字节 00 = 订阅认可） */
    uint8_t suback[] = { 0x90, 0x03, 0x00, 0x01, 0x00 };
    if (Mqtt_WaitBin(suback, sizeof(suback), 3000) == 0)
    {
        printf("[MQTT] SUBACK FAIL\r\n");
        return 0;
    }

    return 1;
}

uint8_t Mqtt_Publish(const char *json)
{
    uint8_t  pkt[MQTT_TX_PKT_SIZE];
    uint16_t pkt_len;

    /* 未握手成功不发上行报文：避免链路坏时持续 CIPSEND 把模组顶进 busy */
    if (!mqtt_connected) return 0;

    /* 组并发 PUBLISH 报文（上报主题 + JSON 载荷，QoS0 无需 PUBACK） */
    pkt_len = Mqtt_BuildPublish(pkt, MQTT_TOPIC_UP, json);

    /* 失败重试 1 次：实测运行中出现过单次 SEND OK FAIL（缓冲 busy s...）、下一周期又恢复，
     * 说明是模组协议栈瞬时忙，不是链路断。理由：丢一条数据没必要，退避 300ms 再发一次即可。 */
    if (Mqtt_TcpSendData(pkt, pkt_len) == 1)
    {
        publish_fail_cnt = 0;
        return 1;
    }
    HAL_Delay(300);
    Mqtt_BufClear();
    if (Mqtt_TcpSendData(pkt, pkt_len) == 1)
    {
        publish_fail_cnt = 0;
        return 1;
    }

    /* 主动断线判据：CLOSED 是模组被动上报，可能丢（与本模块缓冲清空同批次被冲掉），
     * 因此再补一条主动探测 —— 连续 3 个发布周期（约 7.5s）都发不出去，判定链路已断，
     * 交回离线维护走重连。依据：SEND OK 是模组 TCP 发送成功的确认，长期拿不到即传输层不可用。 */
    if (++publish_fail_cnt >= 3)
    {
        publish_fail_cnt = 0;
        mqtt_connected = 0;
        printf("[MQTT] publish fail x3 -> offline\r\n");
    }
    return 0;
}

void Mqtt_OnRxByte(uint8_t b)
{
    /* 缓冲没满就追加，并补字符串结尾 '\0'。
     * 必须补结尾：Mqtt_BufHasText 用 strstr 搜索，缺结尾会读到旧数据尾部造成误命中
     * （实测出现过 CIPSTART 只收到 "K\r\n" 却判成命中 "OK" 的情况）。 */
    if (mqtt_rx_len < (MQTT_RX_BUF_SIZE - 1))
    {
        mqtt_rx_buf[mqtt_rx_len++] = b;
        mqtt_rx_buf[mqtt_rx_len]   = 0;
    }
}

/* ====================== 下行解析 / 心跳 / 连接维护 ====================== */

/* 弱定义下行回调：main.c 覆盖实现；未覆盖时为空动作 */
__weak void Mqtt_OnDownPayload(const char *topic, const char *payload)
{
    (void)topic; (void)payload;
}

/* 在接收缓冲里解析一帧 +IPD 下行 PUBLISH，提取主题 + 载荷回调。
 * 模组下行格式：+IPD,<len>:<PUBLISH 报文>；
 * PUBLISH：固定头(0x30,剩余长度) + 主题长度U16BE + 主题 + 载荷(QoS0)。
 * 注：本项目报文短(<128)，剩余长度按单字节解析。
 */
static void Mqtt_ParseDownFrame(void)
{
    uint16_t i = 0, p;
    uint32_t dlen;
    const uint8_t *data;
    char topic[40];
    char payload[80];
    /* 长度快照：中断随时在往缓冲追加字节，全程用局部变量判断，
     * 避免解析中途 mqtt_rx_len 变大导致长度校验与数据拷贝错位 */
    const uint16_t len = mqtt_rx_len;

    /* 1) 定位 "+IPD," */
    while (i + 5 <= len)
    {
        if (mqtt_rx_buf[i] == '+' && mqtt_rx_buf[i+1] == 'I' && mqtt_rx_buf[i+2] == 'P'
            && mqtt_rx_buf[i+3] == 'D' && mqtt_rx_buf[i+4] == ',') break;
        i++;
    }
    if (i + 5 > len) return;

    /* 2) 解析逗号后的长度数字 */
    p = i + 5;
    dlen = 0;
    while (p < len && mqtt_rx_buf[p] >= '0' && mqtt_rx_buf[p] <= '9')
    {
        dlen = dlen * 10 + (mqtt_rx_buf[p] - '0');
        p++;
    }
    if (p >= len || mqtt_rx_buf[p] != ':') return;
    p++;   /* 跳过冒号 */

    /* 3) 冒号后 data 长度应为 dlen，越界丢弃 */
    if (dlen == 0 || p + dlen > len) return;
    data = &mqtt_rx_buf[p];

    /* 4) 解析 PUBLISH 固定头：b0 高 4 位必须是 0x3（PUBLISH）；b1=剩余长度 */
    if (dlen < 2) return;
    if ((data[0] & 0xF0) != 0x30) return;
    if ((uint16_t)(data[1] + 2) != dlen) return;

    uint16_t tlen = ((uint16_t)data[2] << 8) | data[3];
    if (4 + tlen > dlen) return;
    uint16_t pllen = dlen - 4 - tlen;

    if (tlen >= sizeof(topic) || pllen >= sizeof(payload)) return;
    memcpy(topic, &data[4], tlen); topic[tlen] = '\0';
    memcpy(payload, &data[4 + tlen], pllen); payload[pllen] = '\0';

    Mqtt_OnDownPayload(topic, payload);
    Mqtt_BufReset();   /* 解析完复位缓冲，避免同一帧重复处理（用纯复位，防止递归回解析） */
}

/* 发心跳 PINGREQ：报文 C0 00（类型 0xC0，剩余长度 0）；无需等 PINGRESP */
static void Mqtt_SendPing(void)
{
    uint8_t ping[] = { 0xC0, 0x00 };

    /* 心跳发不出去 = 传输层已不可用（CIPSEND/'>'/SEND OK 任一环节失败），
     * 直接判离线交给重连，比等下一轮 publish 连续失败更快恢复。 */
    if (Mqtt_TcpSendData(ping, sizeof(ping)) == 0)
    {
        mqtt_connected = 0;
        printf("[MQTT] ping FAIL -> offline\r\n");
        return;
    }
    last_ping_tick = HAL_GetTick();
}

/* 断线检测：缓冲出现 AT 层上报的 CLOSED 判定离线。
 * 判离线后必须立刻复位缓冲：否则旧的 "CLOSED" 会一直留在缓冲里，
 * 主循环每 500ms 判一次离线，重连刚成功又被旧文本打回离线（无限重连）。 */
static void Mqtt_CheckOffline(void)
{
    const char *closed = strstr((const char *)mqtt_rx_buf, "CLOSED");
    const char *ipd;

    if (closed == NULL) return;

    /* 位置判据：CLOSED 若出现在 +IPD 之后，说明它属于下行载荷内容（云端发的字符串里恰好含这 6 个字母），
     * 不是模组上报的断线，不能据此判离线。只有 CLOSED 在 +IPD 之前（或无 +IPD）才是 AT 层的真实断线信号。 */
    ipd = strstr((const char *)mqtt_rx_buf, "+IPD,");
    if (ipd != NULL && ipd < closed) return;

    mqtt_connected = 0;
    Mqtt_BufReset();
    printf("[MQTT] link CLOSED\r\n");
}

/* ====================== 离线维护：WiFi 门控 + 递增退避重连 ====================== */

static uint32_t last_reconnect_tick = 0;    /* 上次尝试重连的时刻 */
static uint8_t  reconnect_step      = 0;    /* 当前退避档位索引 */

/* 退避表（ms）：每次失败升一档，第 4 档起固定 30s。
 * 取值依据：单次 Mqtt_Connect 最坏要跑 4 轮 CIPSTART（每轮最多 10s 等终态），
 * 失败后需要给模组协议栈与无线层恢复时间，密集重连会把 AT 口顶进 busy（官方 FAQ：命令线性处理）。 */
static const uint32_t reconnect_backoff_ms[] = { 5000, 10000, 20000, 30000 };
#define RECONNECT_STEP_MAX   3
#define WIFI_JOIN_FAIL_MAX   3      /* 连续多少次 MQTT 重连失败后，判定无线层也掉了，重新 CWJAP */

/* 离线时调用：门控 + 退避 + 重连。
 * 门控依据：WiFi 没拿到 IP 时 CIPSTART 必然失败，此时发命令只会白占 AT 口并制造 busy，
 * 因此必须先确认 ESP_IsWiFiReady() 才允许进 MQTT 建连。 */
static void Mqtt_OfflineMaintain(void)
{
    static uint8_t mqtt_fail_cnt = 0;

    /* 门控：无线层没就绪，直接返回，一个 AT 命令都不发 */
    if (!ESP_IsWiFiReady()) return;

    /* 退避：距上次尝试未满当前档位间隔则返回 */
    if (last_reconnect_tick != 0 &&
        (HAL_GetTick() - last_reconnect_tick) < reconnect_backoff_ms[reconnect_step])
    {
        return;
    }

    if (Mqtt_Reconnect())
    {
        reconnect_step = 0;
        mqtt_fail_cnt  = 0;
        printf("[MQTT] reconnect OK\r\n");
    }
    else
    {
        if (reconnect_step < RECONNECT_STEP_MAX) reconnect_step++;
        printf("[MQTT] reconnect FAIL (next in %lus)\r\n",
               (unsigned long)(reconnect_backoff_ms[reconnect_step] / 1000));

        /* 连续多次建连失败 → 无线层可能已掉（热点关了/换信道/模组掉线），
         * 重新 CWJAP 关联一次；这是「断线自愈」的完整闭环，不只是重试 TCP。 */
        if (++mqtt_fail_cnt >= WIFI_JOIN_FAIL_MAX)
        {
            mqtt_fail_cnt = 0;
            printf("[MQTT] rejoin WiFi ...\r\n");
            if (ESP_JoinWiFi(ESP_WIFI_SSID, ESP_WIFI_PWD))
            {
                printf("[MQTT] rejoin WiFi OK\r\n");
                HAL_Delay(2500);   /* 与上电路径一致：GOT IP 后网络栈仍忙 */
            }
            else
            {
                printf("[MQTT] rejoin WiFi FAIL\r\n");
            }
        }
    }
    last_reconnect_tick = HAL_GetTick();
}

/* 主循环调度：在线则检测断线、解析下行、周期心跳；离线则走门控 + 退避重连。
 * 在主循环反复调用（建议 500ms 一次）；不在中断里调用。
 * 注意：内部重连是阻塞的，最坏一次会占住主循环数十秒（裸机 super-loop 的取舍，见台账 D10）。 */
void Mqtt_Task(void)
{
    if (mqtt_connected)
    {
        /* 顺序有讲究：先查断线（CLOSED 是真实断线信号，漏检会让重连延后），再解析下行。
         * 误判风险已由 Mqtt_CheckOffline 内部的位置判据排除（+IPD 之后的 CLOSED 属于载荷内容）。 */
        Mqtt_CheckOffline();
        if (mqtt_connected)
        {
            Mqtt_ParseDownFrame();
            /* 无未完成下行帧时清掉 AT 应答文本残留。
             * 必须清：Task 常驻后缓冲不再被每条命令复位，SEND OK/OK 等文本会持续累积，
             * 512 字节填满后 Mqtt_OnRxByte 直接丢弃新字节，链路会「无声死亡」。
             * 含 "+IPD," 时保留：说明一帧下行只收到一半，留给下一轮 Task 重组。 */
            if (!Mqtt_BufHasText("+IPD,")) Mqtt_BufReset();

            /* 周期心跳：距上次 PINGREQ 超过 KeepAlive 则发一次 */
            if ((HAL_GetTick() - last_ping_tick) >= (uint32_t)MQTT_KEEPALIVE_S * 1000)
            {
                Mqtt_SendPing();
            }
            return;
        }
    }

    Mqtt_OfflineMaintain();
}

uint8_t Mqtt_IsConnected(void)
{
    return mqtt_connected;
}

/* 断线后重新连接：建 TCP + 握手 + 订阅。返回 1=重连成功 */
uint8_t Mqtt_Reconnect(void)
{
    mqtt_connected = 0;
    if (Mqtt_Connect() == 0) return 0;
    /* 握手成功但订阅失败：收不到下行命令，视为未就绪，交回离线维护走退避重连，
     * 避免「在线却聋」的半可用状态被当成正常（依据：MQTT 3.1.1 SUBACK 失败码非 0 即订阅未成立）。 */
    if (Mqtt_Subscribe() == 0)
    {
        mqtt_connected = 0;
        return 0;
    }
    return 1;
}
