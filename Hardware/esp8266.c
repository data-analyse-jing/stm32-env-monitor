#include "esp8266.h"
#include <string.h>
#include <stdio.h>

/* main.c 中定义的 USART2 句柄：PA2=TX, PA3=RX, 115200 8N1 */
extern UART_HandleTypeDef huart2;

/* 接收缓冲：中断把模组回上来的文本逐字节存这里，主循环再在里面找 OK / ERROR / GOT IP */
#define ESP_RX_BUF_SIZE   256
static char   esp_rx_buf[ESP_RX_BUF_SIZE];
static volatile uint16_t esp_rx_len = 0;

/* WiFi 就绪标志：CWJAP 拿到 IP 置 1，之后 CWJAP 失败置 0。
 * 只由主循环写入，中断不碰；MQTT 离线重连前读它做门控。 */
static volatile uint8_t esp_wifi_ready = 0;

/* 清空接收缓冲（发新命令前调用，避免上一条的旧应答干扰判断） */
static void ESP_BufClear(void)
{
    esp_rx_len = 0;
    esp_rx_buf[0] = '\0';
}

/* 判断缓冲里是否出现了指定子串（如 "OK"、"GOT IP"、"ERROR"） */
static uint8_t ESP_BufHas(const char *sub)
{
    return (strstr(esp_rx_buf, sub) != NULL) ? 1 : 0;
}

/* 阻塞发送一串文本（不含结尾换行），超时 100ms */
static void ESP_SendStr(const char *s)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)s, (uint16_t)strlen(s), 100);
}

/* 发送一条 AT 命令：命令体 + 回车换行（CRLF = 0x0D 0x0A） */
static void ESP_SendCmd(const char *cmd)
{
    ESP_SendStr(cmd);
    ESP_SendStr("\r\n");
}

/* 等待应答：在 timeout_ms 内缓冲里出现 expect 判成功；出现 ERROR/FAIL 判失败；超时判失败。
 * 返回：1=等到期望应答；0=失败或超时
 */
static uint8_t ESP_WaitResp(const char *expect, uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < timeout_ms)
    {
        if (ESP_BufHas(expect))  { return 1; }   /* 等到期望关键字 */
        if (ESP_BufHas("ERROR") || ESP_BufHas("FAIL")) { return 0; }
    }
    return 0;
}

uint8_t ESP_Init(void)
{
    uint8_t retry;

    /* 模组和 STM32 同时上电，需先等它启动到 AT 接口可用；
     * 启动窗口内发命令只会回 busy/OK 而不执行（抢跑）。
     * 2500ms：ESP-AT 默认 CWAUTOCONN=1，上电会先用存下的 AP 自动重连，
     *          这段时间 AT 接口被占用，1500ms 容易整个探活窗口都撞 busy。 */
    HAL_Delay(2500);

    /* 1) 探活：AT 重试 6 次、每次间隔 500ms，覆盖自动重连期（原 3 次×300ms 窗口太短） */
    for (retry = 0; retry < 6; retry++)
    {
        ESP_BufClear();
        ESP_SendCmd("AT");
        if (ESP_WaitResp("OK", 1000) == 1)
        {
            break;
        }
        HAL_Delay(500);
    }
    if (retry == 6)
    {
        printf("[ESP] AT no answer (6 tries)\r\n");
        return 0;
    }
    printf("[ESP] AT ok (retry=%d)\r\n", (int)retry);

    /* 2) 设为 Station 站点模式（模组像手机一样去连上级路由器） */
    ESP_BufClear();
    ESP_SendCmd("AT+CWMODE=1");
    if (ESP_WaitResp("OK", 1000) == 0)
    {
        return 0;
    }

    return 1;
}

uint8_t ESP_JoinWiFi(const char *ssid, const char *pwd)
{
    char cmd[128];   /* 原 256：实际命令约 40 字符，缩小以降低栈占用（总栈 1KB） */
    uint8_t retry;

    /* 拼连网命令：AT+CWJAP="<ssid>","<pwd>" */
    snprintf(cmd, sizeof(cmd), "AT+CWJAP=\"%s\",\"%s\"", ssid, pwd);

    /* CWJAP 最多重试 3 次：开机抢跑 / 信号波动时单次关联可能失败，失败间隔 2 秒再试。
     * 每次等 "WIFI GOT IP"，15 秒超时；模组回 ERROR/FAIL 会立即判失败。 */
    for (retry = 0; retry < 3; retry++)
    {
        ESP_BufClear();
        ESP_SendCmd(cmd);
        if (ESP_WaitResp("GOT IP", 15000) == 1)
        {
            esp_wifi_ready = 1;
            return 1;
        }
        HAL_Delay(2000);
    }

    esp_wifi_ready = 0;
    return 0;
}

uint8_t ESP_IsWiFiReady(void)
{
    return esp_wifi_ready;
}

void ESP_OnRxByte(uint8_t b)
{
    /* 缓冲没满就追加；满了就不再塞，防止越界 */
    if (esp_rx_len < (ESP_RX_BUF_SIZE - 1))
    {
        esp_rx_buf[esp_rx_len++] = (char)b;
        esp_rx_buf[esp_rx_len] = '\0';
    }
}
