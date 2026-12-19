#ifndef __ESP8266_H
#define __ESP8266_H

#include "main.h"

/* ====================== WiFi 连接参数（换热点只改这里） ====================== */
#define ESP_WIFI_SSID   "vivo Y200i"   /* 热点名（真实 SSID，不带电脑配置名后缀 2） */
#define ESP_WIFI_PWD    "206324mjtH*"  /* 热点密码 */

/* ====================== 对外接口 ====================== */

/* 初始化 ESP8266：探活 AT → 设为 Station 模式。
 * 返回：1=模组应答正常；0=探活或设模式失败
 */
uint8_t ESP_Init(void);

/* 连接指定 WiFi。
 * ssid：热点名；pwd：热点密码
 * 返回：1=已拿到 IP（WIFI GOT IP）；0=连接超时或失败
 */
uint8_t ESP_JoinWiFi(const char *ssid, const char *pwd);

/* 中断回调入口：USART2 每收到一个字节，由 main.c 的接收回调转发进来。
 * 只做字节缓存，不在中断里做解析重活。
 */
void ESP_OnRxByte(uint8_t b);

/* WiFi 是否已就绪（最近一次 CWJAP 拿到 IP 且此后未判失败）。返回 1=就绪，0=未就绪。
 * 用途：MQTT 离线重连前的门控 —— 无线层没通时一个 AT 命令都不该发。
 */
uint8_t ESP_IsWiFiReady(void);

#endif
