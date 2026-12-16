#ifndef __MQTT_H
#define __MQTT_H

#include "main.h"

/* ====================== MQTT Broker 参数（EMQX 公共调试） ====================== */
#define MQTT_HOST        "broker.emqx.io"   /* Broker 域名（备用），TCP 1883 端口 */
#define MQTT_HOST_IP     "44.232.241.40"    /* Broker IP 直连（绕开 DNS 解析不确定性） */
#define MQTT_PORT        1883               /* MQTT over TCP 端口 */
#define MQTT_CLIENT_ID   "stm32-env-05818d"  /* 设备唯一标识（模组 MAC 后 6 位），不能与他人重复 */
#define MQTT_TOPIC_UP    "envmonitor/up"     /* 设备上报主题：温湿度从这里发出去 */
#define MQTT_TOPIC_DOWN  "envmonitor/cmd"    /* 云端下行主题：后续接收云端下发命令 */

/* ====================== 对外接口 ====================== */

/* 连接 MQTT Broker：先建 TCP 连接，再发 MQTT CONNECT 报文，等 CONNACK。
 * 返回：1=已连接（收到 CONNACK 接受码）；0=TCP 连接或握手失败
 */
uint8_t Mqtt_Connect(void);

/* 订阅云端下行主题 MQTT_TOPIC_DOWN，等 SUBACK。
 * 返回：1=订阅成功；0=失败
 */
uint8_t Mqtt_Subscribe(void);

/* 向上报主题发布一条 JSON 消息（如 {"temp":26.8,"humi":50.0}）。
 * json：待发布的 JSON 字符串
 * 返回：1=发布成功（收到 SEND OK）；0=失败
 */
uint8_t Mqtt_Publish(const char *json);

/* 中断回调入口：USART2 每收到一个字节，由 main.c 接收回调转发进来。
 * 只做字节缓存，不在中断里做解析重活。
 */
void Mqtt_OnRxByte(uint8_t b);

#endif
