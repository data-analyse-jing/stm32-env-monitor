#ifndef __MQTT_H
#define __MQTT_H

#include "main.h"

/* ====================== MQTT Broker 参数（EMQX 公共调试） ====================== */
#define MQTT_HOST        "broker.emqx.io"   /* Broker 域名（备用），TCP 1883 端口 */
#define MQTT_HOST_IP     "44.232.241.40"    /* Broker IP 直连（绕开 DNS 解析不确定性），第一备用 */
#define MQTT_HOST_IP2    "34.243.217.54"    /* Broker 第二备用 IP，第一 IP 路由偶发不通时轮换 */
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

/* 心跳间隔（秒），与 CONNECT 报文里的 KeepAlive 一致；超时 1.5 倍未心跳 Broker 判离线 */
#define MQTT_KEEPALIVE_S   60

/* 主循环调度：解析下行 PUBLISH 帧、周期发心跳 PINGREQ、维护连接状态。
 * 在主循环里反复调用；不在中断里调用。
 */
void Mqtt_Task(void);

/* 查询当前 MQTT 是否已连接（握手成功且未判离线）。返回 1=在线，0=离线 */
uint8_t Mqtt_IsConnected(void);

/* 断线后重新连接：建 TCP + 握手 + 订阅。返回 1=重连成功，0=失败 */
uint8_t Mqtt_Reconnect(void);

/* 下行 PUBLISH 载荷回调：mqtt 驱动解析出主题 + 载荷后调用，由 main.c 覆盖实现做动作。
 * topic：主题字符串；payload：载荷字符串（局部缓冲，回调内用完即弃，不要保存指针）
 */
void Mqtt_OnDownPayload(const char *topic, const char *payload);

#endif
