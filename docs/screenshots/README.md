# 实物截图素材清单

> 烧录验收后拍摄，按下面命名放入本目录；暂未拍摄前保留本说明文件占位。

## 本地显示与报警

- `oled_main.png`：主界面（当前温湿度 + 状态）
- `oled_max.png`：极值页（历史最高温湿度）
- `oled_set.png`：设置页（报警阈值）
- `alarm.png`：超限报警联动（LED 慢闪 / 蜂鸣器响）

## 串口日志

- `usart1_log.png`：USART1 打印温湿度数据（115200-8-N-1）
- `mqtt_log.png`：串口日志：WiFi 已连接、connect OK、subscribe OK、publish OK 序列

## 云端上云

- `mqttx_subscribe.png`：MQTTX 订阅 `envmonitor/up`，收到温湿度 JSON
- `mqttx_downlink.png`：云端下发 `led_on / led_off / beep_on / beep_off`，本地 LED / 蜂鸣器响应
