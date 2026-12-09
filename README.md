# STM32 智能环境监测站（stm32-env-monitor）

基于 **STM32F103C8T6 + HAL 库 + Keil MDK5** 的温湿度监测项目：采集温湿度 → OLED 显示 → 按键切页 → 超限报警 → 串口上报 → ESP8266 上云。

> 方向：嵌入式 + 端侧 AI；主控 STM32F103C8T6，调试下载 ST-LINK（SWD）。

## 一、项目流程（7 步）

`SHT30 温湿度采集 → SSD1306 OLED 显示 → 按键切页 → LED/蜂鸣器报警 → 串口上报电脑 → ESP8266 上传云平台`

缺件到货前先走兜底轨道：温度用 NTC 热敏电阻 ADC 顶替，湿度留占位；上云为延伸功能。

## 二、硬件清单与接线

| 模块 | 引脚 | 说明 |
|-|-|-|
| 板载 LED | PC13 | 推挽输出，共阳，**低电平点亮**，初始高电平（灭） |
| 按键 KEY | PA0 | 上拉输入，按下读低电平（RESET），20ms 消抖 |
| 调试 SWD | PA13=SWDIO，PA14=SWCLK | Serial Wire 下载调试 |
| OLED（SSD1306, I2C） | SCL=PB8，SDA=PB9，VCC=3.3V，GND=GND | I2C1 重映射，地址 0x3C（写地址 0x78） |
| 蜂鸣器（有源，低电平触发） | PB12 | 0 响 / 1 停（待接） |
| 串口 USART1 | TX=PA9，RX=PA10 | 115200-8-N-1，TX/RX 交叉接 CH340（待接） |
| NTC 温度（顶替） | PA1 ADC | 待接 |
| SHT30 温湿度 | I2C 同组 PB8/PB9，地址 0x44 | 缺件，到货接入 |
| ESP8266-01S | USART2：TX=PA2，RX=PA3 | 缺件，到货接入 |

## 三、当前进度

- [x] 工程骨架：Core/Src+Inc、Drivers、Hardware 组，Include Path 配置
- [x] GPIO 复习：LED 翻转 + 按键三态消抖状态机，按一次翻转一次
- [x] OLED 点亮：I2C1 硬件通信，`oled.c/oled.h`，屏幕显示 `Hello STM32`
- [ ] OLED 浮点刷新显示（温湿度数值，局部刷新不闪）
- [ ] 按键切页状态机（主界面 / 极值 / 设置）
- [ ] 报警模块：阈值 + 迟滞，LED 闪 + 蜂鸣器响
- [ ] NTC ADC 采温度 + 均值滤波
- [ ] 串口 printf 重定向 + 上报帧协议
- [ ] SHT30 数字温湿度（带 CRC8）
- [ ] ESP8266 AT 指令联网 + MQTT 上报

## 四、目录结构

```
EnvMonitor/
├── Core/            # CubeMX 生成：main.c、it.c、msp.c、初始化
├── Drivers/         # STM32 HAL 库 + CMSIS
├── Hardware/        # 自研驱动（按模块拆 .c/.h）
│   ├── led.c/led.h      # 板载 LED
│   ├── key.c/key.h      # 按键消抖状态机
│   ├── oled.c/oled.h    # SSD1306 OLED 驱动
│   └── oled_font.h      # 8×16 ASCII 字库
├── MDK-ARM/        # Keil 工程（uvprojx/uvoptx/启动文件）
└── EnvMonitor.ioc  # CubeMX 配置
```

## 五、开发环境

- 芯片：STM32F103C8T6，HSI 内部 8MHz，未开 PLL
- 固件包：STM32Cube FW_F1 V1.8.7
- 工具链：Keil MDK5（V5.32），ST-LINK 下载
- 构建：F7 编译 0 Error 0 Warning，F8 下载

## 六、踩坑记录（现象 → 原因 → 解决）

| 现象 | 原因 | 解决 |
|-|-|-|
| ST-LINK 连不上芯片 | SWD 两根线（SWDIO/PA13、SWCLK/PA14）未配或未接 | CubeMX 选 Serial Wire；四根线 3.3V/GND/SWDIO/SWCLK 接牢并共地 |
| 下载成功但程序不跑 | BOOT0 跳线帽未接 GND，进了串口下载模式 | BOOT0 套到 GND（0）侧，下载后按 RESET |
| 按键要按好几下才触发 | 消抖窗口 20ms，杜邦线短触接触不足 20ms | 按住约 1 秒再松；换弹性好的杜邦线/面包板孔 |
| 杜邦线插拔时通时断 | 廉价面包板簧片/线芯接触不良，半插就导通 | 线插到底、换孔换线；正式版用实体按键固定接线 |
| OLED 花屏/黑屏风险 | 漏发命令/数据控制字节，数据被当命令解析 | 命令前发 `0x00`，数据前发 `0x40` |
| OLED 方向竖排 | 屏体段/扫描方向映射差异 | 调初始化命令 `0xA1/0xA0`、`0xC8/0xC0` 组合（待优化） |

## 七、I2C 关键约定（速记）

- 两根线：SCL 时钟（主机出节拍）、SDA 数据
- 起始：SCL 高电平期间 SDA 高→低；停止：SCL 高电平期间 SDA 低→高
- 应答 ACK：第 9 个时钟 SDA 被拉低
- OLED 7 位地址 `0x3C`，写地址左移补 0 = `0x78`
- 控制字节：`0x00`=命令，`0x40`=显存数据
