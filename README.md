# STM32 智能环境监测站（stm32-env-monitor）

基于 **STM32F103C8T6 + HAL 库 + Keil MDK5** 的嵌入式温湿度监测项目：本地 OLED 实时显示温湿度，按键在主界面 / 极值 / 设置三页间切换；超限由 LED 与蜂鸣器提示；经串口上报电脑，并通过 **ESP8266 手写 MQTT 报文**上传云平台；支持云端下行命令控制 LED/蜂鸣器，带 60s 心跳与断线自动重连。

> 方向：嵌入式 + 端侧 AI；主控 STM32F103C8T6，调试下载 ST-LINK（SWD）。
> 当前状态：**显示 → 切页 → 报警 → 串口上报 → 二进制帧协议 → SHT30 真实温湿度 → ESP8266 联网 + MQTT 上云（真机 6 轮 6/6，云端订阅收到温湿度 JSON）→ 云端下行命令（`led_on/led_off` 状态保持）+ 60s 心跳 + 断线自愈（关热点后自动重连并重新订阅）均已实物验收通过**；`beep_on/beep_off` 待蜂鸣器接线补测；温度预留 NTC 热敏电阻 ADC 兜底。

## 一、项目背景（解决什么现实问题）

实验室、工位或宿舍里的温湿度往往没有直观读数：靠人工不便连续观察，超限也不会主动提醒。本项目做一台**本地可交互的温湿度监测终端**：

- 现场通过 OLED 直接看到当前温湿度，不用接电脑；
- 单按键在「实时数据 / 历史极值 / 报警设置」三页间切换；
- 超过阈值时 LED + 蜂鸣器本地提示；
- 数据经串口上报电脑，并经 ESP8266 以 MQTT 上传云平台，实现远程查看；
- 云端可下发 `led_on / led_off / beep_on / beep_off` 命令，远程控制本地 LED 与蜂鸣器。

SHT30 已接入打通真实采集；ESP8266 已经 USART2 连上热点并完成 MQTT 上云。

## 系统框图

```mermaid
flowchart LR
    subgraph IN[输入侧]
        SHT[SHT30 温湿度<br/>I2C · 待接]
        NTC[NTC 热敏电阻<br/>ADC · 待接]
        KEY[按键 KEY<br/>GPIO · PA0]
    end
    subgraph MCU[STM32F103C8T6 · HAL]
        CORE[采集 → 状态机<br/>页面调度 / 报警判断]
    end
    subgraph OUT[输出侧]
        OLED[OLED 128×64<br/>I2C · PB8/PB9]
        LED[LED · PC13]
        BZ[蜂鸣器 · PB12]
        U1[USART1 → 电脑]
        ESP[ESP8266 · USART2<br/>→ 云平台]
    end
    SHT --> CORE
    NTC --> CORE
    KEY --> CORE
    CORE --> OLED
    CORE --> LED
    CORE --> BZ
    CORE --> U1
    CORE --> ESP
```

## 二、功能与进度

- [x] 工程骨架：Core/Src+Inc、Drivers、Hardware 组，Include Path 配置
- [x] GPIO 复习：LED 翻转 + 按键三态消抖状态机，按一次翻转一次
- [x] OLED 点亮：I2C1 硬件通信，`oled.c/oled.h`，屏幕显示标题与温湿度
- [x] OLED 浮点显示：`OLED_ShowFloat()` 整数 / 小数拆位，占位值每 500ms 局部刷新不闪
- [x] 按键切页状态机：主界面 / 极值 / 设置三页循环切换，按键扫描与 UI 调度解耦
- [x] 报警模块：双阈值迟滞判断，超限 LED 慢闪 + 蜂鸣器响，回落到恢复线解除；LED/蜂鸣器/迟滞状态机已实物验收
- [ ] NTC ADC 采温度 + 均值滤波（SHT30 到货前的兜底温度方案）
- [x] 串口上报：USART1 PA9/PA10，115200-8-N-1，`fputc` 重定向到 `huart1`；CH340 接线后串口助手已收到温湿度数据，实物验收通过
- [x] 串口二进制帧协议：`AA 55` 帧头 + LEN + CMD + DATA（温湿度 int16×10 小端）+ 累加和校验；`protocol.c/.h` 打包与状态机解包，上电自检打包/解包通过、校验失败可检出
- [ ] UART1 接收中断：NVIC 使能 + `USART1_IRQHandler` + 接收回调，下行命令字节喂入解包状态机（代码落地、0 Error；待串口助手 Hex 发帧实物验收）
- [x] SHT30 数字温湿度：I2C1 地址 0x44，单次高重复性命令 0x2C06，CRC8（poly 0x31 / init 0xFF）校验，原始值线性换算温湿度；哈气数值上升、报警联动，已实物验收
- [x] ESP8266 联网：USART2 PA2/PA3，AT 指令连 WiFi 热点拿 IP；裸 TCP 连 Broker 1883，已实物验收
- [x] 手写 MQTT 3.1.1 报文：STM32 端自行组 CONNECT / SUBSCRIBE / PUBLISH 报文（不依赖模组 MQTT 固件命令），云端 MQTTX 订阅 `envmonitor/up` 收到温湿度 JSON，已实物验收
- [ ] 下行命令 + 心跳保活 + 断线重连：`+IPD` 帧解析下行 PUBLISH 并回调本地动作，60s 周期 PINGREQ 心跳，检测 CLOSED 后自动重连；代码落地、0 Error 0 Warning，**暂未挂主循环**，待无线层稳定后真机回归

## 三、硬件清单与接线

| 模块 | 引脚 | 说明 |
|-|-|-|
| 板载 LED | PC13 | 推挽输出，共阳，**低电平点亮**，初始高电平（灭） |
| 按键 KEY | PA0 | 上拉输入，按下读低电平（RESET），20ms 消抖 |
| 调试 SWD | PA13=SWDIO，PA14=SWCLK | Serial Wire 下载调试 |
| OLED（SSD1306, I2C） | SCL=PB8，SDA=PB9，VCC=3.3V，GND=GND | I2C1 重映射，地址 0x3C（写地址 0x78） |
| 蜂鸣器（有源，低电平触发） | PB12 | 0 响 / 1 停，已接入验收 |
| 串口 USART1 | TX=PA9，RX=PA10 | 115200-8-N-1，TX/RX 交叉接 CH340，已接入验收 |
| NTC 温度（顶替） | PA1 ADC | 待接 |
| SHT30 温湿度 | SCL=PB8，SDA=PB9，VCC=3.3V，GND=GND，地址 0x44 | 与 OLED 并联同一组 I2C，已接入验收 |
| ESP8266-01S | USART2：TX=PA2(STM32→模组RX)，RX=PA3(模组TX→STM32) | 115200-8-N-1；模组 VCC 接 5V、共地；已接入验收 |

## 四、目录结构

```
EnvMonitor/
├── Core/            # CubeMX 生成：main.c、it.c、msp.c、初始化
├── Drivers/         # STM32 HAL 库 + CMSIS
├── Hardware/        # 自研驱动（按模块拆 .c/.h）
│   ├── led.c/led.h      # 板载 LED
│   ├── key.c/key.h      # 按键消抖状态机
│   ├── oled.c/oled.h    # SSD1306 OLED 驱动
│   ├── beep.c/beep.h    # 有源蜂鸣器（PB12）
│   ├── protocol.c/protocol.h  # 串口二进制帧协议打包/解包
│   ├── sht30.c/sht30.h      # SHT30 温湿度驱动（CRC8 + 换算）
│   ├── esp8266.c/esp8266.h  # ESP8266 AT 指令连 WiFi（USART2）
│   ├── mqtt.c/mqtt.h        # 手写 MQTT 3.1.1 报文：握手/订阅/发布/下行解析/心跳/重连
│   └── oled_font.h      # 8×16 ASCII 字库
├── MDK-ARM/        # Keil 工程（uvprojx/uvoptx/启动文件）
├── docs/           # 演示截图等图片资料
└── EnvMonitor.ioc  # CubeMX 配置
```

> 三页调度（`ui_task`、页面绘制函数）目前放在 `Core/Src/main.c`；页面增多后再拆为独立 `ui.c/ui.h`。

## 五、开发环境与构建

- 芯片：STM32F103C8T6，HSI 内部 8MHz，未开 PLL
- 固件包：STM32Cube FW_F1 V1.8.7
- 工具链：Keil MDK5，ST-LINK 下载
- 最新构建：**0 Error / 0 Warning**，占用 `Code=17128  RO-data=1832  RW-data=60  ZI-data=2060`（F103C8T6 64KB Flash / 20KB RAM）

**编译与下载步骤**：

1. 用 CubeMX 打开 `EnvMonitor.ioc` 生成代码（已生成，一般无需重跑）；
2. Keil MDK5 打开 `MDK-ARM/EnvMonitor.uvprojx`；
3. `F7`（Build）编译，确认 0 Error 0 Warning；
4. ST-LINK 接 SWD 四线：3.3V / GND / SWDIO(PA13) / SWCLK(PA14)，共地；
5. `F8`（Download）烧录；`BOOT0` 接 GND，下载后按 RESET 运行。

## 六、关键技术点（可展开讲）

- **按键三态消抖状态机**：`IDLE → CONFIRM → RELEASE`，20ms 消抖窗口，一次物理按下只产生一次 `KEY_PRESSED` 事件，避免连跳。
- **页面状态机**：用枚举 `PAGE_MAIN / PAGE_MAX / PAGE_SET` 记录当前页；按键扫描只负责产出事件，UI 调度按页码分发绘制，两者解耦；单键循环翻页 `(page + 1) % PAGE_NUM`。
- **双阈值迟滞报警状态机**：设报警线 `HIGH` 与恢复线 `BACK`（回差区间）；正常态任一超限即报警，报警态必须两项都回落到恢复线以下才解除，临界区间保持原状态，避免阈值附近反复响断。
- **printf 串口重定向**：重写 `fputc`，把标准输出的每个字符经 `HAL_UART_Transmit(&huart1,...)` 从 USART1 发出；开启 MicroLIB 后 `%f` 浮点可正常打印。
- **二进制帧协议**：固定帧头 `AA 55` 定界，LEN 指示数据域长度，CMD 区分命令，DATA 用 int16×10 小端传温湿度，末字节累加和校验；接收端用状态机逐字节找帧头→读长度→收数据→比对校验和，长度异常直接丢帧防越界。
- **I2C 硬件通信驱动 OLED**：处理 7 位地址、ACK 应答、`0x00`（命令）/ `0x40`（显存数据）控制字节，避免数据被误当命令解析导致花屏。
- **SHT30 数字传感器读取**：发单次测量命令 `0x2C06` → 延时等测量 → 读 6 字节（温度字+CRC、湿度字+CRC）；CRC8（poly 0x31、init 0xFF）逐字校验，通过后按 `T=-45+175·S/65535`、`RH=100·S/65535` 线性换算；读取失败保留上次值，不刷新显示。
- **OLED 显存局部刷新**：换页时清屏整页重绘；同一页只覆盖变化的数字位，不清屏重画，消除擦画间隙造成的闪屏。
- **模块化驱动**：LED / 按键 / OLED 各自独立 `.c/.h`，主循环只做调度，便于替换传感器和扩展功能。
- **手写 MQTT 3.1.1 报文**：模组固件不含 MQTT 封装命令，STM32 端按协议自行拼二进制帧——固定头（报文类型+剩余长度）→ 报文标识/版本/标志/KeepAlive → ClientID 长度+ID；`CONNECT 0x10`、`SUBSCRIBE 0x82`、`PUBLISH 0x30`、`PINGREQ 0xC0`；报文含 `0x00` 必须按长度原样二进制发送，不能当 C 字符串用 `strlen`。
- **TCP 透传 + 报文解耦**：AT 层只负责 `CIPSTART` 建 TCP、`CIPSEND=<长度>` 送二进制；MQTT 帧与 AT 应答分缓冲解析，`+IPD,<len>:<data>` 定位下行 PUBLISH，剥出主题与载荷后回调本地动作（`led_on/led_off/beep_on/beep_off` 映射到 PC13 与 PB12，已挂主循环，待真机验收）。
- **心跳保活与断线重连**：每 60s 发一次 PINGREQ 维持会话；`CLOSED`（且位于 `+IPD` 之前，排除载荷误判）判定离线；离线时先过 `ESP_IsWiFiReady()` 门控，再按 5/10/20/30s 递增退避重连（`CIPCLOSE` 清残留 → 建 TCP → 握手 → 订阅），连续 3 次失败重新 `CWJAP` 关联热点；发布连续 3 周期失败或心跳发送失败也会主动判离线。重连为阻塞式，最坏占住主循环数十秒，属裸机 super-loop 的取舍（详见 `docs` 台账 D10）。

## 七、踩坑记录（现象 → 原因 → 解决）

| 现象 | 原因 | 解决 |
|-|-|-|
| ST-LINK 连不上芯片 | SWD 两根线（SWDIO/PA13、SWCLK/PA14）未配或未接 | CubeMX 选 Serial Wire；四根线 3.3V/GND/SWDIO/SWCLK 接牢并共地 |
| 下载成功但程序不跑 | BOOT0 跳线帽未接 GND，进了串口下载模式 | BOOT0 套到 GND（0）侧，下载后按 RESET |
| 按键要按好几下才触发 | 消抖窗口 20ms，杜邦线短触接触不足 20ms | 按住约 1 秒再松；换弹性好的杜邦线/面包板孔 |
| 杜邦线插拔时通时断 | 廉价面包板簧片/线芯接触不良，半插就导通 | 线插到底、换孔换线；正式版用实体按键固定接线 |
| OLED 花屏/黑屏风险 | 漏发命令/数据控制字节，数据被当命令解析 | 命令前发 `0x00`，数据前发 `0x40` |
| 下载报 error 56 找不到 axf | 编译存在 Error，链接中断未生成固件 | 先在 Build Output 消灭编译 Error，链接成功才会生成 `.axf` |
| SHT30 读数固定、湿度异常偏低 | SCL/SDA 接反，I2C 处于半通信状态 | 核对 SCL→PB8、SDA→PB9，纠正后读数随环境实时变化 |
| 网页 MQTTX 一直 Reconnecting | 网页客户端只能走 WebSocket，不能直连裸 TCP 1883；HTTPS 页面只允许加密 `wss://` | 协议选 `wss://broker.emqx.io:8084/mqtt`；裸 TCP 1883 留给 STM32 端 |
| 误判「连接成功」实际未连上 | 老固件默认 ATE1 命令回显，回显行里含 `CONNECT` 子串被 `strstr` 假阳性命中 | 发 `ATE0` 关回显；握手以 CONNACK 二进制应答为准 |
| TCP 已建成却被判建连失败 | 模组 busy 时 CIPSTATUS 未回 `STATUS:3`，旧逻辑把 `STATUS:3` 当唯一判据而误否决 | 判据几经迭代，最终定为「等 `OK` 终态 + `CIPSTATUS` 必须 `STATUS:3`」（详见 `docs` 台账 D9）；CIPSTATUS 重试 4 次并留 busy 消退时间 |
| 串口只有 `AT probe: len=0`，模组一个字节都不回 | 底板 RX/TX 两根信号线错插到面包板 3.3V 电源轨 | 按 PA2→底板 RX、PA3→底板 TX 交叉重接，VCC 单独接 5V |
| `[MQTT] AT FAIL` / `ATE0 FAIL`，整轮连接直接放弃 | 启动阶段命令只给 1 次、1s 超时，失败即 `return 0`；join WiFi 后模组仍在 busy 窗口（同板 `ESP_Init` 的 AT 有 6 次重试，从未失败过） | 抽 `Mqtt_CmdRetry()`：AT 6 次 / ATE0 3 次 / CIPMUX 3 次；join WiFi 后延时提到 2500ms |
| 缓冲 `rx_len=0` 却命中 `busy`；或只收到 `K\r\n` 却判成命中 `OK` | `BufClear` 只清长度不清 `buf[0]`，`OnRxByte` 追加后不写 `'\0'`，`strstr` 读到上一轮旧数据尾部 | `BufClear` 同时置 `buf[0]=0`；`OnRxByte` 每次追加后补 `buf[len]=0` |
| CIPSTART 先报成功、随后 `STATUS:2`，下一轮直接 `ERROR` | 把 `CONNECT`（开始握手）当成已连上，500ms 后就查状态并发 `CIPCLOSE`，掐断进行中的握手、留下残留状态 | 等 `OK` 终态（10s）再查状态；`CIPSTATUS` 轮询 4 次必须 `STATUS:3`；终态结束才执行 CIPCLOSE |
| CIPSTART/CIPSEND 回 busy、link invalid | WiFi 刚 GOT IP 网络栈未就绪，命令连发被打断；或上次 TCP 残留未关 | AT 命令串行执行（官方），必须等上一条应答；JoinWiFi 后延时已提到 2500ms、命令间留延时；CIPSTART 前先发 `AT+CIPCLOSE` 清残留，失败重试 |
| SUBSCRIBE 后无 SUBACK、后续发布也失败 | 老固件回 `>` 后 UART 缓冲未就绪，立刻灌二进制易丢首字节；上一包 `OK >` 残留文本污染 SUBACK 二进制匹配 | `>` 后留约 10ms 再发二进制；等 SUBACK 前先清接收缓冲；以 `Recv N bytes` + `SEND OK` 判断协议栈是否发出 |
| 裸接模组 + CH340 3.3V 供电掉线 | 模组发射峰值电流不足 | 底板 VCC 接 5V、共地；STM32 板只靠 ST-LINK 供电时板上 5V 脚可能没电，需板载 USB 供 5V |
| 挂上 `Mqtt_Task` 后链路跑一阵就「无声死亡」 | Task 常驻后 AT 应答文本不再被每条命令复位，512 字节缓冲被 `OK` / `SEND OK` 填满，`OnRxByte` 之后静默丢弃所有新字节 | Task 每轮在无未完成 `+IPD` 时复位缓冲；`Mqtt_BufClear` 改为先解析 `+IPD` 再复位，避免连下行命令一起冲掉 |
| 判了 `CLOSED` 后每 500ms 重复判离线、无限重连 | 判离线只置标志、不清缓冲，旧的 `CLOSED` 一直留在缓冲里，重连成功又被它打回离线 | 判离线同时复位缓冲；并用位置判据——`CLOSED` 出现在 `+IPD` 之后属下行载荷内容，不算断线 |
| 重连把模组顶进 `busy`、`AT FAIL` 死循环 | WiFi 没拿到 IP 就每 2.5s 连发整套 AT 命令 | 新增 `ESP_IsWiFiReady()` 门控（未就绪一个命令都不发）+ 5/10/20/30s 递增退避；连续 3 次失败才重新 `CWJAP` |
| 云端 `led_on` 后 LED 只亮一下、0.5 秒自己灭 | 主循环正常态每轮无条件 `Led_Off()/Beep_Off()`，把云端刚设的状态当成"报警解除"抹掉，云端命令与报警逻辑优先级未定义 | 输出层改为三级优先级「报警 > 云端命令 > 默认静默」：回调记录 `led_cmd/beep_cmd` 期望值并立即执行一次，主循环按期望值维持 |

## 八、I2C 关键约定（速记）

- 两根线：SCL 时钟（主机出节拍）、SDA 数据
- 起始：SCL 高电平期间 SDA 高→低；停止：SCL 高电平期间 SDA 低→高
- 应答 ACK：第 9 个时钟 SDA 被拉低
- OLED 7 位地址 `0x3C`，写地址左移补 0 = `0x78`
- 控制字节：`0x00`=命令，`0x40`=显存数据

## 九、演示截图

> 待补（实物拍摄后放入 `docs/`）：主界面 / 极值页 / 设置页三页照片、报警联动、串口日志、云端 MQTTX 订阅收到温湿度 JSON、云端下发命令控制 LED/蜂鸣器。

## 十、后续规划

- 先稳定无线层（join WiFi 稳定拿 IP、模组不 busy/不回应答）；再给重连加就绪门控与退避，重新挂回主循环，完成下行命令 / 心跳保活 / 断线重连上板复测；
- NTC ADC 温度采集与均值滤波，作为温度兜底/对比方案；
- 端侧 AI 方向预留：在 MCU 侧做阈值自学习 / 异常温湿度识别。
