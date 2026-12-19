/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "led.h"
#include "key.h"
#include "oled.h"
#include "beep.h"
#include "protocol.h"
#include "sht30.h"
#include "esp8266.h"
#include "mqtt.h"
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* 三个页面编号：枚举给数字起名，避免裸写 0/1/2 */
typedef enum {
    PAGE_MAIN = 0,   /* 主界面：实时温湿度 */
    PAGE_MAX,        /* 极值：最高/最低温湿度（占位） */
    PAGE_SET,        /* 设置：报警阈值（占位） */
    PAGE_NUM         /* 页面总数，固定放最后，用来取模 */
} PageId_t;

static PageId_t page_idx = PAGE_MAIN;  /* 当前在哪一页，上电默认主界面 */
static uint8_t ui_redraw = 1;          /* 1=整页重绘；0=只局部刷新数字 */
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* 报警阈值：HIGH=报警线，BACK=恢复线（回差内保持原状态）*/
#define TEMP_ALARM_HIGH   30.0f   /* 温度 ≥ 30℃ 报警 */
#define TEMP_ALARM_BACK   28.0f   /* 温度 ≤ 28℃ 才解除（回差 2℃）*/
#define HUMI_ALARM_HIGH   70.0f   /* 湿度 ≥ 70% 报警 */
#define HUMI_ALARM_BACK   65.0f   /* 湿度 ≤ 65% 才解除（回差 5%）*/
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
static uint8_t alarm_flag = 0;   /* 0=正常，1=报警中，上电先正常 */
static uint8_t led_cmd  = 0;     /* 云端命令期望的 LED 状态：0=灭，1=亮（主循环维持，报警优先） */
static uint8_t beep_cmd = 0;     /* 云端命令期望的蜂鸣器状态：0=停，1=响 */
static volatile uint8_t cmd_echo_flag = 0;   /* 1=有待回显的下行命令，主循环顶层打印 */
static char     cmd_echo_buf[16];            /* 待回显的命令文本 */
static uint16_t cmd_cnt = 0;                 /* 累计收到的有效命令数（验收对账用） */
static uint8_t rx_byte = 0;                    /* USART1 单次中断收到的一个字节 */
static uint8_t rx2_byte = 0;                   /* USART2 单次中断收到的一个字节（ESP8266） */
static ProtoFrame_t rx_frame;                   /* 解析完成的一帧 */
static volatile uint8_t rx_frame_ready = 0;    /* 1=中断收到完整一帧，待主循环处理 */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* 主界面：标签 + 数字 */
static void Draw_Main(float temp, float humi)
{
    OLED_ShowString(1, 1, "Env Monitor");
    OLED_ShowString(2, 1, "Temp:");
    OLED_ShowChar(2, 12, 'C');
    OLED_ShowString(3, 1, "Humi:");
    OLED_ShowChar(3, 12, '%');
    OLED_ShowFloat(2, 7, temp, 2, 1);
    OLED_ShowFloat(3, 7, humi, 2, 1);
}

/* 极值页：占位，等统计最高/最低后接真实值 */
static void Draw_Max(void)
{
    OLED_ShowString(1, 1, "Max / Min");
    OLED_ShowString(2, 1, "T: -- / --");
    OLED_ShowString(3, 1, "H: -- / --");
}

/* 设置页：占位，等报警阈值确定后接真实值 */
static void Draw_Set(void)
{
    OLED_ShowString(1, 1, "Settings");
    OLED_ShowString(2, 1, "Temp ALM: 30 C");
    OLED_ShowString(3, 1, "Humi ALM: 70 %");
}

static void ui_task(float temp, float humi)
{
    /* 切页才清屏整页重画；同页内数字变化不清屏，避免闪 */
    if (ui_redraw)
    {
        OLED_Clear();
        switch (page_idx)
        {
            case PAGE_MAIN: Draw_Main(temp, humi); break;
            case PAGE_MAX:  Draw_Max(); break;
            case PAGE_SET:  Draw_Set(); break;
        }
        ui_redraw = 0;   /* 重绘完成，把标志清掉 */
    }

    /* 同页内：只局部刷新实时数字（目前只有主界面有实时值） */
    if (page_idx == PAGE_MAIN)
    {
        OLED_ShowFloat(2, 7, temp, 2, 1);
        OLED_ShowFloat(3, 7, humi, 2, 1);
    }
}

/* 登记一条待回显的下行命令。
 * 为什么不在回调里直接 printf：
 * 1) 回调可能从 Mqtt_Publish → Mqtt_TcpSendData → Mqtt_BufClear → Mqtt_ParseDownFrame 的深处触发，
 *    此时栈上已压了 pkt[256] + cmd[64]，总栈仅 1KB，再进 printf 有溢出风险；
 * 2) 即使用 printf 打出来，也会被每 2.5s 一行 publish OK 与每 0.5s 一帧二进制协议帧立刻冲走，肉眼抓不到。
 * 统一交主循环顶层打印：栈最浅、时序稳定，且带累计序号可自证。 */
static void Cmd_Echo(const char *text)
{
    strncpy(cmd_echo_buf, text, sizeof(cmd_echo_buf) - 1);
    cmd_echo_buf[sizeof(cmd_echo_buf) - 1] = '\0';
    cmd_echo_flag = 1;
    cmd_cnt++;
}

/* 云端下行命令回调：mqtt 解析出主题 + 载荷后调用，按载荷映射到本地动作。
 * 约定载荷（主题 envmonitor/cmd）：led_on / led_off / beep_on / beep_off
 * 注意：这里只记录"云端期望状态"并立即执行一次，真正维持由主循环输出层负责——
 * 主循环每 500ms 有报警输出语句，若只在这里点一下，0.5 秒后就会被报警逻辑的
 * Led_Off()/Beep_Off() 抹掉（实测 led_on 只亮一下即灭）。 */
void Mqtt_OnDownPayload(const char *topic, const char *payload)
{
    if (strcmp(topic, MQTT_TOPIC_DOWN) != 0) return;

    if (strcmp(payload, "led_on") == 0)
    {
        led_cmd = 1;
        Led_On();
        Cmd_Echo("led_on");
    }
    else if (strcmp(payload, "led_off") == 0)
    {
        led_cmd = 0;
        Led_Off();
        Cmd_Echo("led_off");
    }
    else if (strcmp(payload, "beep_on") == 0)
    {
        beep_cmd = 1;
        Beep_On();
        Cmd_Echo("beep_on");
    }
    else if (strcmp(payload, "beep_off") == 0)
    {
        beep_cmd = 0;
        Beep_Off();
        Cmd_Echo("beep_off");
    }
    else
    {
        Cmd_Echo(payload);   /* 未识别命令也回显，便于排查发了什么 */
    }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  OLED_Init();
  OLED_ShowString(1, 1, "Env Monitor");

  /* 帧协议自检：打包一帧 → 逐字节喂回解包，校验应通过 */
  {
    uint8_t frame[16];
    ProtoFrame_t frame_rx;
    uint16_t flen = Protocol_PackTempHumi(frame, 25.3f, 56.0f);
    uint8_t res = PROTO_PARSE_NONE;
    for (uint16_t i = 0; i < flen; i++)
    {
        res = Protocol_ParseByte(frame[i], &frame_rx);
    }
    printf("[PROTO] self-test pack/parse: %s (cmd=%d len=%d)\r\n",
           res == PROTO_PARSE_OK ? "OK" : "FAIL", frame_rx.cmd, frame_rx.len);

    /* 故意改坏数据域第 0 字节再解包，应判校验失败 */
    frame[4] ^= 0xFF;
    res = PROTO_PARSE_NONE;
    for (uint16_t i = 0; i < flen; i++)
    {
        res = Protocol_ParseByte(frame[i], &frame_rx);
    }
    printf("[PROTO] self-test bad-checksum: %s\r\n",
           res == PROTO_PARSE_BAD_SUM ? "DETECTED" : "MISS");
  }

  /* 启动 USART1 中断接收：来一个字节就进一次接收回调 */
  HAL_UART_Receive_IT(&huart1, &rx_byte, 1);

  /* 启动 USART2 中断接收：对接 ESP8266（PA2=TX, PA3=RX） */
  HAL_UART_Receive_IT(&huart2, &rx2_byte, 1);

  /* ESP8266 联网：探活 → 设 Station → 连 WiFi（调试阶段阻塞等待，结果经 USART1 打印） */
  if (ESP_Init())
  {
    printf("[ESP] init OK\r\n");
    if (ESP_JoinWiFi(ESP_WIFI_SSID, ESP_WIFI_PWD))
    {
      printf("[ESP] join WiFi OK\r\n");

      /* WiFi 刚拿到 IP，模组内部网络栈（路由/ARP）和 AT 接口都还在忙；
       * 2500ms：实测 1500ms 时后续 AT/ATE0 会撞 busy 导致整轮连接失败 */
      HAL_Delay(2500);

      /* WiFi 已连通：连接 MQTT Broker 并订阅下行主题 */
      if (Mqtt_Connect())
      {
        printf("[MQTT] connect OK\r\n");
        if (Mqtt_Subscribe())
        {
          printf("[MQTT] subscribe OK\r\n");
        }
        else
        {
          printf("[MQTT] subscribe FAIL\r\n");
        }
      }
      else
      {
        printf("[MQTT] connect FAIL\r\n");
      }
    }
    else
    {
      printf("[ESP] join WiFi FAIL\r\n");
    }
  }
  else
  {
    printf("[ESP] init FAIL\r\n");
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	/* 1) 按键扫描：按下才翻一页 */
    if (Key_Scan() == KEY_PRESSED)
    {
        page_idx = (PageId_t)((page_idx + 1) % PAGE_NUM);  /* 循环翻页：0→1→2→0，强转回枚举类型 */
        ui_redraw = 1;                          /* 通知 UI：整页重绘 */
    }

    /* 2) 读取 SHT30 真实温湿度；static 保留上次值，读取失败不刷新 */
    static float temp = 25.0f, humi = 50.0f;
    (void)SHT30_Read(&temp, &humi);

    /* 3) 报警状态机：双阈值迟滞判断 */
    if (alarm_flag == 0)
    {
        /* 正常态：任一超限 → 进入报警 */
        if (temp >= TEMP_ALARM_HIGH || humi >= HUMI_ALARM_HIGH)
        {
            alarm_flag = 1;
        }
    }
    else
    {
        /* 报警态：两个都回落到恢复线以下 → 解除 */
        if (temp <= TEMP_ALARM_BACK && humi <= HUMI_ALARM_BACK)
        {
            alarm_flag = 0;
        }
    }

    /* 4) 输出层：优先级 报警 > 云端命令 > 默认静默。
     *    报警态：LED 慢闪 + 蜂鸣器响（安全优先，云端命令不覆盖告警）；
     *    正常态：按云端命令记住的期望状态输出，不再无条件熄灭——
     *    否则云端刚点亮的 LED 会在下一轮被这里的 Led_Off() 抹掉（实测现象：亮一下即灭）。 */
    if (alarm_flag)
    {
        Led_Toggle();
        Beep_On();
    }
    else
    {
        if (led_cmd)  Led_On();  else Led_Off();
        if (beep_cmd) Beep_On(); else Beep_Off();
    }

    /* 5) 页面调度：画当前页 */
    ui_task(temp, humi);

    /* 6) 串口上报：二进制协议帧（经 USART1 发给电脑/云端解析） */
    uint8_t tx_buf[16];
    uint16_t tx_len = Protocol_PackTempHumi(tx_buf, temp, humi);
    HAL_UART_Transmit(&huart1, tx_buf, tx_len, HAL_MAX_DELAY);

    /* 6.5) MQTT 链路维护（500ms 一次）：
     *      在线 → 检测 CLOSED、解析 +IPD 下行命令、每 60s 发 PINGREQ 心跳；
     *      离线 → WiFi 就绪门控 + 递增退避（5/10/20/30s）自动重连，连续 3 次失败重新 CWJAP。
     *      注：重连内部是阻塞的，最坏一次会占住主循环数十秒，属裸机 super-loop 的取舍（台账 D10）。 */
    Mqtt_Task();

    /* 6.6) 周期上报：每 5 轮（约 2.5s）发布一次温湿度 JSON 到 envmonitor/up。 */
    static uint8_t pub_cnt = 0;
    if (++pub_cnt >= 5)
    {
        pub_cnt = 0;
        /* 链路未就绪（未握手成功）则跳过本轮发布：不在坏链路上持续发 CIPSEND 轰炸模组，
         * 避免把 AT 状态机顶进 busy（依据：ESP-AT 命令线性处理，busy 时不响应新命令）。 */
        if (Mqtt_IsConnected())
        {
            char json[96];
            snprintf(json, sizeof(json), "{\"temp\":%.1f,\"humi\":%.1f}", temp, humi);
            if (Mqtt_Publish(json))
            {
                printf("[MQTT] publish OK: %s\r\n", json);
            }
            else
            {
                printf("[MQTT] publish FAIL\r\n");
            }
        }
    }

    /* 6.7) 下行命令回显：统一在主循环顶层打印（栈最浅、时序稳定），带累计序号便于对账。
     *      只打一次，打完清标志；命令本身已在回调里立即执行，这里只负责留痕。 */
    if (cmd_echo_flag)
    {
        cmd_echo_flag = 0;
        printf("[MQTT] >>> CMD %s (total %d) <<<\r\n", cmd_echo_buf, (int)cmd_cnt);
    }

    /* 7) 处理中断收到的下行命令帧（中断只置标志，这里才做解析后的动作） */
    if (rx_frame_ready)
    {
        rx_frame_ready = 0;
        printf("[UART] rx cmd=0x%02X len=%d\r\n", rx_frame.cmd, rx_frame.len);
        /* 后续按 cmd 分发：查询状态 / 设置阈值等命令 */
    }

    HAL_Delay(500);
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function（对接 ESP8266：PA2=TX, PA3=RX）
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : LED_Pin */
  GPIO_InitStruct.Pin = LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : KEY_Pin */
  GPIO_InitStruct.Pin = KEY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(KEY_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* 蜂鸣器 PB12：有源低电平触发（0 响 / 1 停），上电默认停响=高电平 */
  HAL_GPIO_WritePin(BEEP_GPIO_Port, BEEP_Pin, GPIO_PIN_SET);
  GPIO_InitStruct.Pin = BEEP_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(BEEP_GPIO_Port, &GPIO_InitStruct);
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/* printf 重定向：把 printf 输出的每个字符经 USART1(PA9) 发出 */
int fputc(int ch, FILE *f)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
    return ch;
}

/* USART1 接收完成回调：中断里只喂字节、存结果、置标志，重活放主循环 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        uint8_t res = Protocol_ParseByte(rx_byte, &rx_frame);
        if (res == PROTO_PARSE_OK)
        {
            rx_frame_ready = 1;        /* 完整一帧，通知主循环处理 */
        }
        /* 校验失败（BAD_SUM）：当前先忽略，可在此累加错误计数 */
        HAL_UART_Receive_IT(&huart1, &rx_byte, 1);  /* 重新挂接收，准备下一字节 */
    }
    else if (huart->Instance == USART2)
    {
        /* ESP8266 回上来的字节：同时喂给 ESP 驱动和 MQTT 驱动缓存，再重新挂接收 */
        ESP_OnRxByte(rx2_byte);
        Mqtt_OnRxByte(rx2_byte);
        HAL_UART_Receive_IT(&huart2, &rx2_byte, 1);
    }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
