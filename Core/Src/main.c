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
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "usb_device.h"
#include "usbd_cdc_if.h"      /* CDC_Transmit_FS（diagTask 上报诊断计数器） */
#include "stream_buffer.h"    /* FreeRTOS StreamBuffer（USB CDC 接收桥到 micro-ROS transport_read） */

/* micro-ROS */
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/int32.h>
#include <rmw_microros/custom_transport.h>
#include "microros_allocators.h"   /* 板级 binding：FreeRTOS heap 接到 rcutils */
/* USB CDC transport 4 个回调（open/close/write/read），在 usb_cdc_transport.c */
extern bool usb_cdc_transport_open(struct uxrCustomTransport *transport);
extern bool usb_cdc_transport_close(struct uxrCustomTransport *transport);
extern size_t usb_cdc_transport_write(struct uxrCustomTransport *transport, const uint8_t *buf, size_t len, uint8_t *errcode);
extern size_t usb_cdc_transport_read(struct uxrCustomTransport *transport, uint8_t *buf, size_t len, int timeout, uint8_t *errcode);
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

UART_HandleTypeDef huart1;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for ledTask */
osThreadId_t ledTaskHandle;
const osThreadAttr_t ledTask_attributes = {
  .name = "ledTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for printTask03 */
osThreadId_t printTask03Handle;
const osThreadAttr_t printTask03_attributes = {
  .name = "printTask03",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};
/* USER CODE BEGIN PV */
/* USB CDC 接收 StreamBuffer：ISR 写（CDC_Receive_FS）、urosTask 读（transport_read）。
 * 容量 2048 字节，micro-ROS 单条消息通常 < 1KB。
 * 用 StreamBuffer 而非 MessageBuffer：uxr framing 读状态机以小步长（4~5 字节）
 * 反复调用 transport_read，MessageBuffer 整消息取语义会导致 len<消息时返回 0
 * 且不消费 → 数据卡死，握手无法建立（Task 9 调试定位的根因）。
 * StreamBuffer 是字节流，返回 min(可用, len)，与 uxr 契合。
 * 用 Static 分配：micro-ROS 早期 init 阶段 FreeRTOS heap 可能还没稳定，静态更可靠。 */
#define UROS_RX_MSGBUF_SIZE  2048
static uint8_t uros_rx_msgbuf_storage[UROS_RX_MSGBUF_SIZE + 1];
static StaticStreamBuffer_t uros_rx_msgbuf_static;
StreamBufferHandle_t g_rxMsgBuf;   /* transport_read 和 CDC_Receive_FS 共用 */

/* HAL 错误计数器：Error_Handler() 每被调用一次就 +1（非致命，仅诊断）。
 * 调试期可通过观察此值/LED 闪烁频率判断哪类 init 失败。
 * USB 未插时 USB init 会失败几次，计到几都正常，插上 USB 后归零不归零不影响系统运行。 */
volatile uint32_t g_error_handler_count = 0;

/* === Task 9 调试诊断计数器 ===
 * CDC_Receive_FS（USB 下行 ISR）每被调用一次：
 *   g_cdc_rx_calls++   （USB OUT 端点收到数据触发）
 *   g_cdc_rx_bytes += Len
 *   g_cdc_rx_drops++   （StreamBuffer 满，丢弃）
 * diagTask 每秒用 CDC_Transmit_FS 直接发回 host（绕过 micro-ROS 帧），
 * 即使 micro-ROS init 卡住也能看到这些值。
 * 判读：
 *   calls=0  → USB 下行中断根本没触发（接收武装/NVIC 问题）
 *   calls>0, bytes 合理 → 数据到了板子，问题在 StreamBuffer 或 transport_read
 *   drops>0  → StreamBuffer 溢出（uroTask 读太慢或 transport_read 阻塞） */
volatile uint32_t g_cdc_rx_calls = 0;
volatile uint32_t g_cdc_rx_bytes = 0;
volatile uint32_t g_cdc_rx_drops = 0;

/* === Task 9 调试 Phase 6：transport_read 计数器 ===
 * 定位 session 建立后卡死问题。support_init 成功（能收 STATUS），但
 * node_init 卡在 HEARTBEAT 重试（100ms 间隔）直到超时。
 * 关键二元判断：
 *   g_trd_calls=0   → support_init 后 transport_read 没再被调（uxr 读循环没驱动）
 *   g_trd_calls>0, g_trd_zero>0 → 被调了但 StreamBuffer 返回 0（下行又断了？）
 *   g_trd_calls>0, g_trd_bytes>0 → 读到了字节，但 uxr reliable stream 没接受 */
volatile uint32_t g_trd_calls = 0;   /* transport_read 被调用次数 */
volatile uint32_t g_trd_bytes = 0;   /* transport_read 累计返回字节数 */
volatile uint32_t g_trd_zero = 0;    /* transport_read 返回 0 的次数 */

/* urosTask：micro-ROS 主任务，1Hz 发 std_msgs/Int32 计数到 /counter。
 * 栈 8KB（rcl/rmw 调用深），优先级 Normal。 */
osThreadId_t urosTaskHandle;
const osThreadAttr_t urosTask_attributes = {
  .name = "urosTask",
  .stack_size = 2048 * 4,    /* 8192 字节 = 8KB */
  .priority = (osPriority_t) osPriorityNormal,
};

/* diagTask：Task 9 调试用。每秒用 CDC_Transmit_FS 直接发诊断计数器到 host。
 * 独立于 micro-ROS（不走 rmw），所以即使 urosTask 卡在 rclc_support_init，
 * 诊断也能发出来。agent verbose=6 会把这些字节当未知数据打 log。
 * 调试结束后可删除此任务。 */
osThreadId_t diagTaskHandle;
const osThreadAttr_t diagTask_attributes = {
  .name = "diagTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
void StartDefaultTask(void *argument);
void StartTask02(void *argument);
void StartTask03(void *argument);
void StartDiagTask(void *argument);   /* Task 9 调试任务 */
void StartUrosTask(void *argument);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* Enable the CPU Cache */

  /* Enable I-Cache---------------------------------------------------------*/
  SCB_EnableICache();

  /* Enable D-Cache---------------------------------------------------------*/
  SCB_EnableDCache();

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
  /* MX_RTC_Init();      本次不使用 RTC */
  /* MX_DCMI_Init();     本次不使用 DCMI（摄像头） */
  /* MX_DMA2D_Init();    本次不使用 DMA2D */
  /* MX_FMC_Init();      本次不使用 SDRAM */
  /* MX_QUADSPI_Init();  本次不使用 QSPI Flash */
  /* MX_SDMMC1_SD_Init(); */
  /* MX_SPI5_Init();     本次不使用硬件 SPI5 */
  MX_USART1_UART_Init();
  /* MX_LTDC_Init();     本次不使用 RGB 屏 */
  /* USER CODE BEGIN 2 */
  /* USB CDC 初始化（USBD_Init + CDC class + USBD_Start）。
   * Error_Handler 已改为非致命：USB 未插时 init 可能失败几次，
   * 但不再 __disable_irq+while(1) 冻住系统——FreeRTOS 照常启动，LED 照常闪。
   * 插上 USB 后由 CDC 中断驱动重新枚举。 */
  MX_USB_DEVICE_Init();
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* 创建 USB CDC 接收 StreamBuffer（静态分配，osKernelInitialize 之后、osKernelStart 之前）。
   * trigger level=1：USB 收到任意字节即唤醒阻塞的 transport_read。 */
  g_rxMsgBuf = xStreamBufferCreateStatic(UROS_RX_MSGBUF_SIZE,
                                         1,   /* trigger level：1 字节即唤醒 */
                                         uros_rx_msgbuf_storage,
                                         &uros_rx_msgbuf_static);
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of ledTask */
  ledTaskHandle = osThreadNew(StartTask02, NULL, &ledTask_attributes);

  /* creation of printTask03 */
  printTask03Handle = osThreadNew(StartTask03, NULL, &printTask03_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* creation of urosTask：micro-ROS 主任务，1Hz 发 std_msgs/Int32 到 /counter */
  urosTaskHandle = osThreadNew(StartUrosTask, NULL, &urosTask_attributes);
  /* diagTask 已禁用（Task 9 调试用，现已不需要）。
   * diagTask 用 CDC_Transmit_FS 发 ASCII，与 micro-ROS 的 transport_write 共用
   * 同一 USB CDC IN 端点和 TxState —— 两个任务并发调用 CDC_Transmit_FS 会导致：
   *   1) 输出字节交错：DIAG 的 ASCII 混进 XRCE 帧，破坏 framing
   *   2) TxState/SetTxBuffer 竞态：发送缓冲指针被覆盖，帧损坏
   * 这是 micro-ROS 经典坑。握手通了之后必须禁用，否则 session 后续报文会乱。 */
  /* diagTaskHandle = osThreadNew(StartDiagTask, NULL, &diagTask_attributes); */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  __HAL_RCC_SYSCFG_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();
  __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  *
  * NOTE: HSI48 必须在此使能 —— USB OTG_FS 外设时钟源被 usbd_conf.c 配置为
  * RCC_USBCLKSOURCE_HSI48，但 HAL_RCCEx_PeriphCLKConfig 只切换时钟多路复用器，
  * 不会自行启动 HSI48 振荡器。若此处不打开 HSI48，USB PHY 没有有效 48MHz 时钟，
  * D+ 上拉拉不起来，PC 端完全看不到任何 USB 设备（连"未知设备"都没有）。
  * 这是 CubeMX 已知坑：勾选 USB 时钟源 HSI48 后，RCC 振荡器列表里 HSI48 也要勾上。 */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE|RCC_OSCILLATORTYPE_LSE|RCC_OSCILLATORTYPE_HSI48;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 5;
  RCC_OscInitStruct.PLL.PLLN = 192;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_2;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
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
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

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
  __HAL_RCC_GPIOI_CLK_ENABLE();
  __HAL_RCC_GPIOK_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOJ_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/* === Task 9 调试：StartDiagTask ===
 * 每秒用 USB CDC 直接发诊断计数器到 host（绕过 micro-ROS 帧）。
 * 即使 urosTask 卡在 rclc_support_init，这个任务也能跑，
 * host 端 agent -v 6 会把这些 ASCII 字节当作未知数据打印出来。
 * 判读 g_cdc_rx_calls：
 *   =0  → USB 下行中断没触发（NVIC/接收武装问题）
 *   >0  → 数据到了板子，问题在 StreamBuffer/transport_read
 * 调试结束后删除此任务 + USER CODE BEGIN PV 的 diagTask 声明。 */
void StartDiagTask(void *argument)
{
  (void)argument;
  char buf[128];
  extern USBD_HandleTypeDef hUsbDeviceFS;
  /* 等 USB 枚举完成 */
  for (int i = 0; i < 100 && hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED; i++) {
    osDelay(50);
  }
  osDelay(500);   /* 给 host 一点时间 */

  for (uint32_t tick = 0;; tick++) {
    int n = snprintf(buf, sizeof(buf),
        "DIAG t=%lu calls=%lu bytes=%lu drops=%lu errh=%lu\r\n",
        (unsigned long)tick,
        (unsigned long)g_cdc_rx_calls,
        (unsigned long)g_cdc_rx_bytes,
        (unsigned long)g_cdc_rx_drops,
        (unsigned long)g_error_handler_count);
    /* CDC_Transmit_FS 可能返回 BUSY（micro-ROS 正在发），重试几次 */
    for (int retry = 0; retry < 5; retry++) {
      if (CDC_Transmit_FS((uint8_t *)buf, (uint16_t)n) == USBD_OK) break;
      osDelay(5);
    }
    osDelay(1000);
  }
}

/* Retarget printf to USART1 (overrides weak __io_putchar in syscalls.c) */
int __io_putchar(int ch)
{
  HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
  return ch;
}

/* ===================== micro-ROS 任务 =====================
 * 初始化 micro-ROS（USB CDC custom transport + FreeRTOS allocator + rmw init），
 * 创建 node + publisher，1Hz 发 std_msgs/Int32 递增计数到 /counter。
 *
 * 数据流：
 *   rcl_publish → libmicroros CDR 序列化 → usb_cdc_transport_write → CDC_Transmit_FS → USB → Agent → ROS2
 *
 * 初始化失败处理：printf 报错 + 死循环（但不禁中断，不挂其他任务）。
 */
void StartUrosTask(void *argument)
{
  (void)argument;

  /* 等 USB CDC 枚举稳定（USB DEVICE 已在 main 里 init，这里再给点时间） */
  osDelay(500);

  /* 1) 设置 micro-ROS 的 custom transport：把 USB CDC 的 4 个回调注册给 rmw。
   *    framing=true：CDC 是面向字节流的，需要 XRCE framing 来界定消息边界。 */
  rmw_ret_t ret = rmw_uros_set_custom_transport(
      true,    /* framing */
      NULL,    /* args（传给 open 回调，我们不用） */
      usb_cdc_transport_open,
      usb_cdc_transport_close,
      usb_cdc_transport_write,
      usb_cdc_transport_read);
  if (ret != RMW_RET_OK) {
    printf("[uros] set_custom_transport FAIL (ret=%ld)\r\n", (long)ret);
    for (;;) { osDelay(1000); }
  }
  printf("[uros] custom transport (USB CDC) registered.\r\n");

  /* 2) rclc 支持 + 节点 init（用 FreeRTOS heap 的 allocator） */
  rcl_allocator_t allocator = get_rcutils_allocator();
  rclc_support_t support;
  rcl_ret_t rcl_ret = rclc_support_init(&support, 0, NULL, &allocator);
  if (rcl_ret != RCL_RET_OK) {
    printf("[uros] support_init FAIL (ret=%ld)\r\n", (long)rcl_ret);
    /* Phase 6：micro-ROS 已停，可独占 USB 上报诊断计数器（无并发污染） */
    for (;;) {
      char db[160];
      int n = snprintf(db, sizeof(db),
          "FAIL support_init ret=%ld | ISR calls=%lu bytes=%lu drops=%lu | READ calls=%lu bytes=%lu zero=%lu\r\n",
          (long)rcl_ret,
          (unsigned long)g_cdc_rx_calls, (unsigned long)g_cdc_rx_bytes, (unsigned long)g_cdc_rx_drops,
          (unsigned long)g_trd_calls, (unsigned long)g_trd_bytes, (unsigned long)g_trd_zero);
      for (int r = 0; r < 5; r++) { if (CDC_Transmit_FS((uint8_t *)db, (uint16_t)n) == USBD_OK) break; osDelay(5); }
      osDelay(1000);
    }
  }

  rcl_node_t node = rcl_get_zero_initialized_node();
  rcl_ret = rclc_node_init_default(&node, "catopr_uros_node", "", &support);
  if (rcl_ret != RCL_RET_OK) {
    printf("[uros] node_init FAIL (ret=%ld)\r\n", (long)rcl_ret);
    /* Phase 6：micro-ROS 已停，独占 USB 上报诊断计数器 */
    for (;;) {
      char db[160];
      int n = snprintf(db, sizeof(db),
          "FAIL node_init ret=%ld | ISR calls=%lu bytes=%lu drops=%lu | READ calls=%lu bytes=%lu zero=%lu\r\n",
          (long)rcl_ret,
          (unsigned long)g_cdc_rx_calls, (unsigned long)g_cdc_rx_bytes, (unsigned long)g_cdc_rx_drops,
          (unsigned long)g_trd_calls, (unsigned long)g_trd_bytes, (unsigned long)g_trd_zero);
      for (int r = 0; r < 5; r++) { if (CDC_Transmit_FS((uint8_t *)db, (uint16_t)n) == USBD_OK) break; osDelay(5); }
      osDelay(1000);
    }
  }
  printf("[uros] node 'catopr_uros_node' created.\r\n");

  /* 3) 创建 publisher：发布 std_msgs/Int32 到 /counter */
  rcl_publisher_t publisher = rcl_get_zero_initialized_publisher();
  rcl_ret = rclc_publisher_init_default(
      &publisher, &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
      "/counter");
  if (rcl_ret != RCL_RET_OK) {
    printf("[uros] publisher_init FAIL (ret=%ld)\r\n", (long)rcl_ret);
    /* Phase 6：micro-ROS 已停，独占 USB 上报诊断计数器 */
    for (;;) {
      char db[160];
      int n = snprintf(db, sizeof(db),
          "FAIL publisher_init ret=%ld | ISR calls=%lu bytes=%lu drops=%lu | READ calls=%lu bytes=%lu zero=%lu\r\n",
          (long)rcl_ret,
          (unsigned long)g_cdc_rx_calls, (unsigned long)g_cdc_rx_bytes, (unsigned long)g_cdc_rx_drops,
          (unsigned long)g_trd_calls, (unsigned long)g_trd_bytes, (unsigned long)g_trd_zero);
      for (int r = 0; r < 5; r++) { if (CDC_Transmit_FS((uint8_t *)db, (uint16_t)n) == USBD_OK) break; osDelay(5); }
      osDelay(1000);
    }
  }
  printf("[uros] publisher /counter (std_msgs/Int32) ready.\r\n");

  /* 4) 主循环：1Hz 发递增计数 */
  std_msgs__msg__Int32 msg;
  msg.data = 0;
  for (;;)
  {
    rcl_ret = rcl_publish(&publisher, &msg, NULL);
    if (rcl_ret != RCL_RET_OK) {
      printf("[uros] publish FAIL (ret=%ld, data=%d)\r\n", (long)rcl_ret, (int)msg.data);
    } else {
      printf("[uros] pub /counter = %d\r\n", (int)msg.data);
    }
    msg.data++;
    osDelay(1000);   /* 1Hz */
  }
}
/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN 5 */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartTask02 */
/**
* @brief Function implementing the ledTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask02 */
void StartTask02(void *argument)
{
  /* USER CODE BEGIN StartTask02 */
  /* Toggle PC13 (board LED) at ~1Hz */
  for(;;)
  {
    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    osDelay(500);
  }
  /* USER CODE END StartTask02 */
}

/* USER CODE BEGIN Header_StartTask03 */
/**
* @brief Function implementing the printTask03 thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask03 */
void StartTask03(void *argument)
{
  /* USER CODE BEGIN StartTask03 */
  /* Print a heartbeat line on USART1 once per second */
  for(;;)
  {
    printf("FreeRTOS running on FK743M5-XIH6, tick=%lu\r\n",
           (unsigned long)osKernelGetTickCount());
    osDelay(1000);
  }
  /* USER CODE END StartTask03 */
}

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0xC0000000;
  MPU_InitStruct.Size = MPU_REGION_SIZE_32MB;
  MPU_InitStruct.SubRegionDisable = 0x0;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_FULL_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_ENABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_NOT_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_HFNMI_PRIVDEF);

}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6) {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* 改为非致命：不再 __disable_irq + while(1)（原 CubeMX 默认实现会冻住整个系统，
   * 导致 LED 不闪、FreeRTOS 不启动——调试期 USB 未插时 USB init 失败即触发）。
   * 现在只计数 + 返回，让调用者继续往下走。这样：
   *   - USB 未插时 USB init 失败几次但不影响 FreeRTOS 启动（LED 照常闪）
   *   - 后续 USB 插上后由 CDC 中断驱动重新枚举
   * 生产期若需要严格错误处理，可在此恢复 __disable_irq+while(1) 或加复位逻辑。 */
  extern volatile uint32_t g_error_handler_count;   /* 定义在 USER CODE BEGIN PV */
  g_error_handler_count++;
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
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
