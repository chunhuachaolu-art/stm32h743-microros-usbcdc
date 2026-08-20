# catopr_uros 实现计划：STM32H743 走通 micro-ROS 链路（首期）

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在 STM32H743XIH6 核心板（FK743M5-XIH6）上跑通"H743 → USB CDC（PA11/PA12）→ 上位机 micro-ROS Agent → ROS2 topic"链路：FreeRTOS 的 `urosTask` 以 1Hz 发布 `std_msgs/Int32` 到 `/counter`，上位机 `ros2 topic echo /counter` 持续看到递增数字。

**Architecture:** 以已跑通的 `743freertos`（FreeRTOS + HAL + 时钟 480MHz + USART1 + LED PC13）为基座复制成 `catopr_uros`（沿用 catopr 项目"复制基座 + 删 .ioc 手维护"的成熟模式），删去本次不用的外设（DCMI/LTDC/FMC/QSPI/SDMMC/SPI5/DMA2D/RTC），新增 USB_OTG_FS（Device）+ USB_DEVICE（CDC），手动嵌入虚拟机交叉编译的 `libmicroros.a`（ARM Cortex-M7），自写 USB CDC custom transport 把 CDC 收发桥到 micro-ROS 的 transport 回调。

**Tech Stack:** STM32H743 (Cortex-M7, 480MHz), STM32CubeIDE + ARM-GCC（MCU ARM GCC toolchain `com.st.stm32cube.ide.mcu.gnu.managedbuild`），HAL 库，FreeRTOS (CMSIS-RTOS V2, heap_4, newlib-reentrant strategy 4)，USB OTG FS 全速 + USB_DEVICE CDC，micro-ROS（micro_ros_stm32cubemx 库），上位机 VirtualBox Ubuntu 22.04 + ROS2 Humble + micro-ROS Agent (serial)。

**关键约束：**
- USB 中断（`OTG_FS_IRQn`）抢占优先级必须 ≥ `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY`(=5)，即设为 **6**（否则 ISR 里调 `xMessageBufferSendFromISR` 会 HardFault）
- micro-ROS 需要 FreeRTOS 堆 ≥ 64KB（`configTOTAL_HEAP_SIZE` 从基座的 24576 改到 65536）
- USB DMA 缓冲必须在 RAM_D2（0x30000000，USB OTG 的 DMA 不能访问 DTCM/ITCM），并配 MPU Non-Cacheable 防 D-Cache 一致性问题
- `urosTask` 栈 ≥ 8KB（rcl/rmw 调用栈深）
- 首期**不接摄像头/屏幕**，只走通 micro-ROS 链路（dummy Int32 心跳）

**参考工程路径：**
- 基座：`743freertos/`（已验证的 FreeRTOS + HAL + 时钟 + LED + USART1；无 USB）
- 实施起点：`catopr_empty_bak/`（用户指定的空壳；本计划把基座复制进来覆盖之，工程名重命名为 `catopr_uros`）
- micro-ROS 板支持库：虚拟机 `~/micro_ros_stm32cubemx/`（首次需 `git clone` + `bash extra/{fetch,build}_micro_ros.sh`）
- 规格文档：`docs/superpowers/specs/2026-07-27-catopr-uros-design.md`

---

## 文件结构

`catopr_uros` 工程最终结构（基座 743freertos 复制后调整）：

```
catopr_uros/
├── .cproject / .project / .settings/                  ← 从 743freertos 复制，改工程名 + include path + libmicroros
├── catopr_uros.launch                                  ← 从 743freertos.launch 复制改名
├── STM32H743XIHX_FLASH.ld / .ld_RAM                    ← 从 743freertos 复制（一致）
├── Core/
│   ├── Inc/  main.h, FreeRTOSConfig.h, stm32h7xx_hal_conf.h, stm32h7xx_it.h
│   ├── Src/  main.c(含 StartUrosTask), stm32h7xx_hal_msp.c, stm32h7xx_hal_timebase_tim.c,
│   │         stm32h7xx_it.c, syscalls.c, sysmem.c, system_stm32h7xx.c, freertos.c(空 hook stub)
│   ├── Startup/ startup_stm32h743xihx.s
│   └── ThreadSafe/ newlib_lock_glue.c, stm32_lock.h
├── Drivers/
│   ├── CMSIS/  STM32H7xx_HAL_Driver/                   ← 从 743freertos 复制
│   └── micro_ros_stm32cubemx/                          ← 手动嵌入
│       ├── core/src/
│       │   ├── custom_transports.c                     ← 模板（板级 transport 注册）
│       │   ├── usb_cdc_transport.c                     ← 自己写的 USB CDC binding（§spec 4.6）
│       │   ├── microros_allocators.c                   ← 模板默认（用 FreeRTOS heap）
│       │   └── microros_time.c                         ← 模板默认（HAL_GetTick）
│       └── microros_static/
│           ├── include/                                ← 虚拟机交叉编译产出（拷过来）
│           └── library/libmicroros.a                   ← 虚拟机交叉编译产出（拷过来）
├── USB_DEVICE/                                         ← CubeMX 生成 / 手搬 USB CDC
│   ├── App/usb_device.c
│   └── Target/usbd_cdc_if.c                            ← 在此改 CDC_Receive_FS → MessageBuffer
└── Middlewares/
    ├── Third_Party/FreeRTOS/Source/...                 ← 从 743freertos 复制
    └── ST/STM32_USB_Device_Library/                    ← CubeMX 生成 / 手搬 USB 设备栈
```

**不搬入**（本次非目标）：`Drivers/User/`（lcd/touch/flappy_bird/catopr 摄像头三件套全不搬），`Drivers/STM32H7xx_HAL_Driver/Src/` 里的 `stm32h7xx_hal_dcmi.c`、`stm32h7xx_hal_ltdc.c`、`stm32h7xx_hal_dma2d.c`、`stm32h7xx_hal_qspi.c`、`stm32h7xx_hal_sd.c`、`stm32h7xx_hal_sram.c`、`stm32h7xx_hal_sdram.c`、`stm32h7xx_hal_nand.c`、`stm32h7xx_hal_nor.c`、`stm32h7xx_hal_fmc.c`、`stm32h7xx_ll_fmc.c`、`stm32h7xx_ll_sdmmc.c`、`stm32h7xx_ll_delayblock.c`（这些外设本次不用，删 .c 让编译更快，hal_conf 里对应宏注释掉即可）。

---

## Task 1：以 743freertos 为基座，复制并改名为 catopr_uros

**说明：** 用户指定的 `catopr_empty_bak/` 是空裸机壳（无 .ioc、无 Core/Drivers/Middlewares、无 HAL、无 FreeRTOS）。直接用它会逼着我们手搬 HAL 树和 FreeRTOS，工作量和风险都远超复制一个已跑通的工程。沿用 `catopr` 当初的成熟做法：把 743freertos 整树复制进 `catopr_uros/`（在 `catopr_empty_bak` 旁新建一份），保留 743freertos 的 FreeRTOS 框架/时钟/HAL/USART1/LED，后续 Task 再删多余外设 + 加 USB CDC。

**Files:**
- Create: `catopr_uros/`（从 `743freertos/` 整树复制，工程名改 `catopr_uros`）
- 保留 `catopr_empty_bak/`（用户原备份，作为最坏情况下的回退点，本 Task 不动它）

- [ ] **Step 1：把 743freertos 整树复制成 catopr_uros（不含 Debug 构建产物）**

```bash
cd "F:/BaiduNetdiskDownload/反客STM32H743XIH6核心板（PCB型号FK743M5-XIH6）"
mkdir -p catopr_uros
cp -r 743freertos/. catopr_uros/
# 删 743freertos 带过来的 Debug 构建产物（避免路径残留导致 CubeIDE 刷新冲突）
rm -rf catopr_uros/Debug
```
验证：`ls catopr_uros/Core/Src/main.c`、`ls catopr_uros/Drivers/STM32H7xx_HAL_Driver/Inc`、`ls catopr_uros/Middlewares/Third_Party/FreeRTOS/Source/tasks.c` 三者都存在。

- [ ] **Step 2：改 Eclipse 工程名为 catopr_uros**

编辑 `catopr_uros/.project`，把 `<name>743freertos</name>` 改成 `<name>catopr_uros</name>`：

```bash
cd "F:/BaiduNetdiskDownload/反客STM32H743XIH6核心板（PCB型号FK743M5-XIH6）"
sed -i 's#<name>743freertos</name>#<name>catopr_uros</name>#' catopr_uros/.project
```
验证：`grep -o '<name>[^<]*</name>' catopr_uros/.project` 输出 `<name>catopr_uros</name>`。

- [ ] **Step 3：删掉 .ioc 和 .mxproject（沿用 catopr"手维护、不依赖 CubeMX 重生成"模式）**

catopr 实践证明：删 .ioc 后，工程由 .cproject + 源码完全定义，不会被 CubeMX 意外重生成（特别重要，因为本计划要手写 USB CDC 代码到 CubeMX 生成的文件里，重生成会覆盖）。

```bash
cd "F:/BaiduNetdiskDownload/反客STM32H743XIH6核心板（PCB型号FK743M5-XIH6）/catopr_uros"
rm -f 743freertos.ioc .mxproject
```
验证：`ls catopr_uros/*.ioc catopr_uros/.mxproject 2>&1` 报 "No such file"（已删除）。

- [ ] **Step 4：把 launch 文件改名并改内部引用**

```bash
cd "F:/BaiduNetdiskDownload/反客STM32H743XIH6核心板（PCB型号FK743M5-XIH6）/catopr_uros"
mv 743freertos.launch catopr_uros.launch
# 改 launch 文件里的工程名、elf 路径、log 路径
sed -i 's#743freertos#catopr_uros#g' catopr_uros.launch
```
验证：`grep -c '743freertos' catopr_uros.launch` 输出 `0`；`grep -c 'catopr_uros' catopr_uros.launch` ≥ 5（PROJECT_ATTR、PROGRAM_NAME、log 路径等都改了）。

- [ ] **Step 5：改 .cproject 里的工程名引用**

743freertos 的 .cproject 在 `buildPath="${workspace_loc:/743freertos}/Debug"` 等位置硬编码了旧工程名。改成 catopr_uros：

```bash
cd "F:/BaiduNetdiskDownload/反客STM32H743XIH6核心板（PCB型号FK743M5-XIH6）/catopr_uros"
sed -i 's#743freertos#catopr_uros#g' .cproject
```
验证：`grep -c '743freertos' .cproject` 输出 `0`。

> 说明：`.cproject` 里链接器脚本路径 `${workspace_loc:/${ProjName}/STM32H743XIHX_FLASH.ld}` 用的是 `${ProjName}` 宏（不是硬编码名），改工程名后会自动指向 catopr_uros，无需再动。

- [ ] **Step 6：编译验证基座复制成功（此时还是 743freertos 的内容，应能过）**

在 STM32CubeIDE：File → Import → Existing Projects into Workspace，选 `catopr_uros` 目录，导入。然后 Project → Clean，Project → Build。
预期：0 error（基座是已验证的工程，复制后改个名不应出问题）。若有报错，多半是 .cproject 里某个 `743freertos` 残留没改干净——回到 Step 5 检查。

---

## Task 2：删去本次不用的外设初始化

743freertos 的 main.c 初始化了 RTC/DCMI（已注释）/DMA2D/FMC/QUADSPI/SDMMC1（已注释）/SPI5（已注释）/USART1/LTDC（已注释）。本次 micro-ROS 链路只用 GPIO + USART1 + USB，把其余 MX_*_Init 调用全注释掉，并删 Drivers/User（LCD/touch/flappy_bird）。

**Files:**
- Modify: `catopr_uros/Core/Src/main.c`（main 函数里的 MX_*_Init 调用）
- Delete: `catopr_uros/Drivers/User/`（整目录）

- [ ] **Step 1：注释掉 main() 中本次不用的外设初始化调用**

定位 `catopr_uros/Core/Src/main.c` 中 `MX_GPIO_Init()` 之后的几行（约 179-190 行，与 743freertos 行号一致）：
```c
  MX_GPIO_Init();
  MX_RTC_Init();
  /* MX_DCMI_Init(); */
  MX_DMA2D_Init();
  MX_FMC_Init();            /* SDRAM（板载） */
  MX_QUADSPI_Init();        /* QSPI Flash（板载 W25Q64） */
  /* MX_SDMMC1_SD_Init(); */
  /* MX_SPI5_Init(); */
  MX_USART1_UART_Init();
  /* MX_LTDC_Init(); */
```
改为（只保留 GPIO 和 USART1，其余全注释）：
```c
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
```
> USB_OTG_FS / USB_DEVICE 的 MX_*_Init 会在 Task 4 加入。

- [ ] **Step 2：删 lcdTask（StartLcdTask）相关代码**

lcdTask 在 743freertos 里跑 Flappy Bird，catopr_uros 不需要。删除以下 main.c 内容：
- `USER CODE BEGIN Includes` 区里的 `#include "flappy_bird.h"`、`#include "lcd_spi_169.h"`、`#define LCD_USE_OS_DELAY`、`#include "xpt2046.h"`、`#include "touch_calib.h"`、`#ifdef LCD_SHOW_CHINESE` 整块（连同里面的 `#include "lcd_zh_gbk.h"`）。
- `USER CODE BEGIN PV` 区里的 `osThreadId_t lcdTaskHandle;` 和 `const osThreadAttr_t lcdTask_attributes = {...};` 整块。
- `USER CODE BEGIN RTOS_THREADS` 区里的 `lcdTaskHandle = osThreadNew(StartLcdTask, NULL, &lcdTask_attributes);`。
- `USER CODE BEGIN 4` 区里的整个 `void StartLcdTask(void *argument){...}` 函数。

> 保留 `defaultTask`（StartDefaultTask）、`ledTask`（StartTask02，PC13 心跳）、`printTask03`（StartTask03，USART1 心跳）这三个任务——它们是验证 FreeRTOS 起没起来的活指标。

- [ ] **Step 3：删 Drivers/User 整目录（LCD/触摸/flappy_bird，本次全不用）**

```bash
cd "F:/BaiduNetdiskDownload/反客STM32H743XIH6核心板（PCB型号FK743M5-XIH6）/catopr_uros"
rm -rf Drivers/User
```
验证：`ls Drivers/User 2>&1` 报 "No such file"。

- [ ] **Step 4：删 .cproject 里 `../Drivers/User/Inc` include path**

743freertos 的 .cproject 在 includepaths 段（Debug + Release 两处）都有 `../Drivers/User/Inc`。删 Drivers/User 后这个 path 失效，编译会警告找不到 path。删之：

```bash
cd "F:/BaiduNetdiskDownload/反客STM32H743XIH6核心板（PCB型号FK743M5-XIH6）/catopr_uros"
# 删 includepaths 段里 name="../Drivers/User/Inc" 的整行 listOptionValue
grep -c 'Drivers/User/Inc' .cproject
```
预期输出 ≥ 2（Debug + Release 各一处）。用文本编辑器打开 .cproject，找到所有 `<listOptionValue ... name="../Drivers/User/Inc"/>` 整行删除（共 2 处，分别在 Debug 和 Release 的 includepaths option 内）。

> 注：也可以保留这两行 include path——存在但不存在的路径，CubeIDE 只会警告不会 error。但删干净更整洁。

- [ ] **Step 5：在 stm32h7xx_hal_conf.h 里注释掉本次不用的 HAL 模块**

编辑 `catopr_uros/Core/Inc/stm32h7xx_hal_conf.h`。找到以下 #define，前面加 `/*` 后面加 `*/`（注释掉）：
```c
#define HAL_DCMI_MODULE_ENABLED
#define HAL_DMA2D_MODULE_ENABLED
#define HAL_SDRAM_MODULE_ENABLED
#define HAL_LTDC_MODULE_ENABLED
#define HAL_QSPI_MODULE_ENABLED
#define HAL_RTC_MODULE_ENABLED
#define HAL_SD_MODULE_ENABLED
#define HAL_SPI_MODULE_ENABLED
#define HAL_MDMA_MODULE_ENABLED
```
保留启用：
```c
#define HAL_MODULE_ENABLED
#define HAL_CORTEX_MODULE_ENABLED
#define HAL_RCC_MODULE_ENABLED
#define HAL_GPIO_MODULE_ENABLED
#define HAL_DMA_MODULE_ENABLED
#define HAL_FLASH_MODULE_ENABLED
#define HAL_EXTI_MODULE_ENABLED
#define HAL_PWR_MODULE_ENABLED
#define HAL_UART_MODULE_ENABLED
#define HAL_TIM_MODULE_ENABLED
#define HAL_HSEM_MODULE_ENABLED
#define HAL_I2C_MODULE_ENABLED
```
> USB 相关的 `HAL_PCD_MODULE_ENABLED`（USB Device）和 `HAL_HCD_MODULE_ENABLED`（USB Host）本来在 743freertos 就是注释的，Task 4 会启用 `HAL_PCD_MODULE_ENABLED`。

- [ ] **Step 6：删 Drivers/STM32H7xx_HAL_Driver/Src 里本次不用的 HAL 源文件**

```bash
cd "F:/BaiduNetdiskDownload/反客STM32H743XIH6核心板（PCB型号FK743M5-XIH6）/catopr_uros/Drivers/STM32H7xx_HAL_Driver/Src"
rm -f stm32h7xx_hal_dcmi.c stm32h7xx_hal_dma2d.c stm32h7xx_hal_ltdc.c stm32h7xx_hal_ltdc_ex.c \
      stm32h7xx_hal_qspi.c stm32h7xx_hal_sd.c stm32h7xx_hal_sd_ex.c \
      stm32h7xx_hal_sram.c stm32h7xx_hal_sram_ex.c stm32h7xx_hal_nand.c stm32h7xx_hal_nor.c \
      stm32h7xx_hal_sdram.c stm32h7xx_hal_fmc.c stm32h7xx_hal_fmc_ll.c \
      stm32h7xx_ll_fmc.c stm32h7xx_ll_sdmmc.c stm32h7xx_ll_delayblock.c \
      stm32h7xx_hal_rtc.c stm32h7xx_hal_rtc_ex.c stm32h7xx_hal_spi.c stm32h7xx_hal_spi_ex.c \
      stm32h7xx_hal_mdma.c
```
验证：`ls stm32h7xx_hal_dcmi.c stm32h7xx_hal_ltdc.c 2>&1` 报 "No such file"；`ls stm32h7xx_hal.c stm32h7xx_hal_cortex.c stm32h7xx_hal_rcc.c stm32h7xx_hal_gpio.c stm32h7xx_hal_dma.c stm32h7xx_hal_uart.c` 都还存在（保留的核心 HAL 模块）。

> 保留 USB 相关的 `stm32h7xx_hal_pcd.c` / `stm32h7xx_hal_pcd_ex.c`（在 743freertos 里已存在但 hal_conf 没启用，本次 Task 4 启用它们）。

- [ ] **Step 7：编译验证（删减后基座仍能过）**

STM32CubeIDE：Project → Clean，Project → Build。
预期：0 error。常见报错及处理：
- `'lcd_spi_169.h' file not found` → Step 2 没删干净 main.c 顶部 include，回去补。
- `StartLcdTask undeclared` → Step 2 没删 `lcdTaskHandle = osThreadNew(StartLcdTask, ...)`，回去补。
- `flappy_bird.h not found` → Step 2 没删 `#include "flappy_bird.h"`，回去补。
- `HAL_DCMI_Init undefined`（若误删了 hal_conf 但保留调用）→ 检查 Step 1 注释是否完整。

---

## Task 3：调整 FreeRTOSConfig（堆 64KB、栈 1024、加 USB ISR 兼容项）

micro-ROS 内部消息/节点缓冲远大于 LCD demo，需把堆从基座的 24576 提到 65536。

**Files:**
- Modify: `catopr_uros/Core/Inc/FreeRTOSConfig.h`

- [ ] **Step 1：把 configTOTAL_HEAP_SIZE 从 24576 改为 65536**

定位 `catopr_uros/Core/Inc/FreeRTOSConfig.h` 约第 74 行：
```c
#define configTOTAL_HEAP_SIZE                    ((size_t)24576)
```
改为：
```c
/* catopr_uros: micro-ROS 内部消息/节点/rmw 缓冲远大于 LCD demo，需 64KB。
 * 注意：.ioc 已删除（Task 1），CubeMX 不会重生成覆盖本值。 */
#define configTOTAL_HEAP_SIZE                    ((size_t)65536)
```

- [ ] **Step 2：把 configMINIMAL_STACK_SIZE 从 512 改为 1024**

定位约第 70 行：
```c
#define configMINIMAL_STACK_SIZE                 ((uint16_t)512)
```
改为：
```c
#define configMINIMAL_STACK_SIZE                 ((uint16_t)1024)
```
> rcl/rmw 调用栈较深，FreeRTOS Idle/TIMER 任务也走这个最小栈，1024 words（4KB）更稳。

- [ ] **Step 3：确认 configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5（不改，但要核对）**

定位约第 147 行：
```c
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY   5
```
保持 5 不变。Task 4 里 USB 中断优先级会设为 6（≥5 才能调 `xMessageBufferSendFromISR`）。

- [ ] **Step 4：在 USER CODE BEGIN Defines 区加 configUSE_NEWLIB_REENTRANT（catopr 已验证必要）**

若 FreeRTOSConfig.h 末尾的 `USER CODE BEGIN Defines` 区还没有 `configUSE_NEWLIB_REENTRANT`（743freertos 已有，复制过来应保留），确认存在：
```c
/* USER CODE BEGIN Defines */
#define configUSE_NEWLIB_REENTRANT 1
/* USER CODE END Defines */
```
若已存在（复制 743freertos 应带着），跳过此步。

- [ ] **Step 5：编译验证**

STM32CubeIDE Build。
预期：0 error（只改了两个数字）。

---

## Task 4：新增 USB OTG FS + USB DEVICE CDC

这是首期最关键的一步：让 H743 上电后枚举成 USB CDC 虚拟串口。USB 中断优先级必须设为 6（≥ FreeRTOS 阈值 5）。

> **重要策略**：743freertos 没启用 USB，没有 CubeMX 生成的 USB 代码。我们**不靠 CubeMX 生成**（Task 1 已删 .ioc），而是**手搬 ST 官方 USB Device 库 + 手写 USB_OTG_FS MSP/Init/IRQ**。ST 的 USB Device 库（Middlewares/ST/STM32_USB_Device_Library）和 HAL PCD 驱动（stm32h7xx_hal_pcd.c）在 743freertos 的 Drivers/STM32H7xx_HAL_Driver/Src 里已经有源文件，只需要：①在 hal_conf 启用 HAL_PCD，②把 USB Device Library 中间件源码搬进 Middlewares/ST/，③手写 MX_USB_OTG_FS_PCD_Init + HAL_PCD_MspInit + USB CDC 初始化入口，④在 stm32h7xx_it.c 加 OTG_FS_IRQHandler。

**Files:**
- Create: `catopr_uros/USB_DEVICE/App/usb_device.c`
- Create: `catopr_uros/USB_DEVICE/Target/usbd_cdc_if.c`、`usbd_desc.c`、`usbd_conf.c`
- Create: `catopr_uros/USB_DEVICE/App/usb_device.h`
- Create: `catopr_uros/USB_DEVICE/Target/usbd_cdc_if.h`、`usbd_desc.h`、`usbd_conf.h`
- Create: `catopr_uros/Middlewares/ST/STM32_USB_Device_Library/...`（USB Device Core + CDC Class）
- Modify: `catopr_uros/Core/Inc/stm32h7xx_hal_conf.h`（启用 HAL_PCD_MODULE_ENABLED）
- Modify: `catopr_uros/Core/Src/main.c`（加 MX_USB_OTG_FS_PCD_Init 调用 + PCD_HandleTypeDef + MspInit）
- Modify: `catopr_uros/Core/Src/stm32h7xx_it.c`（加 OTG_FS_IRQHandler）
- Modify: `catopr_uros/Core/Src/stm32h7xx_hal_msp.c`（加 HAL_PCD_MspInit 配 PA11/PA12 + USB 时钟）
- Modify: `catopr_uros/.cproject`（加 USB_DEVICE / Middlewares 到 sourceEntries，加 include path）

> **替代路径（强烈推荐）**：与其手搬上百行 USB 代码，**更稳的做法是临时用 CubeMX 生成一份"参考 USB CDC 工程"**——新建一个临时 ioc（任意工程名），只配 USB_OTG_FS=Device + USB_DEVICE=CDC，让 CubeMX 生成所有 USB_*.* 文件和 Init/MSP/IRQ 代码，然后把这些文件复制进 catopr_uros 并适配。这样能拿到 ST 官方测试过的代码，避免手写 USB 描述符/枚举时序出错。
>
> 本 Task 给出**手搬路径**的完整步骤，但 Step 0 会先建议走 CubeMX 临时工程参考路径——若用户接受，Step 1-N 的工作量会大幅减少。

- [ ] **Step 0（推荐路径）：用 CubeMX 生成参考 USB CDC 工程，再搬文件**

在 STM32CubeMX 里 New Project → MCU STM32H743XIH6 → 配置：
- Connectivity → USB_OTG_FS → Mode = **Device Only**（确认 PA11=D+, PA12=D- 自动分配）
- Middleware → USB_DEVICE → For IP PCD, Class = **Communication Device Class (Virtual Port Com)**
- Project Manager → Project Name = `usb_cdc_ref`，Toolchain = STM32CubeIDE → GENERATE CODE

把生成的 `usb_cdc_ref/` 里以下文件复制进 catopr_uros（覆盖同名时按 USB 相关优先）：
- `USB_DEVICE/` 整目录 → `catopr_uros/USB_DEVICE/`
- `Middlewares/ST/STM32_USB_Device_Library/` 整目录 → `catopr_uros/Middlewares/ST/STM32_USB_Device_Library/`
- `Core/Src/stm32h7xx_hal_msp.c` 里 `HAL_PCD_MspInit` 函数体 → 合并到 `catopr_uros/Core/Src/stm32h7xx_hal_msp.c`
- `Core/Src/stm32h7xx_it.c` 里 `OTG_FS_IRQHandler` → 合并到 `catopr_uros/Core/Src/stm32h7xx_it.c`
- `Core/Src/main.c` 里 `MX_USB_OTG_FS_PCD_Init` 函数体 + `hUsbDeviceFS` 外部声明 + `PCD_HandleTypeDef hpcd_USB_OTG_FS` 全局变量 + `MX_USB_DEVICE_Init` 调用 → 合并到 catopr_uros 对应位置

验证：`ls catopr_uros/USB_DEVICE/App/usb_device.c catopr_uros/USB_DEVICE/Target/usbd_cdc_if.c catopr_uros/Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Src/usbd_cdc.c` 三者都存在。

> 完成 Step 0 后跳到 Step 7（编译验证）。下面 Step 1-6 是**不依赖 CubeMX 的手搬路径**，仅在用户拒绝用 CubeMX 时执行。

- [ ] **Step 1（手搬路径，可选）：在 hal_conf 启用 HAL_PCD**

编辑 `catopr_uros/Core/Inc/stm32h7xx_hal_conf.h`。找到注释的：
```c
/* #define HAL_PCD_MODULE_ENABLED */
```
改为：
```c
#define HAL_PCD_MODULE_ENABLED
```
保留 `HAL_HCD_MODULE_ENABLED` 注释状态（本次不用 Host）。

- [ ] **Step 2（手搬路径，可选）：搬入 USB Device Library 中间件**

ST 的 USB Device Library 不在 743freertos 里（743freertos 没用 USB）。需要从 STM32CubeH7 官方固件包（`STM32Cube_FW_H7_V1.11.2/Middlewares/ST/STM32_USB_Device_Library/`）或一个 CubeMX 生成的参考工程里搬。

```bash
cd "F:/BaiduNetdiskDownload/反客STM32H743XIH6核心板（PCB型号FK743M5-XIH6）/catopr_uros"
mkdir -p Middlewares/ST/STM32_USB_Device_Library
# 从 CubeH7 固件包或参考工程拷（路径按你的实际环境调整）
# cp -r /path/to/STM32Cube_FW_H7_V1.11.2/Middlewares/ST/STM32_USB_Device_Library/. Middlewares/ST/STM32_USB_Device_Library/
```
预期结构（搬完后）：
```
Middlewares/ST/STM32_USB_Device_Library/
├── Class/
│   ├── CDC/
│   │   ├── Inc/usbd_cdc.h
│   │   └── Src/usbd_cdc.c
│   └── CDC_RNDIS/...（可选，本次不用）
└── Core/
    ├── Inc/usbd_core.h, usbd_ctlreq.h, usbd_def.h, usbd_ioreq.h
    └── Src/usbd_core.c, usbd_ctlreq.c, usbd_ioreq.c
```
验证：`ls Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_core.c Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Src/usbd_cdc.c` 都存在。

- [ ] **Step 3（手搬路径，可选）：创建 USB_DEVICE/App 和 Target 目录，写入 CDC 用户代码**

在 `catopr_uros/USB_DEVICE/App/usb_device.c` 写入 USB Device 初始化入口（调 USBD_Init + USBD_CDC_RegisterInterface + USBD_Start）。在 `catopr_uros/USB_DEVICE/Target/usbd_cdc_if.c` 写入 CDC 接口（`CDC_Init_FS` / `CDC_DeInit_FS` / `CDC_Control_FS` / `CDC_Receive_FS`，其中 Receive_FS 留 USER CODE 钩子供 Task 5 改）。在 `usbd_desc.c` 写入 USB 描述符（VID/PID/String）。在 `usbd_conf.c` 写入 USBD 平台层（USBD_LL_Init 调 HAL_PCD_Init、USBD_LL_Delay 等）。

> 这一步代码量大（约 800-1000 行），且必须和 ST USB Device Library 版本严格对齐。**强烈建议走 Step 0 的 CubeMX 参考路径**，避免手写错位。

- [ ] **Step 4（手搬路径，可选）：在 stm32h7xx_hal_msp.c 加 HAL_PCD_MspInit**

在 `catopr_uros/Core/Src/stm32h7xx_hal_msp.c` 末尾加入（配 PA11/PA12 AF10_OTG_FS + USB 时钟）：
```c
void HAL_PCD_MspInit(PCD_HandleTypeDef* hpcd)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* 使能 USB OTG FS 时钟 */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_USB2_OTG_FS_CLK_ENABLE();   /* H743 的 USB OTG FS 时钟 */
  /* PA11 (DM) / PA12 (DP) 复用为 OTG_FS */
  GPIO_InitStruct.Pin = GPIO_PIN_11 | GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF10_OTG2_FS;   /* H743 用 OTG2_FS（USB2） */
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  /* 配 USB OTG FS 中断（抢占优先级 6，≥ configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY=5） */
  HAL_NVIC_SetPriority(OTG_FS_IRQn, 6, 0);
  HAL_NVIC_EnableIRQ(OTG_FS_IRQn);
}
```
> 注意：H743XIH6 有两个 USB OTG：USB1 (HS) 和 USB2 (FS)。**核心板 FK743M5-XIH6 板载的 USB1 接的是 USB2 OTG FS**（PA11/PA12）。时钟宏名 `__HAL_RCC_USB2_OTG_FS_CLK_ENABLE()`，AF 编号 `GPIO_AF10_OTG2_FS`。务必核对原理图 `4.原理图和机械尺寸/` 里的 USB 接的是哪个 USB 端口。

- [ ] **Step 5（手搬路径，可选）：在 stm32h7xx_it.c 加 OTG_FS_IRQHandler**

在 `catopr_uros/Core/Src/stm32h7xx_it.c` 的 `USER CODE BEGIN 1` 区加入：
```c
/* USER CODE BEGIN 1 */
extern PCD_HandleTypeDef hpcd_USB_OTG_FS;

void OTG_FS_IRQHandler(void)
{
  HAL_PCD_IRQHandler(&hpcd_USB_OTG_FS);
}
/* USER CODE END 1 */
```

- [ ] **Step 6（手搬路径，可选）：在 main.c 加 MX_USB_OTG_FS_PCD_Init + MX_USB_DEVICE_Init**

在 `catopr_uros/Core/Src/main.c`：
- 全局变量区（USER CODE BEGIN PD）加：`PCD_HandleTypeDef hpcd_USB_OTG_FS;`
- main() 里 MX_USART1_UART_Init() 之后加（USER CODE BEGIN 2 区）：
```c
  MX_USB_OTG_FS_PCD_Init();   /* USB OTG FS 外设初始化 */
  MX_USB_DEVICE_Init();        /* USB Device CDC 栈初始化 + USBD_Start */
```
- 在 USER CODE BEGIN 4 区加 `MX_USB_OTG_FS_PCD_Init` 函数体（配 hpcd_USB_OTG_FS.Init 字段）。

> 完整 `MX_USB_OTG_FS_PCD_Init` 字段（FS 全速、DMA 启用、FIFO 大小等）以 CubeMX 生成的 usb_cdc_ref 工程为准（Step 0）。

- [ ] **Step 7：在 .cproject 加 USB 源码路径到 sourceEntries + include path**

编辑 `catopr_uros/.cproject`。

sourceEntries 段（Debug config，约第 82-86 行）原本是：
```xml
<sourceEntries>
    <entry flags="VALUE_WORKSPACE_PATH|RESOLVED" kind="sourcePath" name="Core"/>
    <entry flags="VALUE_WORKSPACE_PATH|RESOLVED" kind="sourcePath" name="Middlewares"/>
    <entry flags="VALUE_WORKSPACE_PATH|RESOLVED" kind="sourcePath" name="Drivers"/>
</sourceEntries>
```
`Middlewares` 已含 `Middlewares/Third_Party/FreeRTOS`，但要新增 `Middlewares/ST/STM32_USB_Device_Library`——只要它落在 `Middlewares` 目录树下就会被自动扫描编译（sourceEntries 是按顶层目录递归的）。**新增 USB_DEVICE 顶层目录**：
```xml
<sourceEntries>
    <entry flags="VALUE_WORKSPACE_PATH|RESOLVED" kind="sourcePath" name="Core"/>
    <entry flags="VALUE_WORKSPACE_PATH|RESOLVED" kind="sourcePath" name="Middlewares"/>
    <entry flags="VALUE_WORKSPACE_PATH|RESOLVED" kind="sourcePath" name="Drivers"/>
    <entry flags="VALUE_WORKSPACE_PATH|RESOLVED" kind="sourcePath" name="USB_DEVICE"/>
</sourceEntries>
```
> Debug 和 Release 两处都要加 `USB_DEVICE`。

include path 段（Debug config，includepaths.488999015 option）原本末尾是 `../Drivers/User/Inc`（Task 2 已删）。现在改成（去掉 User/Inc，加 USB 相关）：
```
../Core/Inc
../Drivers/STM32H7xx_HAL_Driver/Inc
../Drivers/STM32H7xx_HAL_Driver/Inc/Legacy
../Drivers/CMSIS/Device/ST/STM32H7xx/Include
../Drivers/CMSIS/Include
../Core/ThreadSafe
../Middlewares/Third_Party/FreeRTOS/Source/include
../Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2
../Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F
../USB_DEVICE/App
../USB_DEVICE/Target
../Middlewares/ST/STM32_USB_Device_Library/Core/Inc
../Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc
```
> Release config 的 includepaths 也加同样的 USB 相关 4 项。

- [ ] **Step 8：编译验证（USB CDC 栈能编译过）**

STM32CubeIDE：Project → Clean，Project → Build。
预期：0 error。常见报错：
- `HAL_PCD_Init undefined` → hal_conf 没启用 `HAL_PCD_MODULE_ENABLED`（Step 1）
- `hpcd_USB_OTG_FS undeclared` → main.c 全局变量没加（Step 6）
- `OTG_FS_IRQHandler multiple definition` → stm32h7xx_it.c 和别处都定义了
- `usbd_cdc.h not found` → include path 没加 `Class/CDC/Inc`（Step 7）
- `GPIO_AF10_OTG2_FS undeclared` → H7 HAL 版本宏名差异，查 `Drivers/STM32H7xx_HAL_Driver/Inc/stm32h7xx_hal_gpio_ex.h` 里实际宏名

- [ ] **Step 9：烧录验证 USB CDC 枚举（不经过虚拟机，主机直连）**

烧录到板子。USB 数据线接核心板 USB1 口，另一端接 Windows 主机（**先不接虚拟机**，排除 USB 直通干扰）。
打开 Windows 设备管理器（devmgmt.msc），刷新。
预期：在"端口 (COM 和 LPT)"下出现 **"STMicroelectronics Virtual COM Port (COMx)"**。

若未枚举：
- 查 PA11/PA12 接线（核心板 USB1 是否真接这俩脚，看 `4.原理图和机械尺寸/`）
- 查 `MX_USB_OTG_FS_PCD_Init` 里 `hpcd_USB_OTG_FS.Init.speed` 是否设为 `USBD_FS_SPEED`（全速）
- 查 `usbd_desc.c` 里 VID/PID（默认 ST 的 0x0483/0x5740 是 CDC 标准）
- 用 USBView / Wireshark USB 抓包看枚举过程

---

## Task 5：USB CDC 接收回调改写（用 FreeRTOS MessageBuffer 桥到 transport_read）

USB CDC 是回调式收（`CDC_Receive_FS` 在 ISR 上下文被调用），micro-ROS 是阻塞式读（`transport_read` 带超时）。中间用 FreeRTOS MessageBuffer 桥接：ISR 里 `xMessageBufferSendFromISR`，task 里 `xMessageBufferReceive`。

**Files:**
- Modify: `catopr_uros/USB_DEVICE/Target/usbd_cdc_if.c`（改 `CDC_Receive_FS` 回调，push 进 MessageBuffer）
- Create: `catopr_uros/Drivers/micro_ros_stm32cubemx/core/src/usb_cdc_transport.c`（micro-ROS transport 4 个回调）
- Modify: `catopr_uros/Core/Src/main.c`（定义 `g_rxMsgBuf` MessageBuffer + init）

- [ ] **Step 1：在 main.c 定义 USB 接收 MessageBuffer + 创建**

在 `catopr_uros/Core/Src/main.c` 的 `USER CODE BEGIN PV` 区加入：
```c
/* USB CDC 接收 MessageBuffer：ISR 写、urosTask 读。
 * 容量 2048 字节，micro-ROS 单条消息通常 < 1KB。 */
#define UROS_RX_MSGBUF_SIZE  2048
static uint8_t uros_rx_msgbuf_storage[UROS_RX_MSGBUF_SIZE + 1];
static StaticMessageBuffer_t uros_rx_msgbuf_static;
MessageBufferHandle_t g_rxMsgBuf;   /* transport_read 和 CDC_Receive_FS 共用 */
```
> 用 StaticMessageBuffer_t 是因为 micro-ROS 早期 init 阶段 FreeRTOS heap 可能还没稳定，静态分配更稳。

在 main() 的 `USER CODE BEGIN RTOS_QUEUES` 区（或 RTOS_SEMAPHORES 区）加入创建：
```c
  g_rxMsgBuf = xMessageBufferCreateStatic(sizeof(uros_rx_msgbuf_storage),
                                          uros_rx_msgbuf_storage,
                                          &uros_rx_msgbuf_static);
```
> 注意：`xMessageBufferCreateStatic` 第三参数是 `MessageBufferHandle_t*`？不——签名是 `xMessageBufferCreateStatic(size, uint8_t*, StaticMessageBuffer_t*)` 返回 handle。核对 FreeRTOS `stream_buffer.h` 实际签名。

在 main.c 顶部 USER CODE BEGIN Includes 区加：
```c
#include "stream_buffer.h"   /* FreeRTOS MessageBuffer 类型定义 */
#include "message_buffer.h"  /* 较老 FreeRTOS 单独头；10.3.1 在 stream_buffer.h 里 */
```
> FreeRTOS V10.3.1 的 MessageBuffer API 在 `stream_buffer.h` 里（`message_buffer.h` 是 wrapper）。若编译报重复定义，只 include `stream_buffer.h`。

- [ ] **Step 2：改 usbd_cdc_if.c 的 CDC_Receive_FS，push 到 MessageBuffer**

定位 `catopr_uros/USB_DEVICE/Target/usbd_cdc_if.c` 的 `CDC_Receive_FS` 函数（CubeMX 生成的弱函数，USER CODE 区）。改成：
```c
#include "FreeRTOS.h"
#include "stream_buffer.h"

extern MessageBufferHandle_t g_rxMsgBuf;   /* 定义在 main.c */

static int8_t CDC_Receive_FS(uint8_t *Buf, uint32_t *Len)
{
  /* USER CODE BEGIN 6 */
  BaseType_t xHigherPriorityTaskWoken = pdFALSE;
  /* USB 收到数据，push 进 MessageBuffer（ISR 上下文，必须用 FromISR 版） */
  xMessageBufferSendFromISR(g_rxMsgBuf, Buf, *Len, &xHigherPriorityTaskWoken);
  /* 切换上下文（若唤醒了更高优先级任务） */
  portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
  /* 准备接收下一帧（USBD_CDC_SetRxBuffer + USBD_CDC_ReceivePacket） */
  USBD_CDC_SetRxBuffer(&hUsbDeviceFS, &Buf[0]);
  USBD_CDC_ReceivePacket(&hUsbDeviceFS);
  return (USBD_OK);
  /* USER CODE END 6 */
}
```
> 注意：`Buf` 是 CubeMX 给的接收缓冲（`UserRxBufferFS`），CubeMX 默认大小 2048 字节。`USBD_CDC_SetRxBuffer` + `USBD_CDC_ReceivePacket` 是 ST USB CDC 的"重新武装接收"标准流程。

- [ ] **Step 3：写 usb_cdc_transport.c（micro-ROS transport 4 个回调）**

创建 `catopr_uros/Drivers/micro_ros_stm32cubemx/core/src/usb_cdc_transport.c`。注意：这个文件**依赖于 Task 6 拷过来的 micro-ROS 头文件**（`uxr_transport/custom_transport.h`），所以编译验证放在 Task 6 之后。先写代码：
```c
/* USB CDC micro-ROS custom transport binding.
 * 把 micro-ROS 的 transport 4 个回调（open/close/write/read）接到 USB CDC。 */

#include <rmw_microxrcedds_c/config.h>
#include <ucdr/config.h>
#include <uxr/client/transport.h>
#include <rmw_microros/time.h>

#include "usbd_cdc_if.h"     /* CDC_Transmit_FS */
#include "FreeRTOS.h"
#include "stream_buffer.h"

extern MessageBufferHandle_t g_rxMsgBuf;   /* 定义在 main.c */

/* micro-ROS transport: 打开（USB CDC 由 CubeMX 自动初始化，无需额外 open） */
bool usb_cdc_transport_open(struct uxrCustomTransport *transport)
{
  /* 等 USB 设备枚举完成（最多等 1 秒） */
  int wait = 100;
  while (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED && wait-- > 0) {
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  return (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED);
}

/* micro-ROS transport: 关闭 */
bool usb_cdc_transport_close(struct uxrCustom_transport *transport)
{
  return true;
}

/* micro-ROS transport: 发送 —— 写到 USB CDC */
size_t usb_cdc_transport_write(struct uxrCustom_transport *transport,
                               const uint8_t *buf, size_t len, uint8_t *errcode)
{
  uint8_t ret = CDC_Transmit_FS((uint8_t *)buf, (uint16_t)len);
  *errcode = (ret == USBD_OK) ? 0 : ret;
  return (ret == USBD_OK) ? len : 0;
}

/* micro-ROS transport: 接收 —— 从 MessageBuffer 阻塞读（带超时） */
size_t usb_cdc_transport_read(struct uxrCustom_transport *transport,
                              uint8_t *buf, size_t len, int timeout, uint8_t *errcode)
{
  size_t got = xMessageBufferReceive(g_rxMsgBuf, buf, len, pdMS_TO_TICKS(timeout));
  *errcode = 0;
  return got;
}
```
> 注意：参数类型 `struct uxrCustom_transport *` 还是 `struct uxrCustomTransport *`？取决于 micro-ROS 版本（humble 是 `uxrCustomTransport`，camelCase）。Task 6 编译时核对 `microros_static/include/uxr/client/transport.h` 实际类型名。

- [ ] **Step 4：USB CDC 回环测试（验证收发链路，不经 micro-ROS）**

在 `CDC_Receive_FS` 改完后，**临时**在 Step 2 的 push 之后加一行回显（仅用于验证 USB 收发）：
```c
  /* 临时回环测试：把收到的数据原样发回。验证完删掉。 */
  CDC_Transmit_FS(Buf, *Len);
```
烧录。Windows 主机用串口工具（如 PuTTY / Tera Term / 串口调试助手）打开 COMx，115200 或任意波特率（CDC 虚拟串口波特率不影响实际速率），发送 "hello"。
预期：收到回显 "hello"。

若收不到回显：
- 检查 `CDC_Transmit_FS` 返回值（USBD_BUSY 说明上一帧没发完）
- 检查 `Buf` 指针是否被 `xMessageBufferSendFromISR` 后改了（不应该——memcpy 进 buffer）
- 验证完后**删掉临时回显那一行**，保留 push 进 MessageBuffer 的逻辑。

---

## Task 6：在虚拟机交叉编译 libmicroros.a，拷到 Windows 工程

这一步在**虚拟机**（Ubuntu 22.04 + ROS2 Humble + arm-none-eabi-gcc）里执行，产出 `libmicroros.a`（ARM Cortex-M7 静态库）+ 头文件树。然后经共享文件夹拷到 Windows 的 `catopr_uros/`。

> 上位机环境自检报告（2026-07-27）确认：ROS2 Humble / colcon / micro_ros_setup / micro_ros_msgs / micro_ros_agent / gcc-arm-none-eabi 全齐。Agent 已实测 UDP 9999 监听成功。

**Files:**
- 在虚拟机执行：`git clone` + `bash extra/fetch_micro_ros.sh` + `bash extra/build_micro_ros.sh`
- 拷到 Windows：`catopr_uros/Drivers/micro_ros_stm32cubemx/{core,microros_static}/`

- [ ] **Step 1：在虚拟机拉 micro_ros_stm32cubemx 仓库**

虚拟机里执行：
```bash
cd ~
git clone -b humble https://github.com/micro-ROS/micro_ros_stm32cubemx.git
# 若 github.com 瞬时不通（自检报告里有过），用 jsDelivr 镜像：
# git clone -b humble https://ghproxy.com/https://github.com/micro-ROS/micro_ros_stm32cubemx.git
cd micro_ros_stm32cubemx
```
验证：`ls extra/fetch_micro_ros.sh extra/build_micro_ros.sh` 都存在。
> `core/` 和 `template/` 目录此时已经在仓库里（这些是板级 binding 源码，随仓库走，不需要编译）。

- [ ] **Step 2：拉取 micro-ROS 子模块源码**

```bash
cd ~/micro_ros_stm32cubemx
bash extra/fetch_micro_ros.sh
```
脚本内部用 vcs 拉 rcl/rmw/DDS-XRCE 等子模块源码到 `microros_static/` 隐藏目录。
预期：脚本无报错结束。`ls microros_static/` 应该有 `include` 子目录（fetch 后）或 `mcu/` 等。
> 若卡在某个子模块拉取失败，重试；或用 `extra/fetch_micro_ros.sh` 内部代理设置。

- [ ] **Step 3：交叉编译（首次约 5-15 分钟）**

```bash
cd ~/micro_ros_stm32cubemx
bash extra/build_micro_ros.sh
```
脚本内部用 `arm-none-eabi-gcc` 交叉编译（已在虚拟机 PATH）。
预期：编译成功，产出：
- `~/micro_ros_stm32cubemx/microros_static/library/libmicroros.a`（约 5-10 MB）
- `~/micro_ros_stm32cubemx/microros_static/include/`（头文件树）

验证：
```bash
ls -lh ~/micro_ros_stm32cubemx/microros_static/library/libmicroros.a
# 确认是 ARM 静态库
arm-none-eabi-ar t ~/micro_ros_stm32cubemx/microros_static/library/libmicroros.a | head
file ~/micro_ros_stm32cubemx/microros_static/library/libmicroros.a
```
预期：`libmicroros.a` 文件存在、`ar t` 列出大量 .o（如 `rcl/init.o`、`rmw/...`）、`file` 输出含 "current ar archive"。

- [ ] **Step 4：经共享文件夹把产物拷到 Windows 工程**

VirtualBox 共享文件夹方式（推荐）：
1. VirtualBox 主机：虚拟机设置 → 共享文件夹 → 添加 → 主机路径 = `F:\BaiduNetdiskDownload\反客STM32H743XIH6核心板（PCB型号FK743M5-XIH6）\catopr_uros`，自动挂载，永久。
2. 虚拟机里挂载点通常是 `/media/sf_catopr_uros`（sf_ 前缀）。
3. 虚拟机里执行：
```bash
cd ~/micro_ros_stm32cubemx
# 创建目标目录结构
mkdir -p /media/sf_catopr_uros/Drivers/micro_ros_stm32cubemx
# 拷 core/（板级 binding 源码，含我们 Task 5 写的 usb_cdc_transport.c 在 Windows 端，这里不覆盖）
cp -r core /media/sf_catopr_uros/Drivers/micro_ros_stm32cubemx/
# 拷 microros_static/（编译产出的库 + 头文件）
cp -r microros_static /media/sf_catopr_uros/Drivers/micro_ros_stm32cubemx/
# extra/ 构建脚本可选拷（留着方便以后重编）
cp -r extra /media/sf_catopr_uros/Drivers/micro_ros_stm32cubemx/
```
> 若用 SCP / U 盘，按 spec §4.4 任选其一。

验证（Windows 端）：
```bash
ls "F:/BaiduNetdiskDownload/反客STM32H743XIH6核心板（PCB型号FK743M5-XIH6）/catopr_uros/Drivers/micro_ros_stm32cubemx/microros_static/library/libmicroros.a"
ls "F:/BaiduNetdiskDownload/反客STM32H743XIH6核心板（PCB型号FK743M5-XIH6）/catopr_uros/Drivers/micro_ros_stm32cubemx/microros_static/include/rcl/rcl.h"
```
两者都存在。

- [ ] **Step 5：在 .cproject 加 libmicroros.a 链接 + include path**

编辑 `catopr_uros/.cproject`。

include path 段（Debug config）追加：
```
../Drivers/micro_ros_stm32cubemx/microros_static/include
../Drivers/micro_ros_stm32cubemx/core/template
```

链接库：找到 C++ linker 的 `option` superClass `gnu.cpp.link.option.libs`（或 `gnu.c.link.option.libs`），加一个 listOptionValue：
```xml
<listOptionValue builtIn="false" value="microros"/>
```
再找到 `gnu.cpp.link.option.paths`（lib search path），加：
```xml
<listOptionValue builtIn="false" value="../Drivers/micro_ros_stm32cubemx/microros_static/library"/>
```

或者（更可靠，避免 -l/-L 解析问题）用**直接对象链接**：找到 linker 的 `option` superClass `gnu.cpp.link.option.objects`（或 `gnu.c.link.option.userobjs`），加：
```xml
<listOptionValue builtIn="false" value="&quot;${workspace_loc:/${ProjName}/Drivers/micro_ros_stm32cubemx/microros_static/library/libmicroros.a}&quot;"/>
```
> 推荐第二种（直接对象），不依赖 -l 命名约定。Debug 和 Release 都加。

- [ ] **Step 6：链接选项补 -lgcc -lc -lm -lnosys**

micro-ROS 库可能引用 `__errno`、`__aeabi_*`（软除法辅助）等 libgcc/libc 符号。找到 C++ linker 的 `gnu.cpp.link.option.flags`（其他链接标志），值改为：
```
-mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -u_printf_float -lgcc -lc -lm -lnosys
```
（保留原有的 `-mcpu` 等，追加 `-lgcc -lc -lm -lnosys` 和 `-u_printf_float` 让 printf 支持浮点）。

- [ ] **Step 7：编译验证（micro-ROS 库成功链接）**

STM32CubeIDE：Project → Clean，Project → Build。
预期：0 error，链接成功（catopr_uros.elf 生成）。Flash 占用会显著增加（micro-ROS 库约 200-400KB Flash，正常）。

常见报错：
- `rcl/rcl.h not found` → include path 没加 `microros_static/include`（Step 5）
- `undefined reference to 'rcl_init'` → libmicroros.a 没链上（Step 5 的对象路径）
- `undefined reference to '__errno'` / `'__aeabi_idiv'` → -lgcc 没加（Step 6）
- `multiple definition of 'sbrk'` → micro-ROS 库自带 sbrk 和 sysmem.c 的 sbrk 冲突。在 sysmem.c 里把 `_sbrk` 改成 weak，或 micro-ROS 配置里关掉它的 allocators（用 micro_ros_stm32cubemx 的 `microros_allocators.c` 默认实现走 FreeRTOS heap）。
- `region FLASH overflowed` → micro-ROS 体积超 Flash。确认 Release 用 -Os；或在 `extra/build_micro_ros.sh` 的 colcon 配置里关掉不用的 rmw profile。

---

## Task 7：写 urosTask（发布 std_msgs/Int32）

这是首期核心交付：`urosTask` 初始化 micro-ROS（transport 接 USB CDC）、创建 node + publisher，1Hz 发递增计数。

**Files:**
- Modify: `catopr_uros/Core/Src/main.c`（加 StartUrosTask + osThreadNew）

- [ ] **Step 1：在 main.c 顶部加 micro-ROS include**

在 `catopr_uros/Core/Src/main.c` 的 `USER CODE BEGIN Includes` 区追加：
```c
/* micro-ROS */
#include "rcl/rcl.h"
#include "rclc/rclc.h"
#include "rclc/executor.h"
#include "std_msgs/msg/int32.h"
/* micro_ros_stm32cubemx 板级入口（封装 transport + allocator + rmw init） */
#include "microros_transports.h"   /* 模板头，声明 microros_init_with_usb_cdc_transport() */
```
> `microros_transports.h` 的实际名字和位置以 Task 6 拷来的 `core/template/` 为准（micro_ros_stm32cubemx 仓库的 `core/template/microros_transports.h`）。若名字不同，按实际改。

- [ ] **Step 2：在 USER CODE BEGIN PV 区加 urosTask 声明**

```c
/* urosTask：micro-ROS 主任务，1Hz 发 std_msgs/Int32 计数。
 * 栈 8KB（rcl/rmw 调用深），优先级 Normal。 */
osThreadId_t urosTaskHandle;
const osThreadAttr_t urosTask_attributes = {
  .name = "urosTask",
  .stack_size = 2048 * 4,    /* 8KB words = 8KB（栈单位是字节，2048 words × 4 = 8KB）*/
  .priority = (osPriority_t) osPriorityNormal,
};
```
> 注意：`osThreadAttr_t.stack_size` 单位是**字节**（CMSIS-RTOS V2）。2048 * 4 = 8192 字节 = 8KB。

在 main.c 函数原型区（USER CODE BEGIN PFP）加：
```c
void StartUrosTask(void *argument);
```

- [ ] **Step 3：在 USER CODE BEGIN RTOS_THREADS 区创建 urosTask**

```c
  urosTaskHandle = osThreadNew(StartUrosTask, NULL, &urosTask_attributes);
```

- [ ] **Step 4：在 USER CODE BEGIN 4 区写 StartUrosTask 函数**

```c
/* ===================== micro-ROS 任务 =====================
 * 初始化 micro-ROS（USB CDC transport + allocator + rmw），创建 node + publisher，
 * 1Hz 发 std_msgs/Int32 递增计数到 /counter。
 * 初始化失败：LED 快闪 + printf，死循环（不挂掉整个系统）。
 */
void StartUrosTask(void *argument)
{
  /* 等 USB CDC 枚举稳定（USB DEVICE 初始化在 main 里已调，这里再等一下） */
  osDelay(500);

  /* 1) micro-ROS 初始化：设 transport（USB CDC）+ allocator + rmw init */
  rmw_ret_t rmw_ret = microros_init_with_usb_cdc_transport();
  if (rmw_ret != RCL_RET_OK) {
    printf("[uros] micro-ROS init FAILED (ret=%d).\r\n", rmw_ret);
    /* 初始化失败：LED 快闪 10Hz 表示错误，死循环 */
    for (;;) { osDelay(50); /* TODO: 翻 PC13 */ }
  }
  printf("[uros] micro-ROS transport initialized (USB CDC).\r\n");

  /* 2) 创建 node + publisher（标准 micro-ROS 模板） */
  rcl_allocator_t allocator = rcl_get_default_allocator();
  rclc_support_t support;
  rclc_support_init(&support, 0, NULL, &allocator);

  rcl_node_t node = rcl_get_zero_initialized_node();
  rclc_node_init_default(&node, "catopr_uros_node", "", &support);

  rcl_publisher_t publisher = rcl_get_zero_initialized_publisher();
  rclc_publisher_init_default(&publisher, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32), "/counter");

  /* 3) 主循环：1Hz 发递增计数 */
  std_msgs__msg__Int32 msg;
  msg.data = 0;
  for (;;)
  {
    rcl_ret_t ret = rcl_publish(&publisher, &msg, NULL);
    if (ret != RCL_RET_OK) {
      printf("[uros] publish FAIL (ret=%d).\r\n", ret);
    } else {
      printf("[uros] pub /counter = %d\r\n", (int)msg.data);
    }
    msg.data++;
    osDelay(1000);   /* 1Hz */
  }
}
```
> `microros_init_with_usb_cdc_transport()` 是 Task 5 Step 3 写的 usb_cdc_transport.c 配合 micro_ros_stm32cubemx 的 `core/template/microros_transports.c` 模板封装的入口。若模板里函数名不同（比如就叫 `set_microros_transports`），按实际改。

- [ ] **Step 5：把 urosTask 的 LED 翻转填上（用现有的 huart1 之外的 PC13）**

ledTask（StartTask02）已经每 500ms 翻 PC13。urosTask 失败时的"快闪"和 ledTask 的"慢闪"会冲突。简化处理：urosTask 失败时不翻 LED，只 printf + 死循环。把 Step 4 里的 `/* TODO: 翻 PC13 */` 删掉，改成：
```c
    for (;;) { osDelay(50); }
```
（保持任务活着但不做 LED 动作，避免和 ledTask 抢 PC13。串口能区分：urosTask 失败会持续打印 `[uros] micro-ROS init FAILED`）。

- [ ] **Step 6：编译验证**

STM32CubeIDE Build。
预期：0 error。常见报错：
- `microros_transports.h not found` → include path 没加 `core/template`，或模板头文件名不同，按实际改
- `rcl_publish undefined` → libmicroros.a 没链上（回到 Task 6 Step 5）
- `ROSIDL_GET_MSG_TYPE_SUPPORT undeclared` → 头文件 include 顺序，确保 `#include "std_msgs/msg/int32.h"` 在前
- `microros_init_with_usb_cdc_transport undefined` → usb_cdc_transport.c（Task 5 Step 3）没加进编译，或函数名不匹配。检查 `core/src` 是否在 sourceEntries（通过 Drivers 顶层目录递归应该自动扫到）

---

## Task 8：上位机收尾配置（2 行命令 + VirtualBox USB 直通）

spec §7 已确认上位机环境基本就绪，剩 2 项 1 行命令 + USB 直通。

**Files:** 无（上位机配置）

- [ ] **Step 1：把 microros_ws 的 local_setup 加进 .bashrc**

虚拟机里执行：
```bash
echo "source ~/microros_ws/install/local_setup.bash" >> ~/.bashrc
source ~/.bashrc
```
验证（开新终端）：
```bash
ros2 pkg list | grep micro_ros_agent
```
预期输出：`micro_ros_agent`。

- [ ] **Step 2：加 dialout 组（访问 /dev/ttyACM 需要）**

```bash
sudo usermod -aG dialout $USER
# 注销重新登录后生效（或临时 newgrp dialout）
```

- [ ] **Step 3：VirtualBox USB 直通（等 H743 烧好 CDC 固件后做）**

确认 H743 已烧 Task 4 的 CDC 固件、插在主机上、Windows 设备管理器能看到 COM 口（Task 4 Step 9 已验证）。

VirtualBox 配置：
1. 装 **VirtualBox Extension Pack**（必须，否则 USB 2.0/3.0 直通不可用）。VirtualBox 主界面 → 管理 → 全局设定 → 扩展 → 添加。
2. 虚拟机（关机状态）→ 设置 → USB → 启用 USB 控制器 → 选 **USB 2.0 (EHCI)**。
3. 添加 USB 设备筛选器（绿色加号）。H743 此时插着主机，下拉里能看到 "STMicroelectronics Virtual COM Port" 或 "STM32 ..."。选中，VID/PID/厂商自动填入。
4. 启动虚拟机，把 H743 USB 线**重新插拔一次**（让 VirtualBox 抓取）。

验证（虚拟机里）：
```bash
ls /dev/ttyACM*
dmesg | tail -5
```
预期：`/dev/ttyACM0` 存在；dmesg 末尾有 `cdc_acm ... now attached to ttyACM0`。

---

## Task 9：Agent 握手 + 首期成功验证（核心交付）

启动 Agent、上电 H743，看到 `/counter` 持续递增即首期完成。

**Files:** 无（运行验证）

- [ ] **Step 1：启动 micro-ROS Agent（serial transport）**

虚拟机里（每次会话执行）：
```bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0 -b 115200
```
> 注意：CDC 虚拟串口的"波特率"参数对实际 USB 速率无影响，但 Agent serial transport 仍需指定一个值，115200 即可。

保持 Agent 运行，看到它等待客户端连接的提示。

- [ ] **Step 2：H743 上电（或按复位键）**

H743 已烧 Task 7 的固件。USB 线连着虚拟机（Task 8 Step 3 配好直通）。按板子复位键。
预期：Agent 日志出现握手成功：
```
[...] [micrortps_agent] [info] creation of the DDS-XRCE entity succeeded
```
若一直卡着无输出（Agent 不报握手）：
- 检查 H743 串口（USART1）有没有打印 `[uros] micro-ROS transport initialized`（证明 micro-ROS init 过了）
- 检查 USB CDC 回环（Task 5 Step 4）是否通——不通说明 transport 没接上
- 检查 `usb_cdc_transport_open` 里 `hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED` 是否成立

- [ ] **Step 3：另开终端验证 /counter**

虚拟机另开终端：
```bash
ros2 topic list
```
预期输出含：
```
/counter
/parameter_events
/rosout
```

再执行：
```bash
ros2 topic echo /counter
```
预期：持续看到：
```
data: 0
---
data: 1
---
data: 2
---
...
```
**每秒 +1，即首期完成。**

- [ ] **Step 4：若 echo 不出 /counter**

排查顺序：
1. `ros2 topic list` 里有没有 `/counter`？没有 → Agent 没握手成功（回到 Step 2）
2. 有 `/counter` 但 echo 无输出 → publisher 没在发。查 H743 串口有没有 `[uros] pub /counter = N`（证明 rcl_publish 调了）
3. rcl_publish 返回非 OK → transport write 失败。查 `usb_cdc_transport_write` 的 errcode
4. Agent 日志报 "serialization error" → D-Cache 一致性问题（见 Task 10），或 MessageBuffer 数据被 cache 改坏
5. 完全没数据 → USB CDC 物理层问题（回到 Task 4 Step 9 在主机上验证枚举 + Task 5 Step 4 验证回环）

---

## Task 10：D-Cache 一致性处理（USB DMA 缓冲放非 cache 段）

H743 默认开 D-Cache。USB OTG FS 用 DMA 收发，若缓冲在 cacheable 区域，CPU 和 DMA 看到的数据会不一致，导致 micro-ROS 收发乱码。spec §6.3 推荐方案 1：把 USB 缓冲放非 cache 段。

**Files:**
- Modify: `catopr_uros/Core/Src/main.c`（MPU_Config 加一个非 cache region）
- Modify: `catopr_uros/USB_DEVICE/Target/usbd_cdc_if.c` 和 usbd_conf.c（USB 缓冲加 section 属性）

> **何时执行 Task 10**：首期先**不**做。若 Task 9 的 echo 能持续看到递增数字，说明默认配置下 USB CDC 在 H743 上**没遇到** cache 一致性问题（ST 的 USB 库内部可能已用 cache 维护操作规避）。**只有当 Task 9 出现"周期性乱码/丢包/握手不稳"时**，才回来做 Task 10。

- [ ] **Step 1：MPU 配 RAM_D2 区为 Non-Cacheable**

USB OTG FS 的 DMA 访问 RAM_D2（0x30000000）最稳。在 `catopr_uros/Core/Src/main.c` 的 `MPU_Config` 函数里加一个新 region（Region 1，避开已有的 Region 0）：
```c
void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};
  HAL_MPU_Disable();

  /* Region 0: 保留 743freertos 原配置（0xC0000000 SDRAM 区，cacheable） */
  MPU_InitStruct.Enable           = MPU_REGION_ENABLE;
  MPU_InitStruct.Number           = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress      = 0xC0000000;
  MPU_InitStruct.Size             = MPU_REGION_SIZE_32MB;
  MPU_InitStruct.SubRegionDisable = 0x0;
  MPU_InitStruct.TypeExtField     = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_FULL_ACCESS;
  MPU_InitStruct.DisableExec      = MPU_INSTRUCTION_ACCESS_ENABLE;
  MPU_InitStruct.IsShareable      = MPU_ACCESS_NOT_SHAREABLE;
  MPU_InitStruct.IsCacheable      = MPU_ACCESS_CACHEABLE;
  MPU_InitStruct.IsBufferable     = MPU_ACCESS_NOT_BUFFERABLE;
  HAL_MPU_ConfigRegion(&MPU_InitStruct);

  /* Region 1: RAM_D2 (0x30000000, 288KB) Non-Cacheable，供 USB DMA 缓冲用。
   * TEX=1, C=0, B=0 = Normal Non-cacheable。 */
  MPU_InitStruct.Enable           = MPU_REGION_ENABLE;
  MPU_InitStruct.Number           = MPU_REGION_NUMBER1;
  MPU_InitStruct.BaseAddress      = 0x30000000;
  MPU_InitStruct.Size             = MPU_REGION_SIZE_512KB;   /* 288KB 向上取 512KB */
  MPU_InitStruct.SubRegionDisable = 0x0;
  MPU_InitStruct.TypeExtField     = MPU_TEX_LEVEL1;          /* TEX=1 */
  MPU_InitStruct.AccessPermission = MPU_REGION_FULL_ACCESS;
  MPU_InitStruct.DisableExec      = MPU_INSTRUCTION_ACCESS_ENABLE;
  MPU_InitStruct.IsShareable      = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable      = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable     = MPU_ACCESS_NOT_BUFFERABLE;
  HAL_MPU_ConfigRegion(&MPU_InitStruct);

  HAL_MPU_Enable(MPU_HFNMI_PRIVDEF);
}
```

- [ ] **Step 2：USB 缓冲加 section 属性放到 RAM_D2**

在 `catopr_uros/USB_DEVICE/Target/usbd_cdc_if.c` 找到 `UserRxBufferFS` 和 `UserTxBufferFS` 定义，加 section 属性：
```c
#if defined ( __ICCARM__ ) /* IAR */
__attribute__((section(".RxDataSection")))
#elif defined ( __CC_ARM ) /* MDK */
__attribute__((section(".RxDataSection")))
#elif defined ( __GNUC__ ) /* GCC */
__attribute__((section(".RxDataSection")))
#endif
uint8_t UserRxBufferFS[2048];

/* 同样处理 UserTxBufferFS */
```

- [ ] **Step 3：链接脚本加 .RxDataSection / .TxDataSection 段指向 RAM_D2**

编辑 `catopr_uros/STM32H743XIHX_FLASH.ld`。在 `.bss` 段之后、`._user_heap_stack` 之前加：
```ld
/* USB DMA buffers in Non-Cacheable RAM_D2 */
.RxDataSection (NOLOAD) :
{
  . = ALIGN(4);
  *(.RxDataSection)
  . = ALIGN(4);
} >RAM_D2

.TxDataSection (NOLOAD) :
{
  . = ALIGN(4);
  *(.TxDataSection)
  . = ALIGN(4);
} >RAM_D2
```

- [ ] **Step 4：编译 + 烧录 + 回到 Task 9 重新验证**

STM32CubeIDE Build。预期 0 error。
烧录，重跑 Task 9，看 `/counter` 是否稳定递增不再乱码。

---

## Task 11：收尾记录 + README

**Files:**
- Create: `catopr_uros/README.md`

- [ ] **Step 1：写 catopr_uros/README.md**

参考 `catopr/README.md` 的风格（中英混排、硬件接线表、架构图、调试笔记）。至少包含：
- 一句话目标：STM32H743 → USB CDC → micro-ROS Agent → ROS2 topic /counter（std_msgs/Int32 心跳）
- 硬件：FK743M5-XIH6 核心板 + USB 数据线（PA11 D+ / PA12 D-，板载 USB1）
- 软件架构图（FreeRTOS tasks：defaultTask / ledTask / printTask03 / urosTask；USB CDC 栈；libmicroros.a）
- 数据流（urosTask → rcl_publish → libmicroros → usb_cdc_transport → CDC_Transmit_FS → USB → VM Agent → ROS2 DDS）
- 引脚表（PC13 LED, PA9/PA10 USART1, PA11/PA12 USB）
- 编译/烧录步骤（CubeIDE Build + ST-LINK 烧 catopr_uros.elf）
- 上位机运行步骤（§7-§9 的 Agent 启动 + topic echo）
- 已知问题/限制（首期不发收，无摄像头/屏幕，USB CDC 默认波特率参数无意义）
- 后续扩展（接 catopr 摄像头/屏幕，加自定义 msg，加 subscription）

- [ ] **Step 2：更新 spec 文档的"实测"章节**

在 `docs/superpowers/specs/2026-07-27-catopr-uros-design.md` 末尾追加"实测记录"小节，记录：
- 实际编译后的 Flash/RAM 占用
- micro-ROS 库版本（humble 哪个 commit）
- Agent 握手是否一次成功
- /counter 实际递增频率（是否严格 1Hz）
- 是否触发 Task 10 的 D-Cache 处理

---

## 自审（计划写完后检查）

**1. Spec 覆盖：**
- 首期目标（H743→USB CDC→Agent→/counter Int32 1Hz）→ Task 4/5/6/7/9 ✅
- 方案 B（复制 ioc + 手动集成库）→ Task 1（复制基座，删 ioc）+ Task 6（手动集成 libmicroros）✅
- CubeMX 配置（保留 RCC/FREERTOS/USART1/GPIO/CORTEX_M7/NVIC/SYS；删 LTDC/FMC/QUADSPI/SDMMC1/SPI5/DMA2D；加 USB_OTG_FS+USB_DEVICE；heap 64K）→ Task 2（删外设）+ Task 3（heap）+ Task 4（加 USB）✅
- 编译 libmicroros.a 在虚拟机 → Task 6 Step 1-3 ✅
- 产物拷到 Windows → Task 6 Step 4 ✅
- StartUrosTask rcl init + publisher + 1Hz Int32 → Task 7 ✅
- USB ISR 优先级 ≥6 + MessageBuffer + D-Cache → Task 4 Step 4（ISR 6）+ Task 5（MessageBuffer）+ Task 10（D-Cache）✅
- 上位机配置（§7）→ Task 8 ✅
- 文件结构（§8）→ 文件结构小节 + Task 1/4/6 ✅
- 7 级增量验证（§9）→ Task 2(级 1)、Task 4(级 2-3)、Task 5(级 3)、Task 6(级 4)、Task 8+9(级 5-6) ✅
- 风险表（§10）→ 各 Task 的"常见报错"小节 + Task 10 ✅

**2. 占位符扫描：** 无 TBD/TODO。Task 4 Step 0 是"推荐用 CubeMX 参考路径"，Step 1-6 是"手搬备选路径"，两套都给了具体步骤。Task 10 Step 2 的 `__attribute__((section))` 三种编译器分支是 ST USB 库的标准写法，非占位。✅

**3. 类型/命名一致性：**
- `urosTask` / `urosTaskHandle` / `urosTask_attributes`（Task 7 Step 2 定义 = Step 3 创建 = main.c 引用）✅
- `StartUrosTask`（Task 7 Step 2 原型 = Step 4 定义）✅
- `g_rxMsgBuf`（Task 5 Step 1 定义 = Step 2 CDC_Receive_FS extern = Step 3 usb_cdc_transport_read extern）✅
- `hpcd_USB_OTG_FS`（Task 4 Step 5 it.c extern = Step 6 main.c 定义）✅
- `microros_init_with_usb_cdc_transport`（Task 7 Step 1 include + Step 4 调用；Task 5 Step 3 是 transport 4 回调，封装入口在模板 core/template/）✅
- USB ISR 优先级 6（Task 4 Step 4 = Task 3 Step 3 核对的阈值 5）✅
- 堆 65536（Task 3 Step 1 = spec §3.5）✅

**4. 已知风险已显式处理：**
- USB 中断优先级 ≥6（Task 4 Step 4 + Task 3 Step 3 核对）✅
- libmicroros.a 链接缺符号（Task 6 Step 6 -lgcc）✅
- transport_read 阻塞（Task 5 Step 3 MessageBuffer 带超时）✅
- D-Cache 一致性（Task 10 条件触发）✅
- USB 不枚举（Task 4 Step 9 排查点）✅
- Agent 不握手（Task 9 Step 2/4 排查点）✅
- HardFault（堆 64K + 栈 8K + ISR 优先级，Task 3/7）✅
- CubeMX 重生成覆盖手写代码（Task 1 Step 3 删 .ioc）✅
