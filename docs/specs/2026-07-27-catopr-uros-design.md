# catopr_uros 工程设计：STM32H743 走通 micro-ROS 链路（首期）

- 日期：2026-07-27
- 工程目录：`catopr_uros/`（新建，不动现有 `catopr`、`743freertos`）
- 目标硬件：反客 STM32H743XIH6 核心板（FK743M5-XIH6） + USB 数据线（PA11/PA12，板载 USB1）
- 上位机：VirtualBox 虚拟机内的 ROS2 环境

---

## 1. 目标与范围

### 1.1 首期核心目标（唯一成功标准）
新建 `catopr_uros` 工程，跑通"STM32H743 → USB CDC → 上位机 micro-ROS Agent → ROS2 topic"链路：
H743 上的 FreeRTOS `urosTask` 以 1Hz 发布 `std_msgs/Int32` 计数到 `/counter`，
上位机执行 `ros2 topic echo /counter` 能持续看到递增数字。

### 1.2 非目标（本次不做，后续迭代）
- 不接摄像头、不接屏幕（catopr 的 OV5640/ILI9341 链路留待下一期，复用本次跑通的 micro-ROS 链路）
- 不做自定义 msg（首期只用 `std_msgs/Int32`）
- 不做接收方向（H743 不订阅上位机，只发布）
- 不做 Wi-Fi/以太网（H743 无原生以太网，USB CDC 足够）

### 1.3 为什么是这个范围
micro-ROS + USB CDC + FreeRTOS 三者叠加的首版集成风险最高。先跑通最小链路（dummy 心跳），
再迭代加摄像头/屏幕/识别，符合"增量验证"。任何后续功能都建立在这条链路已验证的基础上。

---

## 2. 架构方案（方案 B：复制 ioc + 手动集成 micro-ROS 库）

### 2.1 选型理由
- **复制 743freertos.ioc 改造**：复用已验证的 480MHz 时钟配置和 FreeRTOS 骨架，避免手填时钟分频出错。
- **手动集成 `micro_ros_stm32cubemx` 库（非 ST 的 X-CUBE-MICROROS 扩展包）**：micro-ROS 官方维护、版本可控、不依赖 STM32CubeIDE 扩展机制。代价是首版步骤多（colcon 交叉编译、改 .cproject 路径、写 transport binding），但一次跑通后后续可复用。

### 2.2 整体数据流
```
┌────────── 新建工程 catopr_uros ──────────┐
│  FreeRTOS:                              │
│    defaultTask (CubeMX 默认, 留空)      │
│    urosTask (新增):                     │
│      rclc init → publisher 创建          │
│      loop: 1Hz 发 Int32 计数++          │
│            ↓                            │
│  micro-ROS 库 (libmicroros, 静态链接)    │
│            ↓ CDR 序列化                  │
│  custom transport: usb_cdc_transport    │
│            ↓                            │
│  USB_DEVICE CDC (CubeMX 生成)            │
└────────────┬─────────────────────────────┘
             │ USB 全速 (PA11 D+ / PA12 D-)
             ▼
┌────────── 上位机 (VirtualBox VM) ────────┐
│  USB 直通 (passthrough) → /dev/ttyACM0   │
│  micro-ROS Agent (serial transport)      │
│            ↓                             │
│  ROS2 DDS: /counter [std_msgs/Int32]     │
│  验证: ros2 topic echo /counter          │
└──────────────────────────────────────────┘
```

---

## 3. CubeMX 配置（复制 743freertos.ioc 改造）

### 3.1 复制 ioc 作为起点
```bash
cd "F:/BaiduNetdiskDownload/反客STM32H743XIH6核心板（PCB型号FK743M5-XIH6）"
mkdir -p catopr_uros
cp 743freertos/743freertos.ioc catopr_uros/catopr_uros.ioc
```
然后用 STM32CubeMX 打开 `catopr_uros.ioc`（首次打开会警告工程名不一致，按提示改名）。

### 3.2 保留的外设（已验证可用，不动）
| 外设 | 配置 | 说明 |
|------|------|------|
| RCC | HSE 25MHz → PLL1(M=5,N=192,P=2) → SYSCLK 480MHz, HCLK 240MHz | 时钟已验证，**绝不改动** |
| FREERTOS | CMSIS-RTOS V2, 3 个任务 | 堆大小需调，见 §3.5 |
| USART1 | PA9 TX / PA10 RX, 115200, Asynchronous | 保留作 printf 调试 |
| GPIO | PC13 推挽输出 | 板载 LED 心跳 |
| CORTEX_M7 | 默认（Cache 使能） | 不动 |
| SYS | Debug=Serial Wire, Timebase=SysTick | 不动 |

### 3.3 删除的外设（本次不用，避免占用引脚和编译依赖）
| 外设 | 删除原因 |
|------|----------|
| **LTDC** | 本次无 RGB 屏，删后释放大量 PC/PD/PE/PF/PG/PH/PI/PJ/PK 引脚 |
| **FMC** | 本次无 SDRAM，删后释放 PD/PE/PF/PG 引脚 |
| **QUADSPI** | 本次无 QSPI Flash |
| **SDMMC1** | 本次无 SD 卡 |
| **SPI5** | 本次无 SPI 屏 |
| **DMA2D** | 本次无图像加速 |

> CubeMX 删除方法：在 Pinout 视图点对应外设 → Mode 选 `Disable`。被占用的引脚会自动变成复位态。

### 3.4 新增的外设（micro-ROS 链路必需）

#### 3.4.1 USB_OTG_FS（物理层）
- `Connectivity → USB_OTG_FS → Mode = Device Only`
- 不勾 High Speed（核心板 USB1 走全速 PHY）
- 引脚自动分配 PA11 (D+) / PA12 (D-)，确认无冲突（删除 LTDC/FMC 后这两个脚空着）

#### 3.4.2 USB_DEVICE（CDC 类）
- `Middleware → USB_DEVICE → Class = Communication Device Class (Virtual Port Com)`
- 其他参数默认（VID/PID 用默认，缓冲区默认大小）

> 完成后 CubeMX 会生成 `USB_DEVICE/App/usb_device.c`、`USB_DEVICE/Target/usbd_cdc_if.c` 等。其中 `usbd_cdc_if.c` 的 `CDC_Transmit_FS` 是 micro-ROS transport 发数据的入口。

### 3.5 FreeRTOS 调整
| 参数 | 743freertos 现值 | 新值 | 原因 |
|------|------------------|------|------|
| `configTOTAL_HEAP_SIZE` | 16384 | **65536** | micro-ROS 内部消息/节点缓冲较大，16KB 远不够 |
| `configMINIMAL_STACK_SIZE` | 512 | 1024 | micro-ROS rcl 调用栈较深 |
| 任务清单 | defaultTask/ledTask/printTask03 | 删 printTask03（printf 改到 urosTask 或保留 USART 直驱），保留 defaultTask/ledTask，**新增 urosTask** | 见 §5 |

新增 `urosTask` 在 CubeMX 的 FreeRTOS → Tasks and Queues 里加：
- Name: `urosTask`, Priority: `osPriorityNormal`, Stack: `2048` words (8KB)

### 3.6 生成代码与工程位置
- CubeMX → Project Manager → Toolchain/IDE = **STM32CubeIDE**
- Project Name = `catopr_uros`
- 生成到 `catopr_uros/`（覆盖 .ioc 旁的工程文件）
- 生成后先 **Build 一次确认空壳能编译**（此时还没加 micro-ROS 库）

---

## 4. micro-ROS 库手动集成

> micro-ROS 在 MCU 端需要一份**静态编译好的 `libmicroros.a`**（含 rcl/rmw/DDS-XRCE），
> 以及 custom transport 的 binding 代码。
>
> **编译宿主**：虚拟机（Ubuntu 22.04）。虚拟机已具备全部前置条件：
> ROS2 Humble ✅ / colcon ✅ / `gcc-arm-none-eabi` ✅（已确认工具链就绪）。
> 编译产物 `libmicroros.a` + 头文件经共享文件夹拷到 Windows 工程目录。
>
> **重要区分**：虚拟机 `~/microros_ws` 里已编译的是 **上位机 Agent（x86_64 二进制）**，
> 本节编译的是 **H743 端的 ARM Cortex-M7 静态库**，两者独立，不可互替。

### 4.1 上位机环境（已就绪，无需再装）
自检报告确认：ROS2 Humble + colcon + `micro_ros_setup` + `micro_ros_msgs` + `micro_ros_agent` + `gcc-arm-none-eabi` 全齐。
Agent 已实测在 UDP 9999 监听成功。**唯一待做**：把 `~/microros_ws/install/local_setup.bash` 加进 `~/.bashrc`（见 §7.1）。

### 4.2 拉 micro-ROS STM32 板支持库
在虚拟机（注意：若 GitHub 主站波动，按报告里已验证的 jsDelivr 镜像方式拉）：
```bash
cd ~
git clone -b humble https://github.com/micro-ROS/micro_ros_stm32cubemx.git
# 若 github.com 瞬时不通，改用镜像：
# git clone -b humble https://ghproxy.com/https://github.com/micro-ROS/micro_ros_stm32cubemx.git
```
这个仓库提供：
- `extra/fetch_micro_ros.sh` —— 拉 micro-ROS 源码
- `extra/build_micro_ros.sh` —— 用 colcon 交叉编译（针对 ARM Cortex-M7）
- `microros_static/library/libmicroros.a` —— 编译产物（要嵌入工程）
- `microros_static/include/` —— 头文件
- `core/` —— 板级 binding 模板（transport、clock、内存分配钩子）

### 4.3 编译 micro-ROS 库（首次约 5-15 分钟）
```bash
cd ~/micro_ros_stm32cubemx
# 1. 拉取 micro-ROS 子模块源码（脚本内部用 vcs，已装）
bash extra/fetch_micro_ros.sh
# 2. 交叉编译（脚本内部用 arm-none-eabi-gcc，已装）
bash extra/build_micro_ros.sh
```
产物：
- `microros_static/library/libmicroros.a`（约 5-10 MB，ARM Cortex-M7 静态库）
- `microros_static/include/**`（头文件树）

> 编译失败常见原因：网络拉不到子模块源码（用镜像，见 §4.2）、`arm-none-eabi-gcc` 不在 PATH
> （确认 `which arm-none-eabi-gcc` 有输出）。成功标志：`ls -lh microros_static/library/libmicroros.a` 有文件。

### 4.4 把产物从虚拟机拷到 Windows 工程目录
虚拟机到 Windows 的搬运方式（任选其一）：
- **VirtualBox 共享文件夹**（推荐）：主机设一个共享目录，虚拟机挂载后直接 `cp`
- **SCP**：Windows 主机跑 `scp`（需虚拟机开 ssh）
- **U盘 / 拖拽**：小文件可拖拽（libmicroros.a 约 10MB，头文件树若干 KB）

把以下目录从虚拟机 `~/micro_ros_stm32cubemx/` 复制到 Windows 的 `catopr_uros/`：
```
catopr_uros/                                    ← Windows 工程根
└── Drivers/
    └── micro_ros_stm32cubemx/
        ├── core/                               ← transport/binding 源码（要改）
        │   ├── src/
        │   └── template/
        ├── microros_static/
        │   ├── include/                        ← 头文件（从虚拟机拷）
        │   └── library/libmicroros.a           ← 静态库（从虚拟机拷）
        └── extra/                              ← 构建脚本（可选，留着方便重编）
```

### 4.5 改 STM32CubeIDE 工程配置（.cproject）
1. **Include paths** 追加：
   - `../Drivers/micro_ros_stm32cubemx/microros_static/include`
   - `../Drivers/micro_ros_stm32cubemx/core/template`（或 `core/src`，取决于模板版本）
2. **Source folders** 加入 `Drivers/micro_ros_stm32cubemx/core/src`
3. **Linked libraries / Objects** 加入：
   - `../Drivers/micro_ros_stm32cubemx/microros_static/library/libmicroros.a`
4. **Linker flags** 确保 `-lc -lm -lnosys` 在列；若链接报 `__errno` 等缺符号，补 `-lgcc`
5. **优化级别**：micro-ROS 推荐至少 `-O2`（体积/性能）

### 4.6 自定义 USB CDC transport（核心 binding，要自己写）
micro-ROS transport 接口要求实现 4 个回调（在 `core/src/custom_transports.c` 或 `cube/` 模板里），
绑定到 USB CDC 的收发。骨架（写入 `Drivers/micro_ros_stm32cubemx/core/src/usb_cdc_transport.c`）：

```c
#include "usbd_cdc_if.h"   /* CubeMX 生成的 USB CDC 接口 */

/* micro-ROS transport: 打开 */
bool usb_cdc_transport_open(struct uxrCustomTransport *transport) {
    /* USB CDC 由 CubeMX 自动初始化，无需额外 open；
       可在此等设备枚举完成（如轮询 hUsbDeviceFS.dev_state） */
    return true;
}

/* micro-ROS transport: 关闭 */
bool usb_cdc_transport_close(struct uxrCustomTransport *transport) {
    return true;
}

/* micro-ROS transport: 发送 —— 写到 USB CDC */
size_t usb_cdc_transport_write(struct uxrCustomTransport *transport,
                               const uint8_t *buf, size_t len, uint8_t *errcode) {
    uint8_t ret = CDC_Transmit_FS((uint8_t *)buf, (uint16_t)len);
    *errcode = (ret == USBD_OK) ? 0 : ret;
    return (ret == USBD_OK) ? len : 0;
}

/* micro-ROS transport: 接收 —— 从 USB CDC 读。
   USB CDC 是中断驱动的，需要在 usbd_cdc_if.c 的 CDC_Receive_FS 回调里
   把数据塞进环形缓冲，这里从环形缓冲读。 */
size_t usb_cdc_transport_read(struct uxrCustomTransport *transport,
                              uint8_t *buf, size_t len, int timeout, uint8_t *errcode) {
    /* 首选 FreeRTOS MessageBuffer（阻塞带超时，ISR 安全）——见 §6.2 */
    size_t got = xMessageBufferReceive(g_rxMsgBuf, buf, len, pdMS_TO_TICKS(timeout));
    *errcode = 0;
    return got;
}
```

> **关键**：micro-ROS 的 serial transport 是阻塞读，但 USB CDC 的 `CDC_Receive_FS` 是回调式。
> 桥接方式：在 `CDC_Receive_FS` 回调里把数据 push 进缓冲，`usb_cdc_transport_read` 从缓冲带超时地读。
> **缓冲实现统一用 FreeRTOS MessageBuffer**（见 §6.2），不手写环形缓冲——上方代码里的 `ringbuf_read`
> 是占位示意，实际替换为 `xMessageBufferReceive`。

### 4.7 板级其他钩子（micro-ROS 要求）
micro-ROS 还需要：clock（`rmw_uros_set_micro_ros_time_init`）、内存分配（`rcl_allocator`）。
micro_ros_stm32cubemx 模板已提供 `cube/` 目录下的默认实现（用 HAL_GetTick 做 clock、
FreeRTOS heap 做分配），首期直接用模板默认即可。

---

## 5. urosTask 实现（发布 std_msgs/Int32）

`urosTask` 写在 `Core/Src/freertos.c`（CubeMX 的 FreeRTOS 任务默认文件）的
`StartUrosTask` 函数体（USER CODE 区）。骨架：

```c
/* USER CODE BEGIN Includes */
#include "rcl/rcl.h"
#include "rclc/rclc.h"
#include "rclc/executor.h"
#include "std_msgs/msg/int32.h"
#include "micro_ros_stm32cubemx/core/microros_base.h"  /* 或模板的入口头 */
/* USER CODE END Includes */

void StartUrosTask(void *argument)
{
  /* 1. micro-ROS 初始化：设 transport（USB CDC）+ allocator + rmw init */
  bool init_ok = microros_init_with_usb_cdc_transport();  /* 见模板封装 */
  if (!init_ok) {
    /* 初始化失败：LED 快闪 + printf，然后死循环 */
    for (;;) { osDelay(100); }
  }

  /* 2. 创建节点 + publisher */
  rcl_node_t node = rcl_get_zero_initialized_node();
  rcl_publisher_t publisher = rcl_get_zero_initialized_publisher();
  /* ... rcl_node_init / rcl_publisher_init（标准 micro-ROS 模板） ... */

  /* 3. 主循环：1Hz 发递增计数 */
  std_msgs__msg__Int32 msg;
  msg.data = 0;
  for (;;)
  {
    rcl_publish(&publisher, &msg, NULL);
    msg.data++;
    osDelay(1000);
  }
}
```

> 具体 rcl_init/rcl_node_init/rcl_publisher_init 的完整写法用 micro_ros_stm32cubemx 仓库
> `core/template/` 里的 `main.c` 模板，复制其 publisher 例程替换消息类型即可（模板默认就是
> 发 Int32 的 pub + sub，正好契合首期需求）。

---

## 6. 关键实现细节与陷阱

### 6.1 USB CDC 与 FreeRTOS 的优先级
- USB CDC 中断优先级（`USB_LP_IRQn` / `OTG_FS_IRQn`）必须满足 FreeRTOS 的
  `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` 约束（默认 5）：
  USB 中断抢占优先级设 **≥ 6**（数值大 = 优先级低），否则在 ISR 里调 FreeRTOS API 会 HardFault。
- 在 CubeMX → NVIC → USB 中断，把 Preemption Priority 设为 6。

### 6.2 USB CDC 接收缓冲（transport 桥接）
micro-ROS 的 read 是阻塞式，USB CDC 是回调式，中间需要缓冲层。**首选 FreeRTOS MessageBuffer**：
- `CDC_Receive_FS` 回调里 `xMessageBufferSendFromISR(g_rxMsgBuf, data, len, &xHigher)`
- `transport_read` 里 `xMessageBufferReceive(g_rxMsgBuf, buf, len, pdMS_TO_TICKS(timeout))`

> 为什么用 MessageBuffer 而非手写环形缓冲：它原生支持阻塞超时读、ISR 安全写、
> FreeRTOS 内核维护，省掉手写环形缓冲 + 信号量 + 锁的全部复杂度。

下面是手写环形缓冲的等价实现（**仅供理解原理，不要照抄，直接用 MessageBuffer**）：

```c
/* 简化的环形缓冲（实际用 FreeRTOS StreamBuffer 或 MessageBuffer 更省事） */
#define RX_BUF_SIZE 2048
static uint8_t  rx_buf[RX_BUF_SIZE];
static volatile uint16_t rx_head, rx_tail;

/* 在 usbd_cdc_if.c 的 CDC_Receive_FS 回调里调 */
void usb_cdc_on_rx(const uint8_t *data, uint32_t len) {
    for (uint32_t i = 0; i < len; i++) {
        uint16_t next = (rx_head + 1) % RX_BUF_SIZE;
        if (next != rx_tail) { rx_buf[rx_head] = data[i]; rx_head = next; }
    }
    /* 可选：osSemaphoreGive 唤醒等待的 read */
}

size_t ringbuf_read(uint8_t *buf, size_t len, int timeout_ms) {
    size_t got = 0;
    /* 简化版：带超时轮询。生产版用 FreeRTOS MessageBuffer 更好。 */
    uint32_t start = HAL_GetTick();
    while (got < len && (HAL_GetTick() - start) < (uint32_t)timeout_ms) {
        if (rx_head != rx_tail) {
            buf[got++] = rx_buf[rx_tail];
            rx_tail = (rx_tail + 1) % RX_BUF_SIZE;
        } else {
            osDelay(1);
        }
    }
    return got;
}
```

> **推荐**：直接用 FreeRTOS 的 **MessageBuffer**（`stream_buffer.h`），它原生支持
> 阻塞超时读、ISR 安全写，省掉手写环形缓冲 + 信号量的麻烦。`CDC_Receive_FS` 回调里调
> `xMessageBufferSendFromISR`，`transport_read` 里调 `xMessageBufferReceive`。

### 6.3 D-Cache 一致性（H7 特有）
H743 默认开 D-Cache。USB DMA 收发用的缓冲区若被 cache 缓存，CPU 与 USB DMA 看到的数据会不一致，
导致 micro-ROS 收发乱码。处理：
- 方案 1（简单）：USB 收发缓冲区 `__attribute__((section(".axisram_nocache")))` 放到非 cache 段，
  MPU 把该段配成 Non-cacheable。
- 方案 2（通用）：每次 `CDC_Transmit_FS` 前 `SCB_CleanDCache_by_Addr`，每次收完 `SCB_InvalidateDCache_by_Addr`。
- 首期建议方案 1（一次配好，不用每次维护）。

### 6.4 micro-ROS Agent 不连时的行为
H743 启动时若上位机 Agent 没启动，`rcl_init` 会阻塞重试（模板默认）。
首期可接受（板子插上 PC、启动 Agent 后自动连上）。若想不阻塞，
模板的 `rmw_uros_set_micro_ros_discovery_session` 可调，但首期不改。

### 6.5 USB 设备枚举时序
H743 上电后 USB 枚举需要几百 ms。urosTask 里 micro-ROS 初始化前最好 `osDelay(500)` 等 USB 稳定，
否则首条消息可能丢失。

---

## 7. 上位机配置（VirtualBox 虚拟机 / Ubuntu 22.04 / ROS2 Humble）

> 自检报告（2026-07-27 20:21）已确认环境就绪：
> - Ubuntu 22.04.5 + ROS2 Humble（ROS_DISTRO 已写进 .bashrc）✅
> - colcon + vcs ✅
> - micro-ROS 三件套（setup/msgs/agent）全部源码编译完成，`~/microros_ws/install/` 就绪 ✅
> - Agent 实测在 UDP 9999 监听成功 ✅
> - ARM 交叉编译器 `gcc-arm-none-eabi` 已装 ✅
> - apt 依赖（git/cmake/gcc/flex/clang-tidy…）全齐 ✅
> - GitHub 主站偶发波动，已用 jsDelivr 镜像永久绕过 ✅
>
> **剩余 2 项待做**（§7.1、§7.2），都是一行命令级别的小事。

### 7.1 加 microros_ws 到 .bashrc（待做，1 行）
自检发现 `~/microros_ws/install/local_setup.bash` 没进 `.bashrc`，新终端会找不到 micro_ros_agent。
```bash
echo "source ~/microros_ws/install/local_setup.bash" >> ~/.bashrc
source ~/.bashrc
# 验证（新终端里）
ros2 pkg list | grep micro_ros_agent    # 应输出 micro_ros_agent
```

### 7.2 dialout 组（待做，访问 ttyACM 需要）
```bash
sudo usermod -aG dialout $USER
# 注销重新登录后生效（或 newgrp dialout 临时生效）
```

### 7.3 VirtualBox USB 直通（等 H743 烧好 CDC 固件后做，§9 验证 2 通过后）
默认 VirtualBox 不把 USB 设备透传进虚拟机。配置：
1. 装 **VirtualBox Extension Pack**（必须，否则 USB 2.0/3.0 直通不可用）
   - 主机下载与 VirtualBox 版本匹配的 Extension Pack
   - VirtualBox 主界面 → 菜单"管理"→"全局设定"→"扩展"→ 添加下载的包
2. 虚拟机（关机状态）→ 设置 → USB → 勾选 **"启用 USB 控制器"** → 选 **USB 2.0 (EHCI)**
3. 点 **"添加 USB 设备筛选器"**（绿色加号）
   - H743 此时已插着主机并烧了 CDC 固件，筛选器下拉列表能看到 "STMicroelectronics Virtual COM Port" 或 "STM32 ..."
   - 选中它，VID/PID/厂商自动填入
4. 启动虚拟机，把 H743 USB 线**重新插拔一次**（让 VirtualBox 抓取），虚拟机里：
   ```bash
   ls /dev/ttyACM*        # 应看到 /dev/ttyACM0
   dmesg | tail -5        # 看到 "cdc_acm: ... now attached to ttyACM0"
   ```

### 7.4 启动 micro-ROS Agent（serial）
虚拟机里（每次会话执行）：
```bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0 -b 115200
```
看到类似下面这行表示 Agent 与 H743 握手成功：
```
[...] [micrortps_agent] [info] creation of the DDS-XRCE entity succeeded
```
若一直卡着无输出：检查 H743 micro-ROS transport 是否正确 open/write（§6 的 USB CDC 回环验证 3 先过）。

### 7.5 验证（首期成功标志）
另开一个终端：
```bash
ros2 topic list              # 应看到 /counter（和 /parameter_events /rosout）
ros2 topic echo /counter     # 应持续看到 data: N (N 每秒 +1)
```
**看到递增数字即首期完成。**

---

## 8. 工程文件清单（catopr_uros 最终结构）

```
catopr_uros/
├── catopr_uros.ioc                       ← 从 743freertos.ioc 复制改造
├── .cproject / .project / .settings/     ← STM32CubeIDE 工程文件
├── STM32H743XIHX_FLASH.ld / .ld_RAM      ← 链接脚本（CubeMX 生成）
├── Core/
│   ├── Inc/  main.h, FreeRTOSConfig.h, stm32h7xx_hal_conf.h, stm32h7xx_it.h
│   └── Src/  main.c, freertos.c(含 StartUrosTask), stm32h7xx_hal_msp.c,
│              stm32h7xx_it.c, stm32h7xx_hal_timebase_tim.c,
│              syscalls.c, sysmem.c, system_stm32h7xx.c
├── Drivers/
│   ├── CMSIS/  STM32H7xx_HAL_Driver/      ← CubeMX 生成
│   └── micro_ros_stm32cubemx/             ← §4.4 手动嵌入
│       ├── core/src/
│       │   ├── custom_transports.c        ← 模板
│       │   ├── usb_cdc_transport.c        ← §4.6 自己写
│       │   ├── microros_allocators.c      ← 模板默认
│       │   └── microros_time.c            ← 模板默认
│       └── microros_static/
│           ├── include/                   ← §4.3 编译产出
│           └── library/libmicroros.a      ← §4.3 编译产出
├── USB_DEVICE/                            ← CubeMX 生成（USB CDC）
│   ├── App/usb_device.c
│   └── Target/usbd_cdc_if.c               ← 在此改 CDC_Receive_FS → 环形缓冲
└── Middlewares/ST/STM32_USB_Device_Library/  ← CubeMX 生成
```

---

## 9. 增量验证顺序（首期交付）

按下面顺序逐级验证，每级失败先排查再进下一级：

0. **上位机环境就绪**（前置，§7，**大部分已完成**）：自检报告确认 ROS2/colcon/Agent/ARM-GCC 全齐。
   仅剩 2 项 1 行命令小事：§7.1（加 local_setup 到 .bashrc）+ §7.2（dialout 组）。
   验证：`ros2 pkg list | grep micro_ros_agent` 有输出、`arm-none-eabi-gcc --version` 有输出。
1. **CubeMX 生成 + 空壳编译**：Build 0 error（此时还没加 micro-ROS 库）
2. **USB CDC 枚举**：烧录后，主机设备管理器看到 "STMicroelectronics Virtual COM Port"
   （用主机直接验证，不经过虚拟机，排除 USB 直通干扰）
3. **USB CDC 回环**：在 USB CDC 收发回调里加 `CDC_Transmit_FS(rxbuf, len)` 回显，
   主机用串口工具发数据能收到回显，证明 CDC 收发链路通
4. **micro-ROS 库编译嵌入**：上位机 `bash extra/build_micro_ros.sh` 成功产出 libmicroros.a，
   嵌入工程后 Build 0 error
5. **Agent 握手**：虚拟机配好 USB 直通（§7.4），启动 Agent，H743 上电，
   Agent 日志出现 "DDS-XRCE entity succeeded"
6. **首期成功**：`ros2 topic echo /counter` 持续看到递增数字

> 每级的失败排查点详见 §6 和 §10。

---

## 10. 风险与应对

| 风险 | 应对 |
|------|------|
| 复制 ioc 后 CubeMX 打开报外设冲突 | 删 LTDC/FMC 时引脚会释放，重新 Check 解决 |
| USB CDC 不枚举（主机看不到 COM 口） | 检查 PA11/PA12 接线、USB1 口、USB_DEVICE Class 是否选 CDC、供电（核心板 USB 供电足否） |
| 虚拟机看不到 /dev/ttyACM0 | §7.2 VirtualBox Extension Pack + USB 筛选器 + 重新插拔 |
| libmicroros.a 链接报缺符号（__errno 等） | 链接选项补 `-lgcc -lc -lm -lnosys` |
| transport_read 永久阻塞 | USB CDC 接收回调没正确 push 到环形缓冲；先用 §6.1 MessageBuffer |
| micro-ROS 收发乱码 | D-Cache 一致性，按 §6.3 处理 |
| Agent 不握手 | H743 micro-ROS transport 没正确 open/write；先用串口回环验证 CDC 链路（验证 3） |
| HardFault | USB 中断优先级 ≥ 6（§6.1）；urosTask 栈 ≥ 8KB；FreeRTOS 堆 ≥ 64KB |
| 编译 micro-ROS 库时间过长 | 首次 5-15 分钟正常；后续改 transport 不需重编库 |

---

## 11. 后续扩展（不在首期范围）

- **加摄像头**：catopr 的 OV5640 + DCMI 链路嫁接进来，新建 cameraTask，识别结果经 micro-ROS 发布
- **加屏幕**：ILI9341 软 SPI 刷屏链路嫁接（catopr 已验证）
- **自定义 msg**：定义 `Detection.msg`（x,y,w,h,label），需要在上位机编译 micro-ROS 库时一起生成
- **接收方向**：urosTask 加 subscription，接收上位机控制指令
- **micro-ROS discovery 自动配置**：用 `rmw_uros_set_micro_ros_discovery_session` 替代手动 Agent 串口参数
- **双缓冲**：cameraTask 与刷屏/识别任务共享帧缓冲升级为乒乓双缓冲（catopr spec 第 11 节预埋）
