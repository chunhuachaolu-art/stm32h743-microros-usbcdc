# micro-ROS 链路说明（STM32H743 ↔ Ubuntu VM）

反客 FK743M5-XIH6 核心板上跑 micro-ROS：`urosTask` 以 1Hz 把 `std_msgs/Int32`
递增计数发布到 `/counter`，经 USB CDC 传到 VirtualBox Ubuntu VM 里的
`micro_ros_agent`，再桥接到 ROS2 Humble DDS，最终 `ros2 topic echo /counter`
能看到 `data: N` 每秒 +1。

本文件记录**实测可用的链路、两个根因修复、VM 侧操作、以及如何复现/排错**。
代码主体在 `catopr_uros/`，辅助脚本和本文档在 `docs/`。

---

## 1. 硬件 / 软件版本

| 项 | 值 |
|---|---|
| 核心板 | 反客 FK743M5-XIH6（STM32H743XIH6，Cortex-M7 @ 480MHz） |
| USB | 板载 USB Type-C，OTG_FS，枚举为 CDC-ACM |
| MCU 固件 | FreeRTOS + micro-ROS（micro_ros_stm32cubemx 静态库） |
| USB 下行 | `/dev/ttyACM0`（VirtualBox USB 直通） |
| Host | VirtualBox Ubuntu 22.04，ROS2 Humble |
| Agent | `micro_ros_agent`（serial 模式，`--dev /dev/ttyACM0 -v 6`） |

时钟配置（`catopr_uros/Core/Src/main.c` `SystemClock_Config`）：
- HSE 25MHz → PLL（M=5,N=192,P=2,R=2）→ SYSCLK 480MHz
- **HSI48 必须显式开启**（`RCC_HSI48_ON`）—— 这是 USB OTG_FS PHY 的 48MHz 时钟源，
  不开则 USB 完全不枚举。详见第 4 节根因 #0。

---

## 2. 数据流

```
STM32H743 urosTask                VirtualBox Ubuntu VM
┌─────────────────────┐           ┌──────────────────────────┐
│ rcl_publish(Int32)  │           │ micro_ros_agent (serial) │
│   ↓ CDR 序列化      │           │   --dev /dev/ttyACM0     │
│ usb_cdc_transport_  │  USB CDC  │   ↓ HDLC 去 framing      │
│   write ─────────────────────────→   ↓ XRCE-DDS 解析       │
│   (CDC_Transmit_FS) │           │   ↓ DDS 网桥             │
│                     │           │   ↓                      │
│ usb_cdc_transport_  │  USB CDC  │ ros2 topic echo /counter │
│   read ←─────────────────────────┘                         │
│   (StreamBuffer)    │  Agent 下行帧                         │
└─────────────────────┘           └──────────────────────────┘
```

关键文件：

- `catopr_uros/Drivers/micro_ros_stm32cubemx/core/src/usb_cdc_transport.c`
  — custom transport 的 4 个回调（open/close/write/read）。
- `catopr_uros/USB_DEVICE/App/usbd_cdc_if.c`
  — `CDC_Receive_FS` ISR 把下行字节 push 进 `g_rxMsgBuf`（StreamBuffer）。
- `catopr_uros/Core/Src/main.c`
  — `StartUrosTask`：注册 transport → `rclc_support_init` → 建 node/publisher → 1Hz 发。
- `catopr_uros/Drivers/micro_ros_stm32cubemx/microros_static/library/`
  — 预编译静态库（含 `libmicroros` + micro-ROS headers）。

---

## 3. 实测结果（第一阶段验收）

VM 侧 `micro_ros_agent -v 6` 日志（开机后无人工干预）：

```
112.466 session established
112.487 participant created
112.493 topic created
112.496 publisher created
112.499 datawriter created
```

另一终端：

```
$ ros2 topic list
/counter
/parameter_events
/rosout

$ ros2 topic echo /counter
data: 32
---
data: 33
---
data: 34
---
data: 35
---
```

1Hz 递增，稳定。**用户检查点 D 通过。**

> 注：实测中观察过一次 `122.157 session re-established`（USB 物理抖动/枚举重连），
> 之后自动恢复继续发，不影响功能。

---

## 4. 三个根因修复（调试史）

握手从"完全连不上"到"稳定 echo"，定位并修了 3 个独立 bug。每个都按
「先证根因，再改代码」的流程，不留猜测式修改。

### 根因 #0 — HSI48 未启用，USB 不枚举

**现象**：板子插上 USB，PC（VM）端 `lsusb` 完全看不到设备，连"未知设备"都没有。
D+ 上拉从未拉起。

**根因**：`usbd_conf.c` 把 USB OTG_FS 时钟源配成 `RCC_USBCLKSOURCE_HSI48`，
但 `HAL_RCCEx_PeriphCLKConfig` 只切时钟多路复用器，**不会自行启动 HSI48 振荡器**。
CubeMX 已知坑：勾选"USB 时钟源 = HSI48"后，RCC 振荡器列表里 HSI48 也要单独勾上，
但 CubeMX 不强制关联这两项。

**修复**：`SystemClock_Config` 里显式开 HSI48：

```c
RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE
                                 | RCC_OSCILLATORTYPE_LSE
                                 | RCC_OSCILLATORTYPE_HSI48;
RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;   // ← 关键，CubeMX 默认不加
```

### 根因 #1 — MessageBuffer 卡死，握手建不起来

**现象**：USB 枚举正常，agent 收到板子上行 CREATE_CLIENT（0x80）并回 STATUS，
但板子的 `transport_read` 永远读不到 STATUS，session 一直建不起来。
agent 日志只看到反复重发 CREATE_CLIENT，从无 session established。

**根因**：接收桥用了 `MessageBuffer`。`xMessageBufferReceive` 是**整消息取语义**：
当请求长度 `len` 小于缓冲里完整消息长度时，返回 0 且**不消费任何字节**。
而 uxr framing 读状态机会以小步长（4~5 字节）反复调用 `transport_read`，
CDC ISR 却把 agent 发来的整帧（如 26 字节 STATUS）作为一条消息塞进去。
→ 读 4 字节请求遇到 26 字节消息 → 返回 0 → 消息永远卡在 buffer → 握手死锁。

**修复**：三个文件统一改用 `StreamBuffer`（字节流语义，返回 `min(可用, len)`）：

- `main.c`：`xMessageBufferCreateStatic` → `xStreamBufferCreateStatic`（trigger level=1）
- `usbd_cdc_if.c`：`xMessageBufferSendFromISR` → `xStreamBufferSendFromISR`
- `usb_cdc_transport.c`：`xMessageBufferReceive` → `xStreamBufferReceive`

改完握手立即通（session established）。

### 根因 #2 — transport_write 非阻塞，BUSY 时丢包

**现象**：握手通了（session established），但 `participant/topic/publisher/datawriter`
一直建不起来。agent 日志：板子反复重发 HEARTBEAT（100ms 间隔），约 900ms 后放弃，
进入死循环。`ros2 topic list` 没有 `/counter`。

**根因**：原 `transport_write` 直接 `return (ret==USBD_OK)?len:0`。
但 `CDC_Transmit_FS` 在上一帧未发完（`TxState != 0`）时返回 `USBD_BUSY`——
这不是真错，只是"忙，稍后重试"。直接返回 0 让 uxr 以为发送失败，
**可靠流消息（CREATE_PARTICIPANT 等）被丢弃**，永远收不到 ACK → heartbeat 重试到超时。

**修复**：对齐 `micro_ros_stm32cubemx_utils` 官方 `dma_transport.c` 的阻塞语义
（`while(gState != READY) osDelay(1)`），改成有限重试循环：

```c
size_t usb_cdc_transport_write(struct uxrCustomTransport *transport,
                               const uint8_t *buf, size_t len, uint8_t *errcode)
{
  (void)transport;
  uint8_t ret;
  int wait_ms = 0;
  do {
    ret = CDC_Transmit_FS((uint8_t *)buf, (uint16_t)len);
    if (ret == USBD_OK) { *errcode = 0; return len; }
    if (ret == USBD_BUSY) { vTaskDelay(pdMS_TO_TICKS(1)); wait_ms++; }
    else break;                 /* USBD_FAIL 等真错，不重试 */
  } while (wait_ms < 100);      /* 最多等 100ms */
  *errcode = ret;
  return 0;
}
```

> 用 `vTaskDelay` 而非 `osDelay`：本文件只 include 了 `task.h`，
> `osDelay` 来自 CMSIS-RTOS2 头（`cmsis_os2.h`），不 include 会报
> `implicit declaration of function 'osDelay'`。两者行为等价（都是 1ms tick 延时）。

改完 `/counter` 立即出现，echo 正常。**这是第一阶段验收的关键修复。**

---

## 5. VM 侧操作（复现 / 验收）

VM 里需要先装好 `micro_ros_agent`（colcon 编译 `micro_ros_setup` 的 agent target）。
单次验收流程：

```bash
# 终端 1：起 agent
source /opt/ros/humble/setup.bash
source ~/microros_agent_ws/install/setup.bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0 -v 6
```

```bash
# 终端 2：确认 topic + echo
source /opt/ros/humble/setup.bash
ros2 topic list              # 应看到 /counter
ros2 topic echo /counter     # 应看到 data: N 每秒 +1
```

板子上电 / 按 RST 复位后，agent 日志应在 ~1 秒内出现：
`session established → participant/topic/publisher/datawriter created`。

> `/dev/ttyACM0` 在板子复位时会重新枚举，agent 那条 ttyACM0 fd 会变 stale（读返回 EIO）。
> 重启 agent 即可。这是 USB CDC 设备的通病，非本工程问题。

VirtualBox USB 直通配置：设备 → USB → 勾选 STM32 设备（VID 0x ST），加 USB 设备筛选器。
板子每次复位后筛选器会自动重新抓取。

---

## 6. 代码里的诊断残留（保留，未启用）

第一阶段调试时加了一批诊断计数器和 FAIL 路径 USB 输出。**功能已验收通过，
这些诊断默认不启动、不影响运行**，但代码保留，便于第二阶段（摄像头/屏幕）出问题时
快速重新启用复现。具体：

| 位置 | 内容 | 状态 |
|---|---|---|
| `main.c:271` | `diagTaskHandle = osThreadNew(...)` | **已注释**，不启动 |
| `main.c` `StartDiagTask` | 每秒用 `CDC_Transmit_FS` 发 `DIAG calls=X bytes=Y drops=Z` | 函数体在，不调用 |
| `main.c` `g_cdc_rx_*` / `g_trd_*` | volatile 计数器定义 | 在，被 ISR/transport_read 自增（无锁，纯计数） |
| `usb_cdc_transport.c:104-107` | `transport_read` 里 `g_trd_*` 自增 | 在，每帧执行 |
| `usbd_cdc_if.c:279-289` | `CDC_Receive_FS` ISR 里 `g_cdc_rx_*` 自增 | 在，每次下行触发 |
| `main.c` 3 处 FAIL 路径 | `support/node/publisher_init` 失败时 USB 发诊断行 | 在，仅 init 失败时触发 |

**若要重新启用 diagTask 排查**：取消 `main.c:271` 的注释即可。但注意——
diagTask 与 urosTask **共用同一个 USB CDC IN 端点和 TxState**，并发 `CDC_Transmit_FS`
会导致输出字节交错 + TxState/SetRxBuffer 竞态，破坏 framing。所以**只在握手本身已断、
需要诊断时启用**；握手正常时绝不能开，否则会出现 `session re-established` 周期重连。

---

## 7. 关键配置常量（micro-ROS 静态库）

`microros_static/library/include/uxr/client/config.h`：

- `UXR_CONFIG_CUSTOM_TRANSPORT_MTU 512` — custom transport 单帧上限
- `UXR_CONFIG_MIN_HEARTBEAT_TIME_INTERVAL 100` — HEARTBEAT 最小重发间隔（ms），对应日志里的 100ms 重试
- `UCLIENT_PROFILE_STREAM_FRAMING` + `UCLIENT_PROFILE_CUSTOM_TRANSPORT` — 启用 HDLC framing + custom transport
- `/* #undef UCLIENT_PROFILE_MULTITHREAD */` — **无后台读线程**，transport_read 由 uxr 读循环在 urosTask 上下文同步调用

`microros_static/library/include/rmw_microxrcedds_c/config.h`：

- `RMW_UXRCE_ENTITY_CREATION_TIMEOUT 1000` — 实体创建超时（ms），对应日志里的 ~900ms 后放弃
- `RMW_UXRCE_STREAM_HISTORY_INPUT/OUTPUT 4` — reliable 流历史深度
- `RMW_UXRCE_MAX_NODES 1`, `MAX_PUBLISHERS 10` — 实体上限（本工程用 1 node + 1 publisher）

重新配这些常量需要**重编 micro-ROS 静态库**（不是普通重新编译工程），流程见
`micro_ros_stm32cubemx` 仓库的 `scripts/` 目录。

---

## 8. 排错速查

| 现象 | 先查 |
|---|---|
| VM `lsusb` 看不到 STM32 | HSI48 是否开（根因 #0）；USB 线/Type-C；VirtualBox 筛选器 |
| agent 收到 CREATE_CLIENT 但无 session established | 接收桥是否 StreamBuffer（根因 #1）；`g_cdc_rx_calls` 是否 >0 |
| session established 但无 participant | transport_write 是否阻塞重试（根因 #2）；`g_trd_*` 计数器 |
| 周期性 session re-established | diagTask 是否误启用（第 6 节）；USB 物理接触 |
| `ros2 topic echo` 卡住不动 | agent 是否还在跑；`/dev/ttyACM0` 是否 stale（重启 agent） |

诊断计数器读取方法：取消 `main.c:271` 注释启动 diagTask，板子会用 CDC 发
`DIAG t=N calls=X bytes=Y drops=Z errh=W` ASCII 行；VM 侧
`cat /dev/ttyACM0` 或 `screen /dev/ttyACM0 115200` 可看。详见 `docs/diag_usb.py`。
