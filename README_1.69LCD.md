# SPI 液晶屏移植说明（STM32H743 + FreeRTOS）

在反客 FK743M5-XIH6 核心板的 `743freertos` 工程上，基于反客官方历程
`2.参考例程/1.基础例程/彩色液晶屏驱动-基于1.69寸240x280分辨率.zip` 完成驱动框架移植，
并接入 FreeRTOS。**当前驱动已切换为适配 2.8 寸 ILI9341 屏**（普中 ESP32-S3 套件屏，
9 针 2.54mm 排针接口），**全部信号走 P2/P3 排针上的 GPIO，用软件 bit-bang 实现 SPI**。

> 设计变更历史：
> - **V1**：按反客 1.69 寸 SPI169M1（ST7789V2）移植，用硬件 SPI5（FPC 接口的 PK0/PJ10/PH5）。
> - **V2**：屏换成 ILI9341，但仍想用硬件 SPI5 —— **失败**，原因见下节。
> - **V3（当前）**：改用 P2/P3 排针 GPIO（PB10~PB15）+ 软件 SPI，触摸三信号也一起预留。

---

## ⚠️ 为什么不能用反客的硬件 SPI5 / FPC 接口

反客核心板上的 SPI 液晶信号（`PK0=SCK`, `PJ10=MOSI`, `PH5=NSS`, `PJ11=DC`, `PH6=BLK`）
**只接到板载的 10P FPC 0.5mm 翻盖插座**（专配反客自家 1.69 寸 SPI 屏），**没有引到
P2/P3 排针上**。原理图明确注明：

> *"被 RGB 接口、SPI 液晶接口、以及 QSPI Flash 占用的引脚没有引出"*

也就是说，如果你手上是一块 9 针 2.54mm 排针接口的屏（比如普中 ESP32-S3 套件那块），
**根本无法用 FPC 接口**，除非自己做 0.5mm→2.54mm 转接板。最实用的办法是：
**把所有信号接到 P2/P3 排针上空闲的 GPIO，用软件 SPI 驱动**。

---

## 当前配置：2.8 寸 ILI9341 屏

| 项目 | 规格 |
|------|------|
| 尺寸 | 2.8 寸 |
| 驱动 IC | **ILI9341** |
| 分辨率 | **240 × 320** |
| 接口 | 4 线 SPI，16 位 RGB565 |
| 触摸 | XPT2046 电阻触摸（**当前未启用，引脚已预留**） |
| 模组丝印 | UH784 3Q 1X12750925A（模组编号，非 IC 型号） |
| MCU 连接方式 | **P2/P3 排针 GPIO + 软件 SPI** |

---

## 一、硬件接线（全部走 P2/P3 排针，软件 SPI）

| 屏针脚 | MCU GPIO | P2/P3 排针位置 | 功能 | 说明 |
|--------|----------|----------------|------|------|
| VCC    | 3.3V     | 排针上任意 3.3V 针 | 电源 | |
| GND    | GND      | 排针上任意 GND 针 | 地   | |
| CLK    | **PB10** | 对照丝印图-正面.png 查 PB10 针号 | 软件 SPI 时钟 SCK | Mode 0，推挽输出 |
| MOSI   | **PB11** | 对照丝印图查 PB11 针号 | 软件 SPI 主出 MOSI | 推挽输出 |
| MISO   | **PB12** | 对照丝印图查 PB12 针号 | 软件 SPI 主入 MISO | 输入；显示阶段悬空也行，触摸用 |
| DC     | **PB13** | 对照丝印图查 PB13 针号 | 数据/指令选择 | 低=指令，高=数据 |
| CS1    | **PB14** | 对照丝印图查 PB14 针号 | LCD 片选 | 低有效 |
| RST    | **PB15** | 对照丝印图查 PB15 针号 | LCD 硬件复位 | 低复位，ILI9341 必须 |
| BLK    | **3.3V** | 接 3.3V 直接点亮 | 背光 | 不做 PWM 调光，最省事 |
| CS2    | **PB0**  | 对照丝印图查 PB0 针号 | 触摸 XPT2046 片选 | 低有效，**本工程预留** |
| PEN    | **PB1**  | 对照丝印图查 PB1 针号 | 触摸 PENIRQ 中断 | 低有效，**本工程预留** |

### 找针号的办法

1. 打开 `4.原理图和机械尺寸/丝印图-正面.png`。
2. 在排针 P2（24×2）和 P3（24×2）上找丝印标 `PB10`、`PB11`…`PB15`、`PB0`、`PB1` 的针。
3. 排针丝印的物理位置：P2 在板子一侧，P3 在另一侧（丝印图上有 P2/P3 字样）。

### 为什么选 PB10~PB15

①全部在 P2/P3 排针上（原理图确认）；②相邻引脚好接线；③避开 PB2(BOOT1)/PB3(JTDO)/
PB4(JNTRST) 等 JTAG/BOOT 引脚；④不占用任何外设功能（FMC/SDRAM/QSPI/LTDC/DCMI 都没用到 PB10~PB15）。

### 软件 SPI 时序参数

- **Mode 0**：CPOL=0（空闲低电平），CPHA=0（上升沿采样）
- **MSB first**
- bit-bang 实现（`HAL_GPIO_WritePin` 翻转）
- 估算速率：H7 GPIO 翻转约 10~20ns，软件 SPI 实际约 **2~4 Mbps**
  （ILI9341 写显存理论最高 ~10MHz，软件 SPI 远低于此上限，稳定可靠）

---

## 二、改动清单（相对反客官方裸机历程）

### 1. 新增文件

- `Drivers/User/Inc/`：`lcd_spi_169.h`、`lcd_fonts.h`、`lcd_image.h`、`lcd_zh_gbk.h`
- `Drivers/User/Src/`：`lcd_spi_169.c`、`lcd_fonts.c`、`lcd_image.c`、`lcd_zh_gbk.c`
- `README_1.69LCD.md`（本文件）

### 2. `Drivers/User/Inc/lcd_spi_169.h`（重写引脚宏）

- **删除**原反客的 `LCD_Backlight_*` / `LCD_DC_*`(PJ11) / `LCD_RST_*`(PI0) 宏（这些引脚都在 FPC 上，排针接不到）。
- **新增**软件 SPI 全套引脚宏（`PB10~PB15`）：`LCD_SCK_*`、`LCD_MOSI_*`、`LCD_MISO_*`、
  `LCD_DC_*`、`LCD_CS_*`、`LCD_RST_*`。
- **新增**触摸预留宏：`LCD_TCS_*`(PB0)、`LCD_TPEN_*`(PB1)。
- 保留 `LCD_Width=240` / `LCD_Height=320`、ILI9341 颜色与方向常量。

### 3. `Drivers/User/Src/lcd_spi_169.c`（核心改动）

- **删除** `extern SPI_HandleTypeDef hspi5` 和 `#define LCD_SPI hspi5`。
- **新增**底层软件 SPI 函数：
  - `static void LCD_SW_SPI_WriteByte(uint8_t byte)` — bit-bang，MSB first，Mode 0
  - `static uint8_t LCD_SW_SPI_ReadByte(void)` — 读 MISO，触摸用（本工程暂未调用）
- **改写** `LCD_WriteCommand / LCD_WriteData_8bit / LCD_WriteData_16bit`：
  DC 置位 → CS 拉低 → 软 SPI 写 → CS 拉高。
- **改写** `LCD_WriteBuff`（批量 16 位写）：整批只拉一次 CS，循环调 `LCD_SW_SPI_WriteByte`。
- **改写** `LCD_Clear / LCD_ClearRect / LCD_FillRect`：去掉 `LCD_SPI.Init.DataSize=16BIT;
  HAL_SPI_Init()` 那套硬件 SPI 切换，直接调新版 `LCD_SPI_Transmit(color, size)`。
- **改写** `LCD_SPI_Transmit` 签名：从 `(SPI_HandleTypeDef*, uint16_t, uint32_t)` 简化为
  `(uint16_t color, uint32_t size)`，内部用软 SPI 实现。
- **删除** 文件末尾整段从 HAL 库魔改来的 `LCD_SPI_TransmitBuffer` / `LCD_SPI_WaitOnFlagUntilTimeout`
  / `LCD_SPI_CloseTransfer`（基于硬件 SPI 寄存器，软 SPI 用不到）。
- **保留** `SPI_LCD_Init()` 的 ILI9341 初始化序列、RST 复位脉冲、`LCD_DELAY` 宏、
  `LCD_SetDirection()` 全部逻辑；所有上层函数（字体、绘图）不变。

### 4. `Core/Src/main.c`

- **注释掉** `MX_SPI5_Init()` 调用（保留函数体，便于将来换回硬件 SPI）。
  → 由于不调 `MX_SPI5_Init`，`HAL_SPI_MspInit` 也不会被触发，PK0/PJ10/PH5 不会被配成 SPI AF，FPC 接口保持空闲。
- **重写** `MX_GPIO_Init` 的 `USER CODE BEGIN/END MX_GPIO_Init_2` 区域：
  - 使能 `__HAL_RCC_GPIOB_CLK_ENABLE()`
  - 配置 PB10/PB11/PB13/PB14/PB15/PB0 推挽输出（SCK/MOSI/DC/CS/RST/CS2），`GPIO_SPEED_FREQ_VERY_HIGH`
  - 配置 PB12 输入下拉（MISO）
  - 配置 PB1 输入上拉（PEN）
  - 初始电平：SCK=低、CS=高、CS2=高、RST=高
- `USER CODE BEGIN Includes`：`#define LCD_USE_OS_DELAY` + `lcd_spi_169.h`；可选 `#define LCD_SHOW_CHINESE`。
- `USER CODE BEGIN PV`：`lcdTaskHandle` + `lcdTask_attributes`（栈 4KB，`osPriorityBelowNormal`）。
- `USER CODE BEGIN RTOS_THREADS`：`osThreadNew(StartLcdTask, ...)`。
- `USER CODE BEGIN/END 4`：实现 `StartLcdTask()` —— 调 `SPI_LCD_Init()` 初始化，循环演示。
- `MX_LTDC_Init()` / `MX_DCMI_Init()` 调用注释（RGB 屏/摄像头未用）。

### 5. `Core/Inc/FreeRTOSConfig.h`

- `configTOTAL_HEAP_SIZE` 16384 → 24576（给 lcdTask 留堆空间）。

### 6. `.cproject`

- 两处 `includepaths` 追加 `../Drivers/User/Inc`。

---

## 三、中文显示（编码很重要）

反客中文字库 `lcd_fonts.c` 是**小字库**（用到才取模），字模索引按 **GBK** 字节存储；
`LCD_DisplayText`/`LCD_DisplayChinese` 按"汉字 = 2 字节"比对。

本工程源文件是 UTF-8。中文字符串集中放在 **GBK 编码**的 `lcd_zh_gbk.c`（已用脚本生成，
选用的字均不含 0x5c 字节，编译安全）。`main.c` 顶部 `#define LCD_SHOW_CHINESE` 可开关。

> 在 STM32CubeIDE 里改 `lcd_zh_gbk.c` 编码：
> 右键 → Properties → Resource → Text file encoding → Other → `GBK`。

---

## 四、运行效果

上电后串口（USART1，PA9/PA10，115200）输出：

```
FreeRTOS running on FK743M5-XIH6, tick=0
[lcd] ILI9341 240x320 initialized (soft SPI on PB10-PB15).
[lcd] loop=0 bg=0
...
```

屏幕每 2 秒切换一次背景色（黑/白/亮蓝/亮绿/亮黄/亮灰），显示标题、循环计数、
矩形/圆/直线、系统 tick。板载 LED（PC13）按 0.5Hz 闪烁。

---

## 五、验证要点（上电后检查）

| 现象 | 可能原因 | 处理 |
|------|----------|------|
| 全白屏 | PB15(RST) 没接 / 复位序列没执行 | 确认 PB15 接屏 RST，万用表测上电瞬间有低-高跳变 |
| 全黑/无反应 | 电源没接 / CS 一直高 | 确认 VCC=3.3V、GND、BLK 接 3.3V；CS 必须接 PB14 |
| 红蓝互换 | 0x36 的 BGR 位没置对 | 检查 `LCD_SetDirection` 里 0x36 数据，bit3 应为 1 |
| 花屏/雪花 | 软件 SPI 时序错误 / 走线太长 | 检查杜邦线长度；必要时降低 `GPIO_SPEED_FREQ`（其实软 SPI 已很慢） |
| 坐标错位 | 偏移没设对 | 确认 `LCD_SetDirection` 里 X_Offset=Y_Offset=0 |
| 上下颠倒 | 0x36 方向位不对 | 换 Direction_V_Flip / 调整 0x36 的 MX/MY 位 |
| 颜色深浅不对 | 0x36 的 BGR 位反了 | 把 BGR(bit3) 在 1 和 0 之间切换试 |
| 显示但很慢 | 软件 SPI 固有开销 | 正常现象；如要更快可换回硬件 SPI（见下节） |

---

## 六、想换回硬件 SPI（提高刷屏速度）怎么做

如果将来你想用硬件 SPI 提速（软件 SPI 约 2~4Mbps，硬件 SPI5 可到 15~60Mbps）：

1. **前提**：必须用反客自家 1.69 寸 SPI 屏（FPC 接口），或自制 FPC→排针转接板。
2. 在 `main.c` 恢复 `MX_SPI5_Init()` 调用（取消注释）。
3. 在 `lcd_spi_169.c` 顶部恢复 `extern SPI_HandleTypeDef hspi5; #define LCD_SPI hspi5`。
4. 把 `LCD_WriteCommand/WriteData_*` / `LCD_WriteBuff` / `LCD_Clear*` 等改回用 `HAL_SPI_Transmit`。
5. 引脚宏改回反客的 PK0/PJ10/PH5/PJ11/PH6/PI0。

> **不推荐**为了一块屏去改硬件设计。软件 SPI 速度完全够 ILI9341 流畅刷静态界面和动画。

---

## 七、后续：启用触摸（XPT2046）

当前只点亮了显示，触摸未启用。**好消息：本工程已把触摸三信号预留好**（PB0/PB1/PB12），
后续只要写 XPT2046 驱动即可，无需重新规划引脚或改 SPI 配置。

要启用触摸需做：

1. **接线**（已规划，照表接即可）：
   - MISO → **PB12**（已配置为输入）
   - CS2  → **PB0**（已配置为推挽输出，初始高=不选中）
   - PEN  → **PB1**（已配置为输入上拉）

2. **新建 `xpt2046.c/.h`**：
   - 用同一个软件 SPI（SCK=PB10, MOSI=PB11, MISO=PB12）
   - 片选 CS2=PB0（不影响 LCD 的 CS1=PB14）
   - 发 0x90/0xD0 控制字读 12 位 ADC 坐标
   - 做 4 点校准，把原始 ADC 值映射到 240×320 像素

3. **PEN 中断**（可选）：把 PB1 改成 `GPIO_MODE_IT_FALLING`，在 EXTI1 ISR 里发任务通知，
   唤醒触摸扫描。

4. **共享 SPI 注意**：LCD 和 XPT2046 共用 SCK/MOSI/MISO 三线，靠各自的 CS 区分。
   读取触摸时先 `LCD_CS_HIGH`（释放 LCD），再 `LCD_TCS_LOW`（选中触摸）。
