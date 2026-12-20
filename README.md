# catopr_uros — STM32H743 micro-ROS 工程入口

反客 FK743M5-XIH6 核心板上的 micro-ROS 工程：FreeRTOS + micro-ROS（静态库），
`urosTask` 以 1Hz 把 `std_msgs/Int32` 递增计数发布到 `/counter`，经 USB CDC 传到
VM 里的 `micro_ros_agent`，桥接到 ROS2 Humble。

**完整链路说明、实测结果、三个根因修复、VM 侧操作、排错速查 → 见 [`docs/micro_ros_link.md`](docs/micro_ros_link.md)**

设计文档：[`docs/specs/2026-07-27-catopr-uros-design.md`](docs/specs/2026-07-27-catopr-uros-design.md) ｜ 实施计划：[`docs/plans/2026-07-27-catopr-uros.md`](docs/plans/2026-07-27-catopr-uros.md)

## 工程结构

```
catopr_uros/
├── Core/Src/main.c              ← SystemClock_Config（HSI48）、StartUrosTask、diagTask（已禁用）
├── USB_DEVICE/App/usbd_cdc_if.c ← CDC_Receive_FS ISR：下行字节 → StreamBuffer
├── Drivers/micro_ros_stm32cubemx/
│   ├── core/src/usb_cdc_transport.c   ← custom transport 4 回调（open/close/write/read）
│   └── microros_static/library/       ← 预编译静态库 + micro-ROS headers
└── catopr_uros.launch                ← STM32CubeIDE 调试启动配置
```

## 快速验证

1. 编译烧录本工程。
2. VM 侧：`ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0 -v 6`
3. 另一终端：`ros2 topic echo /counter`
4. 应在 ~1 秒内看到 `data: N` 每秒 +1。

详细步骤和坑 → [`docs/micro_ros_link.md`](docs/micro_ros_link.md)

## 许可证

- 自有代码（`Core/`、`USB_DEVICE/`、`.ld` 链接脚本、launch 配置与文档）以 MITNC-1.0（MIT + No Claude）发布，见 [`LICENSE`](LICENSE)。
- `Drivers/`、`Middlewares/` 下的第三方组件（ST HAL、CMSIS、STM32 USB Device Library、FreeRTOS、micro-ROS）保持各自上游许可证（BSD-3-Clause / Apache-2.0 / MIT），不在根 LICENSE 覆盖范围内。
