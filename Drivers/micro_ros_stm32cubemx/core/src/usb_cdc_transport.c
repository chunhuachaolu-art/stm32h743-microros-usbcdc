/* USB CDC micro-ROS custom transport binding.
 * 把 micro-ROS 的 transport 4 个回调（open/close/write/read）接到 USB CDC。
 *
 * 数据流：
 *   上行（H743 → Agent）：rcl_publish → libmicroros 序列化 → transport_write → CDC_Transmit_FS → USB
 *   下行（Agent → H743）：USB → CDC_Receive_FS (ISR) → xStreamBufferSendFromISR → transport_read (阻塞读) → libmicroros
 *
 * 接收桥用 StreamBuffer（非 MessageBuffer）：
 *   uxr framing 读状态机会以小步长（4~5 字节）反复调用 transport_read。
 *   MessageBuffer 是"整消息取"语义，len 小于消息时返回 0 且不消费 → 数据卡死。
 *   StreamBuffer 是字节流，返回 min(可用, len)，与 uxr 契合。
 *
 * 依赖：Task 6 拷来的 micro-ROS 头文件（uxr/client/transport.h 等）。
 * 本文件在 Task 6 完成前编译会报"头文件找不到"，属正常。
 */

#include <stdbool.h>
#include <string.h>

/* micro-ROS transport 接口头文件（Task 6 拷来后才存在） */
#include "uxr/client/core/communication/communication.h"
#include "uxr/client/config.h"
#include "uxr/client/transport.h"

/* USB CDC 发送接口（CubeMX 生成） */
#include "usbd_cdc_if.h"

/* FreeRTOS StreamBuffer（接收桥）+ 延时。
 * 用 StreamBuffer 而非 MessageBuffer：uxr framing 读状态机会以小步长
 * （如 4 字节）反复调用 transport_read，MessageBuffer 是"整消息取"语义，
 * len 小于消息长度时返回 0 且不消费 → 数据卡死，握手无法建立。
 * StreamBuffer 是字节流语义，返回 min(可用, len) 字节，与 uxr 契合。 */
#include "FreeRTOS.h"
#include "task.h"
#include "stream_buffer.h"

/* USB 设备句柄（用于判断枚举状态）。
 * hUsbDeviceFS 定义在 USB_DEVICE/App/usb_device.c，usb_device.h 未声明，需 extern。 */
#include "usb_device.h"
extern USBD_HandleTypeDef hUsbDeviceFS;

extern StreamBufferHandle_t g_rxMsgBuf;   /* 定义在 main.c */

/* micro-ROS transport: 打开 —— 等 USB 设备枚举完成（最多 1 秒） */
bool usb_cdc_transport_open(struct uxrCustomTransport *transport)
{
  (void)transport;
  int wait_ms = 1000;
  while (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED && wait_ms > 0) {
    vTaskDelay(pdMS_TO_TICKS(10));
    wait_ms -= 10;
  }
  return (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED);
}

/* micro-ROS transport: 关闭（USB CDC 由 CubeMX 管理，无需额外关闭） */
bool usb_cdc_transport_close(struct uxrCustomTransport *transport)
{
  (void)transport;
  return true;
}

/* micro-ROS transport: 发送 —— 写到 USB CDC。
 * 必须阻塞到发送完成（参考 micro_ros_stm32cubemx_utils 的 dma_transport：
 *   while(gState != READY) osDelay(1)）。
 * 否则 CDC_Transmit_FS 在上一帧未发完时返回 USBD_BUSY，若直接返回 0，
 * uxr 会以为发送失败，可靠流消息被丢弃 → 永远收不到 ACK → heartbeat 重试卡死。
 * 这里用有限重试循环，等 TxState 空闲后再发。 */
size_t usb_cdc_transport_write(struct uxrCustomTransport *transport,
                               const uint8_t *buf, size_t len, uint8_t *errcode)
{
  (void)transport;
  uint8_t ret;
  int wait_ms = 0;
  /* 上层传入的 buf 是 uxr 内部 buffer，调用期间指针稳定，可多次重试同一 buf */
  do {
    ret = CDC_Transmit_FS((uint8_t *)buf, (uint16_t)len);
    if (ret == USBD_OK) {
      *errcode = 0;
      return len;
    }
    if (ret == USBD_BUSY) {
      vTaskDelay(pdMS_TO_TICKS(1));
      wait_ms++;
    } else {
      break;  /* USBD_FAIL 或其它，不再重试 */
    }
  } while (wait_ms < 100);   /* 最多等 100ms，避免永久阻塞 */
  *errcode = ret;
  return 0;
}

/* micro-ROS transport: 接收 —— 从 StreamBuffer 阻塞读（带超时）。
 * StreamBuffer 是字节流语义：返回 min(可用字节, len)，绝不会因 len 小于
 * 某条消息而返回 0 卡死。uxr framing 读状态机会以小步长（4~5 字节）反复
 * 调用本函数，StreamBuffer 正好匹配这种访问模式。 */
size_t usb_cdc_transport_read(struct uxrCustomTransport *transport,
                              uint8_t *buf, size_t len, int timeout, uint8_t *errcode)
{
  (void)transport;
  size_t got = xStreamBufferReceive(g_rxMsgBuf, buf, len, pdMS_TO_TICKS(timeout));
  *errcode = 0;
  /* Task 9 Phase 6 诊断计数器（定义在 main.c）*/
  extern volatile uint32_t g_trd_calls, g_trd_bytes, g_trd_zero;
  g_trd_calls++;
  g_trd_bytes += got;
  if (got == 0) g_trd_zero++;
  return got;
}
