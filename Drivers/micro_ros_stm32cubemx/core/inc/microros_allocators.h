/* micro-ROS 板级 binding：内存分配器。
 * micro-ROS 的 rcutils/rcl 内部用 rcutils_allocator_t 做动态分配，
 * 在 MCU 上我们接到 FreeRTOS 的 pvPortMalloc/vPortFree（heap_4）。
 * 这是 micro_ros_stm32cubemx 官方模板的标准做法。 */

#ifndef MICROROS_ALLOCATORS_H
#define MICROROS_ALLOCATORS_H

#include <rcutils/allocator.h>

/* 返回一个用 FreeRTOS heap 的 rcutils_allocator_t */
rcutils_allocator_t get_rcutils_allocator(void);

#endif /* MICROROS_ALLOCATORS_H */
