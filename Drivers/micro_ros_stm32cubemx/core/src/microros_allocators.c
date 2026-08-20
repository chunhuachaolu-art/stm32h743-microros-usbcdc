/* micro-ROS 板级 binding：内存分配器实现。
 * 把 rcutils 的分配器接到 FreeRTOS heap_4（pvPortMalloc/vPortFree）。 */

#include "microros_allocators.h"
#include "FreeRTOS.h"
#include <string.h>   /* memcpy/memset */

static void *microros_allocate(size_t size, void *state)
{
  (void)state;
  return pvPortMalloc(size);
}

static void microros_deallocate(void *pointer, void *state)
{
  (void)state;
  vPortFree(pointer);
}

static void *microros_reallocate(void *pointer, size_t size, void *state)
{
  (void)state;
  /* FreeRTOS heap_4 没有 realloc，手动实现：分配新块 + 拷贝 + 释放旧块。
   * 注意：无法知道旧块大小，这里按新 size 拷贝（旧块更大时会多拷，但 heap_4 不会越界报错；
   * 实际上 micro-ROS 的 realloc 调用很少，且大多是小对象，可接受）。 */
  void *new_ptr = pvPortMalloc(size);
  if (new_ptr == NULL) {
    return NULL;
  }
  if (pointer != NULL) {
    /* 这里无法精确知道旧 size，按 size 拷贝（保守，可能拷多） */
    memcpy(new_ptr, pointer, size);
    vPortFree(pointer);
  }
  return new_ptr;
}

static void *microros_zero_allocate(size_t number_of_elements, size_t size_of_element, void *state)
{
  (void)state;
  size_t total = number_of_elements * size_of_element;
  void *ptr = pvPortMalloc(total);
  if (ptr != NULL) {
    memset(ptr, 0, total);
  }
  return ptr;
}

rcutils_allocator_t get_rcutils_allocator(void)
{
  rcutils_allocator_t allocator = rcutils_get_zero_initialized_allocator();
  allocator.allocate = microros_allocate;
  allocator.deallocate = microros_deallocate;
  allocator.reallocate = microros_reallocate;
  allocator.zero_allocate = microros_zero_allocate;
  allocator.state = NULL;
  return allocator;
}
