/**
 ******************************************************************************
 * @file      microros_stubs.c
 * @brief     micro-ROS / newlib-nano 链接桩（stubs）
 *
 * 作用：libmicroros.a 中残留的若干 PC 端系统调用 / C++ 运行时符号
 * 在 Cortex-M 上没有对应实现。这些桩提供最小满足：
 *
 *   clock_gettime() —— rcutils/microxrcedds 用它取单调时基；
 *                      newlib-nano 没实现，用 HAL_GetTick() 提供毫秒级 CLOCK_MONOTONIC。
 *
 *   __cxa_begin_catch / __cxa_end_catch / __cxa_pure_virtual /
 *   __cxa_throw / __cxa_allocate_exception —— C++ 异常 / RTTI。
 *                      正常 MCU 路径不会触发（rmw 已静态绑定、C 接口不走异常），
 *                      仅为消除 rosidl_typesupport_introspection_cpp
 *                      残留 obj 的未定义引用；若被调用则记录到 g_uros_stub_fault。
 *
 *   __sync_(fetch_and_add|synchronize) —— GCC 内嵌原子 builtin 回退，
 *                      Cortex-M7 上由 libgcc 提供真正的实现，这里只是兜底。
 *
 * 注：所有桩都是 weak（默认），真实实现（如 libgcc）会覆盖之。
 ******************************************************************************
 */

#include <stdint.h>
#include <time.h>
#include <sys/time.h>
#include "stm32h7xx_hal.h"

/* 上层可观察的故障计数器：任何"本不该被调用"的桩被触发时自增。
 * 调试期可读此值判断 micro-ROS 是否误入 PC 端代码路径。 */
volatile uint32_t g_uros_stub_fault = 0;

/* ------------------------------------------------------------------ *
 *  POSIX clock_gettime —— 提供 CLOCK_MONOTONIC / CLOCK_REALTIME
 *  时基 = HAL_GetTick() (SysTick 毫秒 tick)。精度 1ms，足够 micro-ROS。
 * ------------------------------------------------------------------ */
__attribute__((weak))
int clock_gettime(clockid_t clk_id, struct timespec *tp)
{
  (void)clk_id;
  if (tp == (struct timespec *)0) {
    return -1;
  }
  uint32_t ms = HAL_GetTick();
  tp->tv_sec  = (time_t)(ms / 1000U);
  tp->tv_nsec = (long)((ms % 1000U) * 1000000L);
  return 0;
}

/* 兼容 micro-ROS 部分代码（rcutils/testing）调用 gettimeofday 的情形 */
__attribute__((weak))
int gettimeofday(struct timeval *tv, void *tz)
{
  (void)tz;
  if (tv == (struct timeval *)0) {
    return -1;
  }
  uint32_t ms = HAL_GetTick();
  tv->tv_sec  = (long)(ms / 1000U);
  tv->tv_usec = (long)((ms % 1000U) * 1000L);
  return 0;
}

/* ------------------------------------------------------------------ *
 *  C++ 异常运行时桩（rmw 静态绑定后正常路径不会触发；
 *  仅消除 typesupport_introspection_cpp 残留 obj 的未定义引用）
 * ------------------------------------------------------------------ */
__attribute__((weak))
void __cxa_pure_virtual(void)
{
  g_uros_stub_fault++;
  while (1) { /* 不应到达；保留便于断点定位 */ }
}

__attribute__((weak))
void *__cxa_begin_catch(void *thrown_object)
{
  (void)thrown_object;
  g_uros_stub_fault++;
  return (void *)0;
}

__attribute__((weak))
void __cxa_end_catch(void)
{
  g_uros_stub_fault++;
}

__attribute__((weak))
void __cxa_throw(void *thrown_object, void *tinfo, void (*dest)(void *))
{
  (void)thrown_object; (void)tinfo; (void)dest;
  g_uros_stub_fault++;
  while (1) { }
}

__attribute__((weak))
void *__cxa_allocate_exception(size_t thrown_size)
{
  (void)thrown_size;
  g_uros_stub_fault++;
  return (void *)0;
}

/* ------------------------------------------------------------------ *
 *  GCC __sync 内建原子回退（一般由 libgcc 提供；兜底用关中断临界区）
 * ------------------------------------------------------------------ */
__attribute__((weak))
void __sync_synchronize(void)
{
  __DMB();
}

__attribute__((weak))
int32_t __sync_fetch_and_add_4(volatile void *ptr, int32_t value)
{
  int32_t result;
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  result = *(volatile int32_t *)ptr;
  *(volatile int32_t *)ptr = result + value;
  __set_PRIMASK(primask);
  return result;
}
