/**
  ******************************************************************************
  * @file    pc_log.c
  * @brief   串口日志实现
  *
  * 为什么不用 printf：
  *   本工程的 syscalls.c 只声明了 __weak __io_putchar 却没实现，
  *   直接调用 printf 会跳到空指针。这里自己格式化 + 直接发 USART1，
  *   既安全又不会把 BLE 协议栈的时序拖垮（带 20ms 超时）。
  ******************************************************************************
  */
#include <stdio.h>
#include <stdarg.h>
#include "main.h"
#include "hw_if.h"
#include "pc_log.h"

static uint8_t  s_ready = 0;
static uint32_t s_dropped = 0;

void pc_log_init(void)
{
  s_ready = 1;
  s_dropped = 0;
}

void pc_log_write(int level, const char *fmt, ...)
{
  char buf[PC_LOG_BUF];
  va_list ap;
  int n;

  if (!s_ready || level > PC_LOG_LEVEL)
  {
    return;
  }

  va_start(ap, fmt);
  n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);

  if (n <= 0)
  {
    return;
  }
  if (n >= (int)sizeof(buf))
  {
    n = (int)sizeof(buf) - 1;   /* 截断，保证不越界 */
  }

  /* 追加换行，统一 115200 8N1 */
  if (n < (int)sizeof(buf) - 3)
  {
    buf[n++] = '\r';
    buf[n++] = '\n';
  }
  buf[n] = '\0';

  if (HW_UART_Transmit(PC_LOG_UART, (uint8_t *)buf, (uint16_t)n, PC_LOG_TIMEOUT_MS) != hw_uart_ok)
  {
    s_dropped++;   /* 串口忙就丢弃，绝不阻塞业务 */
  }
}

uint32_t pc_log_dropped(void)
{
  return s_dropped;
}
