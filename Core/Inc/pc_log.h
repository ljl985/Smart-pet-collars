/**
  ******************************************************************************
  * @file    pc_log.h
  * @brief   串口日志（不依赖 printf 的 _io_putchar，直接走 USART1）
  ******************************************************************************
  */
#ifndef PC_LOG_H
#define PC_LOG_H

#include <stdint.h>
#include "pc_config.h"

void pc_log_init(void);
void pc_log_write(int level, const char *fmt, ...);
/** 因串口忙被丢弃的日志条数（评估日志开销用） */
uint32_t pc_log_dropped(void);

/* 分级日志：PC_LOG_LEVEL 控制是否编译/输出 */
#if (PC_LOG_LEVEL >= 1)
#define LOG_E(...)  pc_log_write(1, "E " __VA_ARGS__)
#else
#define LOG_E(...)  do { } while (0)
#endif

#if (PC_LOG_LEVEL >= 2)
#define LOG_W(...)  pc_log_write(2, "W " __VA_ARGS__)
#else
#define LOG_W(...)  do { } while (0)
#endif

#if (PC_LOG_LEVEL >= 3)
#define LOG_I(...)  pc_log_write(3, "I " __VA_ARGS__)
#else
#define LOG_I(...)  do { } while (0)
#endif

#if (PC_LOG_LEVEL >= 4)
#define LOG_D(...)  pc_log_write(4, "D " __VA_ARGS__)
#else
#define LOG_D(...)  do { } while (0)
#endif

#endif /* PC_LOG_H */
