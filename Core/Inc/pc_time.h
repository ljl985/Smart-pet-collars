/**
  ******************************************************************************
  * @file    pc_time.h
  * @brief   毫秒时基 + 软定时器（不占用硬件定时器，适合协作式调度）
  ******************************************************************************
  */
#ifndef PC_TIME_H
#define PC_TIME_H

#include <stdint.h>

/** 软件定时器：记录上次触发时刻，到周期就返回 1 并自动滚动 */
typedef struct
{
  uint32_t last;      /* 上次触发的 tick */
  uint32_t period;    /* 周期 ms */
  uint8_t  enabled;
} pc_timer_t;

uint32_t pc_time_ms(void);                    /* 当前毫秒（HAL_GetTick 包装，溢出安全） */
uint32_t pc_time_elapsed(uint32_t since);     /* 距离 since 过去了多少 ms */

void     pc_timer_start(pc_timer_t *t, uint32_t period_ms);
void     pc_timer_stop(pc_timer_t *t);
void     pc_timer_fire(pc_timer_t *t);        /* 把 last 置为当前时刻（重置相位） */
uint8_t  pc_timer_expired(pc_timer_t *t);     /* 到期返回 1，并自动开始下一周期 */
uint32_t pc_timer_elapsed(const pc_timer_t *t);

#endif /* PC_TIME_H */
