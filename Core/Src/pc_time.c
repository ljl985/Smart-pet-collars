/**
  ******************************************************************************
  * @file    pc_time.c
  * @brief   毫秒时基与软定时器
  *
  * 所有比较都用无符号差值，天然处理 49 天回绕，不需要额外处理。
  ******************************************************************************
  */
#include "main.h"
#include "pc_time.h"

uint32_t pc_time_ms(void)
{
  return HAL_GetTick();
}

uint32_t pc_time_elapsed(uint32_t since)
{
  return (uint32_t)(HAL_GetTick() - since);
}

void pc_timer_start(pc_timer_t *t, uint32_t period_ms)
{
  if (t == 0)
  {
    return;
  }
  t->period  = period_ms;
  t->last    = HAL_GetTick();
  t->enabled = 1;
}

void pc_timer_stop(pc_timer_t *t)
{
  if (t != 0)
  {
    t->enabled = 0;
  }
}

void pc_timer_fire(pc_timer_t *t)
{
  if (t != 0)
  {
    t->last = HAL_GetTick();
  }
}

uint8_t pc_timer_expired(pc_timer_t *t)
{
  uint32_t now;

  if ((t == 0) || (t->enabled == 0) || (t->period == 0))
  {
    return 0;
  }

  now = HAL_GetTick();
  if ((uint32_t)(now - t->last) < t->period)
  {
    return 0;
  }

  /* 用 += period 而不是 = now：避免任务偶尔迟到时累积漂移 */
  t->last += t->period;
  if ((uint32_t)(now - t->last) >= t->period)
  {
    t->last = now;   /* 落后太多（调试断点等）就直接对齐，别追帧 */
  }
  return 1;
}

uint32_t pc_timer_elapsed(const pc_timer_t *t)
{
  if (t == 0)
  {
    return 0;
  }
  return (uint32_t)(HAL_GetTick() - t->last);
}
