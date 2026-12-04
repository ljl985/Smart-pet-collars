/**
  ******************************************************************************
  * @file    pc_sched.c
  * @brief   协作式任务调度器
  *
  * 为什么不用 FreeRTOS：
  *   1. 这个项目的实时性要求是"秒级"（心率 1Hz、行为 50Hz），裸机足够；
  *   2. BLE 协议栈本身是事件驱动 + 中断，加 RTOS 后优先级更难调；
  *   3. 一个人写四周，出 bug 时裸机更好查。
  *
  * 代价：任何任务都不能死等（不能用长 delay），驱动要写成非阻塞的。
  ******************************************************************************
  */
#include "main.h"
#include "pc_log.h"
#include "pc_time.h"
#include "pc_sched.h"

static pc_task_t s_tasks[PC_SCHED_MAX_TASKS];
static uint8_t   s_count = 0;

/* Cortex-M4 的 DWT 周期计数器，用来量任务耗时（单位 us） */
static uint8_t s_dwt_ok = 0;

static void sched_dwt_init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
  s_dwt_ok = (DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) ? 1u : 0u;
}

void pc_sched_init(void)
{
  uint8_t i;

  for (i = 0; i < PC_SCHED_MAX_TASKS; i++)
  {
    s_tasks[i].name        = 0;
    s_tasks[i].fn          = 0;
    s_tasks[i].period_ms   = 0;
    s_tasks[i].last_ms     = 0;
    s_tasks[i].runs        = 0;
    s_tasks[i].max_cost_us = 0;
  }
  s_count = 0;
  sched_dwt_init();
}

int pc_sched_add(const char *name, pc_task_fn_t fn, uint32_t period_ms)
{
  if ((fn == 0) || (s_count >= PC_SCHED_MAX_TASKS))
  {
    LOG_E("sched add failed: %s", (name != 0) ? name : "?");
    return -1;
  }

  s_tasks[s_count].name        = name;
  s_tasks[s_count].fn          = fn;
  s_tasks[s_count].period_ms   = period_ms;
  s_tasks[s_count].last_ms     = pc_time_ms();
  s_tasks[s_count].runs        = 0;
  s_tasks[s_count].max_cost_us = 0;

  LOG_I("task[%d] %s every %lums", s_count, name, (unsigned long)period_ms);
  return (int)s_count++;
}

void pc_sched_run(void)
{
  uint32_t now = pc_time_ms();
  uint32_t t0, cost;
  uint8_t  i;

  for (i = 0; i < s_count; i++)
  {
    pc_task_t *t = &s_tasks[i];

    if (t->fn == 0)
    {
      continue;
    }
    if ((uint32_t)(now - t->last_ms) < t->period_ms)
    {
      continue;
    }

    /* 对齐相位并结算（迟到不补跑，避免积压雪崩） */
    t->last_ms = now;

    t0 = s_dwt_ok ? DWT->CYCCNT : 0;
    t->fn();
    if (s_dwt_ok)
    {
      cost = (uint32_t)((DWT->CYCCNT - t0) / (SystemCoreClock / 1000000u));
      if (cost > t->max_cost_us)
      {
        t->max_cost_us = cost;
      }
    }
    t->runs++;
  }
}

void pc_sched_report(void)
{
  uint8_t i;

  LOG_I("---- scheduler ----");
  for (i = 0; i < s_count; i++)
  {
    LOG_I("%-8s runs=%lu max=%luus",
          (s_tasks[i].name != 0) ? s_tasks[i].name : "?",
          (unsigned long)s_tasks[i].runs,
          (unsigned long)s_tasks[i].max_cost_us);
  }
}
