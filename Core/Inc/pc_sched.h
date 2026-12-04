/**
  ******************************************************************************
  * @file    pc_sched.h
  * @brief   协作式任务调度器（裸机版 "RTOS"，够用且不会踩优先级坑）
  *
  * 设计原则：
  *   1. 每个任务是"跑一下就返回"的非阻塞函数，绝不能在任务里死等；
  *   2. 任务按注册顺序轮询，各自按自己的周期到点执行；
  *   3. 不用动态内存，任务表在编译期定长。
  *
  * 加入新功能 = 写一个 xx_task() + pc_sched_add("xx", xx_task, 周期)，
  * 不要再往 main.c 的 while(1) 里塞代码。
  ******************************************************************************
  */
#ifndef PC_SCHED_H
#define PC_SCHED_H

#include <stdint.h>

#define PC_SCHED_MAX_TASKS   12

typedef void (*pc_task_fn_t)(void);

typedef struct
{
  const char  *name;
  pc_task_fn_t fn;
  uint32_t     period_ms;
  uint32_t     last_ms;
  uint32_t     runs;
  uint32_t     max_cost_us;   /* 单次最长耗时（性能体检用） */
} pc_task_t;

void pc_sched_init(void);
/** 注册任务，返回槽位号（-1 表示表满） */
int  pc_sched_add(const char *name, pc_task_fn_t fn, uint32_t period_ms);
/** 主循环里调用，每个 tick 跑一遍到期的任务 */
void pc_sched_run(void);
/** 打印各任务的执行次数与最长耗时（答辩"实时性"素材） */
void pc_sched_report(void);

#endif /* PC_SCHED_H */
