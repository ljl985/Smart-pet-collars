/**
  ******************************************************************************
  * @file    pc_sensor.h
  * @brief   传感器中枢：统一采集、滤波、故障回退、产出快照
  *
  * 数据流：
  *   各驱动 read() ──失败(PC_NO_HW)──> 模拟源 pc_sim_fill()
  *        │成功
  *        v
  *   一阶滤波(EMA) ──> pc_health_t 快照 ──> 分析/存储/BLE 都读这一份
  *
  * 上层永远不直接调用驱动，只调用：
  *   pc_sensor_get()   -> 读快照
  *   pc_sensor_task()  -> 由调度器每秒调用
  ******************************************************************************
  */
#ifndef PC_SENSOR_H
#define PC_SENSOR_H

#include <stdint.h>
#include "pc_types.h"

void pc_sensor_init(void);
/** 采集一轮：驱动 → 滤波 → 更新快照（由调度器按 PC_TASK_PERIOD_SENSOR 调用） */
void pc_sensor_task(void);
/** 取只读快照（返回内部指针，别改它） */
const pc_health_t *pc_sensor_get(void);
/** 健康自检：打印每个通道当前是"真实/模拟/失效" */
void pc_sensor_report(void);
/** 演示用：强制把围栏状态翻转（按键触发时用） */
void pc_sensor_toggle_fence_demo(void);

/* ---- 模拟源（pc_sim.c）：只在 PC_SIM_ENABLE 且驱动无硬件时生效 ---- */
void pc_sim_init(void);
/** 为缺失的通道填上合理假数据；返回补充后的有效位，acc_mag 回填模拟加速度模长 */
uint16_t pc_sim_fill(pc_health_t *h, float *acc_mag);
void pc_sim_impulse_fall(void);      /* 模拟跌倒，触发行为识别用 */
void pc_sim_force_outside(uint8_t on); /* 模拟越界，演示报警链路用 */

#endif /* PC_SENSOR_H */
