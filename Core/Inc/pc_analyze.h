/**
  ******************************************************************************
  * @file    pc_analyze.h
  * @brief   本地智能：行为识别、电子围栏、电量换算、告警判定
  *
  * 这一层是"项圈自己会想事"的部分，全部在 MCU 上算，
  * 不依赖云端，断网也能报警（答辩强调点）。
  ******************************************************************************
  */
#ifndef PC_ANALYZE_H
#define PC_ANALYZE_H

#include <stdint.h>
#include "pc_types.h"

void pc_analyze_init(void);

/* ---- 行为识别：阈值 + 状态机（先 4 类，够答辩） ---- */
/** 喂一个加速度模长（单位 g），返回 pc_motion_t */
uint8_t pc_behavior_update(float acc_mag);
/** 当前运动状态 */
uint8_t pc_behavior_state(void);

/* ---- 电子围栏 ---- */
/** 判断点是否在围栏内，并输出距离圆心米数 */
uint8_t pc_fence_check(int32_t lat_e7, int32_t lon_e7, uint16_t *dist_m);
/** 运行时改围栏（手机 App 下发时用） */
void    pc_fence_set(int32_t lat_e7, int32_t lon_e7, uint16_t radius_m);
uint8_t pc_fence_enabled(void);
void    pc_fence_enable(uint8_t on);

/* ---- 电量 ---- */
uint8_t pc_power_pct(uint16_t mv);
void    pc_power_init(void);

/* ---- 综合判定：根据快照产出事件位 ---- */
uint16_t pc_analyze_evaluate(const pc_health_t *h);

#endif /* PC_ANALYZE_H */
