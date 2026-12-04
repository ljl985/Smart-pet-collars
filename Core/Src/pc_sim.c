/**
  ******************************************************************************
  * @file    pc_sim.c
  * @brief   模拟数据源 —— 没有硬件时的"假传感器"
  *
  * 它的存在意义：让整条链路（采集→行为识别→围栏→协议→BLE→缓存）
  * 在元器件还没到货时就能跑通、能演示、能调试。硬件一到，
  * 把 pc_config.h 里的 PC_HAS_xxx 改成 1，这里自动退居二线。
  *
  * 数据是"看起来合理"而不是随机噪声：
  *   - 心率 70~110 慢波动（模拟静息→轻微活动）
  *   - 体温 38.2~39.0（宠物正常体温比人高）
  *   - 加速度模长在静止 1.0g 附近抖，偶尔走两步
  *   - 电量从 100% 缓慢下降
  ******************************************************************************
  */
#include <math.h>
#include "pc_config.h"
#include "pc_types.h"
#include "pc_log.h"
#include "pc_time.h"
#include "pc_sensor.h"
#include "main.h"
#include <stddef.h>

static uint32_t s_t0 = 0;
static uint32_t s_last_ms = 0;
static uint16_t s_bat_mv = 4100;
static uint8_t  s_fall_req = 0;
static uint8_t  s_force_out = 0;
static uint32_t s_last_fall_ms = 0;

void pc_sim_init(void)
{
  s_t0 = pc_time_ms();
  s_last_ms = s_t0;
  s_bat_mv = 4100;
  s_fall_req = 0;
  s_force_out = 0;
  LOG_I("sim source enabled (no hardware needed)");
}

void pc_sim_impulse_fall(void)
{
  s_fall_req = 1;
  s_last_fall_ms = pc_time_ms();
}

void pc_sim_force_outside(uint8_t on)
{
  s_force_out = on;
}

uint16_t pc_sim_fill(pc_health_t *h, float *acc_mag)
{
  uint32_t t;
  uint16_t added = 0;
  float phase;

  if (h == NULL)
  {
    return 0;
  }

  t = pc_time_ms() - s_t0;
  phase = (float)t / 1000.0f;

  /* ---- 心率：72 + 8*sin(0.13t) + 3*sin(0.7t) ---- */
  if ((h->flags & PC_VLD_HR) == 0u)
  {
    float hr = 72.0f + 8.0f * sinf(phase * 0.13f) + 3.0f * sinf(phase * 0.7f);
    h->hr_bpm = (int16_t)(hr + 0.5f);
    added |= PC_VLD_HR;
  }

  /* ---- 体温：38.5 附近慢漂 ---- */
  if ((h->flags & PC_VLD_TEMP) == 0u)
  {
    float tc = 38.5f + 0.35f * sinf(phase * 0.03f);
    h->temp_cx100 = (int16_t)(tc * 100.0f);
    added |= PC_VLD_TEMP;
  }

  /* ---- 加速度模长：静止 1.0g，每 12 秒"走 4 秒" ---- */
  if ((h->flags & PC_VLD_IMU) == 0u)
  {
    float mag = 1.00f;
    uint32_t cycle = t % 12000u;

    if (cycle < 4000u)
    {
      /* 行走段：1.0~1.9g 抖动 */
      mag = 1.0f + 0.9f * fabsf(sinf(phase * 3.1f));
    }
    else
    {
      mag = 0.98f + 0.06f * sinf(phase * 1.7f);
    }

    /* 跌倒脉冲：4g 以上持续 300ms */
    if (s_fall_req)
    {
      mag = 4.6f;
      if (pc_time_elapsed(s_last_fall_ms) > 300u)
      {
        s_fall_req = 0;
      }
    }

    if (acc_mag != NULL)
    {
      *acc_mag = mag;
    }
    h->activity = (uint8_t)((mag - 0.9f) * 50.0f);
    if (h->activity > 100u)
    {
      h->activity = 100u;
    }
    added |= PC_VLD_IMU;
  }

  /* ---- 电池：每 10 分钟掉 50mV，模拟真实耗电 ---- */
  if ((h->flags & PC_VLD_BAT) == 0u)
  {
    if (pc_time_elapsed(s_last_ms) >= 600000u)
    {
      s_last_ms = pc_time_ms();
      s_bat_mv = (uint16_t)((s_bat_mv > 3400u) ? (s_bat_mv - 50u) : s_bat_mv);
    }
    h->bat_mv = s_bat_mv;
    added |= PC_VLD_BAT;
  }

  /* ---- GPS：围着围栏中心小幅漂移，按键可强制放到界外 ---- */
  if ((h->flags & PC_VLD_GPS) == 0u)
  {
    if (s_force_out)
    {
      h->lat_e7 = PC_FENCE_CENTER_LAT_E7 + 20000;   /* 约 +220m，明显界外 */
      h->lon_e7 = PC_FENCE_CENTER_LON_E7;
      h->fence_inside = 0;
    }
    else
    {
      h->lat_e7 = PC_FENCE_CENTER_LAT_E7 + (int32_t)(20.0f * sinf(phase * 0.05f));
      h->lon_e7 = PC_FENCE_CENTER_LON_E7 + (int32_t)(20.0f * cosf(phase * 0.05f));
      h->fence_inside = 1;
    }
    h->gps_fix = 1;
    h->sats = 9;
    added |= PC_VLD_GPS;
  }

  return added;
}
