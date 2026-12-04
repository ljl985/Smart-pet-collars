/**
  ******************************************************************************
  * @file    pc_analyze.c
  * @brief   本地智能：行为识别（阈值+状态机）、电子围栏、电量、告警判定
  *
  * 为什么先在 MCU 上做而不是全丢云端：
  *   1. 断网也要能报警（小区没信号/楼道里没网），这是产品底线；
  *   2. 云端只负责"翻译成人话"，实时判定必须在端侧；
  *   3. 答辩时"边缘计算"这个点，靠的就是这个文件。
  ******************************************************************************
  */
#include <math.h>
#include "pc_config.h"
#include "pc_types.h"
#include "pc_time.h"
#include "pc_log.h"
#include "pc_analyze.h"
#include "main.h"
#include <stddef.h>

/* ---- 行为识别阈值（先用经验值，实测后按数据回调） ---- */
#define ACC_STILL_MAX_G     1.25f   /* 低于它算静止 */
#define ACC_WALK_MAX_G      2.60f   /* 低于它算行走，之上算奔跑 */
#define ACC_FALL_G          3.80f   /* 单次冲击超过它 → 疑似跌倒 */

static uint8_t  s_motion = PC_MOTION_STILL;
static uint32_t s_fall_ms = 0;
static uint8_t  s_fence_on = 1;
static int32_t  s_fence_lat = PC_FENCE_CENTER_LAT_E7;
static int32_t  s_fence_lon = PC_FENCE_CENTER_LON_E7;
static uint16_t s_fence_r   = PC_FENCE_RADIUS_M;

void pc_analyze_init(void)
{
  s_motion   = PC_MOTION_STILL;
  s_fall_ms  = 0;
  s_fence_on = 1;
  s_fence_lat = PC_FENCE_CENTER_LAT_E7;
  s_fence_lon = PC_FENCE_CENTER_LON_E7;
  s_fence_r   = PC_FENCE_RADIUS_M;
  LOG_I("analyze init: fence r=%um, thresholds still<%.2fg walk<%.2fg fall>%.2fg",
        s_fence_r, ACC_STILL_MAX_G, ACC_WALK_MAX_G, ACC_FALL_G);
}

/* --------------------------------------------------------------------------
 * 行为识别：阈值 + 状态机
 *
 * 真实项目里这里会换成功耗更低、准确率更高的做法（如决策树/CNN），
 * 但"先用几个阈值把链路跑通"是对的起步方式——不然你永远在调算法，
 * 却不知道数据到底通没通。
 * -------------------------------------------------------------------------- */
uint8_t pc_behavior_update(float acc_mag)
{
  static uint8_t still_cnt = 0;

  /* 跌倒：冲击过大，立刻锁存 3 秒，避免同一次跌倒刷屏 */
  if (acc_mag >= ACC_FALL_G)
  {
    if (pc_time_elapsed(s_fall_ms) > 3000u)
    {
      s_fall_ms = pc_time_ms();
      s_motion  = PC_MOTION_FALL;
      LOG_W("behavior: FALL detected (%.2fg)", acc_mag);
      return s_motion;
    }
  }

  /* 跌倒锁存期内保持 */
  if ((s_motion == PC_MOTION_FALL) && (pc_time_elapsed(s_fall_ms) < 3000u))
  {
    return s_motion;
  }

  if (acc_mag < ACC_STILL_MAX_G)
  {
    if (still_cnt < 3u)
    {
      still_cnt++;
    }
    if (still_cnt >= 3u)          /* 连续 3 秒静止才判定静止，去抖 */
    {
      s_motion = PC_MOTION_STILL;
    }
  }
  else
  {
    still_cnt = 0;
    if (acc_mag < ACC_WALK_MAX_G)
    {
      s_motion = PC_MOTION_WALK;
    }
    else
    {
      s_motion = PC_MOTION_RUN;
    }
  }

  return s_motion;
}

uint8_t pc_behavior_state(void)
{
  return s_motion;
}

/* --------------------------------------------------------------------------
 * 电子围栏：圆心 + 半径的最简模型
 *
 * 用等距圆柱近似算距离，几十米量级误差 < 1%，足够做越界判定；
 * 以后要围栏多边形/多点，把这里换掉即可，接口不变。
 * -------------------------------------------------------------------------- */
uint8_t pc_fence_check(int32_t lat_e7, int32_t lon_e7, uint16_t *dist_m)
{
  float dlat, dlon, dy, dx, d;
  float lat_rad;

  dlat = (float)(lat_e7 - s_fence_lat) / 10000000.0f;
  dlon = (float)(lon_e7 - s_fence_lon) / 10000000.0f;
  lat_rad = (float)s_fence_lat / 10000000.0f * 0.017453293f;

  dy = dlat * 110540.0f;
  dx = dlon * 111320.0f * cosf(lat_rad);

  d = sqrtf(dx * dx + dy * dy);

  if (dist_m != NULL)
  {
    *dist_m = (uint16_t)(d + 0.5f);
  }

  if (!s_fence_on)
  {
    return 1u;   /* 围栏关掉时永远算"在内" */
  }
  return (d <= (float)s_fence_r) ? 1u : 0u;
}

void pc_fence_set(int32_t lat_e7, int32_t lon_e7, uint16_t radius_m)
{
  s_fence_lat = lat_e7;
  s_fence_lon = lon_e7;
  s_fence_r   = radius_m;
  LOG_I("fence set: (%ld,%ld) r=%um",
        (long)lat_e7, (long)lon_e7, radius_m);
}

uint8_t pc_fence_enabled(void)
{
  return s_fence_on;
}

void pc_fence_enable(uint8_t on)
{
  s_fence_on = (on != 0u) ? 1u : 0u;
  LOG_I("fence %s", s_fence_on ? "ON" : "OFF");
}

/* --------------------------------------------------------------------------
 * 电量：单节锂电的线性近似
 * 实测后建议换成 OCV 查表（带负载补偿），这里先保证不胡说。
 * -------------------------------------------------------------------------- */
uint8_t pc_power_pct(uint16_t mv)
{
  if (mv >= PC_BAT_FULL_MV)
  {
    return 100;
  }
  if (mv <= PC_BAT_EMPTY_MV)
  {
    return 0;
  }
  return (uint8_t)(((uint32_t)(mv - PC_BAT_EMPTY_MV) * 100u) /
                   (uint32_t)(PC_BAT_FULL_MV - PC_BAT_EMPTY_MV));
}

void pc_power_init(void)
{
  /* 预留：将来这里做电压采样标定 */
}

/* --------------------------------------------------------------------------
 * 综合判定：把"数据"翻译成"事件"
 * -------------------------------------------------------------------------- */
uint16_t pc_analyze_evaluate(const pc_health_t *h)
{
  uint16_t evt = 0;

  if (h == NULL)
  {
    return 0;
  }

  if (h->flags & PC_VLD_HR)
  {
    if ((h->hr_bpm > 0) && (h->hr_bpm >= PC_HR_HIGH_BPM))
    {
      evt |= PC_EVT_HR_HIGH;
    }
    if ((h->hr_bpm > 0) && (h->hr_bpm <= PC_HR_LOW_BPM))
    {
      evt |= PC_EVT_HR_LOW;
    }
  }

  if ((h->flags & PC_VLD_TEMP) && (h->temp_cx100 >= PC_TEMP_HIGH_CX100))
  {
    evt |= PC_EVT_TEMP_HIGH;
  }

  if (h->motion == PC_MOTION_FALL)
  {
    evt |= PC_EVT_FALL;
  }

  if ((h->flags & PC_VLD_GPS) && (!h->fence_inside) && pc_fence_enabled())
  {
    evt |= PC_EVT_FENCE_OUT;
  }

  if ((h->flags & PC_VLD_BAT) && (h->bat_pct <= PC_BAT_LOW_PCT))
  {
    evt |= PC_EVT_BAT_LOW;
  }

  return evt;
}
