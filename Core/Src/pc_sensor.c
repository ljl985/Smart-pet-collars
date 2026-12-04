/**
  ******************************************************************************
  * @file    pc_sensor.c
  * @brief   传感器中枢：一轮采集 = 驱动 → 滤波 → 模拟补齐 → 分析 → 上报
  *
  * 这个函数是整个固件的心脏，1Hz 跑一次，顺序不能乱：
  *   1. 逐通道读驱动（失败就记下来，不中断）；
  *   2. 对缺失通道用模拟源补齐（只影响演示，不影响真实硬件）；
  *   3. 滤波（心率 EMA、加速度 EMA）；
  *   4. 行为识别 / 围栏判定 / 电量换算；
  *   5. 打包上报（BLE 不通就自动落缓存）。
  ******************************************************************************
  */
#include <string.h>
#include <math.h>
#include "pc_config.h"
#include "pc_types.h"
#include "pc_time.h"
#include "pc_log.h"
#include "pc_hw.h"
#include "pc_drivers.h"
#include "pc_sensor.h"
#include "pc_analyze.h"
#include "pc_ble.h"
#include "pc_proto.h"

#define ALL_VLD   (PC_VLD_HR | PC_VLD_TEMP | PC_VLD_IMU | PC_VLD_GPS | PC_VLD_BAT)

static pc_health_t s_h;
static float       s_hr_ema   = 0.0f;
static float       s_acc_ema  = 1.0f;

void pc_sensor_init(void)
{
  pc_status_t st;

  memset(&s_h, 0, sizeof(s_h));
  s_h.hr_bpm       = PC_HR_INVALID;
  s_h.temp_cx100   = PC_TEMP_INVALID;
  s_h.lat_e7       = PC_FENCE_CENTER_LAT_E7;
  s_h.lon_e7       = PC_FENCE_CENTER_LON_E7;
  s_h.fence_inside = 1;
  s_h.bat_mv       = PC_BAT_FULL_MV;
  s_h.bat_pct      = 100;

  /* 逐个初始化，谁失败都不影响别人（硬件是分批到货的） */
  st = pc_max30102_init();   LOG_I("init max30102 : %d", st);
  st = pc_lsm6ds3_init();    LOG_I("init lsm6ds3  : %d", st);
  st = pc_ds18b20_init();    LOG_I("init ds18b20  : %d", st);
  st = pc_ssd1315_init();    LOG_I("init ssd1315  : %d", st);
  st = pc_atgm336h_init();   LOG_I("init atgm336h : %d", st);
  st = pc_battery_init();    LOG_I("init battery  : %d", st);
  st = pc_w25q64_init();     LOG_I("init w25q64   : %d", st);

  pc_sim_init();
}

void pc_sensor_report(void)
{
  static const char *motion_name[] = {"UNK", "STILL", "WALK", "RUN", "FALL"};

  LOG_I("snapshot: hr=%d temp=%d.%02d motion=%s bat=%u%%(%umV) gps=%u sats=%u fence=%um %s",
        s_h.hr_bpm,
        s_h.temp_cx100 / 100, s_h.temp_cx100 % 100,
        motion_name[(s_h.motion <= 4u) ? s_h.motion : 0u],
        s_h.bat_pct, s_h.bat_mv,
        s_h.gps_fix, s_h.sats, s_h.fence_dist_m,
        s_h.fence_inside ? "IN" : "OUT");
  LOG_I("valid flags=0x%04X (HR=%d TEMP=%d IMU=%d GPS=%d BAT=%d)",
        s_h.flags,
        (s_h.flags & PC_VLD_HR) ? 1 : 0,
        (s_h.flags & PC_VLD_TEMP) ? 1 : 0,
        (s_h.flags & PC_VLD_IMU) ? 1 : 0,
        (s_h.flags & PC_VLD_GPS) ? 1 : 0,
        (s_h.flags & PC_VLD_BAT) ? 1 : 0);
}

void pc_sensor_task(void)
{
  pc_health_t h;
  uint16_t vld = 0;
  uint16_t evt;
  uint16_t mv = 0;
  uint16_t dist = 0;
  int16_t  hr = 0;
  int16_t  temp = 0;
  float    ax = 0.0f, ay = 0.0f, az = 0.0f;
  float    acc_mag = 1.0f;
  pc_gnss_t gnss;

  h = s_h;                 /* 继承上一轮，避免字段时有时无 */
  h.ts_ms = pc_time_ms();
  h.flags = 0;

  /* ---------- 1. 采集 ---------- */
  if (pc_max30102_read(&hr) == PC_OK)
  {
    if (s_hr_ema <= 0.0f)
    {
      s_hr_ema = (float)hr;
    }
    else
    {
      s_hr_ema = 0.7f * s_hr_ema + 0.3f * (float)hr;
    }
    h.hr_bpm = (int16_t)(s_hr_ema + 0.5f);
    vld |= PC_VLD_HR;
  }

  if (pc_lsm6ds3_read(&ax, &ay, &az, NULL, NULL, NULL) == PC_OK)
  {
    acc_mag = sqrtf(ax * ax + ay * ay + az * az);
    vld |= PC_VLD_IMU;
  }

  if (pc_ds18b20_read(&temp) == PC_OK)
  {
    h.temp_cx100 = temp;
    vld |= PC_VLD_TEMP;
  }

  if (pc_atgm336h_get(&gnss) == PC_OK)
  {
    h.gps_fix = gnss.fix;
    h.sats    = gnss.sats;
    h.lat_e7  = gnss.lat_e7;
    h.lon_e7  = gnss.lon_e7;
    vld |= PC_VLD_GPS;
  }

  if (pc_battery_read_mv(&mv) == PC_OK)
  {
    h.bat_mv  = mv;
    h.bat_pct = pc_power_pct(mv);
    vld |= PC_VLD_BAT;
  }

  h.flags = vld;

  /* ---------- 2. 模拟补齐（硬件没到位时的演示通道） ---------- */
#if (PC_SIM_ENABLE == 1)
  if (vld != ALL_VLD)
  {
    h.flags |= pc_sim_fill(&h, &acc_mag);
  }
#endif

  /* ---------- 3. 滤波 + 分析 ---------- */
  if (h.flags & PC_VLD_IMU)
  {
    s_acc_ema = 0.8f * s_acc_ema + 0.2f * acc_mag;   /* 平滑抖动，跌倒时仍有尖峰 */
    h.motion = pc_behavior_update(acc_mag);
    h.activity = (uint8_t)((s_acc_ema < 1.0f) ? 0.0f : ((s_acc_ema - 1.0f) * 45.0f));
    if (h.activity > 100u)
    {
      h.activity = 100u;
    }
  }

  if (h.flags & PC_VLD_GPS)
  {
    h.fence_inside = pc_fence_check(h.lat_e7, h.lon_e7, &dist);
    h.fence_dist_m = dist;
  }

  /* 电量百分比：无论数据来自真实 ADC 还是模拟源，都由电压换算，
     否则模拟模式下 bat_pct 会永远停在 100%（只有 mv 在变）。 */
  if (h.flags & PC_VLD_BAT)
  {
    h.bat_pct = pc_power_pct(h.bat_mv);
  }

  /* ---------- 4. 综合判定 ---------- */
  evt = pc_analyze_evaluate(&h);

  s_h = h;

  /* ---------- 5. 上报 ---------- */
  {
    uint8_t payload[PC_FRAME_MAX];
    uint8_t plen = pc_proto_telemetry(&s_h, evt, payload, sizeof(payload));
    if (plen > 0u)
    {
      (void)pc_ble_send(PC_FRAME_TELEMETRY, payload, plen);
    }
  }

  if (evt != 0u)
  {
    (void)pc_ble_send_event(evt);
    LOG_W("event 0x%04X raised", evt);
  }

  /* 告警灯：有事件亮红，否则熄灭 */
  pc_led_alarm((evt != 0u) ? 1u : 0u);
}

const pc_health_t *pc_sensor_get(void)
{
  return &s_h;
}

void pc_sensor_toggle_fence_demo(void)
{
  static uint8_t outside = 0;
  outside = (uint8_t)(!outside);
  pc_sim_force_outside(outside);
  LOG_I("demo: force %s fence", outside ? "OUTSIDE" : "INSIDE");
}
