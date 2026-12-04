/**
  ******************************************************************************
  * @file    pc_drv_battery.c
  * @brief   电池电压检测（ADC 分压）
  *
  * 电路：VBAT --[100k]--+--[33k]-- GND
  *                      |
  *                    ADC_IN
  *   VBAT = ADC_mV * (100 + 33) / 33
  *
  * 注意：
  *   - 分压电阻取 100k/33k 是为了把 1.8~4.2V 压到 ADC 量程内，同时静态漏电小；
  *   - 上电先拿万用表量实际电压，再回填 pc_power_pct 的曲线，
  *     不然答辩时"电量 60% 却突然关机"很难解释。
  ******************************************************************************
  */
#include "pc_config.h"
#include "pc_types.h"
#include "pc_hw.h"
#include "pc_log.h"
#include "pc_drivers.h"
#include "main.h"
#include <stddef.h>

static uint8_t s_ready = 0;

pc_status_t pc_battery_init(void)
{
  uint16_t mv = 0;

  s_ready = 0;

  if (pc_battery_read_mv(&mv) != PC_OK)
  {
    LOG_W("battery adc not configured");
    return PC_NO_HW;
  }
  s_ready = 1;
  LOG_I("battery ok, %umV", mv);
  return PC_OK;
}

pc_status_t pc_battery_read_mv(uint16_t *mv)
{
  if (mv == NULL)
  {
    return PC_PARAM;
  }
  return pc_hw_battery_mv(mv);
}
