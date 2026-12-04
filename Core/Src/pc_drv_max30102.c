/**
  ******************************************************************************
  * @file    pc_drv_max30102.c
  * @brief   GY-MAX30102 心率传感器驱动（I2C 0x57）
  *
  * 硬件要点：
  *   - 用成品模块（12 元），不要自己焊裸片：玻璃盖板 + 回流焊失败率高；
  *   - I2C 需要 4.7k 上拉（BOM 去耦套件里有）；
  *   - 手指/宠物皮肤要贴住，环境光会灌进来 → 结构上留遮光窗。
  *
  * 算法说明（重要，答辩会被问）：
  *   这里用的是"红光 DC 分量 + 峰值间隔"的简化算法，静息态够用；
  *   运动/毛发遮挡下会失真，所以上层只采信"静息 + 有有效值"的数据。
  *   要做准：加带通滤波（0.5~5Hz）+ 峰值校验，或者换专用 AFE。
  ******************************************************************************
  */
#include <string.h>
#include "pc_config.h"
#include "pc_types.h"
#include "pc_hw.h"
#include "pc_log.h"
#include "pc_drivers.h"
#include "main.h"
#include <stddef.h>

#define MAX30102_ADDR        0x57

/* 寄存器 */
#define REG_INTR_STATUS_1    0x00
#define REG_INTR_ENABLE_1    0x02
#define REG_FIFO_WR_PTR      0x04
#define REG_OVF_COUNTER      0x05
#define REG_FIFO_RD_PTR      0x06
#define REG_FIFO_DATA        0x07
#define REG_FIFO_CONFIG      0x08
#define REG_MODE_CONFIG      0x09
#define REG_SPO2_CONFIG      0x0A
#define REG_LED1_PA          0x0C   /* 红光 LED 电流 */
#define REG_LED2_PA          0x0D   /* 红外 LED 电流 */
#define REG_PART_ID          0xFF

#define PART_ID_VALUE        0x15

/* 峰值检测参数：4 秒窗口，采样率 100Hz */
#define PPG_FS_HZ            100
#define PPG_WIN_SAMPLES      400
#define PPG_MIN_BPM          30
#define PPG_MAX_BPM          220

static uint32_t s_ppg[PPG_WIN_SAMPLES];
static uint16_t s_ppg_idx = 0;
static uint16_t s_ppg_cnt = 0;
static uint8_t  s_ready = 0;

static pc_status_t max_write(uint8_t reg, uint8_t val)
{
  return pc_i2c_write_reg(MAX30102_ADDR, reg, val);
}

static pc_status_t max_read(uint8_t reg, uint8_t *buf, uint16_t len)
{
  return pc_i2c_read_regs(MAX30102_ADDR, reg, buf, len);
}

pc_status_t pc_max30102_init(void)
{
  uint8_t id = 0;
  uint8_t tmp;

  s_ready = 0;
  s_ppg_idx = 0;
  s_ppg_cnt = 0;

  if (max_read(REG_PART_ID, &id, 1) != PC_OK)
  {
    LOG_W("max30102 not on bus");
    return PC_NO_HW;
  }
  if (id != PART_ID_VALUE)
  {
    LOG_E("max30102 part id 0x%02X (expect 0x15)", id);
    return PC_ERR;
  }

  /* 软复位 */
  (void)max_write(REG_MODE_CONFIG, 0x40);
  HAL_Delay(10);

  /* FIFO: 平均 4 采样、不翻转、满 17 触发；SMP_AVE=2, ROLLOVER=0, A_FULL=0 -> 0x0F  */
  (void)max_write(REG_FIFO_CONFIG, 0x0F);
  /* 模式：SpO2 模式（红光+红外，两路都开） */
  (void)max_write(REG_MODE_CONFIG, 0x03);
  /* SpO2: ADC 量程 4096nA，采样率 400Hz，脉宽 411us -> 0x27 */
  (void)max_write(REG_SPO2_CONFIG, 0x27);
  /* LED 电流：0x1F ≈ 6.2mA，宠物皮肤反射弱可以先给满再调 */
  (void)max_write(REG_LED1_PA, 0x24);
  (void)max_write(REG_LED2_PA, 0x24);

  /* 清中断 + 复位 FIFO 指针 */
  (void)max_read(REG_INTR_STATUS_1, &tmp, 1);
  (void)max_write(REG_FIFO_WR_PTR, 0x00);
  (void)max_write(REG_FIFO_RD_PTR, 0x00);
  (void)max_write(REG_OVF_COUNTER, 0x00);

  s_ready = 1;
  LOG_I("max30102 ok, partid=0x%02X", id);
  return PC_OK;
}

pc_status_t pc_max30102_read(int16_t *hr_bpm)
{
  uint8_t  ptr[3];
  uint8_t  fifo[6 * 12];
  uint8_t  n;
  uint16_t i;
  uint32_t sum_dc = 0;
  uint32_t mean;
  uint16_t peaks = 0;
  uint32_t first = 0, last = 0;
  uint8_t  have_first = 0;
  uint8_t  above = 0;

  if (hr_bpm == NULL)
  {
    return PC_PARAM;
  }
  if (!s_ready)
  {
    return PC_NO_HW;
  }

  /* FIFO 里有几组数据：WR - RD */
  if (max_read(REG_FIFO_WR_PTR, ptr, 3) != PC_OK)
  {
    return PC_ERR;
  }
  n = (uint8_t)((ptr[0] - ptr[2]) & 0x1F);
  if (n == 0)
  {
    return PC_BUSY;
  }
  if (n > 12)
  {
    n = 12;   /* 一次最多取 12 组，避免阻塞 */
  }

  if (max_read(REG_FIFO_DATA, fifo, (uint16_t)(n * 6)) != PC_OK)
  {
    return PC_ERR;
  }

  for (i = 0; i < n; i++)
  {
    /* 每组 6 字节：RED[17:0] + IR[17:0]，高位在字节 0/3，取 18bit 里的 16bit 有效部分 */
    uint32_t red = (((uint32_t)fifo[i * 6 + 0] << 16) |
                    ((uint32_t)fifo[i * 6 + 1] << 8) |
                    (uint32_t)fifo[i * 6 + 2]) & 0x3FFFFu;
    red >>= 2;

    s_ppg[s_ppg_idx] = red;
    s_ppg_idx = (uint16_t)((s_ppg_idx + 1) % PPG_WIN_SAMPLES);
    if (s_ppg_cnt < PPG_WIN_SAMPLES)
    {
      s_ppg_cnt++;
    }
  }

  if (s_ppg_cnt < (PPG_FS_HZ * 2))
  {
    return PC_BUSY;   /* 至少攒 2 秒再算 */
  }

  /* DC 分量 */
  for (i = 0; i < s_ppg_cnt; i++)
  {
    sum_dc += s_ppg[i];
  }
  mean = sum_dc / s_ppg_cnt;
  if (mean == 0u)
  {
    return PC_ERR;
  }

  /* 简化峰值检测：越过 DC 的上升沿计数，并记录首末峰值位置换算间隔 */
  for (i = 0; i < s_ppg_cnt; i++)
  {
    uint32_t v = s_ppg[i];
    if ((v > mean) && (above == 0u))
    {
      above = 1u;
      peaks++;
      if (!have_first)
      {
        first = i;
        have_first = 1u;
      }
      last = i;
    }
    else if (v <= mean)
    {
      above = 0u;
    }
  }

  if ((peaks < 2u) || (last <= first))
  {
    return PC_ERR;
  }

  /* 平均峰间距（样本）→ bpm */
  {
    float interval = (float)(last - first) / (float)(peaks - 1);
    float bpm = (60.0f * (float)PPG_FS_HZ) / interval;

    if ((bpm < (float)PPG_MIN_BPM) || (bpm > (float)PPG_MAX_BPM))
    {
      return PC_ERR;   /* 明显是噪声，不污染上层 */
    }
    *hr_bpm = (int16_t)(bpm + 0.5f);
  }

  return PC_OK;
}
