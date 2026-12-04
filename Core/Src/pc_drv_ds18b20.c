/**
  ******************************************************************************
  * @file    pc_drv_ds18b20.c
  * @brief   DS18B20 体温传感器驱动（1-Wire）
  *
  * 三条铁律（血泪经验）：
  *   1. 上电前必须确认 VDD/GND 没接反 —— 接反一次芯片就报废；
  *   2. 必须 4.7k 上拉到 3V3，很多"读出来一直是 85℃"都是上拉缺失；
  *   3. 12 位精度转换要 750ms，别在中断里等，用 开始→稍后读 两步式。
  *
  * 85.00℃ 是 DS18B20 的上电默认值，读到它基本等于"没通信成功"。
  ******************************************************************************
  */
#include "pc_config.h"
#include "pc_types.h"
#include "pc_hw.h"
#include "pc_log.h"
#include "pc_drivers.h"
#include "main.h"
#include <stddef.h>

/* ROM 命令 */
#define OW_CMD_SKIP_ROM    0xCC
#define OW_CMD_CONVERT_T   0x44
#define OW_CMD_READ_SCR    0xBE

static uint8_t s_ready = 0;
static uint8_t s_last_ok = 0;

/* ---- 1-Wire 位/字节操作 ---- */
static void ow_write_byte(uint8_t b)
{
  uint8_t i;
  for (i = 0; i < 8; i++)
  {
    pc_ow_write_bit((uint8_t)(b & 0x01u));
    b >>= 1;
  }
}

static uint8_t ow_read_byte(void)
{
  uint8_t i;
  uint8_t b = 0;
  for (i = 0; i < 8; i++)
  {
    b >>= 1;
    if (pc_ow_read_bit())
    {
      b |= 0x80u;
    }
  }
  return b;
}

/* Dallas CRC8，多项式 x^8 + x^5 + x^4 + 1 */
static uint8_t ow_crc8(const uint8_t *data, uint8_t len)
{
  uint8_t crc = 0;
  uint8_t i, j;
  for (i = 0; i < len; i++)
  {
    uint8_t b = data[i];
    for (j = 0; j < 8; j++)
    {
      uint8_t mix = (uint8_t)((crc ^ b) & 0x01u);
      crc >>= 1;
      if (mix)
      {
        crc ^= 0x8Cu;
      }
      b >>= 1;
    }
  }
  return crc;
}

pc_status_t pc_ds18b20_init(void)
{
  s_ready = 0;
  s_last_ok = 0;

  if (pc_ow_reset() != PC_OK)
  {
    LOG_W("ds18b20 no presence pulse (check pull-up / wiring)");
    return PC_NO_HW;
  }

  s_ready = 1;
  LOG_I("ds18b20 ok");
  return PC_OK;
}

pc_status_t pc_ds18b20_start(void)
{
  if (!s_ready)
  {
    return PC_NO_HW;
  }
  if (pc_ow_reset() != PC_OK)
  {
    return PC_ERR;
  }
  ow_write_byte(OW_CMD_SKIP_ROM);
  ow_write_byte(OW_CMD_CONVERT_T);
  return PC_OK;
}

pc_status_t pc_ds18b20_read(int16_t *temp_cx100)
{
  uint8_t scr[9];
  int16_t raw;
  uint8_t i;

  if (temp_cx100 == NULL)
  {
    return PC_PARAM;
  }
  if (!s_ready)
  {
    return PC_NO_HW;
  }

  if (pc_ow_reset() != PC_OK)
  {
    return PC_ERR;
  }
  ow_write_byte(OW_CMD_SKIP_ROM);
  ow_write_byte(OW_CMD_READ_SCR);
  for (i = 0; i < 9; i++)
  {
    scr[i] = ow_read_byte();
  }

  if (ow_crc8(scr, 8) != scr[8])
  {
    return PC_ERR;   /* CRC 不过，直接丢弃 */
  }

  raw = (int16_t)(((uint16_t)scr[1] << 8) | scr[0]);

  /* 上电默认 85℃ = 0x0550，说明没真正转换过 */
  if (raw == 0x0550)
  {
    return PC_ERR;
  }

  /* 0.0625℃/LSB -> 0.01℃ 单位 */
  *temp_cx100 = (int16_t)(((int32_t)raw * 625) / 100);
  s_last_ok = 1;
  return PC_OK;
}
