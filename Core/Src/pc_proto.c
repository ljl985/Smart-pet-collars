/**
  ******************************************************************************
  * @file    pc_proto.c
  * @brief   协议实现：CRC16-CCITT + 组帧 + 校验 + 载荷编码
  ******************************************************************************
  */
#include <string.h>
#include "pc_config.h"
#include "pc_types.h"
#include "pc_proto.h"

/* CRC16-CCITT（多项式 0x1021，初值 0xFFFF），和手机端实现保持一致 */
uint16_t pc_crc16(const uint8_t *data, uint16_t len)
{
  uint16_t crc = 0xFFFF;
  uint16_t i;
  uint8_t  b;

  if (data == NULL)
  {
    return 0;
  }

  for (i = 0; i < len; i++)
  {
    crc ^= (uint16_t)((uint16_t)data[i] << 8);
    for (b = 0; b < 8; b++)
    {
      if (crc & 0x8000u)
      {
        crc = (uint16_t)((crc << 1) ^ 0x1021u);
      }
      else
      {
        crc = (uint16_t)(crc << 1);
      }
    }
  }
  return crc;
}

uint16_t pc_proto_pack(uint8_t type, uint8_t seq,
                       const uint8_t *payload, uint8_t len,
                       uint8_t *out, uint16_t out_size)
{
  uint16_t total;
  uint16_t crc;

  if (out == NULL)
  {
    return 0;
  }
  total = (uint16_t)len + 7u;   /* 5 字节头 + 载荷 + 2 字节 CRC */
  if (total > out_size)
  {
    return 0;
  }

  out[0] = PC_PROTO_MAGIC;
  out[1] = PC_PROTO_VER;
  out[2] = type;
  out[3] = seq;
  out[4] = len;
  if ((len > 0u) && (payload != NULL))
  {
    memcpy(&out[5], payload, len);
  }

  crc = pc_crc16(&out[1], (uint16_t)(len + 4u));   /* VER..PAYLOAD */
  out[5 + len]     = (uint8_t)(crc & 0xFFu);
  out[5 + len + 1] = (uint8_t)(crc >> 8);

  return total;
}

pc_status_t pc_proto_verify(const uint8_t *frame, uint16_t len)
{
  uint8_t plen;
  uint16_t crc_calc;
  uint16_t crc_recv;

  if ((frame == NULL) || (len < 7u))
  {
    return PC_PARAM;
  }
  if (frame[0] != PC_PROTO_MAGIC)
  {
    return PC_ERR;
  }
  plen = frame[4];
  if ((uint16_t)(plen + 7u) != len)
  {
    return PC_ERR;
  }

  crc_calc = pc_crc16(&frame[1], (uint16_t)(plen + 4u));
  crc_recv = (uint16_t)((uint16_t)frame[5 + plen] | ((uint16_t)frame[5 + plen + 1] << 8));

  return (crc_calc == crc_recv) ? PC_OK : PC_ERR;
}

/* --------------------------------------------------------------------------
 * 载荷编码
 * -------------------------------------------------------------------------- */
uint8_t pc_proto_telemetry(const pc_health_t *h, uint16_t evt,
                           uint8_t *out, uint8_t out_size)
{
  int16_t  temp;
  uint8_t  flags = 0;

  if ((h == NULL) || (out == NULL) || (out_size < PC_TELEMETRY_LEN))
  {
    return 0;
  }

  /* 心率：0 表示本轮无效（比发 -1 更省事，手机端判 0 即可） */
  out[0] = (h->hr_bpm > 0) ? (uint8_t)((h->hr_bpm > 255) ? 255 : h->hr_bpm) : 0u;

  temp = (h->flags & PC_VLD_TEMP) ? h->temp_cx100 : PC_TEMP_INVALID;
  out[1] = (uint8_t)((uint16_t)temp & 0xFFu);
  out[2] = (uint8_t)((uint16_t)temp >> 8);

  out[3] = h->motion;
  out[4] = h->activity;
  out[5] = h->bat_pct;

  out[6] = (uint8_t)(h->bat_mv & 0xFFu);
  out[7] = (uint8_t)(h->bat_mv >> 8);

  out[8]  = (uint8_t)(evt & 0xFFu);
  out[9]  = (uint8_t)(evt >> 8);

  if (h->flags & PC_VLD_GPS)      { flags |= 0x01u; }
  if (h->fence_inside)            { flags |= 0x02u; }
  out[10] = flags;

  out[11] = (uint8_t)(h->fence_dist_m & 0xFFu);
  out[12] = (uint8_t)(h->fence_dist_m >> 8);

  return PC_TELEMETRY_LEN;
}

uint8_t pc_proto_event(uint16_t evt, uint8_t *out, uint8_t out_size)
{
  if ((out == NULL) || (out_size < 2u))
  {
    return 0;
  }
  out[0] = (uint8_t)(evt & 0xFFu);
  out[1] = (uint8_t)(evt >> 8);
  return 2u;
}

uint8_t pc_proto_ack(uint8_t cmd, uint8_t result, uint8_t *out, uint8_t out_size)
{
  if ((out == NULL) || (out_size < 2u))
  {
    return 0;
  }
  out[0] = cmd;
  out[1] = result;
  return 2u;
}
