/**
  ******************************************************************************
  * @file    pc_storage.c
  * @brief   离线缓存实现（RAM 环形缓冲区，存完整帧）
  *
  * 注意 RAM 预算：PC_CACHE_SLOTS × PC_FRAME_MAX = 128 × 40 = 5KB，
  * 对 256KB RAM 的 WB55 可以接受；等 Flash 通了换成 1 个扇区做环形区，
  * 就能存几万条（这才是产品形态）。
  ******************************************************************************
  */
#include <string.h>
#include "pc_config.h"
#include "pc_types.h"
#include "pc_log.h"
#include "pc_storage.h"

typedef struct
{
  uint8_t  len;
  uint8_t  data[PC_FRAME_MAX];
} pc_slot_t;

static pc_slot_t s_slots[PC_CACHE_SLOTS];
static uint16_t  s_head = 0;   /* 写入位置 */
static uint16_t  s_tail = 0;   /* 读取位置 */
static uint16_t  s_count = 0;
static uint8_t   s_persistent = 0;

void pc_storage_init(void)
{
  memset(s_slots, 0, sizeof(s_slots));
  s_head = 0;
  s_tail = 0;
  s_count = 0;
  s_persistent = 0;
  LOG_I("storage: %u slots x %u bytes (RAM)", (unsigned)PC_CACHE_SLOTS, (unsigned)PC_FRAME_MAX);
}

pc_status_t pc_storage_push(const uint8_t *frame, uint8_t len)
{
  uint8_t full = 0;

  if ((frame == NULL) || (len == 0u) || (len > PC_FRAME_MAX))
  {
    return PC_PARAM;
  }

  if (s_count >= PC_CACHE_SLOTS)
  {
    /* 满了就丢最旧的：宠物轨迹宁可丢老数据，也不能丢最新的 */
    s_tail = (uint16_t)((s_tail + 1u) % PC_CACHE_SLOTS);
    s_count--;
    full = 1;
  }

  s_slots[s_head].len = len;
  memcpy(s_slots[s_head].data, frame, len);

  s_head = (uint16_t)((s_head + 1u) % PC_CACHE_SLOTS);
  s_count++;

  return full ? PC_BUSY : PC_OK;
}

pc_status_t pc_storage_peek(uint8_t *buf, uint8_t *len)
{
  if ((buf == NULL) || (len == NULL))
  {
    return PC_PARAM;
  }
  if (s_count == 0u)
  {
    return PC_BUSY;
  }

  *len = s_slots[s_tail].len;
  memcpy(buf, s_slots[s_tail].data, *len);
  return PC_OK;
}

pc_status_t pc_storage_pop(uint8_t *buf, uint8_t *len)
{
  pc_status_t st = pc_storage_peek(buf, len);

  if (st != PC_OK)
  {
    return st;
  }

  s_tail = (uint16_t)((s_tail + 1u) % PC_CACHE_SLOTS);
  s_count--;
  return PC_OK;
}

uint16_t pc_storage_count(void)
{
  return s_count;
}

void pc_storage_clear(void)
{
  s_head = 0;
  s_tail = 0;
  s_count = 0;
}

uint8_t pc_storage_persistent(void)
{
  return s_persistent;
}
