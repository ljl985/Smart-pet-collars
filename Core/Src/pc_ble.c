/**
  ******************************************************************************
  * @file    pc_ble.c
  * @brief   BLE 业务层：组帧、发送、断连缓存、命令分发
  *
  * 三条规则（照着做就不会出现"数据丢了还查不出原因"）：
  *   1. 所有上行数据只走 pc_ble_send() 一个出口；
  *   2. 发不出去就进 pc_storage，绝不在业务层写 if (connected)；
  *   3. 补传由 pc_ble_task 每 200ms 泵一条，避免一次性灌爆协议栈。
  ******************************************************************************
  */
#include <string.h>
#include "pc_config.h"
#include "pc_types.h"
#include "pc_time.h"
#include "pc_log.h"
#include "pc_storage.h"
#include "pc_proto.h"
#include "pc_analyze.h"
#include "pc_sensor.h"
#include "pc_ble.h"
#include "pc_gatt.h"

static uint8_t  s_service_ready = 0;
static uint8_t  s_subscribed    = 0;
static uint8_t  s_seq           = 0;
static uint32_t s_sent          = 0;
static uint32_t s_failed        = 0;
static uint32_t s_cached        = 0;
static uint32_t s_backfilled    = 0;

void pc_ble_init(void)
{
  s_service_ready = 0;
  s_subscribed = 0;
  s_seq = 0;
  s_sent = 0;
  s_failed = 0;
  s_cached = 0;
  s_backfilled = 0;
  LOG_I("ble layer init (device=%s)", PC_DEVICE_NAME);
}

uint8_t pc_ble_ready(void)
{
  return (uint8_t)((s_service_ready && s_subscribed) ? 1u : 0u);
}

void pc_ble_on_ready(void)
{
  s_service_ready = 1;
  LOG_I("ble: gatt service registered");
}

void pc_ble_on_notify_state(uint8_t enable)
{
  s_subscribed = enable ? 1u : 0u;
  LOG_I("ble: notify %s", s_subscribed ? "ENABLED (phone listening)" : "DISABLED");
  if (s_subscribed && (pc_storage_count() > 0u))
  {
    LOG_I("ble: %u cached frames waiting for backfill", (unsigned)pc_storage_count());
  }
}

void pc_ble_on_disconnect(void)
{
  if (s_subscribed)
  {
    LOG_I("ble: disconnected, switching to offline cache");
  }
  s_subscribed = 0;
  /* CCCD 随连接失效，必须同步清位，否则会一直尝试向死连接发通知 */
  pc_gatt_reset_notify();
}

pc_status_t pc_ble_send(uint8_t type, const uint8_t *payload, uint8_t len)
{
  uint8_t  frame[PC_FRAME_MAX];
  uint16_t flen;

  flen = pc_proto_pack(type, s_seq++, payload, len, frame, sizeof(frame));
  if (flen == 0u)
  {
    s_failed++;
    return PC_PARAM;
  }

  if (pc_ble_ready())
  {
    if (pc_gatt_notify(frame, (uint8_t)flen) == PC_OK)
    {
      s_sent++;
      return PC_OK;
    }
  }

  /* 发不出去（没订阅/间隔太密/栈忙）→ 落缓存，等重连补传 */
  s_failed++;
  if (pc_storage_push(frame, (uint8_t)flen) != PC_OK)
  {
    s_cached++;
  }
  return PC_BUSY;
}

pc_status_t pc_ble_send_event(uint16_t evt)
{
  uint8_t payload[4];
  uint8_t len = pc_proto_event(evt, payload, sizeof(payload));

  if (len == 0u)
  {
    return PC_PARAM;
  }
  return pc_ble_send(PC_FRAME_EVENT, payload, len);
}

void pc_ble_task(void)
{
  uint8_t  frame[PC_FRAME_MAX];
  uint8_t  len = 0;

  if (!pc_ble_ready())
  {
    return;
  }
  if (pc_storage_count() == 0u)
  {
    return;
  }
  if (pc_storage_peek(frame, &len) != PC_OK)
  {
    return;
  }

  /* 一次只补一帧，剩下的下一轮继续，避免占满协议栈 */
  if (pc_gatt_notify(frame, len) == PC_OK)
  {
    (void)pc_storage_pop(frame, &len);
    s_sent++;
    s_backfilled++;
  }
}

/* --------------------------------------------------------------------------
 * 命令分发：手机写入 1~2 字节即可（也支持完整帧）
 * -------------------------------------------------------------------------- */
void pc_ble_on_command(const uint8_t *data, uint8_t len)
{
  uint8_t cmd;
  uint8_t result = 0;   /* 0 = 成功 */
  uint8_t payload[4];

  if ((data == NULL) || (len == 0u))
  {
    return;
  }

  cmd = data[0];

  switch (cmd)
  {
    case PC_CMD_FENCE_ON:
      pc_fence_enable(1);
      break;

    case PC_CMD_FENCE_OFF:
      pc_fence_enable(0);
      break;

    case PC_CMD_SYNC_NOW:
      LOG_I("cmd: sync now (%u cached)", (unsigned)pc_storage_count());
      break;

    case PC_CMD_CLEAR_CACHE:
      LOG_I("cmd: clear cache (%u dropped)", (unsigned)pc_storage_count());
      pc_storage_clear();
      break;

    case PC_CMD_FALL_DEMO:
      LOG_I("cmd: fall demo");
      pc_sim_impulse_fall();
      break;

    default:
      LOG_W("cmd: unknown 0x%02X", cmd);
      result = 1;
      break;
  }

  /* 回执，让手机知道命令生效了 */
  {
    uint8_t plen = pc_proto_ack(cmd, result, payload, sizeof(payload));
    if (plen > 0u)
    {
      (void)pc_ble_send(PC_FRAME_ACK, payload, plen);
    }
  }
}

void pc_ble_report(void)
{
  LOG_I("ble: sent=%lu failed=%lu cached=%lu backfilled=%lu queue=%u",
        (unsigned long)s_sent, (unsigned long)s_failed,
        (unsigned long)s_cached, (unsigned long)s_backfilled,
        (unsigned)pc_storage_count());
}
