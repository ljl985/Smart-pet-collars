/**
  ******************************************************************************
  * @file    pc_gatt.c
  * @brief   自定义 GATT 服务实现（唯一直接调用 ST BLE 栈 ACI 的文件）
  *
  * 服务 UUID：0000fed0-cc7a-482a-984a-7f2ed5b3e58f
  *   通知特征 0000fed1-...  项圈 -> 手机（20 字节，变长）
  *   写入特征 0000fed2-...  手机 -> 项圈（8 字节）
  *
  * 与 p2pServer 自带服务并存：
  *   - p2p 服务保留，可用来验证"能连上、能点灯"；
  *   - 本服务负责传业务数据。
  *
  * 三个必须同时满足的前置条件（缺一个就收不到通知）：
  *   1. ble_conf.h 里 BLE_CFG_SVC_MAX_NBR_CB ≥ 2
  *   2. app_conf.h 里 CFG_BLE_NUM_GATT_ATTRIBUTES 有余量（默认 68，够）
  *   3. 手机侧对 CCCD 写了 0x0001
  ******************************************************************************
  */
#include <string.h>
#include "common_blesvc.h"
#include "pc_config.h"
#include "pc_types.h"
#include "pc_log.h"
#include "pc_ble.h"
#include "pc_gatt.h"

/* 属性记录数：服务(1) + 通知特征(2) + CCCD(1) + 写特征(2) = 6 */
#define PC_SVC_ATTR_RECORDS   6
#define PC_NOTIFY_VALUE_LEN   20
#define PC_WRITE_VALUE_LEN    8

/* 与服务 UUID 同源的 128 位 UUID 拼装宏（写法照抄 p2p_stm.c） */
#define PC_COPY_UUID_128(u, u15, u14, u13, u12, u11, u10, u9, u8, u7, u6, u5, u4, u3, u2, u1, u0) \
  do { \
    u[0]=u0; u[1]=u1; u[2]=u2;  u[3]=u3; \
    u[4]=u4; u[5]=u5; u[6]=u6;  u[7]=u7; \
    u[8]=u8; u[9]=u9; u[10]=u10; u[11]=u11; \
    u[12]=u12; u[13]=u13; u[14]=u14; u[15]=u15; \
  } while (0)

#define PC_SERVICE_UUID(u)  PC_COPY_UUID_128(u, 0x00,0x00,0xfe,0xD0, 0xcc,0x7a,0x48,0x2a, 0x98,0x4a,0x7f,0x2e, 0xd5,0xb3,0xe5,0x8f)
#define PC_NOTIFY_UUID(u)   PC_COPY_UUID_128(u, 0x00,0x00,0xfe,0xD1, 0xcc,0x7a,0x48,0x2a, 0x98,0x4a,0x7f,0x2e, 0xd5,0xb3,0xe5,0x8f)
#define PC_WRITE_UUID(u)    PC_COPY_UUID_128(u, 0x00,0x00,0xfe,0xD2, 0xcc,0x7a,0x48,0x2a, 0x98,0x4a,0x7f,0x2e, 0xd5,0xb3,0xe5,0x8f)

static uint16_t s_svc_handle    = 0;
static uint16_t s_notify_handle = 0;
static uint16_t s_write_handle  = 0;
static uint8_t  s_registered    = 0;
static uint8_t  s_notify_en     = 0;

static SVCCTL_EvtAckStatus_t pc_gatt_event_handler(void *Event);

pc_status_t pc_gatt_init(void)
{
  Char_UUID_t uuid;
  tBleStatus  ret;

  if (s_registered)
  {
    return PC_OK;
  }

  /* ---- 1. 服务 ---- */
  PC_SERVICE_UUID(uuid.Char_UUID_128);
  ret = aci_gatt_add_service(UUID_TYPE_128,
                             (Service_UUID_t *)&uuid,
                             PRIMARY_SERVICE,
                             PC_SVC_ATTR_RECORDS,
                             &s_svc_handle);
  if (ret != BLE_STATUS_SUCCESS)
  {
    LOG_E("gatt add service failed: 0x%02X", ret);
    return PC_ERR;
  }

  /* ---- 2. 通知特征（项圈 -> 手机） ---- */
  PC_NOTIFY_UUID(uuid.Char_UUID_128);
  ret = aci_gatt_add_char(s_svc_handle,
                          UUID_TYPE_128, &uuid,
                          PC_NOTIFY_VALUE_LEN,
                          CHAR_PROP_NOTIFY,
                          ATTR_PERMISSION_NONE,
                          GATT_NOTIFY_ATTRIBUTE_WRITE,
                          10,   /* encryKeySize */
                          1,    /* isVariable：允许短于一帧的变长通知 */
                          &s_notify_handle);
  if (ret != BLE_STATUS_SUCCESS)
  {
    LOG_E("gatt add notify char failed: 0x%02X", ret);
    return PC_ERR;
  }

  /* ---- 3. 写入特征（手机 -> 项圈） ---- */
  PC_WRITE_UUID(uuid.Char_UUID_128);
  ret = aci_gatt_add_char(s_svc_handle,
                          UUID_TYPE_128, &uuid,
                          PC_WRITE_VALUE_LEN,
                          CHAR_PROP_WRITE_WITHOUT_RESP,
                          ATTR_PERMISSION_NONE,
                          GATT_NOTIFY_ATTRIBUTE_WRITE,
                          10,
                          1,    /* isVariable=1：手机只写 1 字节命令也能被接受 */
                          &s_write_handle);
  if (ret != BLE_STATUS_SUCCESS)
  {
    LOG_E("gatt add write char failed: 0x%02X", ret);
    return PC_ERR;
  }

  /* ---- 4. 注册事件处理器（排在 p2p 之后，两个都会收到事件） ---- */
  SVCCTL_RegisterSvcHandler(pc_gatt_event_handler);

  s_registered = 1;
  LOG_I("gatt service ready (svc=0x%04X notify=0x%04X write=0x%04X)",
        s_svc_handle, s_notify_handle, s_write_handle);

  pc_ble_on_ready();
  return PC_OK;
}

pc_status_t pc_gatt_notify(const uint8_t *data, uint8_t len)
{
  tBleStatus ret;

  if (!s_registered || !s_notify_en)
  {
    return PC_NO_HW;   /* 没注册或手机没订阅 */
  }
  if ((data == NULL) || (len == 0u) || (len > PC_NOTIFY_VALUE_LEN))
  {
    return PC_PARAM;
  }

  ret = aci_gatt_update_char_value(s_svc_handle, s_notify_handle, 0, len, (uint8_t *)data);
  if (ret != BLE_STATUS_SUCCESS)
  {
    /* 0x0C = 未使能通知，通常是手机刚断开，属于正常情况 */
    if (ret != 0x0C)
    {
      LOG_W("gatt notify failed: 0x%02X", ret);
    }
    return PC_BUSY;
  }
  return PC_OK;
}

uint8_t pc_gatt_ready(void)
{
  return (uint8_t)((s_registered && s_notify_en) ? 1u : 0u);
}

void pc_gatt_reset_notify(void)
{
  s_notify_en = 0;
}

/* --------------------------------------------------------------------------
 * 事件处理：CCCD 订阅 + 手机写入
 * 句柄偏移约定（与 ST 示例一致）：特征声明 handle +1 = 值，+2 = CCCD
 * -------------------------------------------------------------------------- */
static SVCCTL_EvtAckStatus_t pc_gatt_event_handler(void *Event)
{
  SVCCTL_EvtAckStatus_t ret = SVCCTL_EvtNotAck;
  hci_event_pckt *event_pckt;
  evt_blecore_aci *blecore_evt;
  aci_gatt_attribute_modified_event_rp0 *attr;

  if (Event == NULL)
  {
    return SVCCTL_EvtNotAck;
  }

  event_pckt = (hci_event_pckt *)(((hci_uart_pckt *)Event)->data);
  if ((event_pckt == NULL) || (event_pckt->evt != HCI_VENDOR_SPECIFIC_DEBUG_EVT_CODE))
  {
    return SVCCTL_EvtNotAck;
  }

  blecore_evt = (evt_blecore_aci *)event_pckt->data;
  if ((blecore_evt == NULL) || (blecore_evt->ecode != ACI_GATT_ATTRIBUTE_MODIFIED_VSEVT_CODE))
  {
    return SVCCTL_EvtNotAck;
  }

  attr = (aci_gatt_attribute_modified_event_rp0 *)blecore_evt->data;
  if (attr == NULL)
  {
    return SVCCTL_EvtNotAck;
  }

  /* ---- 手机订阅 / 取消订阅通知 ---- */
  if (attr->Attr_Handle == (uint16_t)(s_notify_handle + 2u))
  {
    ret = SVCCTL_EvtAckFlowEnable;
    if (attr->Attr_Data_Length >= 2u)
    {
      s_notify_en = (uint8_t)(attr->Attr_Data[0] & 0x01u);
      pc_ble_on_notify_state(s_notify_en);
    }
  }
  /* ---- 手机写入命令 ---- */
  else if (attr->Attr_Handle == (uint16_t)(s_write_handle + 1u))
  {
    ret = SVCCTL_EvtAckFlowEnable;
    if (attr->Attr_Data_Length > 0u)
    {
      pc_ble_on_command(attr->Attr_Data, (uint8_t)attr->Attr_Data_Length);
    }
  }

  return ret;
}
