/**
  ******************************************************************************
  * @file    pc_ble.h
  * @brief   BLE 应用层：发送队列、连接/订阅状态、命令回调
  *
  * 分层关系：
  *   pc_ble.c（本文件，业务）  ->  pc_gatt.c（GATT 服务，ST 栈 API）
  * 业务层不知道 handle、UUID、ACI 的存在，换服务实现只改 pc_gatt.c。
  *
  * 关键行为（对应计划里的"蓝牙快连 + 断线补传"）：
  *   - 手机没订阅通知时，数据自动落 pc_storage，不丢；
  *   - 订阅后由 pc_ble_task 每 200ms 泵一条，平滑补传，不堵协议栈。
  ******************************************************************************
  */
#ifndef PC_BLE_H
#define PC_BLE_H

#include <stdint.h>
#include "pc_types.h"

void pc_ble_init(void);

/* ---- 由 pc_gatt.c 回调上来（不要手工调用） ---- */
void pc_ble_on_ready(void);                 /* 服务注册完成，可以发通知了 */
void pc_ble_on_notify_state(uint8_t enable);/* 手机订阅/取消订阅 */
void pc_ble_on_disconnect(void);            /* 链路断开 */
void pc_ble_on_command(const uint8_t *data, uint8_t len);  /* 收到手机写入 */

/* ---- 业务接口 ---- */
/** 发一帧；通道不可用时自动落缓存 */
pc_status_t pc_ble_send(uint8_t type, const uint8_t *payload, uint8_t len);
/** 发告警事件 */
pc_status_t pc_ble_send_event(uint16_t evt);
/** 发送队列泵（由调度器每 PC_TASK_PERIOD_BLE 调用） */
void pc_ble_task(void);
/** 当前是否可发（已订阅） */
uint8_t pc_ble_ready(void);
/** 统计：已发/失败/缓存条数 */
void pc_ble_report(void);

#endif /* PC_BLE_H */
