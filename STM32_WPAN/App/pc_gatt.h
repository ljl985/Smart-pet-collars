/**
  ******************************************************************************
  * @file    pc_gatt.h
  * @brief   自定义 GATT 服务：遥测通知 + 命令写入
  *
  * 服务结构（nRF Connect 里能看到）：
  *   128-bit 自定义 Service
  *     ├─ Notify 特征（20 字节，变长）  ← 项圈推送遥测帧
  *     └─ Write  特征（8 字节）         ← 手机下发命令
  *   另有 p2pServer 自带的服务保留着，可用来验证连通、点灯。
  *
  * 依赖：ble_conf.h 里 BLE_CFG_SVC_MAX_NBR_CB 必须 ≥ 2（p2p + 本服务），
  *       否则 SVCCTL 只保存第一个事件处理器，本服务的写入事件收不到。
  ******************************************************************************
  */
#ifndef PC_GATT_H
#define PC_GATT_H

#include <stdint.h>
#include "pc_types.h"

/** 注册服务（在 APP_BLE_Init() 里、P2PS_APP_Init() 之后调用） */
pc_status_t pc_gatt_init(void);

/** 推送一包数据（≤20 字节），返回 PC_OK / PC_BUSY / PC_NO_HW */
pc_status_t pc_gatt_notify(const uint8_t *data, uint8_t len);

/** 手机是否已订阅通知（CCCD 已置位），并且链路在 */
uint8_t pc_gatt_ready(void);

/** 链路断开时清掉订阅标志（CCCD 是每连接的，断开即失效） */
void pc_gatt_reset_notify(void);

#endif /* PC_GATT_H */
