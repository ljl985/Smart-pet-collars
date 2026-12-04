/**
  ******************************************************************************
  * @file    pc_proto.h
  * @brief   BLE 应用层协议：帧格式、打包/校验、各类载荷编码
  *
  * 帧格式（小端，手机端按同一格式解即可）：
  *   +------+-----+------+-----+-----+----------+-------+
  *   | 0xA5 | VER | TYPE | SEQ | LEN | PAYLOAD  | CRC16 |
  *   +------+-----+------+-----+-----+----------+-------+
  *    1B     1B    1B     1B    1B     LEN B      2B
  *
  * CRC16 覆盖 VER..PAYLOAD（不含帧头与 CRC 本身），多项式 CCITT。
  *
  * 屏上/串口能看懂的数字，手机端一定能解出来；
  * 手机端解不出来的，就是这里编码写错了 —— 这就是有协议的价值。
  ******************************************************************************
  */
#ifndef PC_PROTO_H
#define PC_PROTO_H

#include <stdint.h>
#include "pc_types.h"

/* 帧类型 */
#define PC_FRAME_TELEMETRY   0x01   /* 项圈 -> 手机：实时快照 */
#define PC_FRAME_EVENT       0x02   /* 项圈 -> 手机：告警事件 */
#define PC_FRAME_CMD         0x10   /* 手机 -> 项圈：命令 */
#define PC_FRAME_ACK         0x11   /* 项圈 -> 手机：命令回执 */

/* 命令码（手机写入 Write 特征的值） */
#define PC_CMD_FENCE_ON      0x01
#define PC_CMD_FENCE_OFF     0x02
#define PC_CMD_SYNC_NOW      0x03   /* 立即回传缓存 */
#define PC_CMD_CLEAR_CACHE   0x04
#define PC_CMD_FALL_DEMO     0x05   /* 模拟跌倒（演示用） */

/* 遥测载荷固定 13 字节，帧总长正好 20 = 默认 MTU 下的单包上限 */
#define PC_TELEMETRY_LEN     13

uint16_t pc_crc16(const uint8_t *data, uint16_t len);

/** 组一帧，返回总长度，0 表示失败 */
uint16_t pc_proto_pack(uint8_t type, uint8_t seq,
                       const uint8_t *payload, uint8_t len,
                       uint8_t *out, uint16_t out_size);

/** 校验并解出帧头信息 */
pc_status_t pc_proto_verify(const uint8_t *frame, uint16_t len);

/** 遥测载荷：hr(u8) temp(i16) motion(u8) act(u8) bat%(u8) batmv(u16) evt(u16) flags(u8) dist(u16) */
uint8_t pc_proto_telemetry(const pc_health_t *h, uint16_t evt,
                           uint8_t *out, uint8_t out_size);

/** 事件载荷：evt(u16) */
uint8_t pc_proto_event(uint16_t evt, uint8_t *out, uint8_t out_size);

/** 回执载荷：cmd(u8) result(u8) */
uint8_t pc_proto_ack(uint8_t cmd, uint8_t result, uint8_t *out, uint8_t out_size);

#endif /* PC_PROTO_H */
