/**
  ******************************************************************************
  * @file    pc_storage.h
  * @brief   离线缓存：存的是"完整协议帧"，重连后原样补发
  *
  * 为什么存整帧而不是存结构体：
  *   补传时不需要再转换一次，帧里已经带了自己当时的序号和时间，
  *   手机端收到的补传数据和实时数据格式完全一致，解析代码只写一份。
  *
  * 现在落在 RAM（掉电丢），W25Q64 通了以后把 pc_storage_push 内部
  * 换成"写 Flash 环形区"即可，接口不变。
  ******************************************************************************
  */
#ifndef PC_STORAGE_H
#define PC_STORAGE_H

#include <stdint.h>
#include "pc_types.h"

void        pc_storage_init(void);
/** 存一整帧（len ≤ PC_FRAME_MAX）；满了覆盖最旧的，返回 PC_BUSY */
pc_status_t pc_storage_push(const uint8_t *frame, uint8_t len);
/** 取最旧一帧（不弹出） */
pc_status_t pc_storage_peek(uint8_t *buf, uint8_t *len);
/** 弹出一帧（补传成功后调用） */
pc_status_t pc_storage_pop(uint8_t *buf, uint8_t *len);
uint16_t    pc_storage_count(void);
void        pc_storage_clear(void);
/** Flash 后端就绪时返回 1（当前恒为 0，W25Q64 接通后实现） */
uint8_t     pc_storage_persistent(void);

#endif /* PC_STORAGE_H */
