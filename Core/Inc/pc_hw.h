/**
  ******************************************************************************
  * @file    pc_hw.h
  * @brief   硬件抽象层（BSP 端口）—— 应用层唯一允许碰 HAL 的地方
  *
  * 为什么要这一层：
  *   换了板子/打了 PCB，引脚和句柄会变，但只要保持这组函数签名不变，
  *   上面所有驱动、服务、协议代码都不用动。
  *
  * 现在所有总线函数在 PC_HAS_xxx = 0 时返回 PC_NO_HW，
  * 于是驱动会如实报告"没硬件"，上层自动回退到模拟数据。
  ******************************************************************************
  */
#ifndef PC_HW_H
#define PC_HW_H

#include <stdint.h>
#include "pc_types.h"

/* ---- 生命周期 ---- */
void pc_hw_init(void);          /* 上电初始化：日志口、板载 LED/按键 */

/* ---- I2C（传感器共用总线） ---- */
pc_status_t pc_i2c_write_reg(uint8_t addr7, uint8_t reg, uint8_t val);
pc_status_t pc_i2c_read_regs(uint8_t addr7, uint8_t reg, uint8_t *buf, uint16_t len);
pc_status_t pc_i2c_probe(uint8_t addr7);

/* ---- SPI（W25Q64 / UWB，每片独立 CS） ---- */
pc_status_t pc_spi_xfer(const uint8_t *tx, uint8_t *rx, uint16_t len);
void        pc_spi_cs(uint8_t dev, uint8_t level);   /* dev: 0=Flash 1=UWB */
#define PC_CS_FLASH   0
#define PC_CS_UWB     1

/* ---- 1-Wire（DS18B20） ---- */
pc_status_t pc_ow_reset(void);          /* 0: 有器件应答，非0: 无 */
void        pc_ow_write_bit(uint8_t b);
uint8_t     pc_ow_read_bit(void);

/* ---- 延时 ---- */
void pc_delay_us(uint32_t us);
void pc_delay_ms(uint32_t ms);

/* ---- 板载人机接口（开发板上已可用） ---- */
void    pc_led_heartbeat(void);         /* 蓝灯心跳，主循环里调用 */
void    pc_led_alarm(uint8_t on);       /* 红灯告警 */
void    pc_buzzer(uint8_t on);          /* 蜂鸣器（PCB 到位后才有声） */
uint8_t pc_button_pressed(void);        /* 按键按下的上升沿返回 1 */

/* ---- 电池 ---- */
pc_status_t pc_hw_battery_mv(uint16_t *mv);

#endif /* PC_HW_H */
