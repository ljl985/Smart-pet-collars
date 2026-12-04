/**
  ******************************************************************************
  * @file    pc_drivers.h
  * @brief   所有器件驱动的统一门面
  *
  * 驱动约定（新加一个器件请照抄这个模板）：
  *   pc_status_t pc_xxx_init(void);      -> 上电初始化，返回 PC_NO_HW 表示没接硬件
  *   pc_status_t pc_xxx_read(...);       -> 读一次，返回 PC_NO_HW 时上层用模拟值
  *
  * 每个驱动只依赖 pc_hw.h 的总线函数，不直接碰 HAL 句柄，
  * 这样换引脚、换板子只需要改 pc_hw.c 一处。
  ******************************************************************************
  */
#ifndef PC_DRIVERS_H
#define PC_DRIVERS_H

#include <stdint.h>
#include "pc_types.h"

/* ============================ 心率 MAX30102 ============================ */
/* I2C 地址 0x57；先读 Part ID(0xFF)=0x15 确认器件在线 */
pc_status_t pc_max30102_init(void);
/** 读一次心率；内部做 FIFO 取数与峰值计数，输出 bpm */
pc_status_t pc_max30102_read(int16_t *hr_bpm);

/* ============================ 六轴 LSM6DS3 ============================ */
/* I2C 地址 0x6A/0x6B；WHO_AM_I(0x0F)=0x6A */
pc_status_t pc_lsm6ds3_init(void);
/**
 * 读加速度（单位 g）与角速度（单位 dps）。
 * 行为识别只需要加速度模长，所以 gx/gy/gz 可以传 NULL。
 */
pc_status_t pc_lsm6ds3_read(float *ax, float *ay, float *az,
                            float *gx, float *gy, float *gz);

/* ============================ 体温 DS18B20 ============================ */
/* 1-Wire，需要 4.7k 上拉；上电前务必确认 VDD/GND 没接反 */
pc_status_t pc_ds18b20_init(void);
/** 发起一次转换（约 750ms），配合 pc_ds18b20_read 使用 */
pc_status_t pc_ds18b20_start(void);
/** 读上次转换结果，单位 0.01℃ */
pc_status_t pc_ds18b20_read(int16_t *temp_cx100);

/* ============================ Flash W25Q64 ============================ */
/* SPI，JEDEC ID 应为 0xEF4017；页 256B，扇区 4KB */
pc_status_t pc_w25q64_init(void);
pc_status_t pc_w25q64_read_id(uint32_t *jedec);
pc_status_t pc_w25q64_erase_sector(uint32_t addr);
pc_status_t pc_w25q64_write(uint32_t addr, const uint8_t *buf, uint16_t len);
pc_status_t pc_w25q64_read(uint32_t addr, uint8_t *buf, uint16_t len);

/* ============================ OLED SSD1315 ============================ */
/* I2C 地址 0x3C，128x64；先做最小可用：4 行文本 */
pc_status_t pc_ssd1315_init(void);
/** 把当前快照画到屏幕（温度/心率/电量/状态） */
pc_status_t pc_ssd1315_show(const pc_health_t *h);
/** 显示一行自定义文本（调试用） */
pc_status_t pc_ssd1315_text(uint8_t line, const char *s);

/* ============================ GPS ATGM336H ============================ */
/* UART 9600 8N1，NMEA；解析 GGA + RMC */
pc_status_t pc_atgm336h_init(void);
/** 中断里每收到一个字节调用一次（把 byte 丢进行缓冲） */
void        pc_atgm336h_feed(uint8_t byte);
/** 主循环里定期调用：把攒够的整行解析成 pc_gnss_t */
void        pc_atgm336h_poll(void);
/** 取最新定位结果 */
pc_status_t pc_atgm336h_get(pc_gnss_t *out);

/* ============================ 电量检测 ============================ */
/* ADC 分压 100k/33k，VBAT = ADC * (100+33)/33 */
pc_status_t pc_battery_init(void);
pc_status_t pc_battery_read_mv(uint16_t *mv);

#endif /* PC_DRIVERS_H */
