/**
  ******************************************************************************
  * @file    pc_drv_lsm6ds3.c
  * @brief   LSM6DS3TR-C 六轴 IMU 驱动（I2C 0x6A）
  *
  * 用法注意：
  *   - 采样率至少 52Hz 才能做行为识别，这里给 416Hz 留余量；
  *   - 量程 ±4g 足够（跑步约 2~3g，跌倒瞬间可取到 4g 以上）；
  *   - 装的时候注意方向：芯片 X 轴朝向宠物前进方向，算法才好解释。
  ******************************************************************************
  */
#include "pc_config.h"
#include "pc_types.h"
#include "pc_hw.h"
#include "pc_log.h"
#include "pc_drivers.h"
#include "main.h"
#include <stddef.h>

#define LSM_ADDR          0x6A

#define REG_WHO_AM_I      0x0F
#define REG_CTRL1_XL      0x10
#define REG_CTRL2_G       0x11
#define REG_CTRL3_C       0x12
#define REG_OUTX_L_G      0x22   /* 陀螺 6 字节 */
#define REG_OUTX_L_XL     0x28   /* 加速度 6 字节 */

#define WHO_AM_I_LSM6DS3  0x6A

/* 灵敏度：±4g -> 0.122 mg/LSB；±500dps -> 17.50 mdps/LSB */
#define ACC_LSB_TO_G      0.000122f
#define GYR_LSB_TO_DPS    0.01750f

static uint8_t s_ready = 0;

pc_status_t pc_lsm6ds3_init(void)
{
  uint8_t who = 0;

  s_ready = 0;

  if (pc_i2c_read_regs(LSM_ADDR, REG_WHO_AM_I, &who, 1) != PC_OK)
  {
    LOG_W("lsm6ds3 not on bus");
    return PC_NO_HW;
  }
  if (who != WHO_AM_I_LSM6DS3)
  {
    LOG_E("lsm6ds3 whoami 0x%02X", who);
    return PC_ERR;
  }

  /* 软复位 + BDU（防止高低字节撕裂） */
  (void)pc_i2c_write_reg(LSM_ADDR, REG_CTRL3_C, 0x44);
  HAL_Delay(10);

  /* 416Hz / ±4g */
  (void)pc_i2c_write_reg(LSM_ADDR, REG_CTRL1_XL, 0x68);
  /* 416Hz / ±500dps */
  (void)pc_i2c_write_reg(LSM_ADDR, REG_CTRL2_G, 0x64);

  s_ready = 1;
  LOG_I("lsm6ds3 ok, whoami=0x%02X", who);
  return PC_OK;
}

pc_status_t pc_lsm6ds3_read(float *ax, float *ay, float *az,
                            float *gx, float *gy, float *gz)
{
  uint8_t raw[12];
  int16_t rx, ry, rz, gxv, gyv, gzv;

  if (!s_ready)
  {
    return PC_NO_HW;
  }

  /* 一次连续读 12 字节：陀螺(0x22~0x27) + 加速度(0x28~0x2D) */
  if (pc_i2c_read_regs(LSM_ADDR, REG_OUTX_L_G, raw, 12) != PC_OK)
  {
    return PC_ERR;
  }

  gxv = (int16_t)((uint16_t)raw[0]  | ((uint16_t)raw[1]  << 8));
  gyv = (int16_t)((uint16_t)raw[2]  | ((uint16_t)raw[3]  << 8));
  gzv = (int16_t)((uint16_t)raw[4]  | ((uint16_t)raw[5]  << 8));
  rx  = (int16_t)((uint16_t)raw[6]  | ((uint16_t)raw[7]  << 8));
  ry  = (int16_t)((uint16_t)raw[8]  | ((uint16_t)raw[9]  << 8));
  rz  = (int16_t)((uint16_t)raw[10] | ((uint16_t)raw[11] << 8));

  if (ax != NULL) { *ax = (float)rx * ACC_LSB_TO_G; }
  if (ay != NULL) { *ay = (float)ry * ACC_LSB_TO_G; }
  if (az != NULL) { *az = (float)rz * ACC_LSB_TO_G; }
  if (gx != NULL) { *gx = (float)gxv * GYR_LSB_TO_DPS; }
  if (gy != NULL) { *gy = (float)gyv * GYR_LSB_TO_DPS; }
  if (gz != NULL) { *gz = (float)gzv * GYR_LSB_TO_DPS; }

  return PC_OK;
}
