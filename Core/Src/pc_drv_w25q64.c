/**
  ******************************************************************************
  * @file    pc_drv_w25q64.c
  * @brief   W25Q64 SPI Flash 驱动（8MB / 4KB 扇区）
  *
  * 用途：断连时的离线缓存（心率摘要、运动状态、GPS 轨迹）。
  *
  * 调试顺序（照这个顺序走，能省半天）：
  *   1. 读 JEDEC ID = 0xEF4017，读不到就别往下走（CS/时钟/供电）；
  *   2. 写一个字节 → 读回比对；
  *   3. 扇区擦除后确认变 0xFF；
  *   4. 再上环形缓冲（每次写都先擦除会很快磨损，要按扇区批量写）。
  ******************************************************************************
  */
#include "pc_config.h"
#include "pc_types.h"
#include "pc_hw.h"
#include "pc_log.h"
#include "pc_drivers.h"
#include "main.h"
#include <stddef.h>

#define CMD_WRITE_ENABLE   0x06
#define CMD_READ_STATUS1   0x05
#define CMD_READ_DATA      0x03
#define CMD_PAGE_PROGRAM   0x02
#define CMD_SECTOR_ERASE   0x20
#define CMD_JEDEC_ID       0x9F

#define W25Q64_JEDEC       0xEF4017u
#define PAGE_SIZE          256u
#define SECTOR_SIZE        4096u

static uint8_t s_ready = 0;

static pc_status_t w25_read_status(uint8_t *st)
{
  uint8_t cmd = CMD_READ_STATUS1;
  uint8_t rx[2] = {0};

  pc_spi_cs(PC_CS_FLASH, 1);
  if (pc_spi_xfer(&cmd, rx, 2) != PC_OK)
  {
    pc_spi_cs(PC_CS_FLASH, 0);
    return PC_ERR;
  }
  pc_spi_cs(PC_CS_FLASH, 0);
  *st = rx[1];
  return PC_OK;
}

/** 等待芯片空闲（BUSY 位清零），超时返回 PC_TIMEOUT */
static pc_status_t w25_wait_idle(uint32_t timeout_ms)
{
  uint32_t start = HAL_GetTick();
  uint8_t  st = 0;

  do
  {
    if (w25_read_status(&st) != PC_OK)
    {
      return PC_ERR;
    }
    if ((st & 0x01u) == 0u)
    {
      return PC_OK;
    }
  } while ((HAL_GetTick() - start) < timeout_ms);

  return PC_TIMEOUT;
}

static pc_status_t w25_write_enable(void)
{
  uint8_t cmd = CMD_WRITE_ENABLE;
  uint8_t rx  = 0;

  pc_spi_cs(PC_CS_FLASH, 1);
  if (pc_spi_xfer(&cmd, &rx, 1) != PC_OK)
  {
    pc_spi_cs(PC_CS_FLASH, 0);
    return PC_ERR;
  }
  pc_spi_cs(PC_CS_FLASH, 0);
  return PC_OK;
}

pc_status_t pc_w25q64_init(void)
{
  uint32_t id = 0;

  s_ready = 0;

  if (pc_w25q64_read_id(&id) != PC_OK)
  {
    LOG_W("w25q64 not responding");
    return PC_NO_HW;
  }
  if (id != W25Q64_JEDEC)
  {
    LOG_E("w25q64 jedec 0x%06lX (expect 0xEF4017)", (unsigned long)id);
    return PC_ERR;
  }

  s_ready = 1;
  LOG_I("w25q64 ok, jedec=0x%06lX", (unsigned long)id);
  return PC_OK;
}

pc_status_t pc_w25q64_read_id(uint32_t *jedec)
{
  uint8_t tx[4] = {CMD_JEDEC_ID, 0x00, 0x00, 0x00};
  uint8_t rx[4] = {0};

  if (jedec == NULL)
  {
    return PC_PARAM;
  }

  pc_spi_cs(PC_CS_FLASH, 1);
  if (pc_spi_xfer(tx, rx, 4) != PC_OK)
  {
    pc_spi_cs(PC_CS_FLASH, 0);
    return PC_NO_HW;
  }
  pc_spi_cs(PC_CS_FLASH, 0);

  *jedec = ((uint32_t)rx[1] << 16) | ((uint32_t)rx[2] << 8) | rx[3];
  return PC_OK;
}

pc_status_t pc_w25q64_read(uint32_t addr, uint8_t *buf, uint16_t len)
{
  uint8_t tx[5];
  uint8_t rx[5] = {0};
  uint16_t i;

  if ((buf == NULL) || (len == 0))
  {
    return PC_PARAM;
  }
  if (!s_ready)
  {
    return PC_NO_HW;
  }

  tx[0] = CMD_READ_DATA;
  tx[1] = (uint8_t)(addr >> 16);
  tx[2] = (uint8_t)(addr >> 8);
  tx[3] = (uint8_t)(addr);

  pc_spi_cs(PC_CS_FLASH, 1);
  if (pc_spi_xfer(tx, rx, 4) != PC_OK)
  {
    pc_spi_cs(PC_CS_FLASH, 0);
    return PC_ERR;
  }
  /* 剩下 len 字节单独收（pc_spi_xfer 要求 tx/rx 等长，这里用哑字节） */
  for (i = 0; i < len; i++)
  {
    uint8_t d = 0xFF, r = 0;
    if (pc_spi_xfer(&d, &r, 1) != PC_OK)
    {
      pc_spi_cs(PC_CS_FLASH, 0);
      return PC_ERR;
    }
    buf[i] = r;
  }
  pc_spi_cs(PC_CS_FLASH, 0);

  return PC_OK;
}

pc_status_t pc_w25q64_write(uint32_t addr, const uint8_t *buf, uint16_t len)
{
  uint8_t tx[4];
  uint16_t i;

  if ((buf == NULL) || (len == 0))
  {
    return PC_PARAM;
  }
  if (!s_ready)
  {
    return PC_NO_HW;
  }
  if (len > PAGE_SIZE)
  {
    return PC_PARAM;   /* 单次写不能跨页，由上层切页 */
  }

  if (w25_write_enable() != PC_OK)
  {
    return PC_ERR;
  }

  tx[0] = CMD_PAGE_PROGRAM;
  tx[1] = (uint8_t)(addr >> 16);
  tx[2] = (uint8_t)(addr >> 8);
  tx[3] = (uint8_t)(addr);

  pc_spi_cs(PC_CS_FLASH, 1);
  {
    uint8_t rx[4] = {0};
    if (pc_spi_xfer(tx, rx, 4) != PC_OK)
    {
      pc_spi_cs(PC_CS_FLASH, 0);
      return PC_ERR;
    }
  }
  for (i = 0; i < len; i++)
  {
    uint8_t r = 0;
    if (pc_spi_xfer(&buf[i], &r, 1) != PC_OK)
    {
      pc_spi_cs(PC_CS_FLASH, 0);
      return PC_ERR;
    }
  }
  pc_spi_cs(PC_CS_FLASH, 0);

  return w25_wait_idle(100);
}

pc_status_t pc_w25q64_erase_sector(uint32_t addr)
{
  uint8_t tx[4];
  uint8_t rx[4] = {0};

  if (!s_ready)
  {
    return PC_NO_HW;
  }

  addr &= ~(SECTOR_SIZE - 1u);   /* 对齐到扇区 */

  if (w25_write_enable() != PC_OK)
  {
    return PC_ERR;
  }

  tx[0] = CMD_SECTOR_ERASE;
  tx[1] = (uint8_t)(addr >> 16);
  tx[2] = (uint8_t)(addr >> 8);
  tx[3] = (uint8_t)(addr);

  pc_spi_cs(PC_CS_FLASH, 1);
  if (pc_spi_xfer(tx, rx, 4) != PC_OK)
  {
    pc_spi_cs(PC_CS_FLASH, 0);
    return PC_ERR;
  }
  pc_spi_cs(PC_CS_FLASH, 0);

  return w25_wait_idle(500);
}
