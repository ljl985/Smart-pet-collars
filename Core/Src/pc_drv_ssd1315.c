/**
  ******************************************************************************
  * @file    pc_drv_ssd1315.c
  * @brief   OLED 0.96" SSD1315 驱动（I2C 0x3C，128x64）
  *
  * 现状：只做了"最小可用"——上电初始化 + 清屏 + 数字/符号显示。
  * 完整字库（中文/英文 5x7 点阵）留作 TODO：
  *   接上硬件后先确认能点亮，再补字库，不要一上来就写 1KB 字模。
  *
  * 结构上要记住两件事：
  *   1. 面板开窗（PPG 遮光窗、天线窗口）在 3D 打印外壳里预留；
  *   2. FPC 排线是易损件（约 30% 失效），装配时不要拉扯。
  ******************************************************************************
  */
#include <string.h>
#include "pc_config.h"
#include "pc_types.h"
#include "pc_hw.h"
#include "pc_log.h"
#include "pc_drivers.h"
#include "main.h"
#include <stddef.h>

#define SSD_ADDR        0x3C
#define SSD_WIDTH       128
#define SSD_HEIGHT      64
#define SSD_PAGES       (SSD_HEIGHT / 8)

/* 控制字节：0x00 = 命令，0x40 = 数据 */
#define SSD_CTRL_CMD    0x00
#define SSD_CTRL_DATA   0x40

static uint8_t s_fb[SSD_PAGES][SSD_WIDTH];
static uint8_t s_ready = 0;

/* 3x5 数字字模：每字符 5 行，每行低 3 位 */
static const uint8_t s_font3x5[][5] =
{
  {0x07, 0x05, 0x05, 0x05, 0x07}, /* 0 */
  {0x02, 0x02, 0x02, 0x02, 0x02}, /* 1 */
  {0x07, 0x01, 0x07, 0x04, 0x07}, /* 2 */
  {0x07, 0x01, 0x07, 0x01, 0x07}, /* 3 */
  {0x05, 0x05, 0x07, 0x01, 0x01}, /* 4 */
  {0x07, 0x04, 0x07, 0x01, 0x07}, /* 5 */
  {0x07, 0x04, 0x07, 0x05, 0x07}, /* 6 */
  {0x07, 0x01, 0x02, 0x02, 0x02}, /* 7 */
  {0x07, 0x05, 0x07, 0x05, 0x07}, /* 8 */
  {0x07, 0x05, 0x07, 0x01, 0x07}, /* 9 */
  {0x00, 0x00, 0x00, 0x00, 0x02}, /* . */
  {0x00, 0x02, 0x00, 0x02, 0x00}, /* : */
  {0x05, 0x01, 0x02, 0x04, 0x05}  /* % */
};

static pc_status_t ssd_cmd(uint8_t c)
{
  uint8_t b[2];
  b[0] = SSD_CTRL_CMD;
  b[1] = c;
  return pc_i2c_write_reg(SSD_ADDR, b[0], b[1]);
}

pc_status_t pc_ssd1315_init(void)
{
  static const uint8_t init_seq[] =
  {
    0xAE,        /* 关显示 */
    0xD5, 0x80,  /* 时钟分频 */
    0xA8, 0x3F,  /* 复用率 1/64 */
    0xD3, 0x00,  /* 显示偏移 */
    0x40,        /* 起始行 0 */
    0x8D, 0x14,  /* 电荷泵开 */
    0x20, 0x00,  /* 水平寻址 */
    0xA1,        /* 段重映射 */
    0xC8,        /* COM 反向扫描 */
    0xDA, 0x12,  /* COM 引脚配置 */
    0x81, 0xCF,  /* 对比度 */
    0xD9, 0xF1,  /* 预充电 */
    0xDB, 0x40,  /* VCOMH */
    0xA4,        /* 显示跟随 RAM */
    0xA6,        /* 正常（非反色） */
    0xAF         /* 开显示 */
  };
  uint16_t i;

  s_ready = 0;

  if (pc_i2c_probe(SSD_ADDR) != PC_OK)
  {
    LOG_W("oled not on bus (0x3C)");
    return PC_NO_HW;
  }

  for (i = 0; i < sizeof(init_seq); i++)
  {
    if (ssd_cmd(init_seq[i]) != PC_OK)
    {
      return PC_ERR;
    }
  }

  memset(s_fb, 0, sizeof(s_fb));
  s_ready = 1;
  LOG_I("oled ok (ssd1315 128x64)");
  return PC_OK;
}

/** 把整片显存刷到屏上 */
static pc_status_t ssd_flush(void)
{
  uint8_t page;

  if (!s_ready)
  {
    return PC_NO_HW;
  }

  for (page = 0; page < SSD_PAGES; page++)
  {
    uint8_t i;
    (void)ssd_cmd((uint8_t)(0xB0 | page));   /* 页地址 */
    (void)ssd_cmd(0x00);                     /* 列低 4 位 */
    (void)ssd_cmd(0x10);                     /* 列高 4 位 */

    for (i = 0; i < SSD_WIDTH; i++)
    {
      uint8_t b[2];
      b[0] = SSD_CTRL_DATA;
      b[1] = s_fb[page][i];
      if (pc_i2c_write_reg(SSD_ADDR, b[0], b[1]) != PC_OK)
      {
        return PC_ERR;
      }
    }
  }
  return PC_OK;
}

static void fb_pixel(uint8_t x, uint8_t y)
{
  if ((x >= SSD_WIDTH) || (y >= SSD_HEIGHT))
  {
    return;
  }
  s_fb[y >> 3][x] |= (uint8_t)(1u << (y & 0x07u));
}

static void fb_fill(uint8_t x0, uint8_t y0, uint8_t w, uint8_t h)
{
  uint8_t x, y;
  for (y = 0; y < h; y++)
  {
    for (x = 0; x < w; x++)
    {
      fb_pixel((uint8_t)(x0 + x), (uint8_t)(y0 + y));
    }
  }
}

/** 画一个 3x5 字符（scale 放大），x 递增。不认识的字符按空格处理。 */
static void draw_glyph(uint8_t x, uint8_t y, char c, uint8_t scale)
{
  const uint8_t *g = NULL;
  uint8_t row, col;

  if ((c >= '0') && (c <= '9'))
  {
    g = s_font3x5[c - '0'];
  }
  else if (c == '.')
  {
    g = s_font3x5[10];
  }
  else if (c == ':')
  {
    g = s_font3x5[11];
  }
  else if (c == '%')
  {
    g = s_font3x5[12];
  }

  if (g == NULL)
  {
    return;   /* TODO(字库)：字母/中文在此基础上扩展 */
  }

  for (row = 0; row < 5; row++)
  {
    for (col = 0; col < 3; col++)
    {
      if (g[row] & (0x04u >> col))
      {
        fb_fill((uint8_t)(x + col * scale), (uint8_t)(y + row * scale), scale, scale);
      }
    }
  }
}

/** 画字符串，返回占用宽度（像素） */
static uint8_t draw_text(uint8_t x, uint8_t y, const char *s, uint8_t scale)
{
  uint8_t cx = x;
  while ((s != NULL) && (*s != '\0'))
  {
    draw_glyph(cx, y, *s, scale);
    cx = (uint8_t)(cx + 4u * scale);
    s++;
  }
  return (uint8_t)(cx - x);
}

pc_status_t pc_ssd1315_text(uint8_t line, const char *s)
{
  if (!s_ready)
  {
    return PC_NO_HW;
  }
  if (line > 7u)
  {
    return PC_PARAM;
  }
  memset(s_fb, 0, sizeof(s_fb));
  draw_text(0, (uint8_t)(line * 8u), s, 1);
  return ssd_flush();
}

pc_status_t pc_ssd1315_show(const pc_health_t *h)
{
  char tmp[24];
  uint8_t w;

  if (!s_ready)
  {
    return PC_NO_HW;
  }
  if (h == NULL)
  {
    return PC_PARAM;
  }

  memset(s_fb, 0, sizeof(s_fb));

  /* 第 1 行：心率大字（3 倍） */
  if (h->hr_bpm == PC_HR_INVALID)
  {
    draw_text(0, 0, "---", 3);
  }
  else
  {
    uint8_t i = 0;
    int16_t v = h->hr_bpm;
    if (v >= 100) { tmp[i++] = (char)('0' + (v / 100)); }
    if (v >= 10)  { tmp[i++] = (char)('0' + ((v / 10) % 10)); }
    tmp[i++] = (char)('0' + (v % 10));
    tmp[i] = '\0';
    draw_text(0, 0, tmp, 3);
  }

  /* 第 2 行：体温 38.5 */
  if (h->temp_cx100 != PC_TEMP_INVALID)
  {
    uint8_t i = 0;
    int16_t t = h->temp_cx100;
    if (t < 0) { t = 0; }
    tmp[i++] = (char)('0' + (t / 1000));
    tmp[i++] = (char)('0' + ((t / 100) % 10));
    tmp[i++] = '.';
    tmp[i++] = (char)('0' + ((t / 10) % 10));
    tmp[i] = '\0';
    draw_text(0, 20, tmp, 2);
  }

  /* 第 3 行：电量百分比 + 进度条 */
  {
    uint8_t i = 0;
    uint8_t p = h->bat_pct;
    if (p > 100u) { p = 100u; }
    if (p >= 100u) { tmp[i++] = '1'; tmp[i++] = '0'; tmp[i++] = '0'; }
    else if (p >= 10u) { tmp[i++] = (char)('0' + (p / 10)); tmp[i++] = (char)('0' + (p % 10)); }
    else { tmp[i++] = (char)('0' + p); }
    tmp[i++] = '%';
    tmp[i] = '\0';
    w = draw_text(0, 38, tmp, 1);

    /* 电量条：只画"已充"部分，外框留空 */
    fb_fill(46, 38, 40, 1);              /* 上边线 */
    fb_fill(46, 43, 40, 1);              /* 下边线 */
    fb_fill(46, 38, 1, 6);               /* 左框 */
    fb_fill(85, 38, 1, 6);               /* 右框 */
    fb_fill(47, 39, (uint8_t)((38u * p) / 100u), 4);   /* 液位 */
    (void)w;
  }

  /* 第 4 行：运动状态 1~4 */
  tmp[0] = (char)('0' + (h->motion <= 4u ? h->motion : 0u));
  tmp[1] = '\0';
  draw_text(0, 52, tmp, 1);

  /* GPS 指示：有定位画个小方块 */
  if (h->gps_fix)
  {
    fb_fill(100, 52, 6, 6);
  }

  return ssd_flush();
}
