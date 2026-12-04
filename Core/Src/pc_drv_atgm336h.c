/**
  ******************************************************************************
  * @file    pc_drv_atgm336h.c
  * @brief   ATGM336H GPS/北斗模块驱动（UART 9600 8N1，NMEA0183）
  *
  * 用法（三步走）：
  *   1. CubeMX 里开 LPUART1，9600 8N1，打开 RX 中断；
  *   2. 在 stm32wbxx_it.c 的 LPUART1_IRQHandler 里调用 pc_atgm336h_rx_isr()（下面有示例）；
  *   3. 主循环定期 pc_atgm336h_poll()，然后 pc_atgm336h_get() 拿结果。
  *
  * 注意：
  *   - 室内基本收不到星，测试必须到窗边/户外；
  *   - 天线接口下单前要核对 IPEX 还是 SMA（BOM 里仍标"待核对"）。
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

#define NMEA_BUF_SIZE   192

static char     s_buf[NMEA_BUF_SIZE];
static uint16_t s_len = 0;
static uint8_t  s_in_line = 0;
static uint16_t s_overflow = 0;

static pc_gnss_t s_gnss;
static uint8_t   s_have_gga = 0;

/* 中断里把整行交给主循环解析（定义在下方） */
void pc_atgm336h_commit_line(const char *line);

pc_status_t pc_atgm336h_init(void)
{
  s_len = 0;
  s_in_line = 0;
  s_overflow = 0;
  s_have_gga = 0;
  memset(&s_gnss, 0, sizeof(s_gnss));

#if (PC_HAS_GPS_UART == 1)
  LOG_I("gps uart ready (9600 8N1)");
  return PC_OK;
#else
  /* 没有 UART 时照样返回 OK：模块可能还没接线，不算错误 */
  return PC_NO_HW;
#endif
}

void pc_atgm336h_feed(uint8_t byte)
{
  if (byte == '$')
  {
    s_len = 0;
    s_in_line = 1;
    s_buf[s_len++] = (char)byte;
    return;
  }
  if (!s_in_line)
  {
    return;
  }
  if ((byte == '\n') || (byte == '\r'))
  {
    s_buf[s_len] = '\0';
    s_in_line = 0;
    /* 这里只搬进整行缓冲，解析放到 poll，避免在中断里做重活 */
    pc_atgm336h_commit_line(s_buf);
    s_len = 0;
    return;
  }
  if (s_len < (NMEA_BUF_SIZE - 1u))
  {
    s_buf[s_len++] = (char)byte;
  }
  else
  {
    s_in_line = 0;   /* 超长行直接丢弃，防止缓冲被撑爆 */
    s_len = 0;
    s_overflow++;
  }
}

/* --------------------------------------------------------------------------
 * 行缓冲 → 待解析队列（单行即可，GPS 每秒 1~10 帧，主循环够快）
 * -------------------------------------------------------------------------- */
static char     s_line[NMEA_BUF_SIZE];
static volatile uint8_t s_line_ready = 0;

void pc_atgm336h_commit_line(const char *line)
{
  uint16_t i;
  if (s_line_ready)
  {
    return;   /* 上一行还没解析完，丢这一行也无所谓 */
  }
  for (i = 0; (i < (NMEA_BUF_SIZE - 1u)) && (line[i] != '\0'); i++)
  {
    s_line[i] = line[i];
  }
  s_line[i] = '\0';
  s_line_ready = 1;
}

/* --------------------------------------------------------------------------
 * NMEA 工具
 * -------------------------------------------------------------------------- */
static uint8_t nmea_checksum_ok(const char *line)
{
  uint8_t  sum = 0;
  uint8_t  in_sum = 0;
  const char *p = line;
  uint8_t  hi = 0, lo = 0;
  uint8_t  have_sum = 0;

  if (*p != '$')
  {
    return 0;
  }
  p++;
  while (*p != '\0')
  {
    if (*p == '*')
    {
      in_sum = 1;
      p++;
      continue;
    }
    if (in_sum)
    {
      uint8_t nib = 0xFF;
      if ((*p >= '0') && (*p <= '9')) { nib = (uint8_t)(*p - '0'); }
      else if ((*p >= 'A') && (*p <= 'F')) { nib = (uint8_t)(*p - 'A' + 10); }
      else if ((*p >= 'a') && (*p <= 'f')) { nib = (uint8_t)(*p - 'a' + 10); }
      if (nib == 0xFF) { return 0; }
      if (!have_sum) { hi = nib; have_sum = 1; }
      else { lo = nib; break; }
      p++;
      continue;
    }
    sum ^= (uint8_t)(*p);
    p++;
  }

  if (!have_sum)
  {
    return 0;
  }
  return (sum == (uint8_t)((hi << 4) | lo)) ? 1u : 0u;
}

/**
 * 取第 idx 个逗号分隔字段，拷进调用方给的 out。
 * 注意：不要返回静态缓冲，否则一次解析里多次调用会互相覆盖。
 */
static void nmea_field(const char *line, uint8_t idx, char *out, uint16_t out_size)
{
  uint16_t i = 0;
  uint8_t  field = 0;
  const char *p = line;

  if ((out == NULL) || (out_size == 0u))
  {
    return;
  }
  out[0] = '\0';

  while ((*p != '\0') && (field <= idx))
  {
    char c = *p++;
    if (c == '*')
    {
      break;
    }
    if (c == ',')
    {
      if (field == idx)
      {
        break;
      }
      field++;
      i = 0;
      continue;
    }
    if ((field == idx) && (i < (out_size - 1u)))
    {
      out[i++] = c;
    }
  }
  out[i] = '\0';
}

/** ddmm.mmmm + 半球 → 度 ×1e7（整数运算，避免 float 精度不够） */
static int32_t nmea_to_e7(const char *val, const char *hemi, uint8_t deg_digits)
{
  int32_t deg = 0;
  uint32_t min_x1e4 = 0;
  uint32_t frac = 0;
  uint8_t  i;
  uint8_t  frac_digits = 0;
  int64_t  e7;

  if ((val == NULL) || (val[0] == '\0'))
  {
    return 0;
  }

  for (i = 0; i < deg_digits; i++)
  {
    if ((val[i] < '0') || (val[i] > '9'))
    {
      return 0;
    }
    deg = deg * 10 + (val[i] - '0');
  }
  i = deg_digits;
  while ((val[i] >= '0') && (val[i] <= '9'))
  {
    min_x1e4 = min_x1e4 * 10u + (uint32_t)(val[i] - '0');
    i++;
  }
  if (val[i] == '.')
  {
    i++;
    while ((val[i] >= '0') && (val[i] <= '9') && (frac_digits < 4))
    {
      frac = frac * 10u + (uint32_t)(val[i] - '0');
      frac_digits++;
      i++;
    }
  }
  while (frac_digits < 4)
  {
    frac *= 10u;
    frac_digits++;
  }
  min_x1e4 = min_x1e4 * 10000u + frac;

  e7 = (int64_t)deg * 10000000LL + ((int64_t)min_x1e4 * 1000LL) / 60LL;
  if ((hemi != NULL) && ((hemi[0] == 'S') || (hemi[0] == 'W')))
  {
    e7 = -e7;
  }
  return (int32_t)e7;
}

/* --------------------------------------------------------------------------
 * 解析
 * -------------------------------------------------------------------------- */
static void parse_gga(const char *line)
{
  char fix[8], sats[8], lat[24], ns[4], lon[24], ew[4];
  int  n = 0;

  nmea_field(line, 6, fix,  sizeof(fix));
  nmea_field(line, 7, sats, sizeof(sats));
  nmea_field(line, 2, lat,  sizeof(lat));
  nmea_field(line, 3, ns,   sizeof(ns));
  nmea_field(line, 4, lon,  sizeof(lon));
  nmea_field(line, 5, ew,   sizeof(ew));

  s_gnss.fix = (fix[0] == '0' || fix[0] == '\0') ? 0u : 1u;

  /* 卫星数用 strtol 解析，避免空字段越界 */
  s_gnss.sats = 0;
  if (sats[0] >= '0' && sats[0] <= '9')
  {
    while ((sats[n] >= '0') && (sats[n] <= '9'))
    {
      s_gnss.sats = (uint8_t)(s_gnss.sats * 10u + (uint8_t)(sats[n] - '0'));
      n++;
    }
  }
  else
  {
    s_gnss.sats = 0;
  }

  if (s_gnss.fix)
  {
    s_gnss.lat_e7 = nmea_to_e7(lat, ns, 2);
    s_gnss.lon_e7 = nmea_to_e7(lon, ew, 3);
    s_have_gga = 1;
  }
}

void pc_atgm336h_poll(void)
{
  char line[NMEA_BUF_SIZE];
  uint16_t i;

  if (!s_line_ready)
  {
    return;
  }

  for (i = 0; (i < (NMEA_BUF_SIZE - 1u)) && (s_line[i] != '\0'); i++)
  {
    line[i] = s_line[i];
  }
  line[i] = '\0';
  s_line_ready = 0;

  if (!nmea_checksum_ok(line))
  {
    return;
  }

  /* 只认 $xxGGA（GNGGA/GPGGA/BDGGA 都认） */
  if ((strstr(line, "GGA") != NULL) && (strlen(line) > 6) && (line[3] == 'G') && (line[4] == 'G'))
  {
    parse_gga(line);
  }
}

pc_status_t pc_atgm336h_get(pc_gnss_t *out)
{
  if (out == NULL)
  {
    return PC_PARAM;
  }
#if (PC_HAS_GPS_UART == 0)
  return PC_NO_HW;
#else
  if (!s_have_gga)
  {
    return PC_BUSY;   /* 还没定上位 */
  }
  *out = s_gnss;
  return PC_OK;
#endif
}

/* --------------------------------------------------------------------------
 * 中断服务：把这个函数挂到 LPUART1_IRQHandler 里
 *
 * void LPUART1_IRQHandler(void)
 * {
 *   HAL_UART_IRQHandler(&hlpuart1);
 * }
 * void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
 * {
 *   if (huart->Instance == LPUART1) {
 *     pc_atgm336h_feed(rx_byte);
 *     HAL_UART_Receive_IT(&hlpuart1, &rx_byte, 1);
 *   }
 * }
 * -------------------------------------------------------------------------- */
