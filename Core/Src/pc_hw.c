/**
  ******************************************************************************
  * @file    pc_hw.c
  * @brief   硬件抽象层实现
  *
  * 这里是整个固件唯一直接调用 HAL / BSP 的地方。
  * 换板子时只需要改这个文件：上面的驱动、服务、协议一行都不用动。
  *
  * 每个总线函数都按 PC_HAS_xxx 编译：
  *   =0 → 直接返回 PC_NO_HW，上层自动回退模拟数据；
  *   =1 → 走真实 HAL 调用。
  ******************************************************************************
  */
#include "main.h"
#include "hw_if.h"
#include "pc_config.h"
#include "pc_types.h"
#include "pc_hw.h"
#include "pc_log.h"
#include "pc_time.h"

#if (PC_HAS_I2C == 1)
extern I2C_HandleTypeDef hi2c1;
#define PC_I2C_TIMEOUT_MS   50
#endif

#if (PC_HAS_SPI == 1)
extern SPI_HandleTypeDef hspi1;
#define PC_SPI_TIMEOUT_MS   50
#endif

#if (PC_HAS_BATTERY_ADC == 1)
extern ADC_HandleTypeDef hadc1;
/* 分压比：(100k + 33k) / 33k = 4.03 */
#define PC_BAT_DIV_NUM      133u
#define PC_BAT_DIV_DEN      33u
#endif

/* ==========================================================================
 * 初始化
 * ========================================================================== */
void pc_hw_init(void)
{
  pc_log_init();

  /* 板载人机接口：BSP 已在 app_entry.c 的 Led_Init/Button_Init 里初始化过 */
  BSP_LED_Off(LED_BLUE);
  BSP_LED_Off(LED_RED);

#if (PC_HAS_BUZZER == 1)
  {
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    g.Pin   = GPIO_PIN_1;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &g);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
  }
#endif

  LOG_I("hw init done (I2C=%d SPI=%d GPS=%d ADC=%d OW=%d SIM=%d)",
        PC_HAS_I2C, PC_HAS_SPI, PC_HAS_GPS_UART,
        PC_HAS_BATTERY_ADC, PC_HAS_OW, PC_SIM_ENABLE);
}

/* ==========================================================================
 * I2C：MAX30102 / LSM6DS3 / SSD1315 共用
 * ========================================================================== */
pc_status_t pc_i2c_write_reg(uint8_t addr7, uint8_t reg, uint8_t val)
{
#if (PC_HAS_I2C == 1)
  if (HAL_I2C_Mem_Write(&hi2c1, (uint16_t)(addr7 << 1), reg,
                        I2C_MEMADD_SIZE_8BIT, &val, 1, PC_I2C_TIMEOUT_MS) != HAL_OK)
  {
    return PC_ERR;
  }
  return PC_OK;
#else
  (void)addr7; (void)reg; (void)val;
  return PC_NO_HW;
#endif
}

pc_status_t pc_i2c_read_regs(uint8_t addr7, uint8_t reg, uint8_t *buf, uint16_t len)
{
#if (PC_HAS_I2C == 1)
  if ((buf == NULL) || (len == 0))
  {
    return PC_PARAM;
  }
  if (HAL_I2C_Mem_Read(&hi2c1, (uint16_t)(addr7 << 1), reg,
                       I2C_MEMADD_SIZE_8BIT, buf, len, PC_I2C_TIMEOUT_MS) != HAL_OK)
  {
    return PC_ERR;
  }
  return PC_OK;
#else
  (void)addr7; (void)reg; (void)buf; (void)len;
  return PC_NO_HW;
#endif
}

pc_status_t pc_i2c_probe(uint8_t addr7)
{
#if (PC_HAS_I2C == 1)
  return (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(addr7 << 1), 3, 20) == HAL_OK)
         ? PC_OK : PC_ERR;
#else
  (void)addr7;
  return PC_NO_HW;
#endif
}

/* ==========================================================================
 * SPI：W25Q64 / BU03
 * ========================================================================== */
pc_status_t pc_spi_xfer(const uint8_t *tx, uint8_t *rx, uint16_t len)
{
#if (PC_HAS_SPI == 1)
  HAL_StatusTypeDef st;
  if ((tx == NULL) || (rx == NULL) || (len == 0))
  {
    return PC_PARAM;
  }
  st = HAL_SPI_TransmitReceive(&hspi1, (uint8_t *)tx, rx, len, PC_SPI_TIMEOUT_MS);
  return (st == HAL_OK) ? PC_OK : PC_ERR;
#else
  (void)tx; (void)rx; (void)len;
  return PC_NO_HW;
#endif
}

void pc_spi_cs(uint8_t dev, uint8_t level)
{
#if (PC_HAS_SPI == 1)
  /* CS 脚在 CubeMX 里配成普通推挽输出；这里按器件选脚 */
  (void)dev;
  (void)level;
  /* TODO(硬件)：例如 HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, level ? GPIO_PIN_SET : GPIO_PIN_RESET); */
#else
  (void)dev; (void)level;
#endif
}

/* ==========================================================================
 * 1-Wire：DS18B20
 * ========================================================================== */
#if (PC_HAS_OW == 1)
#define PC_OW_PIN    GPIO_PIN_1
#define PC_OW_PORT   GPIOA

static void ow_mode_output(void)
{
  GPIO_InitTypeDef g = {0};
  g.Pin   = PC_OW_PIN;
  g.Mode  = GPIO_MODE_OUTPUT_OD;
  g.Pull  = GPIO_PULLUP;
  g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(PC_OW_PORT, &g);
}

static void ow_mode_input(void)
{
  GPIO_InitTypeDef g = {0};
  g.Pin  = PC_OW_PIN;
  g.Mode = GPIO_MODE_INPUT;
  g.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(PC_OW_PORT, &g);
}
#endif

pc_status_t pc_ow_reset(void)
{
#if (PC_HAS_OW == 1)
  uint8_t presence;
  ow_mode_output();
  HAL_GPIO_WritePin(PC_OW_PORT, PC_OW_PIN, GPIO_PIN_RESET);
  pc_delay_us(480);
  ow_mode_input();
  pc_delay_us(70);
  presence = (HAL_GPIO_ReadPin(PC_OW_PORT, PC_OW_PIN) == GPIO_PIN_RESET) ? 0u : 1u;
  pc_delay_us(410);
  ow_mode_output();
  return (presence == 0u) ? PC_OK : PC_ERR;
#else
  return PC_NO_HW;
#endif
}

void pc_ow_write_bit(uint8_t b)
{
#if (PC_HAS_OW == 1)
  ow_mode_output();
  HAL_GPIO_WritePin(PC_OW_PORT, PC_OW_PIN, GPIO_PIN_RESET);
  if (b)
  {
    pc_delay_us(6);
    HAL_GPIO_WritePin(PC_OW_PORT, PC_OW_PIN, GPIO_PIN_SET);
    pc_delay_us(64);
  }
  else
  {
    pc_delay_us(60);
    HAL_GPIO_WritePin(PC_OW_PORT, PC_OW_PIN, GPIO_PIN_SET);
    pc_delay_us(10);
  }
#else
  (void)b;
#endif
}

uint8_t pc_ow_read_bit(void)
{
#if (PC_HAS_OW == 1)
  uint8_t v;
  ow_mode_output();
  HAL_GPIO_WritePin(PC_OW_PORT, PC_OW_PIN, GPIO_PIN_RESET);
  pc_delay_us(3);
  ow_mode_input();
  pc_delay_us(10);
  v = (HAL_GPIO_ReadPin(PC_OW_PORT, PC_OW_PIN) == GPIO_PIN_SET) ? 1u : 0u;
  pc_delay_us(53);
  ow_mode_output();
  return v;
#else
  return 0u;
#endif
}

/* ==========================================================================
 * 延时
 * ========================================================================== */
void pc_delay_us(uint32_t us)
{
  /* 用 DWT 周期计数做微秒级忙等：1-Wire 时序要求比 HAL_Delay 精确得多 */
  uint32_t start = DWT->CYCCNT;
  uint32_t ticks = us * (SystemCoreClock / 1000000u);

  if (ticks == 0u)
  {
    return;
  }
  while ((uint32_t)(DWT->CYCCNT - start) < ticks)
  {
    /* busy wait */
  }
}

void pc_delay_ms(uint32_t ms)
{
  uint32_t start = pc_time_ms();
  while (pc_time_elapsed(start) < ms)
  {
    /* busy wait */
  }
}

/* ==========================================================================
 * 板载人机接口
 * ========================================================================== */
void pc_led_heartbeat(void)
{
  static uint32_t last = 0;
  static uint8_t  on   = 0;

  if (pc_time_elapsed(last) < 500)
  {
    return;
  }
  last = pc_time_ms();
  on = (uint8_t)(!on);
  if (on)
  {
    BSP_LED_On(LED_BLUE);
  }
  else
  {
    BSP_LED_Off(LED_BLUE);
  }
}

void pc_led_alarm(uint8_t on)
{
  if (on)
  {
    BSP_LED_On(LED_RED);
  }
  else
  {
    BSP_LED_Off(LED_RED);
  }
}

void pc_buzzer(uint8_t on)
{
#if (PC_HAS_BUZZER == 1)
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
#else
  (void)on;
#endif
}

uint8_t pc_button_pressed(void)
{
  /* BSP 按键低电平有效；做 20ms 消抖 + 只报上升沿 */
  static uint8_t  last_raw = 1;
  static uint32_t last_ms  = 0;
  uint8_t raw = (BSP_PB_GetState(BUTTON_SW1) == GPIO_PIN_RESET) ? 0u : 1u;

  if ((raw != last_raw) && (pc_time_elapsed(last_ms) > 20u))
  {
    last_ms  = pc_time_ms();
    last_raw = raw;
    if (raw == 0u)
    {
      return 1u;
    }
  }
  return 0u;
}

/* ==========================================================================
 * 电池
 * ========================================================================== */
pc_status_t pc_hw_battery_mv(uint16_t *mv)
{
#if (PC_HAS_BATTERY_ADC == 1)
  uint32_t raw = 0;
  uint32_t sum = 0;
  uint8_t  i;
  if (mv == NULL) { return PC_PARAM; }
  for (i = 0; i < 8; i++)
  {
    if (HAL_ADC_Start(&hadc1) != HAL_OK) { return PC_ERR; }
    if (HAL_ADC_PollForConversion(&hadc1, 10) != HAL_OK) { HAL_ADC_Stop(&hadc1); return PC_TIMEOUT; }
    sum += HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);
  }
  raw = sum / 8u;
  /* V = raw * 3300 / 4095，再乘分压比 */
  *mv = (uint16_t)((raw * 3300u * PC_BAT_DIV_NUM) / (4095u * PC_BAT_DIV_DEN));
  return PC_OK;
#else
  (void)mv;
  return PC_NO_HW;
#endif
}
