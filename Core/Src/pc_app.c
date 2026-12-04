/**
  ******************************************************************************
  * @file    pc_app.c
  * @brief   应用总装：初始化顺序 + 任务注册
  *
  * 初始化顺序是有讲究的，别随意调换：
  *   hw → sched → storage → analyze → ble → sensor(驱动们)
  * 传感器放最后，因为它会尝试 init 各个器件，耗时最长，
  * 前面的骨架先立起来，串口就能立刻看到日志。
  ******************************************************************************
  */
#include "main.h"
#include "pc_config.h"
#include "pc_types.h"
#include "pc_log.h"
#include "pc_sched.h"
#include "pc_time.h"
#include "pc_hw.h"
#include "pc_sensor.h"
#include "pc_analyze.h"
#include "pc_storage.h"
#include "pc_ble.h"
#include "pc_drivers.h"
#include "pc_app.h"

/* ==========================================================================
 * 任务：所有周期性的工作都放这里，不要往 main.c 的 while(1) 里塞代码
 * ========================================================================== */
static void task_sensor(void)
{
  pc_sensor_task();
}

static void task_ble(void)
{
  pc_ble_task();
}

static void task_ui(void)
{
  static uint8_t  tick = 0;
  static uint32_t oled_last = 0;

  pc_led_heartbeat();

  /* 板载按键：按一下 = 模拟越界/回界，用来演示报警链路 */
  if (pc_button_pressed())
  {
    pc_sensor_toggle_fence_demo();
  }

  /* OLED 每 1 秒刷一次就够，刷太快会拖慢 I2C 总线 */
  tick++;
  if ((tick >= 10u) && (pc_time_elapsed(oled_last) >= 1000u))
  {
    tick = 0;
    oled_last = pc_time_ms();
    (void)pc_ssd1315_show(pc_sensor_get());
  }
}

static void task_stat(void)
{
  pc_sensor_report();
  pc_ble_report();
  pc_sched_report();
}

/* ==========================================================================
 * 初始化
 * ========================================================================== */
void PC_App_Init(void)
{
  pc_hw_init();

  LOG_I("================ PetCollar %s ================", PC_FW_VERSION);
  LOG_I("build %s %s", __DATE__, __TIME__);

  pc_sched_init();
  pc_storage_init();
  pc_analyze_init();
  pc_ble_init();

  /* 传感器最后初始化：器件探测可能要几百毫秒 */
  pc_sensor_init();

  (void)pc_sched_add("sensor", task_sensor, PC_TASK_PERIOD_SENSOR);
  (void)pc_sched_add("ble",    task_ble,    PC_TASK_PERIOD_BLE);
  (void)pc_sched_add("ui",     task_ui,     PC_TASK_PERIOD_UI);
  (void)pc_sched_add("stat",   task_stat,   PC_TASK_PERIOD_STAT);

  /* 立刻采一轮，别让用户等 1 秒才看到第一行数据 */
  task_sensor();

  LOG_I("app init done, scheduler running");
}

void PC_App_Process(void)
{
  pc_sched_run();
}
