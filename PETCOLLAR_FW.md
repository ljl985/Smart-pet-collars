# 宠芯项圈固件框架（pc_ 前缀）

> 目标：让一个"不知道从哪下手"的人，**当天就能上电看到数据、连上手机**，
> 后面每接一个器件只改一处开关，不用动业务代码。

- 工程：`D:\STM32Workspace\petcollar_bringup\BLE_p2pServer`（CubeIDE 打开 `STM32CubeIDE` 目录）
- 当前状态：**编译 0 error 0 warning，可烧录**；传感器全部用模拟源跑通全链路
- 固件版本：`PC_FW_VERSION = "0.1.0"`

---

## 一、先跑起来（10 分钟）

0. **工程树长什么样**（改了链接布局后，一个目录一眼能看出放什么）：

```
BLE_p2pServer
├── BLE_p2pServer.ioc          CubeMX 配置文件
├── Core
│   ├── Inc/                   25 个头文件（pc_config.h …）
│   ├── Src/                   29 个源文件（main.c、pc_*.c、syscalls.c…）★主要看这里
│   └── Startup/               启动汇编
├── BLE
│   ├── App/                   app_ble.c、p2p_server_app.c、pc_gatt.c
│   └── Target/                hw_ipcc.c（双核通信）
├── Drivers/                   HAL + BSP —— 库，不用看
├── Middlewares/               BLE 协议栈 —— 库，不用看
└── Utilities/                 功耗/调度小工具 —— 库
```

1. CubeIDE → File → Open Projects from File System → 选 `...\BLE_p2pServer\STM32CubeIDE`
2. **关闭工程再重新打开**（不是只按 F5）——`.project` 里的目录链接是工程加载时读的
3. Project → Build（Debug），应看到 `0 errors, 0 warnings`
4. STLINK-V3MINIE 接 SWD，Debug 烧录
5. 串口助手接 ST-LINK 虚拟串口，**115200 8N1**，应看到：

```
I ================ PetCollar 0.1.0 ================
I build Dec  1 2026 10:44:xx
I task[0] sensor every 1000ms
I task[1] ble every 200ms
I task[2] ui every 100ms
I task[3] stat every 10000ms
I init max30102 : -3        <- -3 = PC_NO_HW，正常，等硬件
...
I snapshot: hr=76 temp=38.52 motion=STILL bat=100%(4100mV) gps=1 sats=9 fence=12m IN
```

6. 手机装 **nRF Connect** → 扫描 `PetCollar` → 连接
   - 看到自定义服务 `0000fed0-...`：通知特征 `fed1`、写入特征 `fed2`
   - 点 `fed1` 的订阅按钮（三个箭头）→ 每秒收到一帧 20 字节数据
   - 对 `fed2` 写 1 字节 `01`（围栏开）/ `05`（模拟跌倒）/ `03`（立即补传）
7. 板载蓝灯（LED_BLUE）1Hz 心跳，红灯告警；**按一下蓝色用户键** = 模拟越界（红灯亮、手机收到事件帧）

> 手机连上但收不到通知 = CCCD 没订阅，不是固件问题。
> 帧头是 `A5`；手机看到的第一个字节是 `A5` 就说明帧对了。

---

## 二、分层结构（从上到下）

```
┌─────────────────────────────────────────────────────────────┐
│ pc_app.c        应用总装：初始化顺序 + 4 个周期任务          │
├─────────────────────────────────────────────────────────────┤
│ 业务层                                                       │
│   pc_sensor.c   传感器中枢：采集→滤波→补齐→分析→上报         │
│   pc_analyze.c  本地智能：行为识别/电子围栏/电量/告警判定     │
│   pc_storage.c  离线缓存：存完整协议帧，重连原样补发          │
│   pc_ble.c      BLE 业务：组帧/发送/断连落缓存/命令分发       │
├─────────────────────────────────────────────────────────────┤
│ 协议层  pc_proto.c   帧格式 A5|VER|TYPE|SEQ|LEN|PAYLOAD|CRC16 │
├─────────────────────────────────────────────────────────────┤
│ 驱动层  pc_drv_*.c   MAX30102 / LSM6DS3 / DS18B20 / W25Q64    │
│                      SSD1315 / ATGM336H / battery            │
├─────────────────────────────────────────────────────────────┤
│ 端口层  pc_hw.c      唯一碰 HAL/BSP 的地方（总线+板载 IO）     │
├─────────────────────────────────────────────────────────────┤
│ 基础层  pc_sched.c（协作调度） pc_time.c（软定时器）          │
│         pc_log.c（串口日志）   pc_sim.c（无硬件模拟源）        │
├─────────────────────────────────────────────────────────────┤
│ BLE 栈  pc_gatt.c    自定义 GATT 服务（唯一碰 ACI 的文件）     │
└─────────────────────────────────────────────────────────────┘
```

**规矩**：越上层越不知道硬件细节。业务层里出现 `HAL_` / `aci_` / 引脚号，就说明分层被破坏了。

---

## 三、上电时序（为什么这么排）

```
main()
 ├─ HAL_Init / MX_APPE_Config / SystemClock / IPCC / GPIO / RTC / RNG
 ├─ MX_APPE_Init()
 │    ├─ System_Init()：把 C2 就绪事件挂上，返回
 │    ├─ APPD_Init()：USART1 初始化  ← 日志从这里开始可用
 │    └─ Led_Init / Button_Init / RxUART_Init
 └─ PC_App_Init()        ← 你写的框架入口
      ├─ pc_hw_init()          日志、LED、总线端口
      ├─ pc_sched_init()       任务表 + DWT 计数器
      ├─ pc_storage_init()     128 槽帧缓存
      ├─ pc_analyze_init()     阈值/围栏参数
      ├─ pc_ble_init()         计数器清零
      ├─ pc_sensor_init()      逐个探测器件（失败只记日志，不阻塞）
      └─ pc_sched_add() ×4 + 立即采一轮

while(1) {
   MX_APPE_Process();   // ST 的 sequencer：BLE 事件都在这跑
   PC_App_Process();    // 我们的调度器
}
```

BLE 服务注册发生在 sequencer 里 C2 就绪后：
`APP_BLE_Init() → P2PS_APP_Init() → USER CODE → pc_gatt_init()`，
所以在 `pc_gatt_init()` 之前**不要**发通知，`pc_ble_send()` 会自动落到缓存。

---

## 四、数据流（一帧数据的一生）

```
定时器 1s 到 → pc_sensor_task()
   ├─ pc_max30102_read()  ──PC_NO_HW──┐
   ├─ pc_lsm6ds3_read()   ──PC_NO_HW──┤
   ├─ pc_ds18b20_read()   ──PC_NO_HW──┼─> pc_sim_fill() 用模拟值补上
   ├─ pc_atgm336h_get()   ──PC_NO_HW──┤
   └─ pc_battery_read_mv()──PC_NO_HW──┘
                  │
                  v
        pc_behavior_update(acc) → motion
        pc_fence_check(lat,lon) → inside/dist
        pc_analyze_evaluate()   → event 位
                  │
                  v
        pc_proto_telemetry() → 13B 载荷
                  │
                  v
        pc_ble_send() ──成功──> aci_gatt_update_char_value → 手机
                  └──失败──> pc_storage_push() → pc_ble_task() 每 200ms 补一帧
```

---

## 五、接硬件的三步法（每种器件都一样）

以 I2C 传感器为例：

1. **CubeMX 里配好**：I2C1 → PB8/PB9，Fast Mode 400kHz，生成代码
2. **打开开关**：`pc_config.h` 里 `#define PC_HAS_I2C 1`
   （此时 `pc_hw.c` 会自动 `extern I2C_HandleTypeDef hi2c1;` 并接管总线读写）
3. **编译 + 看日志**：初始化打印从 `init max30102 : -3` 变成 `init max30102 : 0`，
   说明器件真的应答了；如果还是 -3，查上拉/地址/供电

开关一览：

| 开关 | 改成 1 后接管 | CubeMX 要配什么 |
| --- | --- | --- |
| `PC_HAS_I2C` | MAX30102 / LSM6DS3 / OLED | I2C1：PB8/PB9，400kHz |
| `PC_HAS_SPI` | W25Q64（UWB 以后共用） | SPI1：PA5/6/7 + CS(PA4) 推挽输出 |
| `PC_HAS_GPS_UART` | ATGM336H | LPUART1：PA2/PA3，9600 8N1 + RX 中断 |
| `PC_HAS_BATTERY_ADC` | 电池分压 | ADC1_IN1(PA0)，12bit 单次转换 |
| `PC_HAS_OW` | DS18B20 | PA1 开漏+上拉（4.7k 到 3V3） |
| `PC_HAS_BUZZER` | 蜂鸣器 | PB1 推挽输出 |
| `PC_SIM_ENABLE` | 无硬件时用模拟值 | 不用配 |

> 引脚定义集中在 `pc_config.h` 顶部注释表 + `pc_hw.c`，换 PCB 只改这两处。

---

## 六、协议速查（手机端照这个解）

```
帧头  A5 | VER=01 | TYPE | SEQ | LEN | PAYLOAD... | CRC16(低,高)
CRC16 = CCITT(0x1021, init 0xFFFF)，覆盖 VER..PAYLOAD
```

| TYPE | 含义 | 载荷 |
| --- | --- | --- |
| 0x01 | 遥测 | hr(u8) temp(i16) motion(u8) act(u8) bat%(u8) batmv(u16) evt(u16) flags(u8) dist(u16) = 13B |
| 0x02 | 事件 | evt(u16) |
| 0x10 | 命令（手机→项圈） | 1 字节命令码 |
| 0x11 | 回执 | cmd(u8) result(u8) |

事件位（`evt`）：bit0 心率高、bit1 心率低、bit2 体温高、bit3 跌倒、bit4 越界、bit5 低电量。

命令码：`01` 围栏开 `02` 围栏关 `03` 立即补传 `04` 清缓存 `05` 模拟跌倒。

手机端校验示例（Web Bluetooth）：

```js
const dv = new DataView(e.target.value.buffer);
if (dv.getUint8(0) !== 0xA5) return;              // 帧头
const len = dv.getUint8(4);
if (dv.byteLength !== len + 7) return;            // 长度自洽
const crc = crc16(new Uint8Array(e.target.value.buffer).slice(1, 5 + len));
if (crc !== dv.getUint16(5 + len, true)) return;  // CRC 对得上才用
const hr = dv.getUint8(5);                        // 0 = 本轮无效
const temp = dv.getInt16(6, true) / 100;
```

---

## 七、从现在开始，按这个顺序干（对应四周计划）

**第 1 天（今天）**
- [ ] 编译、烧录、串口看到 `snapshot:` 行
- [ ] nRF Connect 连上，订阅 `fed1`，看到数据在动
- [ ] 按板载按键，确认红灯 + 事件帧

**第 2–3 天：打通 BLE 链路（M1）**
- [ ] 改广播名/连接参数（`app_ble.c` 里 `CFG_FAST_CONN_ADV_INTERVAL_*`）
- [ ] 断线自动重连：断开手机 → 再连，确认能重连且缓存回补
- [ ] 记录一次完整抓包（nRF Connect 日志截图）作为答辩素材

**第 4–7 天：I2C 三个器件**
- [ ] I2C 通了先跑 `pc_i2c_probe(0x57/0x6A/0x3C)`
- [ ] MAX30102：先用**手指**验证心率，再上宠物（毛发遮挡会失真，要留遮光窗）
- [ ] LSM6DS3：静置/摇动看 `motion` 是否切换
- [ ] OLED：能亮 + 显示心率大字（字库只做了数字，字母要自己补）

**第 8–12 天：GPS + Flash**
- [ ] GPS 必须到窗边/户外，室内永远没星
- [ ] W25Q64 先读 JEDEC ID = 0xEF4017，再写一个字节读回比对
- [ ] Flash 通了以后把 `pc_storage_push` 内部换成写 Flash（接口不变）

**第 13 天以后**：UWB（`pc_drv_uwb.c` 还没建，按驱动模板新建即可）、行为算法调参、功耗测量。

---

## 八、已知未完成（如实说，别答辩时被问穿）

| 项 | 现状 | 补法 |
| --- | --- | --- |
| OLED 字库 | 只有数字 + `.` `:` `%` | 在 `s_font3x5` 旁边加 5x7 字库，`draw_glyph` 扩分支 |
| Flash 持久化 | 缓存只在 RAM（128 帧 ≈ 2 分钟） | 把 `pc_storage_push/pop` 换成 W25Q64 环形区 |
| UWB 定位 | 未实现 | 新建 `pc_drv_uwb.c`，沿用驱动模板 |
| 心率算法 | 简化峰值检测，静息态可用 | 加 0.5~5Hz 带通 + 峰值校验，或换 AFE |
| 行为识别 | 4 类阈值法 | 采数据 → 特征 → 决策树，准确率要实测才知道 |
| GATT 服务 | **编译通过，未上板实测** | 第一节第 6 步就是验证方法；失败先看串口 `gatt add service failed: 0xXX` |
| 低功耗 | 未做 | 进 STOP1，BLE 用 LPM 唤醒 |

---

## 九、排错表

| 现象 | 先看什么 |
| --- | --- |
| 串口无输出 | USART1 是否被 CubeMX 关掉了；波特率是否 115200；`CFG_DEBUG_TRACE_UART` 是否为 `hw_uart1` |
| 手机搜不到 `PetCollar` | 无线栈没烧（`stm32wb5x_BLE_Stack_full_fw.bin`）或 32MHz 晶振没起振 |
| 能连但看不到 fed0 服务 | 串口看 `gatt add service failed`；`BLE_CFG_SVC_MAX_NBR_CB` 必须 ≥2 |
| 订阅了收不到通知 | CCCD 是否写 1；`PC_App_Init` 是否在 `MX_APPE_Init` 之后被调用 |
| 数据不动 | `PC_SIM_ENABLE` 是否被关掉了（关了就只信真实硬件） |
| 烧完没反应 | 别做全片擦除，会把无线栈擦掉；按环境笔记第四节重烧 |
| 编译报 `PC_App_Init` 未定义 | 工程没刷新：Project Explorer 按 F5 |

---

## 十、文件清单

`Core/Inc/`：`pc_config.h` `pc_types.h` `pc_log.h` `pc_time.h` `pc_sched.h` `pc_hw.h` `pc_drivers.h` `pc_sensor.h` `pc_analyze.h` `pc_storage.h` `pc_proto.h` `pc_ble.h` `pc_app.h`

`Core/Src/`：`pc_app.c` `pc_log.c` `pc_time.c` `pc_sched.c` `pc_hw.c` `pc_sensor.c` `pc_sim.c` `pc_analyze.c` `pc_storage.c` `pc_proto.c` `pc_ble.c` `pc_drv_max30102.c` `pc_drv_lsm6ds3.c` `pc_drv_ds18b20.c` `pc_drv_w25q64.c` `pc_drv_ssd1315.c` `pc_drv_atgm336h.c` `pc_drv_battery.c`

`STM32_WPAN/App/`：`pc_gatt.c` `pc_gatt.h`

改动过的 ST 文件（都只在 `USER CODE` 段内，CubeMX 重新生成不会丢）：

| 文件 | 加了什么 |
| --- | --- |
| `Core/Src/main.c` | `#include "pc_app.h"`、`PC_App_Init()`、`PC_App_Process()` |
| `STM32_WPAN/App/app_ble.c` | include、`pc_gatt_init()`、`pc_ble_on_disconnect()` |
| `STM32_WPAN/App/ble_conf.h` | `BLE_CFG_SVC_MAX_NBR_CB` 1 → 2 |
| `STM32CubeIDE/.project` | 4 个目录链接：`Core/Src` `Core/Inc` `BLE/App` `BLE/Target` |

原始文件备份在 `D:\STM32Workspace\_backup_before_framework\`。
