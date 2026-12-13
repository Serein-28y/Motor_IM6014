# 宇树IM6014电机驱动库
## 一 ：电机概述
1. IM6014 是宇树推出的一款高性能一体化关节电机模组，内部集成了无刷电机、行星减速器(减速比3：38)、双编码器与 FOC 驱动板。

    双编码器：电机在转子端和输出端各配置了一套单圈绝对位置编码器，正常运行时由转子端编码器进行实时反馈与多圈计数，输出端编码器仅在上电瞬间作为绝对位置标定参考，以解决转子端掉电后整圈计数清零的问题。

2. 该电机一般使用RS485单总线半双工通信，实现一主多从进而可以同时控制多个电机。(本驱动库使用的方案)

    但也可以使用CAN驱动电机，需要使用CAN转485模块，以及根据[宇树CAN转485协议文档](https://oss-global-cdn.unitree.com/static/5795e9ce313b4dcfb4f0e9ad7f2c9e35.pdf)驱动。

3. 该电机默认ID为0，波特率6Mbps，可使用[宇树官方上位机](https://github.com/unitreerobotics/Unitree-Motor-Assistant)进行修改

> 更多信息可参考[宇树官方文档](https://support.unitree.com/home/zh/Motor_IM6014%20Development%20Guide/about_IM6014)


---
---



## 二 ：适用范围/硬件资源需求
1. 本库适用于STM32 HAL库，采用裸机开发及非阻塞状态机
2. 主控以STM32H723VGT6为例，需要支持高速串口(>=6Mbps)，DMA 及浮点运算（推荐带 DWT 周期计数器）。
3. 需要高速RS485收发模块，并引出DE/RE方向控制脚(本驱动板要求DE 与 RE 短接由 MCU 硬件 DE 引脚统一控制)
4. 以本芯片为例，STM32H7 需在 DMA 可访问内存区划分缓冲区（避开 DTCMRAM）


---
---



## 三 ：线路连接及外设相关配置
1. 线路连接：以达妙MC02板为例，将经由RS485收发器转为的A B信号接口与电机A B接口一一相连即可，电源(24-75DC)，需将主控电源与电机电源供地
2. 相关引脚说明及外设配置(以STM32H723VGT6为例)

`引脚说明：`

   | MCU 引脚 | 复用功能 | 速率 / 模式 | 连接目标（RS485 收发器） | 功能说明 |
   | :---: | :---: | :---: | :---: | :--- |
   | `PD4` | `USART2_DE` (AF7) | 推挽复用 / Very High | `DE` 与 `/RE`（短接） | 硬件 RS485 方向控制（高电平发送，低电平接收） |
   | `PD5` | `USART2_TX` (AF7) | 推挽复用 / Very High | `DI` / `TXD` | 串口发送数据线 |
   | `PD6` | `USART2_RX` (AF7) | 推挽复用 / Very High | `RO` / `RXD` | 串口接收数据线 |

`时钟及外设配置`
| 配置项 | 时钟源 / 频率 | 关键参数配置 | NVIC 优先级 | 说明 |
| :---: | :--- | :--- | :---: | :--- |
| **系统时钟** | HSE `24 MHz` → PLL1 → `SYSCLK = 480 MHz` | `HCLK (AHB) = 240 MHz`，`PCLK1 (APB1) = 120 MHz`，`APB1 Timer = 240 MHz` | — | CPU / DWT 运行于 `480 MHz` |
| **`USART2`** | `PCLK1`（APB1 外设，`120 MHz`） | Asynchronous + **Hardware Flow Control (RS485)**（DE Polarity `High`），`6000000 bps`，`8N1` | `0, 0` | 6 Mbps 高速 RS485 半双工通信（120 MHz 整数分频，0 误差） |
| **`DMA1_Stream0`** | `AHB1`（`240 MHz`） | `USART2_RX`，外设到内存，`Normal`，Byte 对齐，内存自增，Priority `High` | `0, 0` | 配合串口空闲中断非阻塞接收电机反馈帧 |
| **`DMA1_Stream1`** | `AHB1`（`240 MHz`） | `USART2_TX`，内存到外设，`Normal`，Byte 对齐，内存自增，Priority `High` | `0, 0` | 非阻塞发送电机控制帧 |
| **`TIM6`** | `APB1 Timer`（`240 MHz`） | `PSC = 239`（`240-1`），`ARR = 999`（`1000-1`），向上计数，开启更新中断 | `1, 0` | 产生 `1 ms`（`1 kHz`）调度节拍，优先级低于串口/DMA 防丢帧 |


---
---



## 四 ：整体架构介绍及实现逻辑
> 本驱动库分为APP，Module，BSP三层结构。APP负责实现具体的功能以及整体的任务调度；Module层负责提供电机的驱动或反馈的接口；BSP负责底层，DMA传输，串口中断的封装等

```mermaid
flowchart TB
    APP["01_APP 应用及任务调度层：task_sched（1ms 节拍调度与控制业务）"]
    MOD["02_Module 电机模块层：im6014_bus · im6014_drv · im6014_protocol"]
    BSP["03_BSP 板级支持层：rs485_uart · uart_it · time_base"]
    HW["STM32 硬件层：TIM6 (1ms) · USART2 + DMA1 · DWT"]

    APP <-->|"控制指令 / 状态反馈 / 轮询调度"| MOD
    MOD <-->|"RS485 非阻塞收发 / 微秒时基"| BSP
    BSP <-->|"HAL 外设驱动 / 串口与 DMA 中断"| HW
```

| 层级 | 目录 / 模块 | 职责简述 | 详细文档 |
| :---: | --- | --- | :---: |
| APP | `01_APP/task_sched` | 1ms 定时调度与电机控制示例 | [task_sched.c](01_APP/task_sched.c) |
| Module | `02_Module/motor_im6014` | 协议帧编解码、单电机驱动与 485 总线轮询 | [im6014.md](02_Module/motor_im6014/im6014.md) |
| BSP | `03_BSP/rs485_uart` | RS485 半双工 DMA 收发状态机与缓冲区管理 | [rs485_uart.md](03_BSP/rs485_uart/rs485_uart.md) |
| BSP | `03_BSP/uart_it` | STM32 HAL 串口发送/接收/错误中断回调统一转发 | [uart_it.md](03_BSP/uart_it/uart_it.md) |
| BSP | `03_BSP/time_base` | 基于 DWT 与 SysTick 的微秒/毫秒时间基准 | [time_base.md](03_BSP/time_base/time_base.md) |






## 五 ：外部调用接口及最小使用程序
### 1.对[Module](..)上层的接口

Bus
```c
void IM6014_Bus_Init(IM6014_Bus_t *bus,Rs485_Bus_t *rs485);
void IM6014_Bus_Add_Motor(IM6014_Bus_t *bus,IM6014_Drv_t *drv);//对电机进行分类配置(将某个电机归到某条485总线上)
void IM6014_Bus_Start_Cycle(IM6014_Bus_t *bus);
void IM6014_Bus_Process(IM6014_Bus_t *bus);
void IM6014_Watchdog_Tick(IM6014_Bus_t *bus,uint32_t now_ms);
```

Drv
```c
bool IM6014_Drv_Init(IM6014_Drv_t *drv, const IM6014_Config_t *cfg);
void IM6014_Drv_Enable(IM6014_Drv_t *drv);
void IM6014_Drv_Disable(IM6014_Drv_t *drv);
void IM6014_Drv_Stop(IM6014_Drv_t *drv);
void IM6014_Drv_Set_Mit(IM6014_Drv_t *drv, float pos, float spd, float tor, float kp, float kd);
void IM6014_Drv_Set_Torque(IM6014_Drv_t *drv, float tor);
void IM6014_Drv_Set_Pos(IM6014_Drv_t *drv, float pos, float kp, float kd);
void IM6014_Drv_Set_Speed(IM6014_Drv_t *drv, float spd, float kd);
void IM6014_Drv_Set_Zero_Offset(IM6014_Drv_t *drv, float offset);
//
//反馈
uint8_t IM6014_Drv_Get_Id(const IM6014_Drv_t *drv);
float   IM6014_Drv_Get_Pos(const IM6014_Drv_t *drv);
float   IM6014_Drv_Get_Spd(const IM6014_Drv_t *drv);
float   IM6014_Drv_Get_Tor(const IM6014_Drv_t *drv);
void    IM6014_Drv_Get_Fbk(const IM6014_Drv_t *drv, IM6014_DrvFbk_t *out_fbk);
bool IM6014_Drv_Is_Online(const IM6014_Drv_t *drv);
bool IM6014_Drv_Is_Fault(const IM6014_Drv_t *drv);

```

Protocol

```c
//无
```

### 2.[最小调用程序](../../01_APP/task_sched.c#L48-L64)

```c
if(s_flag_1ms)
    {
        s_flag_1ms = false;
        IM6014_Watchdog_Tick(&bus, Time_Get_Ms());
        if(IM6014_Drv_Is_Online(&motor_0))
        {
            IM6014_Drv_Enable(&motor_0);
            IM6014_Drv_Set_Speed(&motor_0, 2.0f, 0.5f);
        }
        //IM6014_Drv_Get_Fbk(&motor_0, &fbk_0);
        if(IM6014_Drv_Is_Online(&motor_1))
        {
            IM6014_Drv_Enable(&motor_1);
            IM6014_Drv_Set_Speed(&motor_1, 3.0f, 0.5f);
        }
        //IM6014_Drv_Get_Fbk(&motor_1, &fbk_1);

        IM6014_Bus_Start_Cycle(&bus);
    }
    IM6014_Bus_Process(&bus);
```


## 六 ：特殊说明


