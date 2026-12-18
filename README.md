# 宇树IM6014电机驱动库
> 本驱动库分为APP，Modules两层，其中APP层负责应用以及任务的调度，Modules层负责提供电机驱动控制以及反馈接口


<details>
<summary><code>展开查看目录结构</code></summary>

<pre><code>Motor_IM6014/
├── 01_APP/                         应用与任务调度层
│   ├── <a href="./01_APP/task_sched.c">task_sched.c</a>                1ms 周期调度、电机实例管理、串口空闲中断回调分发
│   └── <a href="./01_APP/task_sched.h">task_sched.h</a>                任务调度层对外接口声明
├── 02_Modules/                     外设/器件驱动模块层
│   └── motor_im6014/               宇树 IM6014 电机驱动模块
│       ├── <a href="./02_Modules/motor_im6014/im6014.c">im6014.c</a>                RS485 非阻塞收发状态机、协议编解码、CRC32 校验与离线保护
│       ├── <a href="./02_Modules/motor_im6014/im6014.h">im6014.h</a>                配置宏、协议帧结构与对外控制/反馈接口
│       └── <a href="./02_Modules/motor_im6014/im6014.md">im6014.md</a>               电机驱动模块详细使用说明
├── Core/                           CubeMX 生成的底层外设初始化与入口
│   └── Src/
│       ├── main.c                  外设初始化、TIM6 1ms 周期回调及任务调度入口
│       └── usart/dma/tim/crc.c     RS485 串口、DMA、定时器及 CRC 外设初始化
├── STM32H723xG_flash.ld            链接脚本（在 RAM_D1 划分 32B 对齐的 .dma_buffer 段）
├── Motor_IM6014.ioc                STM32CubeMX 工程配置文件
└── CMakeLists.txt                  CMake 顶层构建配置（引入 APP 与 Modules 源码）
</code></pre>

</details>


## 一 ：电机概述
1. **IM6014** 是宇树推出的一款高性能一体化关节电机模组，内部集成了无刷电机、行星减速器(减速比3：38)、双编码器与 FOC 驱动板。

    **双编码器**：电机在转子端和输出端各配置了一套单圈绝对位置编码器，正常运行时由转子端编码器进行实时反馈与多圈计数，输出端编码器仅在上电瞬间作为绝对位置标定参考，以解决转子端掉电后整圈计数清零的问题。

2. 该电机一般使用**RS485**单总线半双工通信，实现一主多从进而可以同时控制多个电机。(本驱动库使用的方案)

    但也可以使用CAN驱动电机，需要使用CAN转485模块，以及根据[宇树CAN转485协议文档](https://oss-global-cdn.unitree.com/static/5795e9ce313b4dcfb4f0e9ad7f2c9e35.pdf)驱动。

3. 该电机默认**ID为0**，**波特率6Mbps**，可使用[宇树官方上位机](https://github.com/unitreerobotics/Unitree-Motor-Assistant)进行修改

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
1. **线路连接**：以达妙MC02板为例，将经由RS485收发器转为的A B信号接口与电机A B接口一一相连即可，电源(24-75DC)，需将主控电源与电机电源供地
2. 相关引脚说明及外设配置(以STM32H723VGT6为例)

**引脚说明：**

   | MCU 引脚 | 复用功能 | 速率 / 模式 | 连接目标（RS485 收发器） | 功能说明 |
   | :---: | :---: | :---: | :---: | :--- |
   | `PD4` | `USART2_DE` (AF7) | 推挽复用 / Very High | `DE` 与 `/RE`（短接） | 硬件 RS485 方向控制（高电平发送，低电平接收） |
   | `PD5` | `USART2_TX` (AF7) | 推挽复用 / Very High | `DI` / `TXD` | 串口发送数据线 |
   | `PD6` | `USART2_RX` (AF7) | 推挽复用 / Very High | `RO` / `RXD` | 串口接收数据线 |

**时钟及外设配置**
| 配置项 | 时钟源 / 频率 | 关键参数配置 | NVIC 优先级 | 说明 _|
| :---: | :--- | :--- | :---: | :--- |
| **`系统时钟`** | HSE `24 MHz` → PLL1 → `SYSCLK = 480 MHz` | `HCLK (AHB) = 240 MHz`，`PCLK1 (APB1) = 120 MHz`，`APB1 Timer = 240 MHz` | — | CPU / DWT 运行于 `480 MHz` |
| **`USART2`** | `PCLK1`（APB1 外设，`120 MHz`） | Asynchronous + **Hardware Flow Control (RS485)**（DE Polarity `High`），`6000000 bps`，`8N1` | `0, 0` | 6 Mbps 高速 RS485 半双工通信（120 MHz 整数分频，0 误差） |
| **`DMA1_Stream0`** | `AHB1`（`240 MHz`） | `USART2_RX`，外设到内存，`Normal`，Byte 对齐，内存自增，Priority `High` | `0, 0` | 配合串口空闲中断非阻塞接收电机反馈帧 |
| **`DMA1_Stream1`** | `AHB1`（`240 MHz`） | `USART2_TX`，内存到外设，`Normal`，Byte 对齐，内存自增，Priority `High` | `0, 0` | 非阻塞发送电机控制帧 |
| **`TIM6`** | `APB1 Timer`（`240 MHz`） | `PSC = 239`（`240-1`），`ARR = 999`（`1000-1`），向上计数，开启更新中断 | `1, 0` | 产生 `1 ms`（`1 kHz`）调度节拍，优先级低于串口/DMA 防丢帧 |
| **`CRC`** |`无` | `Input Data Format ：Words`|`无`|用于数据帧校验| 


 
---
---



## 四 ：Modules/motor_im6014模块
> 本模块主要提供电机驱动以及反馈的接口，供主程序调用
详细使用说明见[IM6014使用文档](02_Modules/motor_im6014/im6014.md)

 




## 五：特殊说明


