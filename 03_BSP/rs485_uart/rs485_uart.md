# `rs485_uart`非阻塞DMA+状态机收发
## 一 ：简要概述
本层主要为传输层，将通过DMA搬运发送以及接收需要的数据帧

>注意:本次使用的是硬件DE，会在发送之前自动置高电平，发送之后释放总线置低电平等待接收.所以不需要考虑软件上该IO口的电平何时变化


## 二 ：收发的五种状态
```c
typedef enum
{
    RS485_STATE_IDLE = 0,  /* 总线空闲，可发起新一轮收发 */
    RS485_STATE_TX_BUSY,   /* 正在通过 DMA 发送数据 */
    RS485_STATE_WAIT_RX,   /* 发送已结束，正在等待回包 */
    RS485_STATE_RX_DONE,   /* 已收到数据，等待主循环取走 */
    RS485_STATE_ERROR      /* 发生过串口/DMA 错误，下轮发送前自动复位 */
} Rs485_State_t;
```
### 整体过程

初始为空闲状态`RS485_STATE_IDLE`，将需要发送的数据(位于tx_data中)拷进tx_buf(该缓冲区数组位于RAM_D1中，因为DMA不能读取DTCMRAM)，先挂起接收再将状态设置为`RS485_STATE_TX_BUSY`开启DMA搬运发送出去，发送完成之后在中断中将状态改为`RS485_STATE_WAIT_RX`接收完成之后在中断里更新成`RS485_STATE_RX_DONE`状态，等待主程序调用`Rs485_Take_Rx_Data() `读取，最后状态复位`RS485_STATE_IDLE`

```mermaid
flowchart LR
    subgraph Main["正常收发主流程"]
        direction TB
        S0(["Rs485_Init 初始化"])
        IDLE["1. RS485_STATE_IDLE (空闲)"]
        TX["2. RS485_STATE_TX_BUSY (DMA发送中)"]
        WAIT["3. RS485_STATE_WAIT_RX (等待回包)"]
        DONE["4. RS485_STATE_RX_DONE (接收完成)"]

        S0 --> IDLE
        IDLE -->|"主循环: Send_And_Prepare_Rx"| TX
        TX -->|"中断: On_Tx_Cplt / DE拉低"| WAIT
        WAIT -->|"中断: On_Rx_Event / TC或IDLE"| DONE
        DONE -->|"主循环: Take_Rx_Data 取走数据"| IDLE
    end

    subgraph Fault["错误与超时处理（独立分支）"]
        direction TB
        ERR["5. RS485_STATE_ERROR (错误态)"]
        RST["下轮发送前: HAL_UART_Abort 安全复位"]
        TO["WAIT_RX 超时: Rs485_Abort_Rx 中止RX"]

        ERR --> RST
        RST ~~~ TO
    end

    Main -.->|"DMA启动失败 / On_Error中断 / 回包超时"| Fault
    Fault -->|"复位回到 IDLE"| Main
```

## 三 ：数据结构及配置宏
| 成员名 | 类型 | 写入位置 | 作用与说明 |
| :--- | :--- | :--- | :--- |
| `huart` | `UART_HandleTypeDef *` | 初始化 | 绑定的 HAL 串口句柄（如 `&huart2`），同时作为中断路由匹配依据 |
| `tx_buf` | `uint8_t *` | 初始化 / 主循环 | 发送 DMA 缓冲区指针，指向 `RAM_D1`（`.dma_buffer`）静态池 |
| `rx_buf` | `uint8_t *` | 初始化 / DMA 硬件 | 接收 DMA 缓冲区指针，指向 `RAM_D1`（`.dma_buffer`）静态池 |
| `buf_size` | `uint16_t` | 初始化 | 单个收发缓冲区容量（固定为 `RS485_DMA_BUF_SIZE`，当前 64 字节） |
| `state` | `volatile Rs485_State_t` | 主循环 + 中断 | 当前总线状态机状态（空闲 / 发送中 / 等回包 / 接收完成 / 错误） |
| `rx_len` | `volatile uint16_t` | 中断写入 / 主循环清零 | 本轮实际接收到的有效字节数 |
| `err_cnt` | `volatile uint32_t` | 中断 + 主循环 | 串口/DMA 错误累计次数，用于调试观测总线通信质量 |

---

## 四 ：外部调用接口
```c
//初始化 RS485 总线句柄及状态并绑定 .dma_buffer 收发缓冲区
 void Rs485_Init(Rs485_Bus_t *bus, UART_HandleTypeDef *huart)
 //挂载空闲接收 DMA 并启动非阻塞发送 DMA（主循环上下文调用）
 bool Rs485_Send_And_Prepare_Rx(Rs485_Bus_t *bus, const uint8_t *tx_data, uint16_t tx_len,uint16_t rx_max_len);
//从接收缓冲区rx_buf内取出数据，将状态更新为RS485_STATE_IDLE空闲
bool Rs485_Take_Rx_Data(Rs485_Bus_t *bus,uint8_t *out_buf, uint16_t buf_size,uint16_t *out_len); 
//获取总线上传输的状态，由bus层轮询时调用判断
Rs485_State_t Rs485_Get_State(const Rs485_Bus_t *bus)
//在总线传输层看是否 超时或异常接收中止时，由bus层轮询检测调用
bool Rs485_Abort_Rx(Rs485_Bus_t *bus)
```

## 五： 移植与CubeMX硬件前置依赖
1. 配置：RS485中DE配置为硬件DE模式`UART_DE_POLARITY_HIGH`
2. 内存与链接依赖：`.dma_buffer `段必须落在 [RAM_D1](../../STM32H723xG_flash.ld#L59)（DMA1 无法访问 DTCMRAM），且为 NOLOAD，具体配置见[STM32H723xG_flash.ld](../../STM32H723xG_flash.ld#L234-L239)













