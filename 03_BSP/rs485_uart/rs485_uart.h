#ifndef RS485_UART_H
#define RS485_UART_H

#include "stm32h7xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

#define RS485_DMA_BUF_SIZE 64U
#define RS485_MAX_BUS_NUM  2U

/* 半双工 RS485 总线状态 */
typedef enum
{
    RS485_STATE_IDLE = 0,  /* 总线空闲，可发起新一轮收发 */
    RS485_STATE_TX_BUSY,   /* 正在通过 DMA 发送数据 */
    RS485_STATE_WAIT_RX,   /* 发送已结束，正在等待回包 */
    RS485_STATE_RX_DONE,   /* 已收到数据，等待主循环取走 */
    RS485_STATE_ERROR      /* 发生过串口/DMA 错误，下轮发送前自动复位 */
} Rs485_State_t;

/* RS485 总线句柄（绑定一条串口线路） */
typedef struct
{
    UART_HandleTypeDef    *huart;
    uint8_t               *tx_buf;   /* 指向 .dma_buffer (RAM_D1) */
    uint8_t               *rx_buf;   /* 指向 .dma_buffer (RAM_D1) */
    uint16_t               buf_size;
    volatile Rs485_State_t state;
    volatile uint16_t      rx_len;
    volatile uint32_t      err_cnt;  /* 串口/DMA 错误次数 */
} Rs485_Bus_t;

/**
 * @brief 初始化 RS485 总线句柄并绑定 .dma_buffer 收发缓冲区，同时登记到中断路由表。
 *
 * @note  bus 指针将被内部静态表保存，调用方需保证 bus 具有全局或静态生命周期。
 *
 * @param bus   RS485 总线句柄指针。
 * @param huart 关联的 HAL UART 句柄指针。
 * @return true  初始化成功。
 * @return false 参数无效或超出最大总线数量限制。
 */
bool Rs485_Init(Rs485_Bus_t *bus, UART_HandleTypeDef *huart);

/**
 * @brief 查询 RS485 总线当前状态。
 */
Rs485_State_t Rs485_Get_State(const Rs485_Bus_t *bus);

/**
 * @brief 挂载空闲接收 DMA 并启动非阻塞发送 DMA（主循环上下文调用）。
 *
 * @param bus        RS485 总线句柄指针。
 * @param tx_data    待发送数据缓冲区。
 * @param tx_len     待发送字节数（1 ~ RS485_DMA_BUF_SIZE）。
 * @param rx_max_len 本轮期望接收的最大字节数（1 ~ RS485_DMA_BUF_SIZE）。
 * @return true  成功启动收发事务。
 * @return false 总线忙、参数非法或 HAL 启动失败。
 */
bool Rs485_Send_And_Prepare_Rx(Rs485_Bus_t *bus,
                               const uint8_t *tx_data,
                               uint16_t tx_len,
                               uint16_t rx_max_len);

/**
 * @brief 从接收缓冲区取出本轮收到的数据并复位总线回 IDLE。
 *
 * @param bus      RS485 总线句柄指针。
 * @param out_buf  输出缓冲区。
 * @param buf_size 输出缓冲区容量。
 * @param out_len  实际取出的字节数。
 * @return true  成功取出数据。
 * @return false 尚未收到完整数据、参数非法或输出缓冲区不足。
 */
bool Rs485_Take_Rx_Data(Rs485_Bus_t *bus,
                        uint8_t *out_buf,
                        uint16_t buf_size,
                        uint16_t *out_len);

/**
 * @brief 超时或异常时强行中止当前等待的 DMA 接收并恢复 IDLE。
 */
void Rs485_Abort_Rx(Rs485_Bus_t *bus);

/**
 * @brief 发送完成回调转发入口（由 HAL_UART_TxCpltCallback 调用，内部按 huart 匹配总线）。
 */
void Rs485_On_Tx_Cplt(UART_HandleTypeDef *huart);

/**
 * @brief 接收完成/空闲回调转发入口（由 HAL_UARTEx_RxEventCallback 调用，内部按 huart 匹配总线）。
 */
void Rs485_On_Rx_Event(UART_HandleTypeDef *huart, uint16_t size);

/**
 * @brief 串口/DMA 错误回调转发入口（由 HAL_UART_ErrorCallback 调用，内部按 huart 匹配总线）。
 */
void Rs485_On_Error(UART_HandleTypeDef *huart);

#endif /* RS485_UART_H */
