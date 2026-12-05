#include "rs485_uart.h"
#include <string.h>

/* DMA1 无法访问 DTCMRAM，缓冲区固定放在 RAM_D1 (.dma_buffer) */
__attribute__((section(".dma_buffer")))
static uint8_t s_tx_dma_pool[RS485_MAX_BUS_NUM][RS485_DMA_BUF_SIZE];

__attribute__((section(".dma_buffer")))
static uint8_t s_rx_dma_pool[RS485_MAX_BUS_NUM][RS485_DMA_BUF_SIZE];

static Rs485_Bus_t *s_bus_table[RS485_MAX_BUS_NUM] = {NULL};
static uint8_t s_bus_used_cnt = 0U;

/* 根据 HAL UART 句柄从登记表中查找对应的 RS485 总线实例 */
static Rs485_Bus_t *Rs485_Find_Bus(const UART_HandleTypeDef *huart)
{
    if (huart == NULL)
    {
        return NULL;
    }

    for (uint8_t i = 0U; i < s_bus_used_cnt; ++i)
    {
        if (s_bus_table[i] != NULL && s_bus_table[i]->huart == huart)
        {
            return s_bus_table[i];
        }
    }
    return NULL;
}

/* 启动 DMA 空闲接收并关闭半传输中断，防止半帧误触发回调 */
static bool Rs485_Start_Rx_Dma(Rs485_Bus_t *bus, uint16_t rx_max_len)
{
    if (HAL_UARTEx_ReceiveToIdle_DMA(bus->huart, bus->rx_buf, rx_max_len) != HAL_OK)
    {
        return false;
    }

    if (bus->huart->hdmarx != NULL)
    {
        __HAL_DMA_DISABLE_IT(bus->huart->hdmarx, DMA_IT_HT);
    }

    return true;
}
/*给总线分配好一块再RAMD1的DMA缓冲区，初始化状态*/
bool Rs485_Init(Rs485_Bus_t *bus, UART_HandleTypeDef *huart)
{
    if (bus == NULL || huart == NULL)
    {
        return false;
    }

    uint8_t idx = RS485_MAX_BUS_NUM;
    for (uint8_t i = 0U; i < s_bus_used_cnt; ++i)
    {
        if (s_bus_table[i] != NULL && s_bus_table[i]->huart == huart)
        {
            idx = i;
            break;
        }
    }

    if (idx == RS485_MAX_BUS_NUM)
    {
        if (s_bus_used_cnt >= RS485_MAX_BUS_NUM)
        {
            return false;
        }
        idx = s_bus_used_cnt++;
    }

    memset(bus, 0, sizeof(*bus));
    bus->huart       = huart;
    bus->tx_buf      = s_tx_dma_pool[idx];
    bus->rx_buf      = s_rx_dma_pool[idx];
    bus->buf_size    = RS485_DMA_BUF_SIZE;
    bus->state       = RS485_STATE_IDLE;
    s_bus_table[idx] = bus;

    /* .dma_buffer 为 NOLOAD 段，启动代码不会自动清零 */
    memset(bus->tx_buf, 0, bus->buf_size);
    memset(bus->rx_buf, 0, bus->buf_size);

    return true;
}
/*获取总线状态*/
Rs485_State_t Rs485_Get_State(const Rs485_Bus_t *bus)
{
    if (bus == NULL)
    {
        return RS485_STATE_ERROR;
    }
    return bus->state;
}

bool Rs485_Send_And_Prepare_Rx(Rs485_Bus_t *bus,const uint8_t *tx_data, uint16_t tx_len, uint16_t rx_max_len)
{
    if (bus == NULL || bus->huart == NULL || tx_data == NULL)
    {
        return false;
    }
    if (tx_len == 0U || tx_len > bus->buf_size || rx_max_len == 0U || rx_max_len > bus->buf_size)
    {
        return false;
    }
    if (bus->state == RS485_STATE_TX_BUSY)
    {
        return false;
    }

    /* 若上轮曾报错，在主循环安全复位硬件后恢复正常发送（避免在 ISR 中轮询超时） */
    if (bus->state == RS485_STATE_ERROR)
    {
        (void)HAL_UART_Abort(bus->huart);/*中止传输*/
        bus->state = RS485_STATE_IDLE;
    }
    /*检测串口发送硬件是否处于空闲状态*/
    if (bus->huart->gState != HAL_UART_STATE_READY)
    {
        return false;
    }

    /* 若上轮因超时导致 RX 仍挂着，先中止再开新一轮接收 */
    if (bus->huart->RxState != HAL_UART_STATE_READY)
    {
        (void)HAL_UART_AbortReceive(bus->huart);
    }
    /*把数据拷贝进DMA缓冲区*/
    memcpy(bus->tx_buf, tx_data, tx_len);
    bus->rx_len = 0U;

    /*先挂DMA接收再发送，防止发送过快接收还没来得及挂起*/
    if (!Rs485_Start_Rx_Dma(bus, rx_max_len))
    {
        bus->state = RS485_STATE_ERROR;
        return false;
    }

    bus->state = RS485_STATE_TX_BUSY;
    /*DMA开始搬运数据*/
    if (HAL_UART_Transmit_DMA(bus->huart, bus->tx_buf, tx_len) != HAL_OK)
    {
        if (HAL_UART_AbortReceive(bus->huart) != HAL_OK)
        {
            bus->err_cnt++;
        }
        bus->state = RS485_STATE_ERROR;
        return false;
    }

    return true;
}
/*检测是否接收到反馈数据*/
bool Rs485_Take_Rx_Data(Rs485_Bus_t *bus, uint8_t *out_buf, uint16_t buf_size, uint16_t *out_len)
{
    if (bus == NULL || out_buf == NULL || out_len == NULL)
    {
        return false;
    }
    if (bus->state != RS485_STATE_RX_DONE)
    {
        return false;
    }

    uint16_t copy_len = bus->rx_len;
    if (copy_len == 0U || copy_len > buf_size)
    {
        bus->rx_len = 0U;
        bus->state  = RS485_STATE_IDLE;
        return false;
    }
    /*将接收到的数据拷贝到输出缓冲区*/
    memcpy(out_buf, bus->rx_buf, copy_len);
    *out_len    = copy_len;
    bus->rx_len = 0U;
    bus->state  = RS485_STATE_IDLE;

    return true;
}
/*超时或异常时中止接收并将状态恢复至空闲*/
void Rs485_Abort_Rx(Rs485_Bus_t *bus)
{
    if (bus == NULL || bus->huart == NULL)
    {
        return;
    }

    if (bus->huart->RxState != HAL_UART_STATE_READY)
    {
        (void)HAL_UART_AbortReceive(bus->huart);
    }

    bus->rx_len = 0U;
    if (bus->state != RS485_STATE_TX_BUSY)
    {
        bus->state = RS485_STATE_IDLE;
    }
}

void Rs485_On_Tx_Cplt(UART_HandleTypeDef *huart)
{
    Rs485_Bus_t *bus = Rs485_Find_Bus(huart);
    if (bus == NULL)
    {
        return;
    }

    if (bus->state == RS485_STATE_TX_BUSY)
    {
        bus->state = RS485_STATE_WAIT_RX;
    }
}

void Rs485_On_Rx_Event(UART_HandleTypeDef *huart, uint16_t size)
{
    Rs485_Bus_t *bus = Rs485_Find_Bus(huart);
    if (bus == NULL)
    {
        return;
    }

    if (size > bus->buf_size)
    {
        size = bus->buf_size;
    }

    bus->rx_len = size;
    bus->state  = RS485_STATE_RX_DONE;
}

void Rs485_On_Error(UART_HandleTypeDef *huart)
{
    Rs485_Bus_t *bus = Rs485_Find_Bus(huart);
    if (bus == NULL)
    {
        return;
    }

    bus->rx_len = 0U;
    bus->err_cnt++;
    bus->state = RS485_STATE_ERROR;
}
