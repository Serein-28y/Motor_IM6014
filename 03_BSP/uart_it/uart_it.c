#include "uart_it.h"
#include "rs485_uart.h"

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    Rs485_On_Tx_Cplt(huart);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    Rs485_On_Rx_Event(huart, Size);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    Rs485_On_Error(huart);
}
