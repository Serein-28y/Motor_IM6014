#include "uart_it.h"
#include "rs485_uart.h"

extern Rs485_Bus_t rs485_bus;

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    Rs485_On_Tx_Cplt(&rs485_bus, huart);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    Rs485_On_Rx_Event(&rs485_bus, huart, Size);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    Rs485_On_Error(&rs485_bus, huart);
}
