# `uart_it`是用来存放全局串口中断回调函数的统一入口
## - 存放的三类串口中断回调
```c
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)//串口发送中断回调
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)//串口接收中断回调
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)//串口错误中断回调
```
---
## - 中断事件处理
```c
Rs485_On_Tx_Cplt(huart);//发送完成之后，将状态改为RS485_STATE_WAIT_RX(等待接收)
Rs485_On_Rx_Event(huart, Size);//接收完成之后，将状态改为RS485_STATE_RX_DONE(接收完成，等待主程序读取走)
Rs485_On_Error(huart);//传输出错，状态改为RS485_STATE_ERROR(串口/DMA错误，下轮发送前自动复位)
```