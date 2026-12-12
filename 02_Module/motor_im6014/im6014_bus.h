#ifndef IM6014_BUS_H
#define IM6014_BUS_H

#include "im6014_drv.h"
#include "rs485_uart.h"
#include "time_base.h"

#define IM6014_BUS_MAX_MOTORS       4U   /* 单条 485 最多挂 4 台电机 (ID 0~14) */
#define IM6014_BUS_FRAME_TIMEOUT_US 500U  /* 等单台电机回包的最长时间 (us) */
#define IM6014_BUS_NEXT_DELAY_US    20U   /* 切到下一台电机前的保护等待时间 (us) */

typedef enum
{
    IM6014_BUS_IDLE = 0,/* 空闲：等下一轮启动 */
    IM6014_BUS_WAIT_RX,   /* 刚发完当前电机，正在等它回包 */
    IM6014_BUS_WAIT_NEXT  /* 刚处理完当前电机，等 20us 再发下一台 */
}IM6014_BusState_t;

typedef struct
{
    /* 1. 花名册：绑定底层 485 线 + 挂在上面的电机 */
    Rs485_Bus_t      *rs485;
    IM6014_Drv_t     *motors[IM6014_BUS_MAX_MOTORS];
    uint8_t           motor_cnt;

    /* 2. 点名进度 */
    IM6014_BusState_t state;
    uint8_t           motor_index;
    uint32_t          wait_start_us;
}IM6014_Bus_t;


void IM6014_Bus_Init(IM6014_Bus_t *bus,Rs485_Bus_t *rs485);
void IM6014_Bus_Add_Motor(IM6014_Bus_t *bus,IM6014_Drv_t *drv);//对电机进行分类配置(将某个电机归到某条485总线上)
void IM6014_Bus_Start_Cycle(IM6014_Bus_t *bus);
void IM6014_Bus_Process(IM6014_Bus_t *bus);
void IM6014_Watchdog_Tick(IM6014_Bus_t *bus,uint32_t now_ms);



#endif /* IM6014_BUS_H */


