#include "im6014_bus.h"
#include "string.h"

/*总线初始化，将485总线和电机绑定，状态设为空闲*/
void IM6014_Bus_Init(IM6014_Bus_t *bus,Rs485_Bus_t *rs485)
{
    if(bus == NULL || rs485 == NULL)
    {
        return;
    }
    memset(bus,0,sizeof(*bus));
    bus->rs485 = rs485;
    bus->state = IM6014_BUS_IDLE;
}

/*将电机分配到某一总线上*/
void IM6014_Bus_Add_Motor(IM6014_Bus_t *bus,IM6014_Drv_t *drv)
{
    if(bus == NULL || drv == NULL || bus->motor_cnt >= IM6014_BUS_MAX_MOTORS)
    {
        return;
    }
    bus->motors[bus->motor_cnt++] = drv;/*放入电机列表*/
}



//(内部辅助调用)
/* 切换到下一台电机；若本轮所有电机都处理完，则回到 IDLE 休息 */
static void IM6014_Bus_Switch_Next(IM6014_Bus_t *bus)
{
    bus->motor_index++;
    if (bus->motor_index >= bus->motor_cnt)
    {
        /* 本轮全部扫完，下标归 0，回到空闲态等下一个 1ms */
        bus->motor_index = 0U;
        bus->state       = IM6014_BUS_IDLE;
    }
    else
    {
        /* 还有下一台：切到 WAIT_NEXT 并记下当前时间，等满 20us 再发 */
        bus->state         = IM6014_BUS_WAIT_NEXT;
        bus->wait_start_us = Time_Get_Us();
    }
}


//(内部辅助调用)
/* 将当前电机的数据走完“导出 -> 打包 -> 485 DMA发送”整条流水线 */
static void IM6014_Bus_Send_Motor(IM6014_Bus_t *bus)
{
    IM6014_Drv_t *drv = bus->motors[bus->motor_index];
    if (drv == NULL)
    {
        IM6014_Bus_Switch_Next(bus);
        return;
    }

    IM6014_Cmd_t cmd;
    uint8_t      tx_buf[IM6014_TX_FRAME_SIZE];

    /* 1. 导出物理量指令（带安全兜底、限幅、正反转与零偏换算） */
    IM6014_Drv_Export_Cmd(drv, &cmd);
    /* 2. 打包成 20 字节串口帧（含帧头与 CRC32） */
    IM6014_Pack_Cmd(&cmd, tx_buf);

    /* 3. 挂好 26 字节 DMA 接收并启动 20 字节 DMA 发送 */
    if (Rs485_Send_And_Prepare_Rx(bus->rs485, tx_buf, IM6014_TX_FRAME_SIZE, IM6014_RX_FRAME_SIZE))
    {
        /* 发送已启动：切到 WAIT_RX 并记下当前时间，用来判 500us 超时 */
        bus->state         = IM6014_BUS_WAIT_RX;
        bus->wait_start_us = Time_Get_Us();
    }
    else
    {
        /* 底层发包失败时不卡死，直接切下一台 */
        IM6014_Bus_Switch_Next(bus);
    }
}


void IM6014_Bus_Start_Cycle(IM6014_Bus_t *bus)
{
    if(bus == NULL || bus->motor_cnt == 0 || bus->rs485 == NULL || bus->state != IM6014_BUS_IDLE)
    {
        return;
    }
    bus->motor_index = 0U;
    IM6014_Bus_Send_Motor(bus);
}

void IM6014_Bus_Process(IM6014_Bus_t *bus)
{
    if(bus == NULL || bus->rs485 == NULL || bus->motor_cnt == 0)
    {
        return;
    }
    switch(bus->state)
    {
        case IM6014_BUS_IDLE:
            /* 空闲态：等下一轮 1ms 调度启动 */
            break;
        case IM6014_BUS_WAIT_RX:
        {
            Rs485_State_t rs485_state = Rs485_Get_State(bus->rs485);
            if (rs485_state == RS485_STATE_RX_DONE)
            {
                uint8_t       rx_buf[IM6014_RX_FRAME_SIZE];      /* 用来接 26 字节原始回包 */
                uint16_t      rx_len  = 0U;                      /* 实际收到了几个字节 */
                IM6014_Fbk_t  fbk;                               /* 用来存解包后的反馈数据 */
                IM6014_Drv_t *cur_drv = bus->motors[bus->motor_index]; /* 当前正在等的那台电机 */

                /*检测是否收到反馈数据并且将数据存入rx_buf*/
                /*将数据进行解包*/
                /*判断id是否正确*/
                if(Rs485_Take_Rx_Data(bus->rs485, rx_buf, sizeof(rx_buf), &rx_len) 
                &&IM6014_Unpack_Fbk(rx_buf, rx_len, &fbk) 
                &&cur_drv != NULL 
                &&fbk.id == IM6014_Drv_Get_Id(cur_drv))
                {
                     IM6014_Drv_Import_Fbk(cur_drv, &fbk, Time_Get_Ms());
                }
                /*进行下一个电机的接收处理*/
                IM6014_Bus_Switch_Next(bus);
            }else if(rs485_state == RS485_STATE_ERROR || rs485_state == RS485_STATE_IDLE)
            {
                 IM6014_Bus_Switch_Next(bus);
            }else
            {   /*判断从上一次发送到接收是否超过500us，满足则可能是电机掉线或者丢包*/
                 if ((Time_Get_Us() - bus->wait_start_us) >= IM6014_BUS_FRAME_TIMEOUT_US)
                {
                    Rs485_Abort_Rx(bus->rs485);/*停止该电机的接收，释放总线*/
                    IM6014_Bus_Switch_Next(bus);/*不妨碍该总线上下一个电机，继续接收*/
                }
            }


        }break;
        case IM6014_BUS_WAIT_NEXT:
        {
            /*上一次发送接收完成之后间隔20us再发送下一台电机*/
            if ((Time_Get_Us() - bus->wait_start_us) >= IM6014_BUS_NEXT_DELAY_US)
            {
                IM6014_Bus_Send_Motor(bus);
            }
        }break;
        default:
            bus->state = IM6014_BUS_IDLE;
            break;
    }

}

void IM6014_Watchdog_Tick(IM6014_Bus_t *bus,uint32_t now_ms)
{
    if(bus == NULL)
    {
        return;
    }
    for (uint8_t i = 0U; i < bus->motor_cnt; ++i)
    {
        IM6014_Drv_Watchdog_Tick(bus->motors[i], now_ms);
    }
}

