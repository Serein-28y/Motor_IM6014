#include "im6014_bus.h"
#include <stddef.h>
#include <string.h>

/* 从 cur_idx 起启动下一台可发送电机；若整轮走完则退回 IDLE */
static void IM6014_Bus_Start_Slot(IM6014_Bus_t *bus, uint32_t now_us)
{
    while (bus->cur_idx < bus->slot_cnt)
    {
        IM6014_BusSlot_t *slot = &bus->slots[bus->cur_idx];
        IM6014_Cmd_t      cmd  = {0};

        IM6014_Drv_Build_Cmd(slot->motor, &cmd);
        IM6014_Pack_Cmd(&cmd, bus->tx_buf);

        if (Rs485_Send_And_Prepare_Rx(bus->rs485,
                                      bus->tx_buf,
                                      IM6014_TX_FRAME_SIZE,
                                      IM6014_RX_FRAME_SIZE))
        {
            bus->tx_start_us = now_us;
            bus->state       = IM6014_BUS_WAIT_RX;
            return;
        }

        slot->err_cnt++;
        bus->cur_idx++;
    }

    bus->cur_idx = 0U;
    bus->state   = IM6014_BUS_IDLE;
}

bool IM6014_Bus_Init(IM6014_Bus_t *bus, Rs485_Bus_t *rs485, uint32_t rx_timeout_us)
{
    if (bus == NULL || rs485 == NULL)
    {
        return false;
    }

    memset(bus, 0, sizeof(*bus));
    bus->rs485         = rs485;
    bus->state         = IM6014_BUS_IDLE;
    bus->rx_timeout_us = (rx_timeout_us == 0U) ? IM6014_BUS_DEFAULT_RX_TIMEOUT_US : rx_timeout_us;

    return true;
}

bool IM6014_Bus_Register_Motor(IM6014_Bus_t *bus, IM6014_Drv_t *motor)
{
    if (bus == NULL || motor == NULL)
    {
        return false;
    }
    if (bus->slot_cnt >= IM6014_BUS_MAX_MOTORS)
    {
        return false;
    }

    uint8_t motor_id = IM6014_Drv_Get_Id(motor);
    if (motor_id > IM6014_DRV_MAX_ID)
    {
        return false;
    }

    for (uint8_t i = 0U; i < bus->slot_cnt; ++i)
    {
        if (bus->slots[i].motor == motor || IM6014_Drv_Get_Id(bus->slots[i].motor) == motor_id)
        {
            return false;
        }
    }

    IM6014_BusSlot_t *slot = &bus->slots[bus->slot_cnt++];
    memset(slot, 0, sizeof(*slot));
    slot->motor = motor;

    return true;
}

void IM6014_Bus_Trigger_Round(IM6014_Bus_t *bus)
{
    if (bus == NULL)
    {
        return;
    }

    if (bus->state != IM6014_BUS_IDLE)
    {
        bus->round_overrun_cnt++;
    }
    bus->round_pending = true;
}

void IM6014_Bus_Poll(IM6014_Bus_t *bus, uint32_t now_us, uint32_t now_ms)
{
    if (bus == NULL || bus->rs485 == NULL || bus->slot_cnt == 0U)
    {
        return;
    }

    switch (bus->state)
    {
        case IM6014_BUS_IDLE:
        {
            if (bus->round_pending)
            {
                bus->round_pending = false;
                bus->cur_idx       = 0U;
                IM6014_Bus_Start_Slot(bus, now_us);
            }
            break;
        }

        case IM6014_BUS_WAIT_RX:
        {
            IM6014_BusSlot_t *slot     = &bus->slots[bus->cur_idx];
            Rs485_State_t     rs_state = Rs485_Get_State(bus->rs485);

            /* 优先处理已到达的数据，避免与同周期超时判定冲突 */
            if (rs_state == RS485_STATE_RX_DONE)
            {
                uint16_t     rx_len = 0U;
                IM6014_Fbk_t fbk    = {0};

                if (Rs485_Take_Rx_Data(bus->rs485, bus->rx_buf, sizeof(bus->rx_buf), &rx_len) &&
                    IM6014_Unpack_Fbk(bus->rx_buf, rx_len, &fbk) &&
                    fbk.id == IM6014_Drv_Get_Id(slot->motor))
                {
                    slot->rx_ok_cnt++;
                    IM6014_Drv_On_Feedback(slot->motor, &fbk, now_ms);
                }
                else
                {
                    slot->err_cnt++;
                }
            }
            else if (rs_state == RS485_STATE_ERROR)
            {
                Rs485_Abort_Rx(bus->rs485);
                slot->err_cnt++;
            }
            else if ((uint32_t)(now_us - bus->tx_start_us) >= bus->rx_timeout_us)
            {
                Rs485_Abort_Rx(bus->rs485);
                slot->timeout_cnt++;
            }
            else
            {
                break;
            }

            bus->cur_idx++;
            IM6014_Bus_Start_Slot(bus, now_us);
            break;
        }

        default:
        {
            bus->cur_idx = 0U;
            bus->state   = IM6014_BUS_IDLE;
            break;
        }
    }
}
