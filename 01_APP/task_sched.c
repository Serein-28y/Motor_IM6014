#include "task_sched.h"
#include "rs485_uart.h"
#include "tim.h"
#include "time_base.h"
#include "usart.h"

static Rs485_Bus_t s_rs485_bus1;
IM6014_Bus_t       g_im_bus1;
IM6014_Drv_t       g_motors[MOTOR_CNT];

static volatile uint8_t s_tick_1ms_flag = 0U;
static uint8_t          s_online_ms     = 0U;
static bool             s_started       = false;

void Task_Sched_Init(void)
{
    /* 1. 初始化微秒时间基准 */
    Time_Init();

    /* 2. 初始化第 1 路 485 总线（以后加第 2 路，这里再抄两行 bus2 即可） */
    Rs485_Init(&s_rs485_bus1, &huart2);
    IM6014_Bus_Init(&g_im_bus1, &s_rs485_bus1, 400U);

    /* 3. 初始化电机并挂载到总线（以后加电机，这里继续 Init + Register） */
    IM6014_Config_t cfg0 = {
        .id                 = 0U,
        .dir                = 1,
        .zero_offset        = 0.0f,
        .offline_timeout_ms = 50U,
        .enable_hw_timeout  = false
    };
    IM6014_Drv_Init(&g_motors[0], &cfg0);
    IM6014_Bus_Register_Motor(&g_im_bus1, &g_motors[0]);

    /* 4. 全部准备就绪后，最后开 1 ms 定时器 */
    HAL_TIM_Base_Start_IT(&htim6);
}

void Task_Sched_On_1ms_Isr(void)
{
    s_tick_1ms_flag = 1U;
}

void Task_Sched_Run(void)
{
    uint32_t now_us = Time_Get_Us();
    uint32_t now_ms = Time_Get_Ms();

    /* 【第 1 块：每 1 ms 到点跑一次】看门狗 + 业务逻辑 + 发令起跑 */
    if (s_tick_1ms_flag != 0U)
    {
        s_tick_1ms_flag = 0U;

        /* 1.1 检查所有电机是否掉线 */
        for (uint8_t i = 0U; i < MOTOR_CNT; ++i)
        {
            IM6014_Drv_Watchdog_Tick(&g_motors[i], now_ms);
        }

        /* 1.2 掉线或报错就停机保护；在线稳定 10 ms 后自动使能一次 */
        if (!IM6014_Drv_Is_Online(&g_motors[0]) || IM6014_Drv_Has_Fault(&g_motors[0]))
        {
            s_online_ms = 0U;
            IM6014_Drv_Disable(&g_motors[0]);
        }
        else if (!s_started)
        {
            if (++s_online_ms >= 10U)
            {
                s_started = true;
                IM6014_Drv_Enable(&g_motors[0]);
            }
        }
        else
        {
            /* 1.3 这里写控制逻辑 */
            IM6014_Drv_Set_Speed(&g_motors[0], 2.0f, 1.0f);





        }

        /* 1.4 目标更新完毕，触发总线开始这一拍的轮询 */
        IM6014_Bus_Trigger_Round(&g_im_bus1);
        /* 两路总线时加一行: IM6014_Bus_Trigger_Round(&g_im_bus2); */
    }

    /* 【第 2 块：每次 while(1) 都跑】非阻塞推进总线收发 */
    IM6014_Bus_Poll(&g_im_bus1, now_us, now_ms);
    /* 两路总线时加一行: IM6014_Bus_Poll(&g_im_bus2, now_us, now_ms); */
}
