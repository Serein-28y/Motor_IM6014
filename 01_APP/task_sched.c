#include "task_sched.h"

static volatile bool s_flag_1ms = false;
static Rs485_Bus_t s_rs485_bus;
IM6014_Bus_t bus;
IM6014_Drv_t motor_0,motor_1;
IM6014_DrvFbk_t fbk_0,fbk_1;


void Task_Sched_1ms(void)
{
    s_flag_1ms = true;
}
/**/
void Task_Sched_Init(void)
{
    Time_Init();
    Rs485_Init(&s_rs485_bus, &huart2);
    IM6014_Config_t cfg_0 = {
    .id = 0,
    .dir = 1,
    .zero_offset = 0.0f,
    .timeout = false,
    .offline_timeout_ms = 50U
    };//电机0参数配置
    IM6014_Config_t cfg_1 = {
    .id = 1,
    .dir = -1,
    .zero_offset = 0.0f,
    .timeout = false,
    .offline_timeout_ms = 50U
    };//电机1参数配置
    IM6014_Drv_Init(&motor_0, &cfg_0);
    IM6014_Drv_Init(&motor_1, &cfg_1);
    IM6014_Bus_Init(&bus,&s_rs485_bus);
    IM6014_Bus_Add_Motor(&bus, &motor_0);
    IM6014_Bus_Add_Motor(&bus, &motor_1);

    //HAL_Delay(100);
    HAL_TIM_Base_Start_IT(&htim6);//开启定时器
}
/*任务调度*/
void Task_Sched_Run(void)
{
    if(s_flag_1ms)
    {
        s_flag_1ms = false;
        IM6014_Watchdog_Tick(&bus, Time_Get_Ms());
        if(IM6014_Drv_Is_Online(&motor_0))
        {
            IM6014_Drv_Enable(&motor_0);
            IM6014_Drv_Set_Speed(&motor_0, 2.0f, 0.5f);
        }
        //IM6014_Drv_Get_Fbk(&motor_0, &fbk_0);
        if(IM6014_Drv_Is_Online(&motor_1))
        {
            IM6014_Drv_Enable(&motor_1);
            IM6014_Drv_Set_Speed(&motor_1, 3.0f, 0.5f);
        }
        //IM6014_Drv_Get_Fbk(&motor_1, &fbk_1);

        IM6014_Bus_Start_Cycle(&bus);/*开始从第一个电机发送预设的数据*/
    }
    IM6014_Bus_Process(&bus);/*在总线层上轮询状态并执行相应状态的程序*/
}