#include "task_sched.h"

static volatile bool s_flag_1ms = false;//定义1ms标志

IM6014_Instance motor_0 = {
    .id      = 0U,     // 电机 ID 0
    .dir     = 1,      // 正向安装
    .zero    = 0.0f,   // 零点偏置 (rad)
    .timeout = false   // 关闭电机内部 1s 超时保护
};

IM6014_Instance motor_1 = {
    .id      = 1U,     // 电机 ID 1
    .dir     = -1,     // 反向安装
    .zero    = 0.0f,   // 零点偏置 (rad)
    .timeout = false   // 关闭电机内部 1s 超时保护
};

IM6014_Fbk_t fbk_0;
IM6014_Fbk_t fbk_1;

/**
*TIM6定时1ms(由HAL_TIM_PeriodElapsedCallback调用) 
*/
void Task_Sched_1ms(void)
{
    s_flag_1ms = true;
}

/**
*
*/
void Task_Sched_Init(void)
{
   IM6014_Init(&huart2,&motor_0);//初始化电机0
   IM6014_Init(&huart2,&motor_1);//初始化电机1
   
   IM6014_Enable(&motor_0);
   IM6014_Enable(&motor_1);

    //HAL_Delay(100);
    HAL_TIM_Base_Start_IT(&htim6);//开启定时器
}

/*任务调度*/
void Task_Sched_Run(void)
{
    if(s_flag_1ms)
    {
        s_flag_1ms = false;
        
        IM6014_Set_Speed(&motor_0,3.0,0.5);
        IM6014_Set_Speed(&motor_1,3.0,0.5);

        IM6014_Start_Send();//开始发送

        //IM6014_Get_Fbk(&motor_0,&fbk_0);
        //IM6014_Get_Fbk(&motor_1,&fbk_1);
    }
   
    IM6014_Poll_Send();//主程序推进发送，上一个电机接收反馈完成后置标志位，判断标志位后发送下一个电机
}



void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart == &huart2)
    {
        IM6014_Rx_Callback(huart, Size);
    }
}

