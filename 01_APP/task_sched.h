#ifndef TASK_SCHED_H
#define TASK_SCHED_H

#include "im6014_bus.h"
#include "im6014_drv.h"

#define MOTOR_CNT 1U

extern IM6014_Bus_t g_im_bus1;
extern IM6014_Drv_t g_motors[MOTOR_CNT];

void Task_Sched_Init(void);
void Task_Sched_On_1ms_Isr(void);
void Task_Sched_Run(void);

#endif /* TASK_SCHED_H */
