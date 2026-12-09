#ifndef TASK_SCHED_H
#define TASK_SCHED_H

#include "usart.h"
#include "tim.h"
#include "im6014_bus.h"
#include "im6014_drv.h"
#include "stdbool.h"

void Task_Sched_1ms(void);
void Task_Sched_Init(void);
void Task_Sched_Run(void);


#endif