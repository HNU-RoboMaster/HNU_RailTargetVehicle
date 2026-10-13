//
// Created by halo on 2026/10/11.
//

#include "motor.h"

#include "cmsis_os2.h"
#include "dji_motor.h"

static volatile uint32_t motor_task_cycles;

void MotorTaskEntry(void *argument)
{
    (void)argument;

    for (;;)
    {
        // static uint8_t cnt = 0; 设定不同电机的任务频率
        // if(cnt%5==0) //200hz
        // if(cnt%10==0) //100hz

        dji_motor_control();
        motor_task_cycles++;
        osDelay(1);
    }
}
