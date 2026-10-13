//
// Created by halo on 2026/10/11.
//
/*
 * 蓝牙串口状态机任务壳: 只负责调度与 Topic 收发,
 * 协议解析/组帧实现保留在 USER/modules/Bluetooth/。
 */

#include "bluetooth_task.h"

#include "Bluetooth/bluetooth.h"
#include "Indicator/indicator.h"
#include "TargetMotor/target_motor.h"
#include "cmsis_os2.h"
#include "drv_msg.h"
#include "ranging_task.h"

static publisher_t *pub_bt;
static subscriber_t *sub_motor;
static subscriber_t *sub_rng;

/* 订阅快照: 全零 = STOP/静止, 失效安全 */
static target_motor_test_state_t motor_fdb;
static ranging_state_t ranging_fdb;
static bt_test_state_t bt_cmd;

void BluetoothTaskEntry(void *argument)
{
    (void)argument;

    pub_bt = pub_register("bt_cmd", sizeof(bt_test_state_t));
    sub_motor = sub_register("motor_fdb", sizeof(target_motor_test_state_t));
    sub_rng = sub_register("ranging_fdb", sizeof(ranging_state_t));
    if ((pub_bt == NULL) || (sub_motor == NULL) || (sub_rng == NULL))
    {
        Indicator_FaultLatch();
        configASSERT(0);
    }

    for (;;)
    {
        (void)sub_get_msg(sub_motor, &motor_fdb);
        (void)sub_get_msg(sub_rng, &ranging_fdb);
        Bluetooth_Process(&motor_fdb, &ranging_fdb);
        Bluetooth_GetState(&bt_cmd);
        (void)pub_push_msg(pub_bt, &bt_cmd);
        osDelay(1);
    }
}
