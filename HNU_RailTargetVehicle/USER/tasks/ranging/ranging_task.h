#ifndef RAIL_TARGET_RANGING_TASK_H
#define RAIL_TARGET_RANGING_TASK_H

#include <stdint.h>

/* 数据超时: 超过此时长没有成功通信 → alive=0,
   Ranging_AutomaticReady 判 false → 自动模式(平移/组合)急停 */
#define RANGING_DATA_TIMEOUT_MS     300U

/* 端点判定(距离阈值 + 迟滞):
   距离 ≤ ENTER → endpoint=1; 距离 > EXIT → endpoint=0; 中间保持原值。
   ENTER=300 同时是手动模式的硬限位: 遥控朝端点方向推进到 300mm 内会被阻断;
   自动模式由 target_motor.c 的提前减速(700)与到位判定(310)先行, 此为兜底。
   无效测量(置信度 < 50%/丢帧)直接清零端点, 由 alive/超时链在消费侧兜底急停 */
#define TOF_ENDPOINT_ENTER_MM       300U
#define TOF_ENDPOINT_EXIT_MM        350U

/*
 * 测距状态(ranging_fdb 话题载荷)
 * 传感器映射: 索引 0 = 车头/left(TinyF ID A), 索引 1 = 车尾/right(TinyF ID B)
 * 发布: RangingTaskEntry 每完成一轮读取后 pub_push("ranging_fdb")
 * 消费: target_motor(端点+就绪判定)、bluetooth(39 字节状态帧字节 23-27/33-34)
 */
typedef struct
{
    uint8_t init_ok;             /* 测距驱动初始化成功 */
    uint8_t left_valid;          /* 左(车头)测量有效 */
    uint8_t right_valid;         /* 右(车尾)测量有效 */
    uint8_t left_alive;          /* 左通信成活(超时内有过成功测距) */
    uint8_t right_alive;
    uint8_t left_range_status;   /* 驱动透传的测量状态 (0=有效) */
    uint8_t right_range_status;
    uint8_t left_endpoint;       /* 左端点(阈值+迟滞), 到端点=1 */
    uint8_t right_endpoint;
    uint16_t left_mm;            /* 左距离(mm), 0xFFFF = 无效/超量程 */
    uint16_t right_mm;
    uint32_t left_update_tick;   /* 左最近一次成功测距时刻 */
    uint32_t right_update_tick;
    uint32_t left_error_count;   /* 左读取失败累计 */
    uint32_t right_error_count;
} ranging_state_t;

void RangingTaskEntry(void *argument);

/* 纯函数: 用调用方持有的 ranging_fdb 快照判定数据是否可用(不读全局) */
uint8_t Ranging_AutomaticReady(const ranging_state_t *state, uint32_t now);

#endif
