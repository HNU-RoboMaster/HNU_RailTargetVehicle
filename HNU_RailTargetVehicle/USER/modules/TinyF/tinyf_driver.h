/**
 * @file    tinyf_driver.h
 * @brief   TinyF 双路激光测距模块驱动
 *
 * 驱动内部完成：
 *   - 通过 BSP_CAN 的 CAN_AddRxListener() 接收原始帧, 按 ID 分流
 *   - 每路独立字节流缓冲 + 逐字节状态机解析
 *   - 解析完成回调 / 调试打印 / LED 闪烁
 *
 * 使用方式（main 只调用下面这些 API）：
 *   TinyF_Init(&hcan2);               // 必须在 CAN_Start() 之前注册监听器
 *   TinyF_SetCallback(my_callback);   // 可选
 *   while (1) { TinyF_Process(); }    // 周期调用(或由 ranging_task 轮询)
 *
 * @note  CAN2 外设的滤波器配置与启动由 BSP_CAN 的 CAN_Start() 统一负责,
 *        本驱动不再调用 HAL_CAN_ConfigFilter/HAL_CAN_Start。
 */

#ifndef TINYF_DRIVER_H
#define TINYF_DRIVER_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 两路 TinyF 对应的 SHARK 模块 board ID（模块上用 id 命令设置） */
#define TINYF_CAN_ID_A 3u
#define TINYF_CAN_ID_B 4u

/* 1: 解析到一帧后通过 USART6 printf 输出；0: 关闭调试打印 */
#ifndef TINYF_DEBUG_PRINT
#define TINYF_DEBUG_PRINT 0
#endif

/* 1: 收到报文时让 LED_BLUE 亮 300ms；0: 关闭 */
#ifndef TINYF_ACTIVITY_LED
#define TINYF_ACTIVITY_LED 0
#endif

/**
 * @brief 解析完成回调
 * @param sensor_id   CAN ID（TINYF_CAN_ID_A 或 TINYF_CAN_ID_B）
 * @param distance_mm 距离，单位 mm；0 表示无效
 * @param confidence  置信度 0~100
 */
typedef void (*TinyF_DataCallback_t)(uint32_t sensor_id,
                                     uint16_t distance_mm,
                                     uint8_t  confidence);

/**
 * @brief 初始化驱动并启动 CAN 接收
 * @param hcan 已由 MX_CANx_Init() 初始化好的 CAN 句柄（本工程用 &hcan2）
 * @note  在 MX_CAN2_Init() 之后调用一次
 */
void TinyF_Init(CAN_HandleTypeDef *hcan);

/**
 * @brief 注册数据回调（可选，随时调用）
 */
void TinyF_SetCallback(TinyF_DataCallback_t callback);

/**
 * @brief 主循环周期调用：消费字节流、解析、触发回调和打印
 */
void TinyF_Process(void);

/** @brief 获取指定传感器最近一次有效距离（mm），无效返回 0 */
uint16_t TinyF_GetDistance(uint32_t sensor_id);

/** @brief 获取指定传感器最近一次置信度（0~100） */
uint8_t TinyF_GetConfidence(uint32_t sensor_id);

/** @brief 获取指定传感器因缓冲区满丢弃的帧数（调试用） */
uint32_t TinyF_GetDropCount(uint32_t sensor_id);

#ifdef __cplusplus
}
#endif

#endif /* TINYF_DRIVER_H */
