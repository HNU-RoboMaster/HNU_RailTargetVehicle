/**
 * @file    BSP_CAN.h
 * @brief   CAN总线BSP驱动接口 (STM32F4 bxCAN)
 * @author  halo
 * @date    2026/6/8
 */

#ifndef BSP_CAN_H
#define BSP_CAN_H

#include <stddef.h>

#include "main.h"

/**
 * @brief CAN 原始帧监听回调(在所有 can1/can2_rx_callback 之后调用)
 * @param hcan 接收报文的 CAN 外设句柄
 * @param id   标准帧 ID
 * @param data 数据缓冲区(仅前 len 字节有效)
 * @param len  DLC(0~8)
 * @note  中断上下文调用, 不得阻塞。适合 TinyF 这类把 CAN 当字节流用的设备
 */
typedef void (*CAN_RxListener_t)(CAN_HandleTypeDef *hcan, uint32_t id,
                                 const uint8_t *data, uint8_t len);

void CAN_Start(void);
uint8_t CANSendMessage(CAN_HandleTypeDef *hcan, uint32_t id, const uint8_t *data, uint8_t len);
uint8_t CANReceiveMessage(CAN_HandleTypeDef *hcan, uint32_t *id, uint8_t *data);
void can1_rx_callback(uint32_t id, uint8_t *data);
void can2_rx_callback(uint32_t id, uint8_t *data);

/**
 * @brief 注册 CAN 原始帧监听器(最多 4 个)
 * @note  在任务上下文调用; 需在 CAN_Start() 之前注册, 避免漏掉启动初期的帧
 */
void CAN_AddRxListener(CAN_RxListener_t listener);

#endif /* BSP_CAN_H */