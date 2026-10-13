/**
 * @file    vl53l0x_app.h
 * @brief   VL53L0X 应用层(双传感器): 上电 / 改址 / 单次测距
 *
 * @note    USART1 为蓝牙二进制协议专用, 本模块禁止任何 printf/日志输出。
 *          连续测距 + 中断模式在集成到 ranging_task 时补充。
 */

#ifndef __VL53L0X_APP_H
#define __VL53L0X_APP_H

#include "vl53l0x_api.h"
#include "vl53l0x_platform.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 两个传感器的自定义 8-bit 地址。
   0x52 只作上电瞬间的过渡地址, 任意时刻不得有两个设备同时响应 0x52 */
#define VL53L0X_ADDR_LEFT    0x54U   /* TOF1: 车头 / left  */
#define VL53L0X_ADDR_RIGHT   0x56U   /* TOF2: 车尾 / right */

/**
 * @brief  初始化传感器: 按 dev->sensor_id 选 XSHUT 断电→上电, DataInit 并验证通信
 * @param  dev  设备句柄, 调用前必须设置 dev->sensor_id = 1(TOF1) 或 2(TOF2)
 * @retval VL53L0X_ERROR_NONE 成功
 * @note   调用前另一路传感器的 XSHUT 应保持低(断电), 使本传感器独占总线
 */
VL53L0X_Error vl53l0x_init(VL53L0X_Dev_t *dev);

/**
 * @brief  把已初始化的传感器(处于默认 0x52)改到 new_addr(8-bit 格式)
 * @param  dev      设备句柄
 * @param  new_addr 新地址, 如 VL53L0X_ADDR_LEFT(0x54)
 * @retval VL53L0X_ERROR_NONE 成功(含新地址回读验证)
 */
VL53L0X_Error vl53l0x_addr_set(VL53L0X_Dev_t *dev, uint8_t new_addr);

/**
 * @brief  单次测距(内部寄存器级轮询, 阻塞约一个 timing budget), 不依赖 GPIO INT
 * @param  dev   设备句柄
 * @param  pdata 测量结果输出
 * @retval VL53L0X_ERROR_NONE 成功(注意: 成功不代表量程内, 看 pdata->RangeStatus)
 */
VL53L0X_Error vl53l0x_single_measure(VL53L0X_Dev_t *dev,
                                     VL53L0X_RangingMeasurementData_t *pdata);

#ifdef __cplusplus
}
#endif

#endif /* __VL53L0X_APP_H */
