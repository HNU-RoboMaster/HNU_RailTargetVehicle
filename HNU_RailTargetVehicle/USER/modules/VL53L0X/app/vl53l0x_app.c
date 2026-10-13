/**
 * @file    vl53l0x_app.c
 * @brief   VL53L0X 应用层(双传感器) 实现: 上电 / 改址 / 单次测距
 *
 * @note    USART1 为蓝牙二进制协议专用, 本文件禁止任何 printf/日志输出。
 */

#include "vl53l0x_app.h"

/**
 * @brief 按 sensor_id 操作对应 XSHUT 引脚
 */
static void tof_xshut_set(const VL53L0X_Dev_t *dev, GPIO_PinState level)
{
    if (dev->sensor_id == 1U)
    {
        HAL_GPIO_WritePin(VL53L0X_XSHUT1_PORT, VL53L0X_XSHUT1_PIN, level);
    }
    else
    {
        HAL_GPIO_WritePin(VL53L0X_XSHUT2_PORT, VL53L0X_XSHUT2_PIN, level);
    }
}

VL53L0X_Error vl53l0x_init(VL53L0X_Dev_t *dev)
{
    VL53L0X_DeviceInfo_t dev_info;
    VL53L0X_Error status;

    dev->I2cDevAddr      = VL53L0X_ADDR_DEFAULT;   /* 上电默认 8-bit 0x52 */
    dev->comms_type      = 1U;                     /* I2C */
    dev->comms_speed_khz = 400U;

    /* 断电→上电, 让本传感器独占总线完成初始化 */
    tof_xshut_set(dev, GPIO_PIN_RESET);
    VL53L0X_DELAY_MS(30);
    tof_xshut_set(dev, GPIO_PIN_SET);
    VL53L0X_DELAY_MS(30);

    status = VL53L0X_DataInit(dev);
    if (status != VL53L0X_ERROR_NONE) return status;

    /* 读设备信息验证 I2C 通信正常 */
    return VL53L0X_GetDeviceInfo(dev, &dev_info);
}

VL53L0X_Error vl53l0x_addr_set(VL53L0X_Dev_t *dev, uint8_t new_addr)
{
    uint16_t model_id = 0U;
    VL53L0X_Error status;

    if (new_addr == dev->I2cDevAddr) return VL53L0X_ERROR_NONE;

    /* 厂商 demo 流程: 切标准模式 → 用当前地址回读 MODEL_ID 确认在线 → 改址 */
    status = VL53L0X_WrByte(dev, 0x88U, 0x00U);
    if (status != VL53L0X_ERROR_NONE) return status;

    status = VL53L0X_RdWord(dev, VL53L0X_REG_IDENTIFICATION_MODEL_ID, &model_id);
    if (status != VL53L0X_ERROR_NONE) return status;
    if (model_id != 0xEEAAU) return VL53L0X_ERROR_CONTROL_INTERFACE;

    /* API 内部把 8-bit 地址 /2 后写入 0x8A 寄存器 */
    status = VL53L0X_SetDeviceAddress(dev, new_addr);
    if (status != VL53L0X_ERROR_NONE) return status;
    dev->I2cDevAddr = new_addr;

    /* 用新地址回读 MODEL_ID 验证改址生效 */
    status = VL53L0X_RdWord(dev, VL53L0X_REG_IDENTIFICATION_MODEL_ID, &model_id);
    if (status != VL53L0X_ERROR_NONE) return status;
    if (model_id != 0xEEAAU) return VL53L0X_ERROR_CONTROL_INTERFACE;

    return VL53L0X_ERROR_NONE;
}

VL53L0X_Error vl53l0x_single_measure(VL53L0X_Dev_t *dev,
                                     VL53L0X_RangingMeasurementData_t *pdata)
{
    /* 内部流程: SetDeviceMode(SINGLE_RANGING) → StartMeasurement → 轮询完成 → 读数据 */
    return VL53L0X_PerformSingleRangingMeasurement(dev, pdata);
}
