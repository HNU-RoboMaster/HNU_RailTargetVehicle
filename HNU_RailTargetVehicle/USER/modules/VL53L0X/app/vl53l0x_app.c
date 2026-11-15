/**
 * @file    vl53l0x_app.c
 * @brief   VL53L0X 双传感器应用层实现
 *          地址分配 / 硬件复位 / 双颗连续测距启动 / 数据读取
 *
 * @note    输出方式：不使用 printf（串口留给其他外设），
 *          测量结果维护在各自的 VL53L0X_Sensor_t.meas 中，供上层任务读取并发布。
 *
 * @note    地址分配时序（最关键的约束）：
 *          两颗上电默认地址都是 0x52，必须先释放的先改走，
 *          否则改地址事务会同时命中两颗，把它们改成同一地址且无法恢复。
 *          本模块最终分配 TOF1=0x54、TOF2=0x56，两颗都不驻留 0x52，
 *          因此任意单颗可随时独立复位（复位回 0x52 不会撞上另一颗）。
 */

#include "vl53l0x_app.h"

/*===========================================================================*/
/* 内部常量                                                                  */
/*===========================================================================*/

/** @brief VL53L0X 型号识别寄存器期望值 */
#define VL53L0X_MODEL_ID_EXPECTED   0xEEAA

/** @brief I2C 标准模式配置寄存器（ST 官方多传感器例程在改地址前写入） */
#define VL53L0X_REG_I2C_STD_MODE    0x88

/*===========================================================================*/
/* 全局变量                                                                  */
/*===========================================================================*/

/* 校准结果输出（仅对应校准模式下写入） */
volatile int32_t  g_cal_offset[VL53L0X_COUNT];
volatile uint32_t g_cal_xtalk[VL53L0X_COUNT];

/* 调试观测: 最近一次滤波前原始读数 */
volatile uint16_t g_tof_last_raw_mm[VL53L0X_COUNT];
volatile uint8_t  g_tof_last_raw_status[VL53L0X_COUNT];

/* 传感器描述符表：XSHUT 端口/引脚、INT 引脚、分配地址 */
VL53L0X_Sensor_t vl53l0x_sensors[VL53L0X_COUNT] = {
    [VL53L0X_TOF1] = {
        .dev        = { .I2cDevAddr = VL53L0X_ADDR_DEFAULT,
                        .comms_type = 1,
                        .comms_speed_khz = 400 },
        .index      = VL53L0X_TOF1,
        .xshut_port = VL53L0X_XSHUT_PORT_OF(VL53L0X_TOF1),
        .xshut_pin  = VL53L0X_XSHUT_PIN_OF(VL53L0X_TOF1),
        .int_port   = VL53L0X_INT_PORT_OF(VL53L0X_TOF1),
        .int_pin    = VL53L0X_INT_PIN_OF(VL53L0X_TOF1),
        .addr       = VL53L0X_ADDR_TOF1,
        .offset_um  = VL53L0X_OFFSET_TOF1_UM,
        .xtalk_rate = VL53L0X_XTALK_TOF1_RATE,
    },
    [VL53L0X_TOF2] = {
        .dev        = { .I2cDevAddr = VL53L0X_ADDR_DEFAULT,
                        .comms_type = 1,
                        .comms_speed_khz = 400 },
        .index      = VL53L0X_TOF2,
        .xshut_port = VL53L0X_XSHUT_PORT_OF(VL53L0X_TOF2),
        .xshut_pin  = VL53L0X_XSHUT_PIN_OF(VL53L0X_TOF2),
        .int_port   = VL53L0X_INT_PORT_OF(VL53L0X_TOF2),
        .int_pin    = VL53L0X_INT_PIN_OF(VL53L0X_TOF2),
        .addr       = VL53L0X_ADDR_TOF2,
        .offset_um  = VL53L0X_OFFSET_TOF2_UM,
        .xtalk_rate = VL53L0X_XTALK_TOF2_RATE,
    },
};

/*===========================================================================*/
/* 4 种预设模式参数表                                                        */
/*===========================================================================*/
const VL53L0X_ModeConfig_t Mode_data[] = {
    /* signalLimit          sigmaLimit           timingBudget  preVcsel  finalVcsel */
    { (FixPoint1616_t)(0.25 * 65536), (FixPoint1616_t)(18 * 65536),  33000, 14, 10 }, /* 默认     */
    { (FixPoint1616_t)(0.25 * 65536), (FixPoint1616_t)(18 * 65536), 200000, 14, 10 }, /* 高精度   */
    { (FixPoint1616_t)(0.1  * 65536), (FixPoint1616_t)(60 * 65536),  33000, 18, 14 }, /* 长距离   */
    { (FixPoint1616_t)(0.25 * 65536), (FixPoint1616_t)(32 * 65536),  20000, 14, 10 }, /* 高速     */
};

/*===========================================================================*/
/* 总线探测                                                                  */
/*===========================================================================*/

/**
 * @brief  探测指定 8-bit 地址上是否有 VL53L0X
 * @param  addr8  目标地址（8-bit 格式，如 0x52）
 * @retval 1 = 有器件（MODEL_ID == 0xEEAA），0 = 无响应或型号不符
 * @note   使用文件级静态句柄，避免大对象（VL53L0X_Dev_t）占用任务栈
 */
uint8_t vl53l0x_probe(uint8_t addr8)
{
    static VL53L0X_Dev_t probe_dev;   /* 静态区，BSS 零初始化 */
    uint16_t id = 0U;

    probe_dev.I2cDevAddr     = addr8;
    probe_dev.comms_type     = 1;
    probe_dev.comms_speed_khz = 400;

    if (VL53L0X_RdWord(&probe_dev, VL53L0X_REG_IDENTIFICATION_MODEL_ID, &id)
            != VL53L0X_ERROR_NONE)
        return 0U;

    return (id == VL53L0X_MODEL_ID_EXPECTED) ? 1U : 0U;
}

/*===========================================================================*/
/* 地址切换                                                                  */
/*===========================================================================*/

/**
 * @brief  切换设备 I2C 地址（含 MODEL_ID 双向验证）
 * @param  dev       设备句柄
 * @param  new_addr  新地址（8-bit 偶数格式，如 0x54）
 * @note   流程：写 0x88=0x00 → 当前地址 probe → SetDeviceAddress
 *         → 同步 I2cDevAddr → 新地址 probe 复验
 * @note   VL53L0X_SetDeviceAddress 只写硬件寄存器 0x8A，不会更新
 *         dev->I2cDevAddr，必须手动同步，否则后续通信全部失败
 */
VL53L0X_Error vl53l0x_addr_set(VL53L0X_Dev_t *dev, uint8_t new_addr)
{
    VL53L0X_Error Status;

    if (new_addr == dev->I2cDevAddr)
        return VL53L0X_ERROR_NONE;   /* 已在目标地址，无需切换 */

    /* 1) 切到 I2C 标准模式（与 ST 官方多传感器例程一致） */
    Status = VL53L0X_WrByte(dev, VL53L0X_REG_I2C_STD_MODE, 0x00);
    if (Status != VL53L0X_ERROR_NONE)
        return Status;

    /* 2) 用当前地址确认总线上确实能读到本器件 */
    if (vl53l0x_probe(dev->I2cDevAddr) == 0U)
        return VL53L0X_ERROR_CONTROL_INTERFACE;

    /* 3) 写入新地址（API 内部写寄存器 0x8A = new_addr / 2） */
    Status = VL53L0X_SetDeviceAddress(dev, new_addr);
    if (Status != VL53L0X_ERROR_NONE)
        return Status;

    /* 4) 立即同步软件地址 —— 漏掉这句后续 I2C 全部发往旧地址 */
    dev->I2cDevAddr = new_addr;

    /* 5) 用新地址复验，确认切换真正生效 */
    if (vl53l0x_probe(new_addr) == 0U)
        return VL53L0X_ERROR_CONTROL_INTERFACE;

    return VL53L0X_ERROR_NONE;
}

/*===========================================================================*/
/* 硬件复位                                                                  */
/*===========================================================================*/

/**
 * @brief  XSHUT 断电复位单颗传感器，并把它重新分配到 s->addr
 * @param  s  传感器描述符
 * @note   复位后器件回到默认地址 0x52；由于两颗都不驻留 0x52，
 *         此函数可对任意一颗安全调用，不会误伤另一颗
 */
VL53L0X_Error vl53l0x_hw_reset(VL53L0X_Sensor_t *s)
{
    VL53L0X_XSHUT_LOW(s->xshut_port, s->xshut_pin);
    VL53L0X_DELAY_MS(VL53L0X_XSHUT_HOLD_MS);
    VL53L0X_XSHUT_HIGH(s->xshut_port, s->xshut_pin);
    VL53L0X_DELAY_MS(VL53L0X_BOOT_MS);

    /* 复位后器件必定回到默认地址 —— 真实同步软硬件，而不是只改软件字段 */
    s->dev.I2cDevAddr = VL53L0X_ADDR_DEFAULT;

    if (vl53l0x_probe(VL53L0X_ADDR_DEFAULT) == 0U)
        return VL53L0X_ERROR_CONTROL_INTERFACE;

    /* 改到分配的地址（此时另一颗不在 0x52，事务只会命中本颗） */
    return vl53l0x_addr_set(&s->dev, s->addr);
}

/*===========================================================================*/
/* 模式寄存器配置（连续/单次共用）                                            */
/*===========================================================================*/

/**
 * @brief  写入模式相关的 limits / 时间预算 / VCSEL 周期
 * @note   不改变 DeviceMode，不动 XSHUT —— 可安全用于已上电在线的器件
 */
static VL53L0X_Error vl53l0x_write_mode_regs(VL53L0X_Dev_t *dev, uint8_t mode)
{
    VL53L0X_Error Status;

    /* Limit Check 使能 */
    Status = VL53L0X_SetLimitCheckEnable(dev,
                VL53L0X_CHECKENABLE_SIGMA_FINAL_RANGE, 1);
    if (Status != VL53L0X_ERROR_NONE) return Status;
    VL53L0X_DELAY_MS(2);

    Status = VL53L0X_SetLimitCheckEnable(dev,
                VL53L0X_CHECKENABLE_SIGNAL_RATE_FINAL_RANGE, 1);
    if (Status != VL53L0X_ERROR_NONE) return Status;
    VL53L0X_DELAY_MS(2);

    /* Limit Check 阈值 */
    Status = VL53L0X_SetLimitCheckValue(dev,
                VL53L0X_CHECKENABLE_SIGMA_FINAL_RANGE, Mode_data[mode].sigmaLimit);
    if (Status != VL53L0X_ERROR_NONE) return Status;
    VL53L0X_DELAY_MS(2);

    Status = VL53L0X_SetLimitCheckValue(dev,
                VL53L0X_CHECKENABLE_SIGNAL_RATE_FINAL_RANGE, Mode_data[mode].signalLimit);
    if (Status != VL53L0X_ERROR_NONE) return Status;
    VL53L0X_DELAY_MS(2);

    /* 测量时间预算 */
    Status = VL53L0X_SetMeasurementTimingBudgetMicroSeconds(dev,
                Mode_data[mode].timingBudget);
    if (Status != VL53L0X_ERROR_NONE) return Status;
    VL53L0X_DELAY_MS(2);

    /* VCSEL 脉冲周期 */
    Status = VL53L0X_SetVcselPulsePeriod(dev, VL53L0X_VCSEL_PERIOD_PRE_RANGE,
                Mode_data[mode].preRangeVcselPeriod);
    if (Status != VL53L0X_ERROR_NONE) return Status;
    VL53L0X_DELAY_MS(2);

    Status = VL53L0X_SetVcselPulsePeriod(dev, VL53L0X_VCSEL_PERIOD_FINAL_RANGE,
                Mode_data[mode].finalRangeVcselPeriod);
    if (Status != VL53L0X_ERROR_NONE) return Status;

    return VL53L0X_ERROR_NONE;
}

/*===========================================================================*/
/* 偏移校准                                                                  */
/*===========================================================================*/

/**
 * @brief  偏移校准：对已知距离的目标测量，计算并应用距离偏移
 * @param  s                传感器描述符
 * @param  cal_distance_mm  参考距离 (mm)，目标须准确放置在该距离处
 * @param  offset_um_out    输出：计算出的偏移 (µm)，可固化后使用
 * @note   调用前需完成 DataInit / StaticInit；内部自行配置单次测量并
 *         取 5 次平均，结果已自动应用到器件（本函数返回后即可用）
 * @note   校准条件：白色/灰卡目标、环境光弱、无其他反射物、传感器已预热
 */
VL53L0X_Error vl53l0x_calibrate_offset(VL53L0X_Sensor_t *s,
                                       uint16_t cal_distance_mm,
                                       int32_t *offset_um_out)
{
    if (cal_distance_mm == 0U || offset_um_out == NULL)
        return VL53L0X_ERROR_INVALID_PARAMS;

    return VL53L0X_PerformOffsetCalibration(&s->dev,
                (FixPoint1616_t)cal_distance_mm << 16,
                offset_um_out);
}

/**
 * @brief  串扰校准：对已知距离的目标测量，计算并应用串扰补偿速率
 * @param  s                传感器描述符
 * @param  cal_distance_mm  参考距离 (mm)，目标须准确放置在该距离处
 * @param  xtalk_rate_out   输出：补偿速率 (FixPoint1616)
 * @note   调用前需完成 DataInit / StaticInit。用于消除保护玻璃/亚克力罩
 *         反射造成的串扰（表现为距离越远偏差越大），结果已自动使能并应用
 * @note   校准条件：17% 反射率灰卡、600mm 距离、环境光弱、无其他反射物
 */
VL53L0X_Error vl53l0x_calibrate_xtalk(VL53L0X_Sensor_t *s,
                                      uint16_t cal_distance_mm,
                                      FixPoint1616_t *xtalk_rate_out)
{
    if (cal_distance_mm == 0U || xtalk_rate_out == NULL)
        return VL53L0X_ERROR_INVALID_PARAMS;

    return VL53L0X_PerformXTalkCalibration(&s->dev,
                (FixPoint1616_t)cal_distance_mm << 16,
                xtalk_rate_out);
}

/*===========================================================================*/
/* 单颗连续测量配置                                                          */
/*===========================================================================*/

/**
 * @brief  对单颗已上电、已分配地址的传感器做完整连续测量配置
 * @param  s     传感器描述符
 * @param  mode  测量模式 (0~3)
 * @note   全程不碰 XSHUT —— 地址分配由 vl53l0x_start_dual 统一负责，
 *         此处若再做硬件复位会把器件打回 0x52 造成地址冲突
 */
static VL53L0X_Error vl53l0x_configure_continuous(VL53L0X_Sensor_t *s, uint8_t mode)
{
    VL53L0X_Error Status;
    uint8_t  VhvSettings;
    uint8_t  PhaseCal;
    uint32_t refSpadCount;
    uint8_t  isApertureSpads;
    uint32_t inter_meas_ms;

    if (mode > VL53L0X_MODE_HIGH_SPEED)
        mode = VL53L0X_MODE_DEFAULT;

    /* 数据初始化（旧实现经 vl53l0x_reset 间接调用，此处必须显式执行） */
    Status = VL53L0X_DataInit(&s->dev);
    if (Status != VL53L0X_ERROR_NONE) return Status;

    /* 静态初始化 */
    Status = VL53L0X_StaticInit(&s->dev);
    if (Status != VL53L0X_ERROR_NONE) return Status;

    /* 参考校准 */
    Status = VL53L0X_PerformRefCalibration(&s->dev, &VhvSettings, &PhaseCal);
    if (Status != VL53L0X_ERROR_NONE) return Status;
    VL53L0X_DELAY_MS(2);

    /* SPAD 管理 */
    Status = VL53L0X_PerformRefSpadManagement(&s->dev, &refSpadCount, &isApertureSpads);
    if (Status != VL53L0X_ERROR_NONE) return Status;
    VL53L0X_DELAY_MS(2);

#if (VL53L0X_CALIBRATE_MODE == 1)
    /* 偏移校准：对参考距离处目标校准，结果自动应用并输出供固化 */
    {
        int32_t off_um = 0;
        Status = vl53l0x_calibrate_offset(s, VL53L0X_CALIBRATE_DISTANCE_MM, &off_um);
        if (Status != VL53L0X_ERROR_NONE) return Status;
        g_cal_offset[s->index] = off_um;
    }
#elif (VL53L0X_CALIBRATE_MODE == 2)
    /* 串扰校准：先应用已固化的偏移值（ST 建议先完成偏移校准再校串扰，
       否则偏移误差会被误算进串扰补偿），再对参考距离目标执行校准 */
    if (s->offset_um != 0) {
        Status = VL53L0X_SetOffsetCalibrationDataMicroMeter(&s->dev, s->offset_um);
        if (Status != VL53L0X_ERROR_NONE) return Status;
    }
    {
        FixPoint1616_t rate = 0;
        Status = vl53l0x_calibrate_xtalk(s, VL53L0X_XTALK_CAL_DISTANCE_MM, &rate);
        if (Status != VL53L0X_ERROR_NONE) return Status;
        g_cal_xtalk[s->index] = rate;
    }
#else
    /* 正常模式：应用固化的偏移与串扰校准值 */
    if (s->offset_um != 0) {
        Status = VL53L0X_SetOffsetCalibrationDataMicroMeter(&s->dev, s->offset_um);
        if (Status != VL53L0X_ERROR_NONE) return Status;
        VL53L0X_DELAY_MS(2);
    }

    if (s->xtalk_rate != 0) {
        Status = VL53L0X_SetXTalkCompensationRateMegaCps(&s->dev, s->xtalk_rate);
        if (Status != VL53L0X_ERROR_NONE) return Status;
        Status = VL53L0X_SetXTalkCompensationEnable(&s->dev, 1);
        if (Status != VL53L0X_ERROR_NONE) return Status;
        VL53L0X_DELAY_MS(2);
    }
#endif

    /* 连续测距模式 */
    Status = VL53L0X_SetDeviceMode(&s->dev, VL53L0X_DEVICEMODE_CONTINUOUS_RANGING);
    if (Status != VL53L0X_ERROR_NONE) return Status;
    VL53L0X_DELAY_MS(2);

    /* limits / 时间预算 / VCSEL */
    Status = vl53l0x_write_mode_regs(&s->dev, mode);
    if (Status != VL53L0X_ERROR_NONE) return Status;

    /* 测量间隔：timingBudget 单位为微秒，此处接口要毫秒。
       旧实现直接把 33000(µs) 当毫秒传入，导致实际间隔约 33 秒 */
    inter_meas_ms = Mode_data[mode].timingBudget / 1000U;
    if (inter_meas_ms == 0U) inter_meas_ms = 1U;
    Status = VL53L0X_SetInterMeasurementPeriodMilliSeconds(&s->dev, inter_meas_ms);
    if (Status != VL53L0X_ERROR_NONE) return Status;
    VL53L0X_DELAY_MS(2);

    /* 顺序不可交换：StopMeasurement 内部会清掉中断配置，
       必须在其之后配置 GPIO 中断，否则中断永远不会来 */
    Status = VL53L0X_StopMeasurement(&s->dev);
    if (Status != VL53L0X_ERROR_NONE) return Status;
    VL53L0X_DELAY_MS(2);

    /* GPIO 中断：新测量就绪 → INT 上升沿 → EXTI（与 CubeMX IT_RISING 匹配） */
    Status = VL53L0X_SetGpioConfig(&s->dev, 0,
                VL53L0X_DEVICEMODE_CONTINUOUS_RANGING,
                VL53L0X_GPIOFUNCTIONALITY_NEW_MEASURE_READY,
                VL53L0X_INTERRUPTPOLARITY_HIGH);
    if (Status != VL53L0X_ERROR_NONE) return Status;
    VL53L0X_DELAY_MS(2);

    Status = VL53L0X_ClearInterruptMask(&s->dev, 0);
    if (Status != VL53L0X_ERROR_NONE) return Status;

    return VL53L0X_ERROR_NONE;
}

/*===========================================================================*/
/* 双传感器启动                                                              */
/*===========================================================================*/

/**
 * @brief  双传感器有序启动总入口
 * @param  s1/s2  两颗传感器描述符
 * @param  mode   测量模式 (0~3)
 * @note   时序：两颗一起拉低 → 释放 TOF1 并改到 0x54 → 释放 TOF2 并改到 0x56
 *         → 各自完整配置 → 最后统一开跑
 *         每一步都严格遵守"先释放的先改走"，避免地址冲突
 */
VL53L0X_Error vl53l0x_start_dual(VL53L0X_Sensor_t *s1, VL53L0X_Sensor_t *s2,
                                 uint8_t mode)
{
    VL53L0X_Error Status;

    /* 0) 两颗一起断电复位：保证无论之前处于什么状态，进入序列时总线干净 */
    VL53L0X_XSHUT_LOW(s1->xshut_port, s1->xshut_pin);
    VL53L0X_XSHUT_LOW(s2->xshut_port, s2->xshut_pin);
    VL53L0X_DELAY_MS(VL53L0X_XSHUT_HOLD_MS);

    /* 1) 先释放 TOF1 —— 此刻它是总线上唯一的 0x52，改地址只会命中它 */
    Status = vl53l0x_hw_reset(s1);
    if (Status != VL53L0X_ERROR_NONE) return Status;

    /* 2) 再释放 TOF2 —— TOF1 已离开 0x52，它独占默认地址后再改到自己的地址 */
    Status = vl53l0x_hw_reset(s2);
    if (Status != VL53L0X_ERROR_NONE) return Status;

    /* 3) 地址互不冲突，两颗各自完整配置 */
    Status = vl53l0x_configure_continuous(s1, mode);
    if (Status != VL53L0X_ERROR_NONE) return Status;

    Status = vl53l0x_configure_continuous(s2, mode);
    if (Status != VL53L0X_ERROR_NONE) return Status;

    /* 4) 两颗都就绪后才统一开跑 */
    Status = VL53L0X_StartMeasurement(&s1->dev);
    if (Status != VL53L0X_ERROR_NONE) return Status;

    Status = VL53L0X_StartMeasurement(&s2->dev);
    if (Status != VL53L0X_ERROR_NONE) return Status;

    return VL53L0X_ERROR_NONE;
}

/*===========================================================================*/
/* 数据读取                                                                  */
/*===========================================================================*/

/**
 * @brief  任务上下文读取单颗测距数据 + 清中断
 * @param  s  传感器描述符
 * @note   必须在任务上下文调用（内部为阻塞 I2C），不可在 ISR 中调用
 * @note   输出前做有效性判断与偏置修正，无效时距离填 VL53L0X_DISTANCE_INVALID
 * @note   无论读取成败都必须清中断：连续模式下 INT 为电平型，
 *         一旦漏清，该颗将永远不再产生上升沿，彻底静默
 */
VL53L0X_Error vl53l0x_read_one(VL53L0X_Sensor_t *s)
{
    VL53L0X_Error Status;
    VL53L0X_RangingMeasurementData_t data;
    uint16_t distance;

    Status = VL53L0X_GetRangingMeasurementData(&s->dev, &data);

    if (Status == VL53L0X_ERROR_NONE) {
        distance = data.RangeMilliMeter;

        /* 调试观测: 保留滤波前原始值(被拦下的鬼影也在这里可见) */
        g_tof_last_raw_mm[s->index]     = data.RangeMilliMeter;
        g_tof_last_raw_status[s->index] = (uint8_t)data.RangeStatus;

        /* 有效性判断 —— 四重防线，任一条命中即判无效：
         * 1) RangeStatus != 0：超量程时相位失败/信号弱，读数会"混叠"跳回
         *    一个较小的假值（如 300/500），只比较距离大小拦不住，必须靠状态位
         * 2) 回波信号强度低于下限：超量程回波极弱，即使状态位漏报也能在此拦下
         * 3) 修正前的原始值超过 (量程上限 + 偏置)：直接判定超量程
         * 4) 修正前的原始值低于 (量程下限 + 偏置)：实测超量程会偶发误报
         *    10~30mm 鬼影小值（状态位/信号强度都可能正常），一并按无效处理
         * 通过全部判断后扣除偏置输出 */
        if (data.RangeStatus != 0U ||
            data.SignalRateRtnMegaCps < VL53L0X_SIGNAL_RATE_MIN ||
            distance > (VL53L0X_DISTANCE_MAX_MM + VL53L0X_DISTANCE_OFFSET_MM) ||
            distance < (VL53L0X_DISTANCE_MIN_MM + VL53L0X_DISTANCE_OFFSET_MM)) {
            distance = VL53L0X_DISTANCE_INVALID;
        } else if (distance > VL53L0X_DISTANCE_OFFSET_MM) {
            distance -= VL53L0X_DISTANCE_OFFSET_MM;
        } else {
            distance = 0U;
        }

        s->meas.distance_mm  = distance;
        s->meas.range_status = (uint8_t)data.RangeStatus;
        s->meas.signal_rate  = data.SignalRateRtnMegaCps;
        s->meas.update_cnt++;
    }

    /* 清中断必须在两种路径下都执行 */
    (void)VL53L0X_ClearInterruptMask(&s->dev, 0);

    return Status;
}

/*===========================================================================*/
/* 中断丢失恢复                                                              */
/*===========================================================================*/

/**
 * @brief  中断丢失恢复：INT 引脚仍为高电平时补读数据并补清中断
 * @param  s  传感器描述符
 * @retval VL53L0X_ERROR_NONE  INT 已为低（无异常）或恢复成功
 * @note   用于任务等待标志超时后的自愈。若某次 I2C 通信失败导致
 *         ClearInterruptMask 未生效，INT 会停留在高电平，而 EXTI 是
 *         上升沿触发，将永远不再产生中断 —— 必须主动补清才能恢复
 */
VL53L0X_Error vl53l0x_recover_stuck(VL53L0X_Sensor_t *s)
{
    /* INT 仍为高电平 → 上次中断状态没被清除干净（多为 I2C 偶发失败） */
    if (HAL_GPIO_ReadPin(s->int_port, s->int_pin) == GPIO_PIN_SET) {
        return vl53l0x_read_one(s);
    }

    return VL53L0X_ERROR_NONE;
}
