/**
 * @file    vl53l0x_app.h
 * @brief   VL53L0X 双传感器应用层头文件
 *          提供多实例描述符、地址分配、双颗连续测距启动与数据读取
 *
 * @note    输出方式：不使用串口 printf（printf 重定向未启用）。
 *          测量结果维护在各 VL53L0X_Sensor_t.meas 中，由上层任务读取并发布。
 */

#ifndef __VL53L0X_APP_H
#define __VL53L0X_APP_H

#include "vl53l0x_api.h"
#include "vl53l0x_platform.h"
#include "vl53l0x_port.h"    /* 提供 GPIO_TypeDef（经 main.h）与引脚/地址宏 */

#ifdef __cplusplus
extern "C" {
#endif

/*===========================================================================*/
/* 测量模式宏                                                                */
/*===========================================================================*/
#define VL53L0X_MODE_DEFAULT        0   /* 默认模式       */
#define VL53L0X_MODE_HIGH_ACCURACY  1   /* 高精度模式     */
#define VL53L0X_MODE_LONG_RANGE     2   /* 长距离模式     */
#define VL53L0X_MODE_HIGH_SPEED     3   /* 高速模式       */

/*===========================================================================*/
/* 传感器索引（数量 VL53L0X_COUNT 由 vl53l0x_port.h 定义）                    */
/*===========================================================================*/
#define VL53L0X_TOF1                0U
#define VL53L0X_TOF2                1U

/*===========================================================================*/
/* 距离数据处理参数                                                          */
/*===========================================================================*/

/** @brief 距离偏置修正：本模块实测读数比真实距离大约 20mm，输出时扣除 */
#define VL53L0X_DISTANCE_OFFSET_MM   20U

/** @brief 有效量程上限 (mm)：修正后超过此值视为无效 */
#define VL53L0X_DISTANCE_MAX_MM      700U

/** @brief 有效量程下限 (mm)：修正后低于此值同样视为无效。
 *         实测超量程时偶发误报 10~30mm 鬼影小值, 会被误当作"真的靠近",
 *         过滤后统一按"量程外(未识别)"处理 */
#define VL53L0X_DISTANCE_MIN_MM      150U

/** @brief 无效距离标志值（超量程、信号弱、相位失败时输出该值） */
#define VL53L0X_DISTANCE_INVALID     0xFFFFU

/** @brief 回波信号强度下限 (FixPoint1616，单位 Mcps = 0.05)
 *  @note  超量程时回波极弱，即使 RangeStatus 漏报、读数跳回小值，
 *         信号强度也会显著低于正常测量。正常目标被误判为无效时调小此值；
 *         设为 0 可禁用该判断 */
#define VL53L0X_SIGNAL_RATE_MIN      ((FixPoint1616_t)(0.05 * 65536))

/*===========================================================================*/
/* 偏移校准                                                                  */
/*===========================================================================*/

/** @brief 校准模式：
 *         0 = 正常运行（启动时应用下方固化的校准值）
 *         1 = 偏移校准（目标准确放在 100mm 处）
 *         2 = 串扰校准（目标准确放在 600mm 处；越远偏差越大时使用）
 *         校准结果分别从 g_cal_offset[] / g_cal_xtalk[] 读出，
 *         填入下方固化值后把本宏置回 0 正常使用 */
#define VL53L0X_CALIBRATE_MODE           0

/** @brief 偏移校准参考距离 (mm)（ST 推荐 100mm） */
#define VL53L0X_CALIBRATE_DISTANCE_MM    100U

/** @brief 串扰校准参考距离 (mm)（ST 推荐 600mm） */
#define VL53L0X_XTALK_CAL_DISTANCE_MM    600U

/** @brief 固化偏移值 (µm)：偏移校准后填入。
 *         例：-20000 表示读数偏大 20mm，会被自动扣除 */
#define VL53L0X_OFFSET_TOF1_UM   0
#define VL53L0X_OFFSET_TOF2_UM   0

/** @brief 固化串扰补偿速率 (FixPoint1616)：串扰校准后填入。
 *         模块带保护玻璃/亚克力罩时必须补偿，否则距离越远偏差越大 */
#define VL53L0X_XTALK_TOF1_RATE  0
#define VL53L0X_XTALK_TOF2_RATE  0

/** @brief 校准结果输出（仅对应校准模式下写入，供调试器读取固化） */
extern volatile int32_t  g_cal_offset[VL53L0X_COUNT];   /* 偏移 (µm)            */
extern volatile uint32_t g_cal_xtalk[VL53L0X_COUNT];    /* 串扰速率 (FixPoint1616) */

/*===========================================================================*/
/* 模式配置结构体                                                            */
/*===========================================================================*/
typedef struct {
    FixPoint1616_t signalLimit;          /* 信号阈值                    */
    FixPoint1616_t sigmaLimit;           /* Sigma 阈值                  */
    uint32_t       timingBudget;         /* 测量时间预算 (微秒)          */
    uint8_t        preRangeVcselPeriod;  /* 预范围 VCSEL 周期           */
    uint8_t        finalRangeVcselPeriod;/* 最终范围 VCSEL 周期          */
} VL53L0X_ModeConfig_t;

/*===========================================================================*/
/* 传感器描述符（含配置、句柄与最新测量结果） */
/*===========================================================================*/
/** @brief 单颗传感器的测量结果 */
typedef struct {
    uint16_t distance_mm;    /* 最新距离 (mm)，已扣偏置；0xFFFF = 无效 */
    uint8_t  range_status;   /* 测量状态，0 = 有效              */
    uint32_t update_cnt;     /* 数据更新计数                    */
    FixPoint1616_t signal_rate;  /* 回波信号强度 (Mcps, 16.16 定点)。
                                    实测调参用：观察 700mm 内与量程边缘
                                    的差异，用于确定 VL53L0X_SIGNAL_RATE_MIN */
} VL53L0X_Measurement_t;

typedef struct {
    VL53L0X_Dev_t dev;            /* ST API 设备句柄                 */
    uint8_t       index;          /* 0 = TOF1, 1 = TOF2              */
    GPIO_TypeDef *xshut_port;     /* XSHUT 端口                      */
    uint16_t      xshut_pin;      /* XSHUT 引脚                      */
    GPIO_TypeDef *int_port;       /* INT 端口（ISR 分流 + 恢复检查）  */
    uint16_t      int_pin;        /* INT 引脚                        */
    uint8_t       addr;           /* 上电后应处的 I2C 8-bit 地址      */
    int32_t       offset_um;      /* 固化偏移校准值 (µm)，0 = 未校准  */
    FixPoint1616_t xtalk_rate;    /* 固化串扰补偿速率，0 = 未补偿     */
    volatile VL53L0X_Measurement_t meas;  /* 最新测量结果（供上层发布） */
} VL53L0X_Sensor_t;

/*===========================================================================*/
/* 其它全局变量                                                              */
/*===========================================================================*/
extern VL53L0X_Sensor_t        vl53l0x_sensors[VL53L0X_COUNT]; /* 传感器描述符表 */
extern const VL53L0X_ModeConfig_t Mode_data[];                 /* 4 种模式参数   */

/** @brief 调试观测: 每颗最近一次"滤波前"的原始读数(含被有效性判断拦下的值)
 *         调试器直接看这两个, 可与 meas.distance_mm 对比定位鬼影 */
extern volatile uint16_t g_tof_last_raw_mm[VL53L0X_COUNT];
extern volatile uint8_t  g_tof_last_raw_status[VL53L0X_COUNT];

/*===========================================================================*/
/* API 函数                                                                  */
/*===========================================================================*/

/** @brief 探测指定 8-bit 地址上是否有 VL53L0X（读 MODEL_ID == 0xEEAA）
 *  @retval 1 = 有器件，0 = 无响应或型号不符 */
uint8_t vl53l0x_probe(uint8_t addr8);

/** @brief 切换设备 I2C 地址（含 MODEL_ID 双向验证，自动同步 I2cDevAddr）
 *  @param  dev       设备句柄
 *  @param  new_addr  新地址（8-bit 偶数格式）
 *  @note   任一步失败都会原样返回 API 错误码 */
VL53L0X_Error vl53l0x_addr_set(VL53L0X_Dev_t *dev, uint8_t new_addr);

/** @brief 硬件复位单颗传感器（XSHUT 断电再上电）并重建其分配地址
 *  @param  s  传感器描述符
 *  @note   复位后器件回到 0x52，函数内部会将其改回 s->addr。
 *          由于两颗都不驻留 0x52，此函数可对任意一颗安全调用 */
VL53L0X_Error vl53l0x_hw_reset(VL53L0X_Sensor_t *s);

/** @brief 双传感器有序启动总入口：分时释放 → 分配地址 → 各自配置 → 统一开跑
 *  @param  s1/s2  两颗传感器描述符
 *  @param  mode   测量模式 (0~3)
 *  @note   成功返回 VL53L0X_ERROR_NONE，失败返回具体 API 错误码 */
VL53L0X_Error vl53l0x_start_dual(VL53L0X_Sensor_t *s1, VL53L0X_Sensor_t *s2,
                                 uint8_t mode);

/** @brief 任务上下文读取单颗测距数据 + 清中断，结果存入 s->meas
 *  @param  s  传感器描述符
 *  @note   无论读取成败都会清中断（INT 为电平型，不清会导致该颗永久静默） */
VL53L0X_Error vl53l0x_read_one(VL53L0X_Sensor_t *s);

/** @brief 中断丢失恢复：INT 引脚仍为高电平时补读数据并补清中断
 *  @param  s  传感器描述符
 *  @retval VL53L0X_ERROR_NONE  INT 已为低（无异常）或恢复成功
 *  @note   用于任务等待标志超时后的自愈。若某次 I2C 通信失败导致
 *          ClearInterruptMask 未生效，INT 会停留在高电平，而 EXTI 是
 *          上升沿触发，将永远不再产生中断 —— 必须主动补清才能恢复 */
VL53L0X_Error vl53l0x_recover_stuck(VL53L0X_Sensor_t *s);

/** @brief 偏移校准：对已知距离的目标测量，计算并应用距离偏移
 *  @param  s                传感器描述符
 *  @param  cal_distance_mm  参考距离 (mm)，目标须准确放置在该距离处
 *  @param  offset_um_out    输出：计算出的偏移 (µm)
 *  @retval VL53L0X_ERROR_NONE 校准成功，偏移已自动应用到器件
 *  @note   需在 StaticInit 之后调用；内部自行配置单次测量并取 5 次平均。
 *          校准结果存于 RAM，掉电丢失，需固化到 VL53L0X_OFFSET_TOFx_UM
 *  @note   校准条件：白色/灰卡目标、环境光弱、无其他反射物、传感器已预热 */
VL53L0X_Error vl53l0x_calibrate_offset(VL53L0X_Sensor_t *s,
                                       uint16_t cal_distance_mm,
                                       int32_t *offset_um_out);

/** @brief 串扰校准：对已知距离的目标测量，计算并应用串扰补偿速率
 *  @param  s                传感器描述符
 *  @param  cal_distance_mm  参考距离 (mm)，目标须准确放置在该距离处
 *  @param  xtalk_rate_out   输出：补偿速率 (FixPoint1616)
 *  @retval VL53L0X_ERROR_NONE 校准成功，补偿已自动使能并应用
 *  @note   需在 StaticInit 之后调用。用于消除保护玻璃/亚克力罩反射造成的
 *         串扰误差（表现为距离越远偏差越大），校准结果存于 RAM 掉电丢失，
 *         需固化到 VL53L0X_XTALK_TOFx_RATE
 *  @note   校准条件：17% 反射率灰卡（可用打印的灰度纸）、600mm 距离、
 *         环境光弱、无其他反射物 */
VL53L0X_Error vl53l0x_calibrate_xtalk(VL53L0X_Sensor_t *s,
                                      uint16_t cal_distance_mm,
                                      FixPoint1616_t *xtalk_rate_out);

#ifdef __cplusplus
}
#endif

#endif /* __VL53L0X_APP_H */
