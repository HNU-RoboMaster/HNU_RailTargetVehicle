/*
 * 测距任务: TinyF 双路 CAN 激光测距 → 端点判定/失效检测 → 发布 ranging_fdb
 *
 * 数据流: CAN2 RX 中断 → BSP_CAN 原始帧监听器 → TinyF 字节流/解析 →
 *         tinyf_on_frame 回调(缓存 + 帧计数) → 本任务 10ms 轮询 →
 *         更新 ranging_state_t → pub_push("ranging_fdb") → 主控/蓝牙消费
 *
 * 传感器映射: ID B(TINYF_CAN_ID_B) = 车头/left,
 *             ID A(TINYF_CAN_ID_A) = 车尾/right
 *
 * 有效性判定: 距离非 0 且置信度 >= RANGING_CONFIDENCE_MIN(50%),
 *             否则按无效(RANGING_DISTANCE_INVALID)处理并清零端点
 *
 * 失效安全: 300ms 无新测距帧 → 该侧 alive=0 →
 *           Ranging_AutomaticReady=false → 自动模式急停
 */

#include "ranging_task.h"

#include <string.h>

#include "Indicator/indicator.h"
#include "can.h"
#include "cmsis_os2.h"
#include "drv_msg.h"
#include "main.h"
#include "tinyf_driver.h"

/* 传感器数量与索引 */
#define RANGING_SENSOR_COUNT       2U
#define RANGING_SENSOR_LEFT        0U   /* 车头 */
#define RANGING_SENSOR_RIGHT       1U   /* 车尾 */

/* 实车映射: A = 车尾/right, B = 车头/left(2026-11-15 实车确认 A/B 与车头车尾相反) */
#define TINYF_ID_FOR_LEFT          TINYF_CAN_ID_B
#define TINYF_ID_FOR_RIGHT         TINYF_CAN_ID_A

/* 置信度门限(%): 低于该值视为本次测量无效 */
#define RANGING_CONFIDENCE_MIN     50U

/* 无效距离标志值 */
#define RANGING_DISTANCE_INVALID   0xFFFFU

/* 轮询周期: 消费 CAN 字节流并检查新帧, 10ms 对应约 100Hz */
#define RANGING_POLL_PERIOD_MS     10U

static publisher_t *pub_rng;
static ranging_state_t s_rng;

/* TinyF 回调写入的最近一帧数据(同一任务上下文读写) */
static uint32_t s_update_cnt[RANGING_SENSOR_COUNT];
static uint16_t s_distance_mm[RANGING_SENSOR_COUNT];
static uint8_t s_confidence[RANGING_SENSOR_COUNT];
static uint32_t s_last_update_cnt[RANGING_SENSOR_COUNT];  /* 上次已同步的帧计数 */

/* 调试观测: 最近一次端点置位瞬间的距离 / 累计置位次数 */
volatile uint16_t g_rng_set_mm[RANGING_SENSOR_COUNT];
volatile uint32_t g_rng_set_count[RANGING_SENSOR_COUNT];

/*---------------------------------------------------------------------------*/
/* 内部辅助                                                                  */
/*---------------------------------------------------------------------------*/

/**
 * @brief CAN ID → 传感器索引
 * @retval -1 不是 TinyF 模块的 ID
 */
static int8_t tinyf_sensor_from_id(uint32_t sensor_id)
{
    if (sensor_id == TINYF_ID_FOR_LEFT)
        return (int8_t)RANGING_SENSOR_LEFT;
    if (sensor_id == TINYF_ID_FOR_RIGHT)
        return (int8_t)RANGING_SENSOR_RIGHT;
    return -1;
}

/**
 * @brief TinyF 解析完成回调(任务上下文, 由 TinyF_Process 触发)
 * @param sensor_id   CAN ID
 * @param distance_mm 距离(mm), 0 = 驱动判定无效
 * @param confidence  置信度 0~100
 */
static void tinyf_on_frame(uint32_t sensor_id, uint16_t distance_mm,
                           uint8_t confidence)
{
    const int8_t sensor = tinyf_sensor_from_id(sensor_id);

    if ((sensor < 0) || ((uint8_t)sensor >= RANGING_SENSOR_COUNT))
        return;

    s_distance_mm[(uint8_t)sensor] = distance_mm;
    s_confidence[(uint8_t)sensor]  = confidence;
    s_update_cnt[(uint8_t)sensor]++;
}

/**
 * @brief 端点判定(距离阈值 + 迟滞, 无多帧确认)
 * @param mm       距离(mm), RANGING_DISTANCE_INVALID = 无效
 * @param previous 上一次的端点标志(迟滞区保持)
 * @return 新的端点标志
 * @note  无效读数直接清零端点——长轨中段读不到墙就是"正常行驶"状态;
 *        ENTER < mm <= EXIT 迟滞区保持原值; > EXIT 单次清除
 */
static uint8_t endpoint_from_mm(uint16_t mm, uint8_t previous)
{
    if (mm == RANGING_DISTANCE_INVALID)
        return 0U;

    if (mm <= TOF_ENDPOINT_ENTER_MM)
        return 1U;

    if (mm > TOF_ENDPOINT_EXIT_MM)
        return 0U;

    return previous;
}

/**
 * @brief 该侧有新测量数据时同步到发布状态
 * @param sensor 传感器索引(0=left, 1=right)
 * @param now    当前 tick
 */
static void side_sync(uint8_t sensor, uint32_t now)
{
    const uint8_t valid = (uint8_t)((s_distance_mm[sensor] != 0U) &&
                                    (s_confidence[sensor] >= RANGING_CONFIDENCE_MIN));
    const uint16_t mm = (valid != 0U) ? s_distance_mm[sensor]
                                      : RANGING_DISTANCE_INVALID;

    if (sensor == RANGING_SENSOR_LEFT)
    {
        const uint8_t was_set = s_rng.left_endpoint;

        s_rng.left_alive        = 1U;
        s_rng.left_update_tick  = now;                  /* 每帧都刷, 含无效帧 */
        s_rng.left_mm           = mm;
        s_rng.left_range_status = (valid != 0U) ? 0U : 1U;
        s_rng.left_valid        = valid;
        s_rng.left_endpoint     = endpoint_from_mm(mm, was_set);

        if ((was_set == 0U) && (s_rng.left_endpoint != 0U))
        {
            g_rng_set_mm[RANGING_SENSOR_LEFT] = mm;
            g_rng_set_count[RANGING_SENSOR_LEFT]++;
        }
    }
    else
    {
        const uint8_t was_set = s_rng.right_endpoint;

        s_rng.right_alive        = 1U;
        s_rng.right_update_tick  = now;
        s_rng.right_mm           = mm;
        s_rng.right_range_status = (valid != 0U) ? 0U : 1U;
        s_rng.right_valid        = valid;
        s_rng.right_endpoint     = endpoint_from_mm(mm, was_set);

        if ((was_set == 0U) && (s_rng.right_endpoint != 0U))
        {
            g_rng_set_mm[RANGING_SENSOR_RIGHT] = mm;
            g_rng_set_count[RANGING_SENSOR_RIGHT]++;
        }
    }
}

/**
 * @brief 该侧收到新帧时同步到发布状态
 */
static void side_handle(uint8_t sensor, uint32_t now)
{
    if (s_update_cnt[sensor] != s_last_update_cnt[sensor])
    {
        s_last_update_cnt[sensor] = s_update_cnt[sensor];
        side_sync(sensor, now);
    }
}

/*---------------------------------------------------------------------------*/
/* 测距任务                                                                  */
/*---------------------------------------------------------------------------*/

void RangingTaskEntry(void *argument)
{
    (void)argument;
    uint32_t now;

    memset(&s_rng, 0, sizeof(s_rng));

    /* 注册发布者(先注册: 启动失败时订阅方也读到全零 = 失效安全) */
    pub_rng = pub_register("ranging_fdb", sizeof(ranging_state_t));
    if (pub_rng == NULL)
    {
        Indicator_FaultLatch();
        configASSERT(0);
    }

    /* TinyF 初始化: main() 中已调用过则直接返回(幂等),
       这里再调用一次保证独立启动, 然后注册测距帧回调 */
    TinyF_Init(&hcan2);
    TinyF_SetCallback(tinyf_on_frame);

    /* alive 保持 0, 收到首帧后置 1; tick 先填当前值作为看门狗计时起点 */
    now = HAL_GetTick();
    s_rng.init_ok = 1U;
    s_rng.left_update_tick = now;
    s_rng.right_update_tick = now;
    (void)pub_push_msg(pub_rng, (void *)&s_rng);

    for (;;)
    {
        /* 消费 CAN 字节流并触发解析回调 */
        TinyF_Process();
        now = HAL_GetTick();

        side_handle(RANGING_SENSOR_LEFT, now);
        side_handle(RANGING_SENSOR_RIGHT, now);

        /* 看门狗: 超时无新帧 → 该侧判死(消费侧 300ms 内急停) */
        if ((now - s_rng.left_update_tick) > RANGING_DATA_TIMEOUT_MS)
        {
            s_rng.left_alive = 0U;
            s_rng.left_valid = 0U;
        }
        if ((now - s_rng.right_update_tick) > RANGING_DATA_TIMEOUT_MS)
        {
            s_rng.right_alive = 0U;
            s_rng.right_valid = 0U;
        }

        /* 发布最新测距状态(含端点判定结果) */
        (void)pub_push_msg(pub_rng, (void *)&s_rng);

        osDelay(RANGING_POLL_PERIOD_MS);
    }
}

/*---------------------------------------------------------------------------*/
/* 就绪判定(纯函数, 消费侧用本地快照调用)                                     */
/*---------------------------------------------------------------------------*/

uint8_t Ranging_AutomaticReady(const ranging_state_t *state, uint32_t now)
{
    if (state == NULL)
        return 0U;

    return (uint8_t)(state->init_ok &&
                     state->left_alive &&
                     state->right_alive &&
                     ((now - state->left_update_tick) <=
                      RANGING_DATA_TIMEOUT_MS) &&
                     ((now - state->right_update_tick) <=
                      RANGING_DATA_TIMEOUT_MS));
}
