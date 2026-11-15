/**
 * @file    tinyf_driver.c
 * @brief   TinyF 双路激光测距模块驱动实现
 *
 * 数据路径：
 *   CAN2 RX 中断 -> 按 ID 分流 -> StreamBuffer -> TinyF_Process()
 *   -> 逐字节状态机 -> 回调 / 调试打印
 */

#include "tinyf_driver.h"
#include "BSP_CAN.h"
#include "stream_buffer.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#define DISTANCE_MIN     20     /* 最小有效距离 (mm) */
#define DISTANCE_MAX     4000   /* 最大有效距离 (mm) */
#define CONFIDENCE_MAX   100    /* 最大置信度（0~100） */

/* TinyF 串口帧解析状态（每个传感器一份） */
typedef struct
{
    uint8_t  recv_buf[16];
    uint8_t  index;
    uint8_t  parsing;
    uint8_t  comma_pos;
    uint16_t distance;
    uint8_t  confidence;
    uint8_t  data_ready;
} TinyF_ParserState_t;

/* 两路独立实例 */
static StreamBuffer_t     s_stream_a;
static StreamBuffer_t     s_stream_b;
static TinyF_ParserState_t s_parser_a;
static TinyF_ParserState_t s_parser_b;

static CAN_HandleTypeDef  *s_hcan = NULL;
static TinyF_DataCallback_t s_callback = NULL;
static uint8_t             s_initialized = 0U;

#if TINYF_ACTIVITY_LED
static volatile uint8_t s_led_pending = 0;
static uint8_t  s_led_on = 0;
static uint32_t s_led_on_tick = 0;
#endif

static StreamBuffer_t *StreamForId(uint32_t id)
{
    if (id == TINYF_CAN_ID_A) return &s_stream_a;
    if (id == TINYF_CAN_ID_B) return &s_stream_b;
    return NULL;
}

static TinyF_ParserState_t *ParserForId(uint32_t id)
{
    if (id == TINYF_CAN_ID_A) return &s_parser_a;
    if (id == TINYF_CAN_ID_B) return &s_parser_b;
    return NULL;
}

static void Parser_Init(TinyF_ParserState_t *p)
{
    memset(p, 0, sizeof(*p));
}

static void Parser_PushByte(TinyF_ParserState_t *p, uint8_t RXdata)
{
    /* 防溢出：如果缓冲区满则重置状态机 */
    if (p->index >= sizeof(p->recv_buf))
    {
        p->index = 0;
        p->parsing = 0;
        p->comma_pos = 0;
        return;
    }

    p->recv_buf[p->index++] = RXdata;

    switch (p->parsing)
    {
        case 0: /* 等待帧头 0x20（空格） */
            if (RXdata == 0x20)
            {
                p->parsing = 1;
                p->index = 1;
            }
            else
            {
                p->index = 0;
            }
            break;

        case 1: /* 解析距离值 */
            if (RXdata == 0x2C) /* 逗号 */
            {
                p->parsing = 2;
                p->comma_pos = p->index - 1;
            }
            break;

        case 2: /* 检查分隔符 0x20（空格） */
            if (RXdata == 0x20)
            {
                p->parsing = 3;
            }
            else
            {
                p->parsing = 0;
                p->index = 0;
                p->comma_pos = 0;
            }
            break;

        case 3: /* 解析置信度，遇到 0x0A 表示一帧结束 */
            if (RXdata == 0x0A)
            {
                uint8_t dist_len = p->comma_pos - 1;
                if (dist_len > 5) dist_len = 5;

                char dist_str[6] = {0};
                memcpy(dist_str, &p->recv_buf[1], dist_len);
                dist_str[dist_len] = '\0';

                uint8_t conf_start = p->comma_pos + 2;
                uint8_t conf_len = p->index - conf_start - 1;
                if (conf_len > 3) conf_len = 3;

                char conf_str[4] = {0};
                memcpy(conf_str, &p->recv_buf[conf_start], conf_len);
                conf_str[conf_len] = '\0';

                p->distance   = atoi(dist_str);
                p->confidence = atoi(conf_str);

                if ((p->distance < DISTANCE_MIN) ||
                    (p->distance > DISTANCE_MAX) ||
                    (p->confidence > CONFIDENCE_MAX))
                {
                    p->distance   = 0;
                    p->confidence = 0;
                }

                p->data_ready = 1;

                p->index = 0;
                p->parsing = 0;
                p->comma_pos = 0;
            }
            break;

        default:
            p->parsing = 0;
            p->index = 0;
            p->comma_pos = 0;
            break;
    }
}

/**
 * @brief  BSP_CAN 原始帧监听器(CAN2 中断上下文)
 * @note   只把 payload 按 ID 压入对应字节流, 解析在 TinyF_Process() 中完成
 */
static void TinyF_CanRxListener(CAN_HandleTypeDef *hcan, uint32_t id,
                                const uint8_t *data, uint8_t len)
{
    StreamBuffer_t *stream;

    if ((s_hcan == NULL) || (hcan != s_hcan) || (data == NULL) || (len == 0U))
    {
        return;
    }

    stream = StreamForId(id);
    if (stream == NULL)
    {
        return;
    }

    Stream_PushFromISR(stream, data, len);

#if TINYF_ACTIVITY_LED
    s_led_pending = 1;
#endif
}

void TinyF_Init(CAN_HandleTypeDef *hcan)
{
    if ((hcan == NULL) || (s_initialized != 0U))
    {
        return;
    }

    s_hcan = hcan;

    Stream_Init(&s_stream_a);
    Stream_Init(&s_stream_b);
    Parser_Init(&s_parser_a);
    Parser_Init(&s_parser_b);

    /* CAN2 的滤波器配置/启动由 BSP_CAN 的 CAN_Start() 负责,
       这里只注册原始帧监听器(须在 CAN_Start() 之前) */
    CAN_AddRxListener(TinyF_CanRxListener);
    s_initialized = 1U;

#if TINYF_DEBUG_PRINT
    printf("TinyF ready: id_a=%u, id_b=%u\r\n",
           (unsigned)TINYF_CAN_ID_A, (unsigned)TINYF_CAN_ID_B);
#endif
}

void TinyF_SetCallback(TinyF_DataCallback_t callback)
{
    s_callback = callback;
}

void TinyF_Process(void)
{
    uint8_t byte;
    uint32_t budget_a = 64u;
    uint32_t budget_b = 64u;

#if TINYF_ACTIVITY_LED
    if (s_led_pending)
    {
        s_led_pending = 0;
        s_led_on = 1;
        s_led_on_tick = HAL_GetTick();
        HAL_GPIO_WritePin(LED_BLUE_GPIO_Port, LED_BLUE_Pin, GPIO_PIN_SET);
    }
    if (s_led_on && ((HAL_GetTick() - s_led_on_tick) >= 300u))
    {
        s_led_on = 0;
        HAL_GPIO_WritePin(LED_BLUE_GPIO_Port, LED_BLUE_Pin, GPIO_PIN_RESET);
    }
#endif

    /* 两路分别逐字节喂给各自的状态机 */
    while ((budget_a > 0u) && Stream_ReadByte(&s_stream_a, &byte))
    {
        budget_a--;
        Parser_PushByte(&s_parser_a, byte);
    }
    while ((budget_b > 0u) && Stream_ReadByte(&s_stream_b, &byte))
    {
        budget_b--;
        Parser_PushByte(&s_parser_b, byte);
    }

    /* 取走本轮的解析结果 */
    {
        uint8_t a_ready = s_parser_a.data_ready;
        uint8_t b_ready = s_parser_b.data_ready;

        if (a_ready && (s_callback != NULL))
        {
            s_callback(TINYF_CAN_ID_A, s_parser_a.distance, s_parser_a.confidence);
        }
        if (b_ready && (s_callback != NULL))
        {
            s_callback(TINYF_CAN_ID_B, s_parser_b.distance, s_parser_b.confidence);
        }

#if TINYF_DEBUG_PRINT
        if (a_ready || b_ready)
        {
            printf("distance_a:%d, confidence_a:%d, distance_b:%d, confidence_b:%d\r\n",
                   s_parser_a.distance, s_parser_a.confidence,
                   s_parser_b.distance, s_parser_b.confidence);
        }
#endif

        s_parser_a.data_ready = 0;
        s_parser_b.data_ready = 0;
    }
}

uint16_t TinyF_GetDistance(uint32_t sensor_id)
{
    TinyF_ParserState_t *p = ParserForId(sensor_id);
    return (p != NULL) ? p->distance : 0u;
}

uint8_t TinyF_GetConfidence(uint32_t sensor_id)
{
    TinyF_ParserState_t *p = ParserForId(sensor_id);
    return (p != NULL) ? p->confidence : 0u;
}

uint32_t TinyF_GetDropCount(uint32_t sensor_id)
{
    StreamBuffer_t *stream = StreamForId(sensor_id);
    return (stream != NULL) ? Stream_GetDropCount(stream) : 0u;
}
