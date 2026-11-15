/**
 * @file    stream_buffer.h
 * @brief   CAN 帧 payload -> 字节流的单生产者/单消费者环形缓冲区
 *
 * 每个流水线实例对应一个 CAN ID：
 *   - 初始化：Stream_Init(&stream)（在启动 CAN 接收之前调用）
 *   - 中断里：Stream_PushFromISR(&stream, data, len)
 *   - 主循环：Stream_Available(&stream) / Stream_Read() / Stream_ReadByte()
 *
 * 本模块只负责“按接收顺序拼接字节”，不保留 CAN 帧边界；
 * 帧头/长度/CRC 等由应用层解析器处理。
 */

#ifndef STREAM_BUFFER_H
#define STREAM_BUFFER_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define STREAM_BUFFER_SIZE 4096u    /* 每个实例的缓冲区大小，必须是 2 的幂 */

typedef struct
{
    uint8_t           buf[STREAM_BUFFER_SIZE];
    volatile uint32_t head;         /* 只由中断写 */
    volatile uint32_t tail;         /* 只由主循环写 */
    volatile uint32_t frame_count;  /* 成功入队的 CAN 帧数 */
    volatile uint32_t byte_count;   /* 成功入队的字节数 */
    volatile uint32_t drop_count;   /* 空间不足而整帧丢弃的帧数 */
} StreamBuffer_t;

/**
 * @brief  清空缓冲区并复位统计计数
 */
void Stream_Init(StreamBuffer_t *stream);

/**
 * @brief  在中断上下文把一帧 CAN payload 压入字节流
 * @param  data 数据指针
 * @param  len  长度，1~8 字节（CAN 最大 payload）
 * @retval true  入队成功
 * @retval false 缓冲区空间不足或参数非法（整帧丢弃，不会写入半帧）
 */
bool Stream_PushFromISR(StreamBuffer_t *stream, const uint8_t *data, uint32_t len);

/**
 * @brief  当前可读字节数
 */
uint32_t Stream_Available(StreamBuffer_t *stream);

/**
 * @brief  从字节流读取数据（主循环上下文调用）
 * @retval 实际读取的字节数（0 表示当前无数据）
 */
uint32_t Stream_Read(StreamBuffer_t *stream, uint8_t *dst, uint32_t max_len);

/**
 * @brief  从字节流取出 1 个字节（主循环上下文调用）
 * @retval true  取到 1 字节
 * @retval false 缓冲区为空
 */
bool Stream_ReadByte(StreamBuffer_t *stream, uint8_t *byte);

uint32_t Stream_GetFrameCount(StreamBuffer_t *stream);
uint32_t Stream_GetByteCount(StreamBuffer_t *stream);
uint32_t Stream_GetDropCount(StreamBuffer_t *stream);

#ifdef __cplusplus
}
#endif

#endif /* STREAM_BUFFER_H */
