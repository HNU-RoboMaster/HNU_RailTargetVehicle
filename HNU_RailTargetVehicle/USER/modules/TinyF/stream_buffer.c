/**
 * @file    stream_buffer.c
 * @brief   CAN payload -> 字节流的单生产者/单消费者环形缓冲区（多实例）
 *
 * 并发模型（每个实例独立）：
 *   - 生产者：CAN2 RX 中断，只写 head
 *   - 消费者：主循环，只写 tail
 *   - 单核 Cortex-M4，32 位对齐访问原子；volatile 保证每次都从内存读写，
 *     __DMB() 保证数据写入先于索引更新可见。
 */

#include "stream_buffer.h"
#include "stm32f4xx.h"
#include <string.h>

#define STREAM_BUFFER_MASK (STREAM_BUFFER_SIZE - 1u)

#if (STREAM_BUFFER_SIZE & (STREAM_BUFFER_SIZE - 1u)) != 0u
#error "STREAM_BUFFER_SIZE must be a power of 2"
#endif

void Stream_Init(StreamBuffer_t *stream)
{
    if (stream == NULL)
    {
        return;
    }

    stream->head = 0u;
    stream->tail = 0u;
    stream->frame_count = 0u;
    stream->byte_count  = 0u;
    stream->drop_count  = 0u;
}

bool Stream_PushFromISR(StreamBuffer_t *stream, const uint8_t *data, uint32_t len)
{
    uint32_t head;
    uint32_t used;
    uint32_t pos;
    uint32_t first;

    if ((stream == NULL) || (data == NULL) || (len == 0u) || (len > 8u))
    {
        return false;
    }

    head = stream->head;
    used = head - stream->tail;

    /* 空间不足时整帧丢弃，绝不能写入半帧，否则流里会出现无法定位的脏字节 */
    if ((STREAM_BUFFER_SIZE - used) < len)
    {
        stream->drop_count++;
        return false;
    }

    pos   = head & STREAM_BUFFER_MASK;
    first = STREAM_BUFFER_SIZE - pos;

    if (len <= first)
    {
        memcpy(&stream->buf[pos], data, len);
    }
    else
    {
        memcpy(&stream->buf[pos], data, first);
        memcpy(&stream->buf[0], data + first, len - first);
    }

    __DMB();                    /* 数据写完，再更新 head */
    stream->head = head + len;

    stream->frame_count++;
    stream->byte_count += len;

    return true;
}

uint32_t Stream_Available(StreamBuffer_t *stream)
{
    if (stream == NULL)
    {
        return 0u;
    }

    __DMB();
    return stream->head - stream->tail;
}

uint32_t Stream_Read(StreamBuffer_t *stream, uint8_t *dst, uint32_t max_len)
{
    uint32_t avail;
    uint32_t tail;
    uint32_t pos;
    uint32_t first;

    if ((stream == NULL) || (dst == NULL) || (max_len == 0u))
    {
        return 0u;
    }

    avail = Stream_Available(stream);
    if (max_len > avail)
    {
        max_len = avail;
    }
    if (max_len == 0u)
    {
        return 0u;
    }

    tail  = stream->tail;
    pos   = tail & STREAM_BUFFER_MASK;
    first = STREAM_BUFFER_SIZE - pos;

    if (max_len <= first)
    {
        memcpy(dst, &stream->buf[pos], max_len);
    }
    else
    {
        memcpy(dst, &stream->buf[pos], first);
        memcpy(dst + first, &stream->buf[0], max_len - first);
    }

    __DMB();
    stream->tail = tail + max_len;

    return max_len;
}

bool Stream_ReadByte(StreamBuffer_t *stream, uint8_t *byte)
{
    uint32_t tail;

    if ((stream == NULL) || (byte == NULL))
    {
        return false;
    }

    __DMB();
    if (stream->head == stream->tail)
    {
        return false;
    }

    tail = stream->tail;
    *byte = stream->buf[tail & STREAM_BUFFER_MASK];

    __DMB();
    stream->tail = tail + 1u;

    return true;
}

uint32_t Stream_GetFrameCount(StreamBuffer_t *stream)
{
    return (stream == NULL) ? 0u : stream->frame_count;
}

uint32_t Stream_GetByteCount(StreamBuffer_t *stream)
{
    return (stream == NULL) ? 0u : stream->byte_count;
}

uint32_t Stream_GetDropCount(StreamBuffer_t *stream)
{
    return (stream == NULL) ? 0u : stream->drop_count;
}
