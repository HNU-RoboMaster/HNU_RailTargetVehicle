//
// Created by Gleam on 25-9-6.
//
/*
* Change Logs:
* Date            Author          Notes
* 2023-09-06      ChuShicheng     first version
* 2026-10-11      halo            去 printf、payload 清零、注册临界区, GBK 转 UTF-8
*/

#ifndef RAIL_TARGET_DRV_MSG_H
#define RAIL_TARGET_DRV_MSG_H

#include "FreeRTOS.h"
#include "semphr.h"
#include <string.h>

#define MAX_TOPIC_COUNT 20    // 最多支持的话题数量
#define MSG_NAME_MAX    12    // 话题名称最大长度(含结束符)

/**
 * @brief 话题实例, 持有消息缓冲区与访问互斥锁
 *
 */
typedef struct topic
{
    char name[MSG_NAME_MAX];
    void *msg;              // 指向消息缓冲区的指针
    SemaphoreHandle_t sem;  // 保证发布/订阅消息的原子性
} topic_t;

/**
 * @brief 订阅者实例, 绑定一个已注册的话题
 *
 */
typedef struct sublisher
{
    const char *topic_name;
    topic_t *tp;               // 话题的指针
    uint8_t len;               // 消息类型长度
} subscriber_t;

/**
 * @brief 发布者实例, 绑定一个已注册的话题
 *
 */
typedef struct publisher
{
    const char *topic_name;
    topic_t *tp;               // 话题的指针
    uint8_t len;               // 消息类型长度
} publisher_t;

/**
 * @brief 订阅name的话题消息
 *
 * @param name 话题名称
 * @param len 消息长度, 通过sizeof()获取
 * @return subscriber_t* 返回订阅者实例
 * @note 必须在调度器启动后、任务上下文中调用; 同一话题的所有发布/订阅方必须传入相同的len
 */
subscriber_t *sub_register(char *name, uint8_t len);

/**
 * @brief 注册成为消息发布者
 *
 * @param name 发布者发布的话题名称(话题)
 * @param len  消息类型长度, 通过sizeof()获取
 * @return publisher_t* 返回发布者实例
 * @note 必须在调度器启动后、任务上下文中调用; 同一话题的所有发布/订阅方必须传入相同的len
 */
publisher_t *pub_register(char *name, uint8_t len);

/**
 * @brief 获取订阅的消息
 *
 * @param sub 订阅者实例指针
 * @param data 数据指针, 接收的消息将会放到此处
 * @return uint8_t 返回值为1说明获取到了新的消息, 0为获取失败(缓冲区保持原值)
 */
uint8_t sub_get_msg(subscriber_t *sub, void *data);

/**
 * @brief 发布消息
 *
 * @param pub 发布者实例指针
 * @param data 数据指针, 将要发布的消息放到此处
 * @return uint8_t 返回值为1说明发布成功, 0为发布失败
 */
uint8_t pub_push_msg(publisher_t *pub, void *data);


#endif //RAIL_TARGET_DRV_MSG_H
