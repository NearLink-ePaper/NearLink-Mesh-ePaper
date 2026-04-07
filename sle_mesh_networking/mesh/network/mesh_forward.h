/**
 * @brief SLE Mesh 网络转发层头文件
 * Copyright (c) 2026. All rights reserved.
 */

#ifndef MESH_FORWARD_H
#define MESH_FORWARD_H

#include <stdint.h>
#include "mesh_types.h"
#include "errcode.h"

#ifdef __cplusplus
#if __cplusplus
extern "C" {
#endif
#endif

/* 初始化 / 反初始化 */

/** 初始化转发层 */
errcode_t mesh_forward_init(void);

/** 反初始化转发层 */
void mesh_forward_deinit(void);

/* 数据接收入口 */

/** 数据接收处理入口（注册给 mesh_transport 的回调函数） */
void mesh_forward_on_data_received(uint16_t conn_id, const uint8_t *data, uint16_t len);

/* 帧封装 */

/** 构建 Mesh 帧（帧头 + 载荷 + CRC16） */
uint16_t mesh_forward_build_frame(mesh_frame_t *frame,
                                   uint8_t msg_type,
                                   uint16_t dst_addr,
                                   const uint8_t *payload,
                                   uint16_t payload_len);

/* 发送接口（供应用层和路由层调用） */

/** 发送单播数据 */
errcode_t mesh_forward_send_unicast(uint16_t dst_addr, const uint8_t *data, uint16_t len);

/** 发送广播数据 */
errcode_t mesh_forward_send_broadcast(const uint8_t *data, uint16_t len);

/** 发送 HELLO-DV 报文（携带距离向量路由摘要） */
errcode_t mesh_forward_send_hello(void);



/* 统计信息 */

/** 转发层统计信息结构体 */
typedef struct {
    uint32_t tx_unicast;        /**< 发送的单播帧总数（含直连发送、路由转发） */
    uint32_t tx_broadcast;      /**< 发送的广播帧总数 */
    uint32_t tx_hello;          /**< 发送的 HELLO 报文总数 */
    uint32_t rx_total;          /**< 接收到的有效帧总数（通过帧头验证后计入） */
    uint32_t rx_for_me;         /**< 目标为本节点的帧数（含广播帧和寻址到本节点的单播帧） */
    uint32_t rx_forwarded;      /**< 成功转发的帧数（单播定向转发 + 广播洪泛转发） */
    uint32_t rx_dropped_dup;    /**< 因重复而丢弃的帧数（环形去重缓存命中） */
    uint32_t rx_dropped_ttl;    /**< 因 TTL 耗尽而丢弃的帧数（TTL == 0） */
    uint32_t rx_dropped_crc;    /**< 因 CRC16 校验失败而丢弃的帧数（数据损坏） */
    uint32_t rx_dropped_rate;   /**< 因洪泛速率限制而丢弃的帧数（超出窗口配额） */
    uint32_t rx_hello;          /**< 接收到的 HELLO 报文总数 */
} mesh_forward_stats_t;

/** 获取转发层统计信息（只读） */
const mesh_forward_stats_t *mesh_forward_get_stats(void);

/** 重置转发层统计信息（所有计数器清零） */
void mesh_forward_reset_stats(void);

/** 打印转发层统计信息到调试串口 */
void mesh_forward_print_stats(void);

/* 应用层回调注册 */

/** 注册应用层数据接收回调 */
void mesh_forward_register_app_rx_callback(mesh_rx_callback_t cb);

/* CRC16-CCITT 校验接口 */

/** 计算 CRC16-CCITT 校验值 */
uint16_t mesh_forward_crc16(const uint8_t *data, uint16_t len);

#ifdef __cplusplus
#if __cplusplus
}
#endif
#endif

#endif /* MESH_FORWARD_H */