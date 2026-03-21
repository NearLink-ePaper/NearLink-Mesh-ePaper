/**
 * @file mesh_route.h
 * @brief SLE Mesh 路由层头文件 — 主动式距离向量 (DV) 路由协议
 *
 * Copyright (c) 2026. All rights reserved.
 *
 * @details
 * 本模块实现了面向 SLE Mesh 网络的主动式距离向量路由协议。
 * 所有节点通过 HELLO-DV 报文周期性交换路由摘要，持续维护全网路由表。
 * 无 RREQ/RREP/RERR 控制消息，无待发送队列，大幅简化代码。
 *
 * History:
 * 2026-02-07, 创建文件。
 * 2026-02-08, P2: AODV 实现。
 * 2026-03-17, DV: 替换 AODV 为主动式距离向量路由。
 */

#ifndef MESH_ROUTE_H
#define MESH_ROUTE_H

#include <stdint.h>
#include <stdbool.h>
#include "errcode.h"
#include "mesh_types.h"

#ifdef __cplusplus
#if __cplusplus
extern "C" {
#endif
#endif

/* ============================================================
 *  路由表条目结构（DV 版 — 简化，无序列号）
 * ============================================================ */
typedef struct {
    uint16_t dest_addr;         /**< 目标节点 mesh 地址 */
    uint16_t next_hop;          /**< 下一跳节点 mesh 地址 */
    uint8_t  hop_count;         /**< 到目标的跳数（直连邻居为 1） */
    uint32_t expire_ms;         /**< 路由过期绝对时间戳（毫秒） */
    bool     valid;             /**< 路由有效标志 */
} mesh_route_entry_t;

/* ============================================================
 *  路由模块初始化与反初始化
 * ============================================================ */

/**
 * @brief 初始化路由模块
 * @return ERRCODE_SUCC
 */
errcode_t mesh_route_init(void);

/**
 * @brief 反初始化路由模块
 *
 * @details 清空路由表，释放路由模块占用的资源。
 *          应在 mesh 协议栈关闭时调用。
 */
void mesh_route_deinit(void);

/* ============================================================
 *  路由表基础操作接口
 * ============================================================ */

uint16_t mesh_route_lookup(uint16_t dest_addr);

errcode_t mesh_route_update(uint16_t dest_addr, uint16_t next_hop,
                             uint8_t hop_count, uint32_t lifetime_ms);

void mesh_route_remove(uint16_t dest_addr);

void mesh_route_remove_by_next_hop(uint16_t next_hop);

void mesh_route_cleanup(void);

uint8_t mesh_route_get_count(void);

bool mesh_route_is_reachable(uint16_t dest_addr);

uint8_t mesh_route_get_hop_count(uint16_t dest_addr);

uint8_t mesh_route_get_table_hop_count(uint16_t dest_addr);

uint8_t mesh_route_get_all_destinations(uint16_t *addrs, uint8_t *hops, uint8_t max_count);

/* ============================================================
 *  DV 路由协议接口
 * ============================================================ */

/**
 * @brief 从 HELLO-DV 报文更新路由表
 *
 * @param sender_addr  发送此 HELLO-DV 的直连邻居地址
 * @param entries      DV 路由条目数组，每条 3 字节 [dest_lo, dest_hi, hops]
 * @param entry_count  条目数量
 */
void mesh_route_update_from_dv(uint16_t sender_addr,
                                const uint8_t *entries, uint8_t entry_count);

/**
 * @brief 构建 DV 路由摘要（供 HELLO 报文使用，含 Poison Reverse）
 *
 * @param[out] buf              输出缓冲区，每条路由 3 字节 [dest_lo, dest_hi, hops]
 * @param[in]  max_entries      最大条目数
 * @param[in]  target_neighbor  目标邻居地址；从该邻居学到的路由 hops 置为 0xFF（毒性逆转）
 *                              传 MESH_ADDR_UNASSIGNED 则不启用毒性逆转
 * @return 实际写入的条目数量
 */
uint8_t mesh_route_build_dv_summary(uint8_t *buf, uint8_t max_entries,
                                    uint16_t target_neighbor);

/**
 * @brief 链路断开事件处理（删除经由该邻居的所有路由）
 */
void mesh_route_on_link_break(uint16_t broken_next_hop);

/**
 * @brief 检查网络路由是否稳定 (FC 预检用)
 */
bool mesh_route_is_network_stable(void);

#ifdef __cplusplus
#if __cplusplus
}
#endif
#endif

#endif /* MESH_ROUTE_H */