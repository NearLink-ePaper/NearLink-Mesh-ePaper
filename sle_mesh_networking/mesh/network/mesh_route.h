/**
 * @brief SLE Mesh 路由层头文件 — 主动式距离向量 (DV) 路由协议
 * Copyright (c) 2026. All rights reserved.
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

/* 路由表条目结构（DV 版 — 简化，无序列号） */
typedef struct {
    uint16_t dest_addr;         /**< 目标节点 mesh 地址 */
    uint16_t next_hop;          /**< 下一跳节点 mesh 地址 */
    uint8_t  hop_count;         /**< 到目标的跳数（直连邻居为 1） */
    uint32_t expire_ms;         /**< 路由过期绝对时间戳（毫秒） */
    bool     valid;             /**< 路由有效标志 */
} mesh_route_entry_t;

/* 路由模块初始化与反初始化 */

/** 初始化路由模块 */
errcode_t mesh_route_init(void);

/** 反初始化路由模块 */
void mesh_route_deinit(void);

/* 路由表基础操作接口 */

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

/* DV 路由协议接口 */

/** 从 HELLO-DV 报文更新路由表 */
void mesh_route_update_from_dv(uint16_t sender_addr,
                                const uint8_t *entries, uint8_t entry_count);

/** 构建 DV 路由摘要（供 HELLO 报文使用，含 Poison Reverse） */
uint8_t mesh_route_build_dv_summary(uint8_t *buf, uint8_t max_entries,
                                    uint16_t target_neighbor);

/** 链路断开事件处理（删除经由该邻居的所有路由） */
void mesh_route_on_link_break(uint16_t broken_next_hop);

/** 检查网络路由是否稳定 (FC 预检用) */
bool mesh_route_is_network_stable(void);

#ifdef __cplusplus
#if __cplusplus
}
#endif
#endif

#endif /* MESH_ROUTE_H */