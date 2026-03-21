/**
 * @file mesh_route.c
 * @brief SLE Mesh 路由层实现 — 主动式距离向量 (DV) 路由协议
 *
 * Copyright (c) 2026. All rights reserved.
 *
 * @details
 * 本文件实现了主动式距离向量路由协议。所有节点通过 HELLO-DV 报文
 * 周期性交换路由摘要，持续维护全网路由表。
 *
 * History:
 * 2026-02-07, 创建文件。
 * 2026-02-08, P2: 初始路由层实现。
 * 2026-03-17, DV: 替换为主动式距离向量路由 + Poison Reverse。
 */

#include "common_def.h"
#include "securec.h"
#include "soc_osal.h"
#include "osal_debug.h"

#include "mesh_types.h"
#include "mesh_config.h"
#include "mesh_route.h"
#include "mesh_transport.h"

/* ============================================================
 *  路由表 — 静态数组，容量 MESH_ROUTE_TABLE_SIZE
 * ============================================================ */
static mesh_route_entry_t g_route_table[MESH_ROUTE_TABLE_SIZE];

/* ============================================================
 *  路由失效突发跟踪 (供 FC 预检使用)
 * ============================================================ */
#define ROUTE_INVAL_BURST_WINDOW_MS  5000
static uint32_t g_inval_burst_tick  = 0;
static uint8_t  g_inval_burst_count = 0;

static void route_invalidation_record(uint8_t count)
{
    uint32_t now = osal_get_tick_ms();
    if (g_inval_burst_tick == 0 || (now - g_inval_burst_tick) > ROUTE_INVAL_BURST_WINDOW_MS) {
        g_inval_burst_count = count;
    } else {
        uint16_t total = (uint16_t)g_inval_burst_count + count;
        g_inval_burst_count = (total > 255) ? 255 : (uint8_t)total;
    }
    g_inval_burst_tick = now;
}

bool mesh_route_is_network_stable(void)
{
    if (g_inval_burst_tick == 0) return true;
    uint32_t elapsed = osal_get_tick_ms() - g_inval_burst_tick;
    if (elapsed > ROUTE_INVAL_BURST_WINDOW_MS) {
        g_inval_burst_count = 0;
        g_inval_burst_tick = 0;
        return true;
    }
    return g_inval_burst_count < 3;
}

/* ============================================================
 *  DV 路由有效期计算
 *  路由通过 HELLO-DV 学习，有效期 = DV_ROUTE_EXPIRE_MULT × HELLO_INTERVAL
 * ============================================================ */
#ifndef MESH_DV_ROUTE_EXPIRE_MULT
#define MESH_DV_ROUTE_EXPIRE_MULT  4
#endif

static uint32_t dv_route_lifetime(void)
{
    return (uint32_t)MESH_DV_ROUTE_EXPIRE_MULT * MESH_HELLO_INTERVAL_MS;
}

/* ============================================================
 *  公开接口实现
 * ============================================================ */

errcode_t mesh_route_init(void)
{
    (void)memset_s(g_route_table, sizeof(g_route_table), 0, sizeof(g_route_table));
    g_inval_burst_tick = 0;
    g_inval_burst_count = 0;
    osal_printk("%s route init ok (DV)\r\n", MESH_LOG_TAG);
    return ERRCODE_SUCC;
}

void mesh_route_deinit(void)
{
    (void)memset_s(g_route_table, sizeof(g_route_table), 0, sizeof(g_route_table));
}

uint16_t mesh_route_lookup(uint16_t dest_addr)
{
    uint32_t now = osal_get_tick_ms();
    for (uint8_t i = 0; i < MESH_ROUTE_TABLE_SIZE; i++) {
        if (g_route_table[i].valid &&
            g_route_table[i].dest_addr == dest_addr &&
            now < g_route_table[i].expire_ms) {
            return g_route_table[i].next_hop;
        }
    }
    return MESH_ADDR_UNASSIGNED;
}

uint8_t mesh_route_get_hop_count(uint16_t dest_addr)
{
    if (mesh_transport_is_direct_neighbor(dest_addr)) {
        return 1;
    }
    uint32_t now = osal_get_tick_ms();
    for (uint8_t i = 0; i < MESH_ROUTE_TABLE_SIZE; i++) {
        if (g_route_table[i].valid &&
            g_route_table[i].dest_addr == dest_addr &&
            now < g_route_table[i].expire_ms) {
            return g_route_table[i].hop_count;
        }
    }
    return 0xFF;
}

uint8_t mesh_route_get_table_hop_count(uint16_t dest_addr)
{
    uint32_t now = osal_get_tick_ms();
    for (uint8_t i = 0; i < MESH_ROUTE_TABLE_SIZE; i++) {
        if (g_route_table[i].valid &&
            g_route_table[i].dest_addr == dest_addr &&
            now < g_route_table[i].expire_ms) {
            return g_route_table[i].hop_count;
        }
    }
    return 0xFF;
}

errcode_t mesh_route_update(uint16_t dest_addr, uint16_t next_hop,
                             uint8_t hop_count, uint32_t lifetime_ms)
{
    uint32_t expire = osal_get_tick_ms() + lifetime_ms;

    /* 查找已有条目 */
    for (uint8_t i = 0; i < MESH_ROUTE_TABLE_SIZE; i++) {
        if (g_route_table[i].valid && g_route_table[i].dest_addr == dest_addr) {
            if (hop_count <= g_route_table[i].hop_count ||
                osal_get_tick_ms() >= g_route_table[i].expire_ms) {
                g_route_table[i].next_hop = next_hop;
                g_route_table[i].hop_count = hop_count;
                g_route_table[i].expire_ms = expire;
                if (!g_mesh_log_suppress) {
                    osal_printk("%s route update: dest=0x%04X next=0x%04X hops=%d\r\n",
                                MESH_LOG_TAG, dest_addr, next_hop, hop_count);
                }
            } else if (expire > g_route_table[i].expire_ms &&
                       next_hop == g_route_table[i].next_hop) {
                /* 同一 next_hop，刷新有效期 */
                g_route_table[i].expire_ms = expire;
            }
            return ERRCODE_SUCC;
        }
    }

    /* 使用空闲槽位 */
    for (uint8_t i = 0; i < MESH_ROUTE_TABLE_SIZE; i++) {
        if (!g_route_table[i].valid) {
            g_route_table[i].dest_addr = dest_addr;
            g_route_table[i].next_hop = next_hop;
            g_route_table[i].hop_count = hop_count;
            g_route_table[i].expire_ms = expire;
            g_route_table[i].valid = true;
            if (!g_mesh_log_suppress) {
                osal_printk("%s route add: dest=0x%04X next=0x%04X hops=%d\r\n",
                            MESH_LOG_TAG, dest_addr, next_hop, hop_count);
            }
            return ERRCODE_SUCC;
        }
    }

    osal_printk("%s route table full!\r\n", MESH_LOG_TAG);
    return ERRCODE_FAIL;
}

void mesh_route_remove(uint16_t dest_addr)
{
    for (uint8_t i = 0; i < MESH_ROUTE_TABLE_SIZE; i++) {
        if (g_route_table[i].valid && g_route_table[i].dest_addr == dest_addr) {
            g_route_table[i].valid = false;
            return;
        }
    }
}

void mesh_route_remove_by_next_hop(uint16_t next_hop)
{
    for (uint8_t i = 0; i < MESH_ROUTE_TABLE_SIZE; i++) {
        if (g_route_table[i].valid && g_route_table[i].next_hop == next_hop) {
            osal_printk("%s route remove: dest=0x%04X (next_hop 0x%04X down)\r\n",
                        MESH_LOG_TAG, g_route_table[i].dest_addr, next_hop);
            g_route_table[i].valid = false;
        }
    }
}

void mesh_route_cleanup(void)
{
    uint32_t now = osal_get_tick_ms();
    for (uint8_t i = 0; i < MESH_ROUTE_TABLE_SIZE; i++) {
        if (g_route_table[i].valid && now >= g_route_table[i].expire_ms) {
            g_route_table[i].valid = false;
        }
    }
}

uint8_t mesh_route_get_count(void)
{
    uint8_t count = 0;
    for (uint8_t i = 0; i < MESH_ROUTE_TABLE_SIZE; i++) {
        if (g_route_table[i].valid) {
            count++;
        }
    }
    return count;
}

bool mesh_route_is_reachable(uint16_t dest_addr)
{
    return (mesh_route_lookup(dest_addr) != MESH_ADDR_UNASSIGNED);
}

uint8_t mesh_route_get_all_destinations(uint16_t *addrs, uint8_t *hops, uint8_t max_count)
{
    uint8_t count = 0;
    uint32_t now = osal_get_tick_ms();
    if (addrs == NULL || hops == NULL) {
        return 0;
    }
    for (uint8_t i = 0; i < MESH_ROUTE_TABLE_SIZE && count < max_count; i++) {
        if (g_route_table[i].valid && g_route_table[i].expire_ms > now) {
            addrs[count] = g_route_table[i].dest_addr;
            hops[count] = g_route_table[i].hop_count;
            count++;
        }
    }
    return count;
}

/* ============================================================
 *  DV 路由协议核心
 * ============================================================ */

void mesh_route_update_from_dv(uint16_t sender_addr,
                                const uint8_t *entries, uint8_t entry_count)
{
    uint32_t lifetime = dv_route_lifetime();

    for (uint8_t i = 0; i < entry_count; i++) {
        uint16_t dest = (uint16_t)(entries[i * 3] | (entries[i * 3 + 1] << 8));
        uint8_t  hops = entries[i * 3 + 2];

        /* 跳过自身 */
        if (dest == g_mesh_node_addr || dest == MESH_ADDR_UNASSIGNED) {
            continue;
        }

        /* Poison Reverse: hops=0xFF 表示不可达，跳过 */
        if (hops >= 0xFF) {
            continue;
        }

        uint8_t new_hops = hops + 1;
        if (new_hops > MESH_DEFAULT_TTL) {
            continue;  /* 超过最大跳数 */
        }

        /* 跳过已是直连邻居的目标（直连 = 1 跳，始终最优） */
        if (mesh_transport_is_direct_neighbor(dest)) {
            continue;
        }

        mesh_route_update(dest, sender_addr, new_hops, lifetime);
    }

    /* 直连邻居自身路由也刷新（sender 作为 1-hop 路由） */
    mesh_route_update(sender_addr, sender_addr, 1, lifetime);
}

uint8_t mesh_route_build_dv_summary(uint8_t *buf, uint8_t max_entries,
                                    uint16_t target_neighbor)
{
    uint8_t count = 0;
    uint32_t now = osal_get_tick_ms();

    /* 1. 先加入所有有效路由表条目（Poison Reverse: 从 target 学的路由 hops=0xFF） */
    for (uint8_t i = 0; i < MESH_ROUTE_TABLE_SIZE && count < max_entries; i++) {
        if (g_route_table[i].valid && g_route_table[i].expire_ms > now) {
            buf[count * 3]     = (uint8_t)(g_route_table[i].dest_addr & 0xFF);
            buf[count * 3 + 1] = (uint8_t)((g_route_table[i].dest_addr >> 8) & 0xFF);
            if (target_neighbor != MESH_ADDR_UNASSIGNED &&
                g_route_table[i].next_hop == target_neighbor &&
                g_route_table[i].dest_addr != target_neighbor) {
                buf[count * 3 + 2] = 0xFF;  /* poison reverse */
            } else {
                buf[count * 3 + 2] = g_route_table[i].hop_count;
            }
            count++;
        }
    }

    /* 2. 加入直连邻居（可能不在路由表中，如刚建立连接还没收到 HELLO-DV） */
    uint16_t nbr_addrs[MESH_HELLO_MAX_NEIGHBORS];
    uint8_t nbr_count = mesh_transport_get_all_neighbor_addrs(nbr_addrs, MESH_HELLO_MAX_NEIGHBORS);
    for (uint8_t n = 0; n < nbr_count && count < max_entries; n++) {
        /* 检查是否已在 DV 中 */
        bool already = false;
        for (uint8_t j = 0; j < count; j++) {
            uint16_t existing = (uint16_t)(buf[j * 3] | (buf[j * 3 + 1] << 8));
            if (existing == nbr_addrs[n]) {
                already = true;
                break;
            }
        }
        if (!already && nbr_addrs[n] != MESH_ADDR_UNASSIGNED) {
            buf[count * 3]     = (uint8_t)(nbr_addrs[n] & 0xFF);
            buf[count * 3 + 1] = (uint8_t)((nbr_addrs[n] >> 8) & 0xFF);
            buf[count * 3 + 2] = 1;  /* 直连 = 1 跳 */
            count++;
        }
    }

    return count;
}

/* ============================================================
 *  链路断开处理（DV 版 — 无 RERR，仅删除路由）
 * ============================================================ */

void mesh_route_on_link_break(uint16_t broken_next_hop)
{
    if (broken_next_hop == MESH_ADDR_UNASSIGNED) {
        return;
    }

    osal_printk("%s link break: next_hop=0x%04X\r\n", MESH_LOG_TAG, broken_next_hop);

    uint8_t invalidated = 0;
    for (uint8_t i = 0; i < MESH_ROUTE_TABLE_SIZE; i++) {
        if (g_route_table[i].valid && g_route_table[i].next_hop == broken_next_hop) {
            osal_printk("%s link break: invalidate dest=0x%04X\r\n",
                        MESH_LOG_TAG, g_route_table[i].dest_addr);
            g_route_table[i].valid = false;
            invalidated++;
        }
    }

    if (invalidated > 0) {
        route_invalidation_record(invalidated);
    }
}
