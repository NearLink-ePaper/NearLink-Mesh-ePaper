/**
 * @brief SLE Mesh 传输层 —— 连接池管理、双角色(Server/Client)数据收发接口
 * Copyright (c) 2026. All rights reserved.
 */

#ifndef MESH_TRANSPORT_H
#define MESH_TRANSPORT_H

#include <stdint.h>
#include <stdbool.h>
#include "mesh_types.h"
#include "mesh_config.h"
#include "sle_common.h"

#ifdef __cplusplus
#if __cplusplus
extern "C" {
#endif
#endif

/* 连接池数据结构 */

/** Mesh 连接池结构体，集中管理所有活跃的 SLE 物理连接条目 */
typedef struct {
    mesh_conn_entry_t entries[MESH_MAX_CONNECTIONS]; /** < 连接条目数组，固定大小，空闲槽 state=IDLE; */
    uint8_t           count;            /**< 当前总活跃连接数，取值范围 [0, MESH_MAX_CONNECTIONS] */
    uint8_t           server_count;     /** < Server 角色（被连接方）的活跃连接数，上限 MESH_MAX_SERVER_CONN; */
    uint8_t           client_count;     /** < Client 角色（主动连接方）的活跃连接数，上限 MESH_MAX_CLIENT_CONN; */
} mesh_conn_pool_t;

/* 初始化 / 反初始化 */

/** 初始化传输层，清空连接池并重置数据接收回调 */
errcode_t mesh_transport_init(void);

/** 反初始化传输层，释放所有连接池资源并清空回调 */
void mesh_transport_deinit(void);

/* 连接池管理 —— 连接 / 断开事件处理 */

/** Server 端新连接建立回调 —— 分配槽位并初始化 Server 角色条目 */
void mesh_transport_on_server_connected(uint16_t conn_id, const sle_addr_t *addr);

/** Server 端连接断开回调 —— 释放槽位并通知路由层 */
void mesh_transport_on_server_disconnected(uint16_t conn_id);

/** Client 端新连接建立回调 —— 分配槽位并初始化 Client 角色条目 */
void mesh_transport_on_client_connected(uint16_t conn_id, const sle_addr_t *addr);

/** Client 端连接断开回调 —— 释放槽位并通知路由层 */
void mesh_transport_on_client_disconnected(uint16_t conn_id);

/* 连接池查询接口 */

/** 根据 SLE 连接 ID 查找连接条目 */
mesh_conn_entry_t *mesh_transport_find_by_conn_id(uint16_t conn_id);

/** 根据 Mesh 网络地址查找连接条目 */
mesh_conn_entry_t *mesh_transport_find_by_mesh_addr(uint16_t mesh_addr);

/** 检查指定 SLE 地址是否已是直连邻居（基于 SLE 地址比对） */
bool mesh_transport_is_neighbor(const sle_addr_t *addr);

/** 检查指定 Mesh 地址是否是直连邻居（基于 mesh_addr 比对） */
bool mesh_transport_is_direct_neighbor(uint16_t mesh_addr);

/** 获取当前所有已连接邻居的总数（Server + Client） */
uint8_t mesh_transport_get_neighbor_count(void);

/** 获取 Server 角色（被连接方）的当前连接数 */
uint8_t mesh_transport_get_server_conn_count(void);

/** 获取 Client 角色（主动连接方）的当前连接数 */
uint8_t mesh_transport_get_client_conn_count(void);

/** 获取连接池只读指针，供外部遍历查看所有连接条目 */
const mesh_conn_pool_t *mesh_transport_get_pool(void);

/* 数据发送接口 */

/** 通过指定连接 ID 发送原始数据 */
errcode_t mesh_transport_send_by_conn_id(uint16_t conn_id, const uint8_t *data, uint16_t len);

/** 向指定 Mesh 地址的直连邻居发送数据 */
errcode_t mesh_transport_send_to_neighbor(uint16_t mesh_addr, const uint8_t *data, uint16_t len);

/** 向所有已连接邻居广播数据，可排除指定连接 */
errcode_t mesh_transport_send_to_all_neighbors(const uint8_t *data, uint16_t len, uint16_t exclude_conn_id);

/* 数据接收回调注册（从 SLE 收到的原始数据） */

/** 数据接收回调函数类型定义 */
typedef void (*mesh_transport_rx_callback_t)(uint16_t conn_id, const uint8_t *data, uint16_t len);

/** 注册数据接收回调函数 */
void mesh_transport_register_rx_callback(mesh_transport_rx_callback_t cb);

/** 数据接收入口，由底层 SLE 收数回调触发 */
void mesh_transport_on_data_received(uint16_t conn_id, const uint8_t *data, uint16_t len);

/* P1: 邻居地址管理 —— Mesh 地址的获取与更新 */

/** 更新指定连接对应邻居的 Mesh 地址（从 HELLO 消息中获取真实地址） */
void mesh_transport_update_mesh_addr(uint16_t conn_id, uint16_t mesh_addr);

/** 获取指定连接 ID 对应的 Mesh 地址 */
uint16_t mesh_transport_get_mesh_addr(uint16_t conn_id);

/** 遍历连接池，获取所有已连接邻居的 Mesh 地址 */
uint8_t mesh_transport_get_all_neighbor_addrs(uint16_t *addrs, uint8_t max_count);

/** P3 fallback 查询: 检查指定邻居是否为远距离弱信号直连 */
bool mesh_transport_is_p3_neighbor(uint16_t mesh_addr);

/** P3 fallback 查询: 获取 P3 邻居在建连前路由表中的原始跳数 */
uint8_t mesh_transport_get_p3_original_hops(uint16_t mesh_addr);

/** 树状收敛: 获取指定连接对应的对端到根节点的跳数, 0xFF 表示未知 */
uint8_t mesh_transport_get_peer_root_hop(uint16_t conn_id);

/** 树状收敛: 更新指定连接对应的对端到根节点的跳数 */
void mesh_transport_update_peer_root_hop(uint16_t conn_id, uint8_t root_hop);

/** 树状收敛: 预约一个目标邻居作为新的上行父节点 */
bool mesh_transport_reserve_parent(uint16_t mesh_addr, uint32_t ttl_ms);

/** 树状收敛: 确认父节点预约, 将占位转为实际使用 */
bool mesh_transport_commit_parent(uint16_t mesh_addr);

/** 树状收敛: 释放父节点预约 */
void mesh_transport_release_parent(uint16_t mesh_addr);

/** 树状收敛: 查询父节点预约是否仍然有效 */
bool mesh_transport_has_parent_reservation(uint16_t mesh_addr);

/* SLE 地址到 Mesh 地址的转换 */

/** 从 SLE 6字节地址中提取 Mesh 16位网络地址 */
uint16_t mesh_transport_addr_from_sle(const sle_addr_t *sle_addr);

/* P6: 僵尸连接定期清理 */

/** 清理过期的僵尸连接，释放连接池槽位 */
uint8_t mesh_transport_cleanup_stale(void);

/* O2: Turbo 模式 —— 动态调整 SLE 连接间隔 */

/** 启用或关闭 Turbo 模式，批量调整所有邻居的 SLE 连接参数 */
void mesh_transport_set_turbo_mode(bool enable);

/** O13: 查询 SLE 链路是否处于拥塞状态 */
bool mesh_transport_is_sle_busy(void);

/* P22: 网络分裂自愈 */

/** 获取连接池中去重后的唯一邻居数量 */
uint8_t mesh_transport_get_unique_neighbor_count(void);

/** P22a: 检测是否与指定 mesh_addr 存在双向连接 */
bool mesh_transport_has_bidirectional(uint16_t mesh_addr);

/** P22c/d: 断开一条指定 conn_id 的连接并清理连接池 */
void mesh_transport_force_disconnect(uint16_t conn_id);

/** P22d: 查找一条存在冗余路径的 server 连接 (环路检测) */
uint16_t mesh_transport_find_redundant_server(void);

/** F30: SLE TX 互斥锁 —— 防止 BT 回调与 Mesh 任务并发访问 SLE 发送 API */
void mesh_transport_tx_lock(void);
void mesh_transport_tx_unlock(void);
bool mesh_transport_is_tx_locked(void);

#ifdef __cplusplus
#if __cplusplus
}
#endif
#endif

#endif /* MESH_TRANSPORT_H */