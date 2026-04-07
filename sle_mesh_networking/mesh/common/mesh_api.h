/**
 * @brief SLE Mesh 应用层公共 API
 * Copyright (c) 2026. All rights reserved.
 */

#ifndef MESH_API_H
#define MESH_API_H

#include <stdint.h>
#include <stdbool.h>
#include "errcode.h"
#include "mesh_types.h"

#ifdef __cplusplus
#if __cplusplus
extern "C" {
#endif
#endif

/* 初始化 / 反初始化 */

/** 初始化 Mesh 网络协议栈 */
errcode_t mesh_init(void);

/** 反初始化 Mesh 网络协议栈 */
void mesh_deinit(void);

/* 数据发送 */

/** 单播发送数据到指定目标节点 */
errcode_t mesh_send(uint16_t dst_addr, const uint8_t *data, uint16_t len);

/** 广播发送数据到网络中所有节点 */
errcode_t mesh_broadcast(const uint8_t *data, uint16_t len);

/* 数据接收 */

/** 注册应用层数据接收回调 */
void mesh_register_rx_callback(mesh_rx_callback_t cb);

/* 状态查询 */

/** 获取本节点 Mesh 短地址 */
uint16_t mesh_get_local_addr(void);

/** 获取当前直连邻居数量 */
uint8_t mesh_get_neighbor_count(void);

/** 获取当前有效路由条目数量 */
uint8_t mesh_get_route_count(void);

/** 检查指定目标节点是否可达 */
bool mesh_is_reachable(uint16_t dst_addr);

/** 树状收敛: 获取当前首选父节点（pending 优先），未知返回 MESH_ADDR_UNASSIGNED */
uint16_t mesh_get_tree_preferred_parent(void);

/** 树状收敛: 设置根节点地址（网关发起拓扑时可主动设置） */
void mesh_set_tree_root_addr(uint16_t root_addr);

#ifdef __cplusplus
#if __cplusplus
}
#endif
#endif

#endif /* MESH_API_H */
