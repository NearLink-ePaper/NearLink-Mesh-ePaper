/**
 * @brief SLE UART 客户端模块 —— 对外接口声明
 * Copyright (c) HiSilicon (Shanghai) Technologies Co., Ltd. 2023-2023. All rights reserved.
 */
#ifndef SLE_UART_CLIENT_H
#define SLE_UART_CLIENT_H

/* === 依赖头文件 === */
#include "sle_ssap_client.h"

/* 基础 API —— 初始化、扫描控制、数据收发 */

/** 初始化 SLE UART 客户端 */
void sle_uart_client_init(ssapc_notification_callback notification_cb, ssapc_indication_callback indication_cb);

/** 启动 SLE 设备扫描 */
void sle_uart_start_scan(void);

/** 暂停 SLE 扫描（P3: 传输期间暂停，避免扫描干扰吞吐） */
void sle_uart_pause_scan(void);   /* P3: 传输期间暂停扫描 */

/** 恢复 SLE 扫描（P5: FC 结束后恢复） */
void sle_uart_resume_scan(void);  /* P5: FC结束后恢复扫描 */

/** 获取全局写请求参数结构体指针 */
ssapc_write_param_t *get_g_sle_uart_send_param(void);

/** SLE Notification 数据接收回调 */
void sle_uart_notification_cb(uint8_t client_id, uint16_t conn_id, ssapc_handle_value_t *data, errcode_t status);

/** SLE Indication 数据接收回调 */
void sle_uart_indication_cb(uint8_t client_id, uint16_t conn_id, ssapc_handle_value_t *data, errcode_t status);

/* Mesh 扩展 API —— 统一连接回调转接 & 多连接管理 */
#if defined(CONFIG_SAMPLE_SUPPORT_SLE_MESH)
#include "sle_common.h"
#include "sle_connection_manager.h"

/** 检查某个连接是否是本节点主动发起的 (Client 出站连接) */
bool sle_uart_client_check_outgoing(const sle_addr_t *addr);

/** Client 端连接建立处理 (由 server 的统一回调调用) */
void sle_uart_client_on_connected(uint16_t conn_id, const sle_addr_t *addr);

/** Client 端连接断开处理 (由 server 的统一回调调用) */
void sle_uart_client_on_disconnected(uint16_t conn_id, const sle_addr_t *disc_addr);

/** Client 端配对完成处理 */
void sle_uart_client_on_pair_complete(uint16_t conn_id, const sle_addr_t *addr, errcode_t status);

/** P8-B fix: Server 连接建立通知 */
void sle_uart_client_on_server_neighbor(const sle_addr_t *addr);

/** 断线重连 & 退避表老化清理 (由主循环周期调用) */
void sle_uart_client_reconnect_cleanup(void);

/** 返回最近扫描可见的 Mesh 节点列表（用于重构 PREPARE 本地可行性判断） */
uint8_t sle_uart_client_get_visible_mesh_nodes(uint16_t *addrs, uint8_t max_count);

/** 强制客户端优先连接指定目标（用于全局重构 COMMIT_PARENT） */
void sle_uart_client_force_connect_target(uint16_t mesh_addr, uint32_t ttl_ms);

#endif /* CONFIG_SAMPLE_SUPPORT_SLE_MESH */

#endif