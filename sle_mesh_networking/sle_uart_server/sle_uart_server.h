/**
 * @brief SLE UART Server 模块头文件（BearPi-Pico H3863 SLE Mesh 图传）
 * Copyright (c) HiSilicon (Shanghai) Technologies Co., Ltd. 2023-2023. All rights reserved.
 */

#ifndef SLE_UART_SERVER_H
#define SLE_UART_SERVER_H

#include <stdint.h>
#include "sle_ssap_server.h"
#include "errcode.h"

#ifdef __cplusplus
#if __cplusplus
extern "C" {
#endif /* __cplusplus */
#endif /* __cplusplus */

/* === UUID 与权限宏定义 === */

#define SLE_UUID_SERVER_SERVICE        0x2222  /**< SSAP 服务 UUID，标识本 Server 提供的服务 */

#define SLE_UUID_SERVER_NTF_REPORT     0x2323  /**< SSAP Property UUID，用于 Notify 上报数据 */

#define SLE_UUID_TEST_PROPERTIES  (SSAP_PERMISSION_READ | SSAP_PERMISSION_WRITE)  /**< Property 读写权限 */

#define SLE_UUID_TEST_OPERATION_INDICATION  (SSAP_OPERATE_INDICATION_BIT_READ | SSAP_OPERATE_INDICATION_BIT_WRITE)  /**< Property 操作指示位：支持读与写 */

#define SLE_UUID_TEST_DESCRIPTOR   (SSAP_PERMISSION_READ | SSAP_PERMISSION_WRITE)  /**< Descriptor 读写权限 */

/* 原有接口（保持兼容，非 Mesh 场景亦可使用） */

/** 初始化 SLE UART Server 模块 */
errcode_t sle_uart_server_init(ssaps_read_request_callback ssaps_read_callback,
    ssaps_write_request_callback ssaps_write_callback);

/** 通过 UUID 方式向当前连接的 Client 发送 Notify 数据 */
errcode_t sle_uart_server_send_report_by_uuid(const uint8_t *data, uint8_t len);

/** 通过 Handle 方式向当前连接的 Client 发送 Notify 数据 */
errcode_t sle_uart_server_send_report_by_handle(const uint8_t *data, uint16_t len);

/** 查询当前是否有 Client 已配对（连接且完成配对） */
uint16_t sle_uart_client_is_connected(void);

/** 消息队列回调函数类型，用于将 SLE 事件通知上层 */
typedef void (*sle_uart_server_msg_queue)(uint8_t *buffer_addr, uint16_t buffer_size);

/** 注册上层消息队列回调（断连等事件会通过此回调通知上层） */
void sle_uart_server_register_msg(sle_uart_server_msg_queue sle_uart_server_msg);

/** 获取当前活动的 SLE 连接 ID */
uint16_t get_connect_id(void);

/* Mesh 新增接口（仅在 CONFIG_SAMPLE_SUPPORT_SLE_MESH 启用时可用） */
#if defined(CONFIG_SAMPLE_SUPPORT_SLE_MESH)

/** 向指定 conn_id 的 Client 发送 Notify 数据（Server 角色） */
errcode_t sle_uart_server_send_to_conn(uint16_t conn_id, const uint8_t *data, uint16_t len);

/** 获取当前 SSAP Server ID */
uint8_t sle_uart_server_get_server_id(void);

/** 获取 Notify Property Handle */
uint16_t sle_uart_server_get_property_handle(void);

/** 获取 Server 角色当前已连接的 Client 数量 */
uint8_t sle_uart_server_get_conn_count(void);

#endif /* CONFIG_SAMPLE_SUPPORT_SLE_MESH */

#ifdef __cplusplus
#if __cplusplus
}
#endif /* __cplusplus */
#endif /* __cplusplus */

#endif
