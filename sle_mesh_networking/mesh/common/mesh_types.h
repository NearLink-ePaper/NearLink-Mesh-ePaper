/**
 * @brief SLE Mesh 核心类型定义与帧格式
 * Copyright (c) 2026. All rights reserved.
 */

#ifndef MESH_TYPES_H
#define MESH_TYPES_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
#if __cplusplus
extern "C" {
#endif
#endif

/* 帧头常量 */
#define MESH_FRAME_MAGIC        0xAE        /* 帧起始标识字节 */
#define MESH_FRAME_VERSION      0x01        /* 协议版本号 */
#define MESH_HEADER_SIZE        16          /* 帧头固定长度 (字节) */
#define MESH_MAX_PAYLOAD        504         /* 最大有效载荷 = MTU(520) - 帧头(16) */
#define MESH_DEFAULT_TTL        15          /* 默认 TTL，增大到 15 跳支持 64 节点更深网络直径 */

/* Mesh 地址常量 */
#define MESH_ADDR_BROADCAST     0xFFFF      /* 广播地址：dst_addr 为此值时全网洪泛 */
#define MESH_ADDR_UNASSIGNED    0x0000      /* 未分配/无效地址：用于标识空条目 */
#define MESH_ADDR_GATEWAY       0xFFFE      /* 网关保留地址 (用于 BLE Gateway 内部标识) */

/* 消息类型枚举 */
typedef enum {
    MESH_MSG_UNICAST     = 0x01,    /* 单播数据帧：携带应用层有效载荷，逐跳转发 */
    MESH_MSG_BROADCAST   = 0x02,    /* 广播数据帧：全网洪泛，去重缓存防止环路 */
    MESH_MSG_HELLO       = 0x20,    /* 邻居发现 + 距离向量路由报文：周期广播，携带 DV 路由摘要 */
} mesh_msg_type_t;

/* Mesh 帧头结构 (16 字节, __attribute__((packed))) */
typedef struct __attribute__((packed)) {
    uint8_t  magic;
    uint8_t  version;
    uint8_t  msg_type;
    uint8_t  ttl;
    uint16_t src_addr;
    uint16_t dst_addr;
    uint16_t seq_num;
    uint16_t payload_len;
    uint16_t hop_count;
    uint16_t checksum;
} mesh_header_t;

/* 完整 Mesh 帧 = 帧头 (16B) + 有效载荷 (0~504B) */
typedef struct {
    mesh_header_t header;
    uint8_t       payload[MESH_MAX_PAYLOAD];
} mesh_frame_t;

/* 节点角色枚举 */
typedef enum {
    MESH_ROLE_SERVER = 0,   /* Server 角色：对端主动连入本节点 */
    MESH_ROLE_CLIENT = 1,   /* Client 角色：本节点主动连出到对端 */
} mesh_role_t;

/* 连接阶段枚举 (Connection FSM) */
typedef enum {
    CONN_IDLE     = 0,   /* 空闲槽位, 可被 alloc_entry() 分配 */
    CONN_WAIT_ID  = 1,   /* Server 已物理连接, 等待首个 HELLO 确认 mesh_addr */
    CONN_ACTIVE   = 2,   /* 正常活跃: mesh_addr 已知, 可收发数据 */
    CONN_STALE    = 3,   /* 僵尸确认: 等待 cleanup 执行 SLE 断连并释放槽位 */
} mesh_conn_phase_t;

/* 连接条目结构 — 连接池 (mesh_transport.c) 中的单条记录 */
typedef struct {
    uint16_t         conn_id;           /* SLE 连接句柄 (由协议栈分配, 0~7) */
    uint16_t         mesh_addr;         /* 对端 Mesh 16-bit 短地址 */
    uint8_t          sle_addr[6];       /* 对端 SLE 6-byte MAC 地址 (用于 disconnect 地址校验) */
    mesh_role_t      role;              /* 本端角色: MESH_ROLE_SERVER / MESH_ROLE_CLIENT */
    mesh_conn_phase_t phase;            /* 连接阶段: IDLE/WAIT_ID/ACTIVE/STALE */
    int8_t           rssi;              /* 信号强度 (预留, 当前未使用) */
    uint32_t         last_active_ms;    /* 最后收到数据的时间戳 (仅 RX 更新, 用于僵尸检测) */
    uint8_t          send_fail_count;   /* 连续 API 级发送失败计数 (成功时重置, 用于僵尸检测) */
    uint32_t         notify_ready_ms;   /* Server 连接: 此时刻后才允许发 notify (P10 延迟) */
    bool             rx_from_peer;      /* 是否曾收到对端数据 (P10 单向死亡检测) */
    bool             notify_echo_ok;    /* Server连接: 对端DV是否包含本节点 (notify通路验证) */
    bool             is_p3_fallback;    /* 是否为 P3 远距离回退直连 */
    uint8_t          p3_original_hops;  /* P3 连接前路由表中到该目标的跳数 */
    uint8_t          root_hop;          /* 对端到当前根节点的跳数, 0xFF 表示未知 */
} mesh_conn_entry_t;

/* 节点状态机枚举 */
typedef enum {
    MESH_NODE_STATE_INIT         = 0,   /* 初始化中 */
    MESH_NODE_STATE_SERVER_SETUP = 1,   /* Server角色启动中 */
    MESH_NODE_STATE_CLIENT_SETUP = 2,   /* Client角色启动中 */
    MESH_NODE_STATE_ACTIVE       = 3,   /* 双角色正常运行 */
} mesh_node_state_t;

/* 回调函数类型定义 */

/** 应用层数据接收回调 */
typedef void (*mesh_rx_callback_t)(uint16_t src_addr, const uint8_t *data, uint16_t len);

/** 连接阶段变化回调 (预留, 当前未使用) */
typedef void (*mesh_conn_change_callback_t)(uint16_t mesh_addr, mesh_conn_phase_t phase, mesh_role_t role);

#ifdef __cplusplus
#if __cplusplus
}
#endif
#endif

#endif /* MESH_TYPES_H */