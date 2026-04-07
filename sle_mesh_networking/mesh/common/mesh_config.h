/**
 * @brief SLE Mesh 全局配置参数定义
 * Copyright (c) 2026. All rights reserved.
 */

#ifndef MESH_CONFIG_H
#define MESH_CONFIG_H

#include <stdbool.h>

#ifdef __cplusplus
#if __cplusplus
extern "C" {
#endif
#endif

/* OSAL 兼容层 */
#include "soc_osal.h"
#ifndef osal_get_tick_ms
#define osal_get_tick_ms()  ((uint32_t)(osal_get_jiffies() * 10))
#endif

/* 节点地址配置 */
#ifndef MESH_NODE_ADDR
#define MESH_NODE_ADDR              0
#endif

/** 运行时节点地址（全局变量） */
extern uint16_t g_mesh_node_addr;

/* 组播 (Multicast) 参数 */
#define MESH_MCAST_MAX_TARGETS  16  /**< 单次组播最大目标节点数 */

/* SLE 广播名称 */
#define MESH_ADV_NAME_PREFIX        "sle_mesh_"
#define MESH_ADV_NAME_MAX_LEN       16      /* 广播名称最大长度 (含末尾 '\0') */

/* SLE 连接并发数限制 */
#define MESH_MAX_SERVER_CONN        1       /* Server 角色最大入向连接数 (芯片硬限制) */
#define MESH_MAX_CLIENT_CONN        4       /* Client 角色最大出向连接数 (芯片硬限制) */
#define MESH_MAX_CONNECTIONS        (MESH_MAX_SERVER_CONN + MESH_MAX_CLIENT_CONN)  /* 单板总并发连接数 (=5) */

/* 连接白名单过滤（调试/测试用，强制构造特定拓扑） */
#ifndef MESH_CONNECT_FILTER_ADDR
#define MESH_CONNECT_FILTER_ADDR    0x0000
#endif

/* 定时器参数（单位：毫秒） */
#define MESH_HELLO_INTERVAL_MS      5000     /* HELLO 心跳广播间隔，默认 5 秒。 */

#define MESH_SCAN_INTERVAL_MS       5000     /* Client 主动扫描周期（由主循环触发）。 */

#define MESH_SCAN_DURATION_MS       2000     /* 单次扫描持续时长。 */

#define MESH_ROUTE_TIMEOUT_MS       90000    /* HELLO 学习的路由条目超时时间，默认 90 秒。 */

#define MESH_CONN_TIMEOUT_MS        15000    /* 连接级超时（预留，当前由 SLE 协议栈管理）。 */

#define MESH_ZOMBIE_TIMEOUT_MS      30000    /* 僵尸连接检测超时，默认 30 秒。 */

#define MESH_SEND_FAIL_THRESHOLD    10       /* 连续 API 级发送失败阈值（P7 补丁）。 */

/* P10: SERVER 角色通知就绪延迟 */
#define MESH_SERVER_NOTIFY_DELAY_MS   3000   /* Server 连接建立后的 notify 静默期 (ms) */
#define MESH_SERVER_ONEWAY_TIMEOUT_MS 20000  /* Server 连接单向检测超时 (ms) */
#define MESH_WAITID_TIMEOUT_MS        8000   /* WAIT_ID 阶段超时 (ms): */

/* P11: exchange_info (MTU 交换) 重试机制 */
#define MESH_EXCHANGE_INFO_RETRY_MAX  3      /* exchange_info 最大重试次数 */
#define MESH_EXCHANGE_INFO_RETRY_MS   500    /* 每次重试的间隔 (ms) */
#define MESH_MAIN_LOOP_INTERVAL_MS  100      /* 主循环空闲 tick 间隔 (ms)。 */

#define MESH_FC_TICK_MS             5        /* O8: 流控引擎活跃时的主循环 tick 间隔 (ms)。 */

#define MESH_SERVER_INIT_DELAY_MS   1000     /* Mesh 主任务启动后等待 SLE Server 初始化完成的延迟 (ms)。 */
                                              /* 从 2000 降至 1000: SSAP 注册是同步调用，1s 已足够 */

/* P8-B: conn_id 冲突防护 */
#define MESH_OUTGOING_SAFE_CLIENT_LIMIT  4     /* 活跃 Client 连接 ≥ 此值时暂停新的 outgoing 连接 */
#define MESH_CONNID_CONFLICT_BACKOFF_MULT 2    /* conn_id 冲突退避乘数 (与普通失败一致, 避免过度退避) */
#define MESH_CONNID_CONFLICT_GIVEUP      4     /* 连续冲突 N 次后暂时放弃。降至 4 (5+10+20+40=75s): */

/* 转发层参数 */
#define MESH_DEDUP_CACHE_SIZE       256      /* 帧去重环形缓存大小（条目数）。 */

#define MESH_ROUTE_TABLE_SIZE       128      /* 路由表最大条目数。 */

/* 广播帧流量控制 */
#define MESH_FLOOD_RATE_LIMIT       20       /* 广播限速：窗口期内最大广播帧数。建议范围: 10 ~ 50 */
#define MESH_FLOOD_WINDOW_MS        1000     /* 广播限速窗口（ms）。建议范围: 500 ~ 2000 */
#define MESH_FORWARD_DELAY_MS       5        /* 转发前微延迟（ms），用于错开射频碰撞。建议范围: 0 ~ 20 */
#define MESH_HELLO_MAX_NEIGHBORS    20       /* HELLO-DV 帧最大路由条目数。建议范围: 10 ~ 30 */

/* DV (Distance Vector) 主动路由参数 */
#define MESH_DV_ROUTE_EXPIRE_MULT   4        /* DV 路由过期倍数。 */

/* SLE 射频连接参数 */
#define MESH_SLE_MTU_SIZE           520      /* SLE MTU 大小 (字节)，Server 与 Client 需一致 */
#define MESH_SLE_CONN_INTV_MIN      0x28     /* 常规连接间隔下界 (slot)。0x28 = 40 slots = 20ms */
#define MESH_SLE_CONN_INTV_MAX      0x28     /* 常规连接间隔上界 (slot)。与 MIN 相同表示固定间隔 */
#define MESH_SLE_ADV_INTV_MIN       0xC8     /* 广播间隔下界 (slot)。0xC8 = 200 slots = 100ms */
#define MESH_SLE_ADV_INTV_MAX       0xC8     /* 广播间隔上界 (slot)。与 MIN 相同表示固定间隔 */

/* Turbo 开关：0=禁用，1=启用 */
#define MESH_TURBO_ENABLE           0

/* O2: Turbo 模式参数（当前默认禁用） */
#define MESH_SLE_TURBO_INTV         0x14     /* O8: Turbo 连接间隔 (slot): 0x14 = 20 slots = 10ms */
#define MESH_TURBO_MAGIC            0xFD     /* Turbo 控制帧前缀魔数 */
#define MESH_TURBO_ON               0x01     /* Turbo 开启命令 */
#define MESH_TURBO_OFF              0x00     /* Turbo 关闭命令 */

/* OSAL 任务参数 */
#define MESH_TASK_STACK_SIZE        0x2000   /* Mesh 主任务栈大小: 8192 字节。waterline=0x7bc(2KB), FC 期间栈上 485B mesh_buf, 8KB 留 2x+ 余量。 */
#define MESH_TASK_PRIO              28       /* Mesh 主任务优先级 (LiteOS, 数值越小越高) */

/* P3: 连接去重回退（允许大地址节点在特定条件下主动连接小地址节点） */
#define MESH_P3_FALLBACK_TIMEOUT_MS     30000   /* P3 回退超时: 30 秒后允许向小地址连接 */
#define MESH_PARTITION_HEAL_TIMEOUT_MS  120000  /* P22: 分区自愈检测: 2 分钟内邻居持续不足则触发 (原 10 分钟太慢) */
#define MESH_CONFLICT_COOLDOWN_MS       1800000 /* 冲突退避冷却: 30 分钟后允许重试冲突目标 */

/* P22: 网络分裂自愈参数 */
#define MESH_P22C_HEAL_INTERVAL_MS      30000   /* P22c 分区自愈检查周期: 30 秒 */
#define MESH_P22C_ISOLATION_THRESHOLD_MS 120000 /* P22c 孤立判定: 唯一邻居 ≤ 1 持续超过 120 秒。 */

/* 拓扑查询（全网拓扑收集功能） */
#define MESH_TOPO_COLLECT_TIMEOUT_MS   18000  /* 拓扑收集窗口 (ms)，16 节点多跳网络预留更充分的收集时间 */
#define MESH_TOPO_MAX_NODES            64     /* 最大收集节点数，支持 64 节点组网 */
#define MESH_TOPO_MAGIC                0xFE   /* 拓扑协议帧前缀魔数 */
#define MESH_TOPO_REQ                  0x01   /* 0xFE 0x01 = 拓扑请求（由 Gateway 广播） */
#define MESH_TOPO_RESP                 0x02   /* 0xFE 0x02 = 拓扑响应（各节点单播回 Gateway） */
#define MESH_TOPO_GLOBAL_REBUILD_PHASE 0x10   /* 0xFE 0x10 = 网关下发全局重构阶段命令 */
#define MESH_TOPO_REBUILD_PREPARE_REQ  0x11   /* 0xFE 0x11 = 网关点名目标节点进入 PREPARE */
#define MESH_TOPO_REBUILD_PREPARE_RESP 0x12   /* 0xFE 0x12 = 目标节点回报 PREPARE 结果 */
#define MESH_TOPO_REBUILD_COMMIT_TARGET 0x13  /* 0xFE 0x13 = 网关下发目标节点执行切换 */
#define MESH_TOPO_REBUILD_COMMIT_PARENT 0x14  /* 0xFE 0x14 = 网关下发新父节点主动连接 */
#define MESH_TOPO_REBUILD_RESULT       0x15   /* 0xFE 0x15 = 目标节点回报切换结果 */
#define MESH_GLOBAL_REBUILD_PHASE_SEC  5      /* 每层重构阶段窗口（秒） */
#define MESH_GLOBAL_REBUILD_MAX_PHASE_SEC 20  /* 每层重构窗口上限（秒） */
#define MESH_REBUILD_PREPARE_TIMEOUT_MS 6000  /* PREPARE 阶段等待超时 */
#define MESH_REBUILD_COMMIT_TIMEOUT_MS  12000 /* COMMIT 阶段等待结果超时 */
#define MESH_REBUILD_CONNECT_WINDOW_SEC 8     /* 节点执行断连重连窗口（秒） */

#define MESH_REBUILD_RESULT_OK         0x00
#define MESH_REBUILD_RESULT_NO_CANDIDATE 0x01
#define MESH_REBUILD_RESULT_TIMEOUT    0x02
#define MESH_REBUILD_RESULT_ABORT      0x03

/* 树状拓扑收敛参数 */
#define MESH_TREE_MODE_ENABLE          1       /* 1=启用逻辑树收敛辅助信息 */
#define MESH_TREE_SWITCH_MIN_GAIN_HOPS 1       /* 最小跳数收益，至少改善 1 跳才考虑切换 */
#define MESH_TREE_SWITCH_HYSTERESIS_MS 5000    /* 切换冷却时间，先收敛为主: 5s */
#define MESH_TREE_RESERVE_TTL_MS       6000    /* 预约名额有效期 */
#define MESH_TREE_ROUND_INTERVAL_MS    2000    /* 网关逐节点收敛调度间隔 */
#define MESH_TREE_FREEZE_MS            0   /* 收敛后冻结窗口 */
#define MESH_TREE_MAX_SWITCH_PER_ROUND 1       /* 单轮最多切换 1 个节点 */

/* 日志抑制标志 */
extern volatile bool g_mesh_log_suppress;

/* O4: FC 大包负载 — 网关流控引擎每个数据包的有效载荷字节数 */
#define IMG_FC_PKT_PAYLOAD          480      /* FC 单包有效载荷 (字节) */

/* 日志标签 */
#define MESH_LOG_TAG                "[sle mesh]"

#ifdef __cplusplus
#if __cplusplus
}
#endif
#endif

#endif /* MESH_CONFIG_H */