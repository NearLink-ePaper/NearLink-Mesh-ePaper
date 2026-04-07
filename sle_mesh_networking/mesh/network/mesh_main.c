/**
 * @brief SLE Mesh 核心主循环 —— 双角色调度、UART 集成、BLE 网关桥接
 * Copyright (c) 2026. All rights reserved.
 */

/* Section 1: 头文件包含 */

/* (a) 系统/SDK 基础头文件 */
#include "common_def.h"
#include "securec.h"
#include "soc_osal.h"
#include "app_init.h"
#include "pinctrl.h"
#include "uart.h"

/* (b) SLE 协议栈头文件 */
#include "sle_common.h"
#include "sle_errcode.h"
#include "sle_device_discovery.h"
#include "sle_connection_manager.h"
#include "sle_ssap_server.h"
#include "sle_ssap_client.h"

/* (c) Mesh 协议栈内部模块 */
#include "mesh_types.h"
#include "mesh_config.h"
#include "mesh_api.h"
#include "mesh_transport.h"
#include "mesh_forward.h"
#include "mesh_route.h"

/* (d) BLE 网关与图片接收模块 —— SLE Mesh ↔ BLE 手机桥接 */
#include "ble_gateway.h"
#include "image_receiver.h"

/* (e) ePaper 显示（仅在同时启用墨水屏样例时编译） */
#include "epaper.h"

/* Section 2: 外部函数声明 */
extern errcode_t sle_uart_server_init(ssaps_read_request_callback read_cb,
                                       ssaps_write_request_callback write_cb);
extern void sle_uart_client_init(ssapc_notification_callback notification_cb,
                                  ssapc_indication_callback indication_cb);
extern void sle_uart_start_scan(void);
extern errcode_t sle_uart_server_adv_init(void);
extern errcode_t sle_uart_announce_register_cbks(void);
extern void sle_uart_client_reconnect_cleanup(void);  /**< P3: 重连黑名单老化清理 */
extern uint8_t sle_uart_client_get_visible_mesh_nodes(uint16_t *addrs, uint8_t max_count);
extern void sle_uart_client_force_connect_target(uint16_t mesh_addr, uint32_t ttl_ms);

/** P3: 重启广播标志（volatile，跨中断/回调使用） */
volatile bool g_need_re_announce = false;

/* Fix-Cooldown: P7 僵尸清理后的重新广播冷却时间戳。 */
uint32_t g_reannounce_earliest_ms = 0;

/* Section 3: 全局变量 —— 运行时节点地址 */
uint16_t g_mesh_node_addr = 0;

/** 初始化本节点 Mesh 地址 */
static void mesh_init_node_addr(void)
{
#if (MESH_NODE_ADDR != 0)
    /* 手动模式: 使用编译时配置 */
    g_mesh_node_addr = MESH_NODE_ADDR;
#else
    /* 自动模式: 此时 SLE 尚未 enable, 无法读取 MAC. */
    g_mesh_node_addr = 0;
#endif
}

/** 获取本节点 Mesh 短地址 */
uint16_t mesh_get_my_addr(void)
{
    return g_mesh_node_addr;
}

/* Section 4: 模块级静态变量 */
static mesh_node_state_t g_node_state = MESH_NODE_STATE_INIT;
static mesh_rx_callback_t g_user_rx_callback = NULL;
static uint16_t g_tree_root_addr = MESH_ADDR_UNASSIGNED;
static uint16_t g_tree_parent_addr = MESH_ADDR_UNASSIGNED;
static uint8_t  g_tree_parent_root_hop = 0xFF;
static uint16_t g_tree_pending_parent_addr = MESH_ADDR_UNASSIGNED;
static uint16_t g_tree_pending_old_parent_addr = MESH_ADDR_UNASSIGNED;
static uint32_t g_tree_pending_since_ms = 0;
static uint32_t g_tree_last_switch_ms = 0;
static uint32_t g_tree_freeze_until_ms = 0;
static uint8_t  g_tree_orch_session_id = 0;
static uint8_t  g_tree_orch_target_hop = 0xFF;
static uint8_t  g_tree_orch_switched = 0;
static uint32_t g_tree_orch_force_until_ms = 0;

static struct {
    bool active;
    uint8_t session_id;
    uint16_t gateway_addr;
    uint16_t expected_parent_addr;
    uint32_t deadline_ms;
} g_tree_rebuild_exec = { 0 };

/* UART 配置 —— 复用 SDK 原有参数，仅用于调试通道 */
#define SLE_UART_BAUDRATE       115200  /**< UART 波特率 (bps)，与 SDK 默认一致 */
#define SLE_UART_TRANSFER_SIZE  512     /**< UART 接收缓冲区大小 (字节)，需 ≥ 最大单帧长度 */
static uint8_t g_app_uart_rx_buff[SLE_UART_TRANSFER_SIZE] = { 0 };  /**< UART DMA 接收缓冲区 */
static uart_buffer_config_t g_app_uart_buffer_config = {  /**< UART 缓冲区配置描述符 */
    .rx_buffer = g_app_uart_rx_buff,
    .rx_buffer_size = SLE_UART_TRANSFER_SIZE
};

/* Section 5: UART 初始化 */

/** 初始化 UART 引脚复用 */
static void mesh_uart_init_pin(void)
{
    if (CONFIG_SLE_UART_BUS == 0) {
        uapi_pin_set_mode(CONFIG_UART_TXD_PIN, PIN_MODE_1);
        uapi_pin_set_mode(CONFIG_UART_RXD_PIN, PIN_MODE_1);
    } else if (CONFIG_SLE_UART_BUS == 1) {
        uapi_pin_set_mode(CONFIG_UART_TXD_PIN, PIN_MODE_1);
        uapi_pin_set_mode(CONFIG_UART_RXD_PIN, PIN_MODE_1);
    }
}

/** 初始化 UART 通信参数（波特率、数据位、停止位、校验位） */
static void mesh_uart_init_config(void)
{
    uart_attr_t attr = {
        .baud_rate = SLE_UART_BAUDRATE,
        .data_bits = UART_DATA_BIT_8,
        .stop_bits = UART_STOP_BIT_1,
        .parity = UART_PARITY_NONE
    };
    uart_pin_config_t pin_config = {
        .tx_pin = CONFIG_UART_TXD_PIN,
        .rx_pin = CONFIG_UART_RXD_PIN,
        .cts_pin = PIN_NONE,
        .rts_pin = PIN_NONE
    };
    uapi_uart_deinit(CONFIG_SLE_UART_BUS);
    uapi_uart_init(CONFIG_SLE_UART_BUS, &pin_config, &attr, NULL, &g_app_uart_buffer_config);
}

/** 树状收敛: 获取当前根节点地址 */
uint16_t mesh_get_root_addr(void)
{
    return g_tree_root_addr;
}

/* 前向声明: 供对外包装函数调用 */
static void mesh_tree_set_root_addr(uint16_t root_addr);
static bool mesh_tree_disconnect_parent_link(void);
static void mesh_tree_send_rebuild_prepare_resp(uint16_t gw_addr, uint8_t session_id,
                                                bool ok, uint16_t candidate_parent,
                                                uint8_t candidate_hop, uint8_t my_hop);
static void mesh_tree_send_rebuild_result(uint16_t gw_addr, uint8_t session_id,
                                          uint8_t status, uint16_t parent_addr);
static void mesh_tree_rebuild_exec_tick(uint32_t now);

/** 树状收敛: 对外暴露设置根节点接口（供网关本地主动设置） */
void mesh_set_tree_root_addr(uint16_t root_addr)
{
    mesh_tree_set_root_addr(root_addr);
}

/** 树状收敛: 获取当前首选父节点（pending 优先） */
uint16_t mesh_get_tree_preferred_parent(void)
{
    if (g_tree_pending_parent_addr != MESH_ADDR_UNASSIGNED) {
        return g_tree_pending_parent_addr;
    }
    return g_tree_parent_addr;
}

/** 树状收敛: 更新当前根节点地址 */
static void mesh_tree_set_root_addr(uint16_t root_addr)
{
    if (root_addr == MESH_ADDR_UNASSIGNED || root_addr == g_tree_root_addr) {
        return;
    }
    g_tree_root_addr = root_addr;
    g_tree_parent_addr = MESH_ADDR_UNASSIGNED;
    g_tree_parent_root_hop = 0xFF;
    g_tree_pending_parent_addr = MESH_ADDR_UNASSIGNED;
    g_tree_pending_old_parent_addr = MESH_ADDR_UNASSIGNED;
    g_tree_pending_since_ms = 0;
    g_tree_freeze_until_ms = 0;  /* 不立即冻结，立即开始树收敛搜索 */
    g_tree_last_switch_ms = 0;
    g_tree_orch_target_hop = 0xFF;
    g_tree_orch_switched = 0;
    g_tree_orch_force_until_ms = 0;
    g_tree_rebuild_exec.active = false;
    osal_printk("%s tree root set to 0x%04X, start convergence search\r\n",
                MESH_LOG_TAG, g_tree_root_addr);
}

static bool mesh_tree_disconnect_parent_link(void)
{
    if (g_tree_parent_addr == MESH_ADDR_UNASSIGNED) {
        return true;
    }

    const mesh_conn_pool_t *pool = mesh_transport_get_pool();
    for (uint8_t i = 0; i < MESH_MAX_CONNECTIONS; i++) {
        const mesh_conn_entry_t *entry = &pool->entries[i];
        if (entry->phase != CONN_ACTIVE || entry->role != MESH_ROLE_SERVER) {
            continue;
        }
        if (entry->mesh_addr == g_tree_parent_addr) {
            osal_printk("%s tree rebuild: disconnect old parent 0x%04X conn_id=%u\r\n",
                        MESH_LOG_TAG, g_tree_parent_addr, entry->conn_id);
            mesh_transport_force_disconnect(entry->conn_id);
            g_tree_parent_addr = MESH_ADDR_UNASSIGNED;
            g_tree_parent_root_hop = 0xFF;
            g_tree_pending_parent_addr = MESH_ADDR_UNASSIGNED;
            g_tree_pending_old_parent_addr = MESH_ADDR_UNASSIGNED;
            g_tree_pending_since_ms = 0;
            return true;
        }
    }
    return false;
}

static void mesh_tree_send_rebuild_prepare_resp(uint16_t gw_addr, uint8_t session_id,
                                                bool ok, uint16_t candidate_parent,
                                                uint8_t candidate_hop, uint8_t my_hop)
{
    uint16_t my_addr = mesh_get_my_addr();
    uint8_t frame[10] = {
        MESH_TOPO_MAGIC,
        MESH_TOPO_REBUILD_PREPARE_RESP,
        session_id,
        (uint8_t)(my_addr >> 8),
        (uint8_t)(my_addr & 0xFF),
        ok ? 1 : 0,
        (uint8_t)(candidate_parent >> 8),
        (uint8_t)(candidate_parent & 0xFF),
        candidate_hop,
        my_hop
    };
    if (gw_addr != MESH_ADDR_UNASSIGNED) {
        (void)mesh_send(gw_addr, frame, sizeof(frame));
    } else {
        (void)mesh_broadcast(frame, sizeof(frame));
    }
}

static void mesh_tree_send_rebuild_result(uint16_t gw_addr, uint8_t session_id,
                                          uint8_t status, uint16_t parent_addr)
{
    uint16_t my_addr = mesh_get_my_addr();
    uint8_t frame[8] = {
        MESH_TOPO_MAGIC,
        MESH_TOPO_REBUILD_RESULT,
        session_id,
        (uint8_t)(my_addr >> 8),
        (uint8_t)(my_addr & 0xFF),
        status,
        (uint8_t)(parent_addr >> 8),
        (uint8_t)(parent_addr & 0xFF)
    };
    if (gw_addr != MESH_ADDR_UNASSIGNED) {
        (void)mesh_send(gw_addr, frame, sizeof(frame));
    } else {
        (void)mesh_broadcast(frame, sizeof(frame));
    }
}

static void mesh_tree_rebuild_exec_tick(uint32_t now)
{
    if (!g_tree_rebuild_exec.active) {
        return;
    }

    const mesh_conn_pool_t *pool = mesh_transport_get_pool();
    for (uint8_t i = 0; i < MESH_MAX_CONNECTIONS; i++) {
        const mesh_conn_entry_t *entry = &pool->entries[i];
        if (entry->phase != CONN_ACTIVE || entry->role != MESH_ROLE_SERVER) {
            continue;
        }
        if (entry->mesh_addr == g_tree_rebuild_exec.expected_parent_addr) {
            g_tree_parent_addr = entry->mesh_addr;
            g_tree_parent_root_hop = entry->root_hop;
            g_tree_last_switch_ms = now;
            g_tree_freeze_until_ms = now + MESH_TREE_SWITCH_HYSTERESIS_MS;
            mesh_tree_send_rebuild_result(g_tree_rebuild_exec.gateway_addr,
                                          g_tree_rebuild_exec.session_id,
                                          MESH_REBUILD_RESULT_OK,
                                          g_tree_rebuild_exec.expected_parent_addr);
            osal_printk("%s tree rebuild success: parent=0x%04X session=%u\r\n",
                        MESH_LOG_TAG,
                        g_tree_rebuild_exec.expected_parent_addr,
                        g_tree_rebuild_exec.session_id);
            g_tree_rebuild_exec.active = false;
            sle_uart_client_force_connect_target(MESH_ADDR_UNASSIGNED, 0);
            return;
        }
    }

    if (now >= g_tree_rebuild_exec.deadline_ms) {
        mesh_tree_send_rebuild_result(g_tree_rebuild_exec.gateway_addr,
                                      g_tree_rebuild_exec.session_id,
                                      MESH_REBUILD_RESULT_TIMEOUT,
                                      g_tree_rebuild_exec.expected_parent_addr);
        osal_printk("%s tree rebuild timeout: parent=0x%04X session=%u\r\n",
                    MESH_LOG_TAG,
                    g_tree_rebuild_exec.expected_parent_addr,
                    g_tree_rebuild_exec.session_id);
        g_tree_rebuild_exec.active = false;
        sle_uart_client_force_connect_target(MESH_ADDR_UNASSIGNED, 0);
    }
}

/** 树状收敛: 打印跳过原因与当前状态，辅助判断为什么没有继续更新拓扑 */
static void mesh_tree_trace_skip(const char *reason, uint32_t now, uint16_t best_addr, uint8_t best_hop)
{
    static uint32_t s_last_trace_ms = 0;
    if (now - s_last_trace_ms < MESH_TREE_ROUND_INTERVAL_MS) {
        return;
    }
    s_last_trace_ms = now;

    uint8_t free_server = (mesh_transport_get_server_conn_count() < MESH_MAX_SERVER_CONN)
                          ? (MESH_MAX_SERVER_CONN - mesh_transport_get_server_conn_count()) : 0;
    uint8_t free_client = (mesh_transport_get_client_conn_count() < MESH_MAX_CLIENT_CONN)
                          ? (MESH_MAX_CLIENT_CONN - mesh_transport_get_client_conn_count()) : 0;
    uint32_t freeze_left = (now < g_tree_freeze_until_ms) ? (g_tree_freeze_until_ms - now) : 0;

    osal_printk("%s tree skip: %s root=0x%04X parent=0x%04X pending=0x%04X best=0x%04X best_hop=%d parent_hop=%d freeze_left=%ums srv_free=%u cli_free=%u img=%d fc=%d\r\n",
                MESH_LOG_TAG,
                reason,
                g_tree_root_addr,
                g_tree_parent_addr,
                g_tree_pending_parent_addr,
                best_addr,
                best_hop,
                g_tree_parent_root_hop,
                freeze_left,
                free_server,
                free_client,
                image_receiver_is_active() ? 1 : 0,
                ble_gateway_fc_is_active() ? 1 : 0);
}

/** 树状收敛: 选择当前最优上行邻居 */
static void mesh_tree_converge_tick(void)
{
    if (!MESH_TREE_MODE_ENABLE) {
        return;
    }

    uint32_t now = osal_get_tick_ms();
    if (g_tree_root_addr == MESH_ADDR_UNASSIGNED) {
        mesh_tree_trace_skip("no-root", now, MESH_ADDR_UNASSIGNED, 0xFF);
        return;
    }

    mesh_tree_rebuild_exec_tick(now);

    /* 根节点不应选择父节点，保持 parent=UNASSIGNED。 */
    if (mesh_get_my_addr() == g_tree_root_addr) {
        if (g_tree_parent_addr != MESH_ADDR_UNASSIGNED ||
            g_tree_pending_parent_addr != MESH_ADDR_UNASSIGNED) {
            g_tree_parent_addr = MESH_ADDR_UNASSIGNED;
            g_tree_parent_root_hop = 0xFF;
            g_tree_pending_parent_addr = MESH_ADDR_UNASSIGNED;
            g_tree_pending_old_parent_addr = MESH_ADDR_UNASSIGNED;
            g_tree_pending_since_ms = 0;
        }
        mesh_tree_trace_skip("root-node", now, MESH_ADDR_UNASSIGNED, 0xFF);
        return;
    }

    if (g_tree_orch_target_hop != 0xFF && now >= g_tree_orch_force_until_ms) {
        osal_printk("%s tree orch window expired: session=%u target_hop=%u switched=%u\r\n",
                    MESH_LOG_TAG, g_tree_orch_session_id, g_tree_orch_target_hop, g_tree_orch_switched);
        g_tree_orch_target_hop = 0xFF;
        g_tree_orch_switched = 0;
        g_tree_orch_force_until_ms = 0;
    }

    bool force_orch = (g_tree_orch_target_hop != 0xFF &&
                       now < g_tree_orch_force_until_ms &&
                       g_tree_orch_switched == 0);

    if (!force_orch && now < g_tree_freeze_until_ms) {
        mesh_tree_trace_skip("freeze", now, MESH_ADDR_UNASSIGNED, 0xFF);
        return;
    }
    if (now - g_tree_last_switch_ms < MESH_TREE_ROUND_INTERVAL_MS) {
        return;
    }
    /* 图传保护: 图片接收进行中时禁用所有树收敛操作（包括修剪、切换等拓扑修改） */
    if (image_receiver_is_active()) {
        mesh_tree_trace_skip("image-transfer", now, MESH_ADDR_UNASSIGNED, 0xFF);
        return;
    }
    if (ble_gateway_fc_is_active()) {
        mesh_tree_trace_skip("gateway-fc", now, MESH_ADDR_UNASSIGNED, 0xFF);
        return;
    }

    const mesh_conn_pool_t *pool = mesh_transport_get_pool();
    uint16_t best_addr = MESH_ADDR_UNASSIGNED;
    uint8_t best_hop = 0xFF;

    for (uint8_t i = 0; i < MESH_MAX_CONNECTIONS; i++) {
        const mesh_conn_entry_t *entry = &pool->entries[i];
        if (entry->phase != CONN_ACTIVE || entry->mesh_addr == MESH_ADDR_UNASSIGNED) {
            continue;
        }
        /* 方向切换: 父边定义为“对端作为 client 主动连到本节点”的 SERVER 角色边。 */
        if (entry->role != MESH_ROLE_SERVER) {
            continue;
        }
        if (entry->root_hop == 0xFF) {
            continue;
        }
        if (best_addr == MESH_ADDR_UNASSIGNED ||
            entry->root_hop < best_hop ||
            (entry->root_hop == best_hop && entry->mesh_addr < best_addr)) {
            best_addr = entry->mesh_addr;
            best_hop = entry->root_hop;
        }
    }

    if (best_addr == MESH_ADDR_UNASSIGNED) {
        mesh_tree_trace_skip("no-candidate", now, best_addr, best_hop);
        return;
    }

    if (g_tree_parent_addr == MESH_ADDR_UNASSIGNED) {
        if (g_tree_pending_parent_addr != best_addr) {
            if (g_tree_pending_parent_addr != MESH_ADDR_UNASSIGNED) {
                mesh_transport_release_parent(g_tree_pending_parent_addr);
            }
            if (!mesh_transport_reserve_parent(best_addr, MESH_TREE_RESERVE_TTL_MS)) {
                return;
            }
            g_tree_pending_parent_addr = best_addr;
            g_tree_pending_old_parent_addr = MESH_ADDR_UNASSIGNED;
            g_tree_pending_since_ms = now;
            osal_printk("%s tree parent pending 0x%04X hop=%d\r\n",
                        MESH_LOG_TAG, best_addr, best_hop);
            return;
        }
        if (now - g_tree_pending_since_ms < MESH_TREE_ROUND_INTERVAL_MS) {
            return;
        }
        if (!mesh_transport_has_parent_reservation(best_addr)) {
            g_tree_pending_parent_addr = MESH_ADDR_UNASSIGNED;
            g_tree_pending_old_parent_addr = MESH_ADDR_UNASSIGNED;
            mesh_tree_trace_skip("pending-expired", now, best_addr, best_hop);
            return;
        }
        if (g_tree_pending_old_parent_addr != MESH_ADDR_UNASSIGNED) {
            mesh_transport_release_parent(g_tree_pending_old_parent_addr);
        }
        g_tree_parent_addr = best_addr;
        g_tree_parent_root_hop = best_hop;
        g_tree_last_switch_ms = now;
        g_tree_pending_parent_addr = MESH_ADDR_UNASSIGNED;
        g_tree_pending_old_parent_addr = MESH_ADDR_UNASSIGNED;
        g_tree_pending_since_ms = 0;
        mesh_transport_commit_parent(best_addr);
        g_tree_freeze_until_ms = now + MESH_TREE_SWITCH_HYSTERESIS_MS;
        osal_printk("%s tree parent init 0x%04X hop=%d freeze=%ums srv_free=%u cli_free=%u\r\n",
                    MESH_LOG_TAG, g_tree_parent_addr, g_tree_parent_root_hop,
                    MESH_TREE_SWITCH_HYSTERESIS_MS,
                    (mesh_transport_get_server_conn_count() < MESH_MAX_SERVER_CONN)
                        ? (MESH_MAX_SERVER_CONN - mesh_transport_get_server_conn_count()) : 0,
                    (mesh_transport_get_client_conn_count() < MESH_MAX_CLIENT_CONN)
                        ? (MESH_MAX_CLIENT_CONN - mesh_transport_get_client_conn_count()) : 0);
        return;
    }

    uint8_t min_gain_hops = force_orch ? 0 : MESH_TREE_SWITCH_MIN_GAIN_HOPS;
    if (best_hop + min_gain_hops < g_tree_parent_root_hop) {
        if (g_tree_pending_parent_addr != best_addr) {
            if (g_tree_pending_parent_addr != MESH_ADDR_UNASSIGNED) {
                mesh_transport_release_parent(g_tree_pending_parent_addr);
            }
            if (!mesh_transport_reserve_parent(best_addr, MESH_TREE_RESERVE_TTL_MS)) {
                return;
            }
            g_tree_pending_parent_addr = best_addr;
            g_tree_pending_old_parent_addr = g_tree_parent_addr;
            g_tree_pending_since_ms = now;
            osal_printk("%s tree switch pending 0x%04X -> 0x%04X hop %d -> %d\r\n",
                        MESH_LOG_TAG, g_tree_parent_addr, best_addr,
                        g_tree_parent_root_hop, best_hop);
            return;
        }
        if (now - g_tree_pending_since_ms < MESH_TREE_ROUND_INTERVAL_MS) {
            return;
        }
        if (!mesh_transport_has_parent_reservation(best_addr)) {
            g_tree_pending_parent_addr = MESH_ADDR_UNASSIGNED;
            g_tree_pending_old_parent_addr = MESH_ADDR_UNASSIGNED;
            return;
        }
        uint16_t old_parent = g_tree_parent_addr;
        uint8_t old_parent_hop = g_tree_parent_root_hop;
        g_tree_parent_addr = best_addr;
        g_tree_parent_root_hop = best_hop;
        g_tree_last_switch_ms = now;
        g_tree_freeze_until_ms = now + MESH_TREE_SWITCH_HYSTERESIS_MS;
        g_tree_pending_parent_addr = MESH_ADDR_UNASSIGNED;
        g_tree_pending_old_parent_addr = MESH_ADDR_UNASSIGNED;
        g_tree_pending_since_ms = 0;
        mesh_transport_release_parent(old_parent);
        mesh_transport_commit_parent(best_addr);
        osal_printk("%s tree switch parent 0x%04X -> 0x%04X, hop %d -> %d, freeze=%ums srv_free=%u cli_free=%u\r\n",
                    MESH_LOG_TAG, old_parent, g_tree_parent_addr,
                    old_parent_hop, g_tree_parent_root_hop,
                    MESH_TREE_SWITCH_HYSTERESIS_MS,
                    (mesh_transport_get_server_conn_count() < MESH_MAX_SERVER_CONN)
                        ? (MESH_MAX_SERVER_CONN - mesh_transport_get_server_conn_count()) : 0,
                    (mesh_transport_get_client_conn_count() < MESH_MAX_CLIENT_CONN)
                        ? (MESH_MAX_CLIENT_CONN - mesh_transport_get_client_conn_count()) : 0);
        if (force_orch) {
            g_tree_orch_switched = 1;
            osal_printk("%s tree orch switch done: session=%u target_hop=%u\r\n",
                        MESH_LOG_TAG, g_tree_orch_session_id, g_tree_orch_target_hop);
        }
        return;
    }

    mesh_tree_trace_skip("stable", now, best_addr, best_hop);

    /* 逐步修剪冗余上行连接: 保留最佳父节点, 断开更差的 SERVER 父边。 */
    if (mesh_transport_get_server_conn_count() > 1 && g_tree_parent_addr != MESH_ADDR_UNASSIGNED) {
        uint16_t prune_conn_id = 0xFFFF;
        uint8_t prune_hop = 0xFF;
        for (uint8_t i = 0; i < MESH_MAX_CONNECTIONS; i++) {
            const mesh_conn_entry_t *entry = &pool->entries[i];
            if (entry->phase != CONN_ACTIVE || entry->role != MESH_ROLE_SERVER) {
                continue;
            }
            if (entry->mesh_addr == g_tree_parent_addr) {
                continue;
            }
            if (entry->root_hop == 0xFF) {
                continue;
            }
            if (prune_conn_id == 0xFFFF || entry->root_hop > prune_hop ||
                (entry->root_hop == prune_hop && entry->mesh_addr > g_tree_parent_addr)) {
                prune_conn_id = entry->conn_id;
                prune_hop = entry->root_hop;
            }
        }
        if (prune_conn_id != 0xFFFF && prune_hop > g_tree_parent_root_hop) {
            /* 图传保护: 图片接收进行中时禁止修剪 */
            if (!image_receiver_is_active()) {
                osal_printk("%s tree prune server-parent conn_id=%d hop=%d (parent hop=%d) srv_free=%u cli_free=%u\r\n",
                            MESH_LOG_TAG, prune_conn_id, prune_hop, g_tree_parent_root_hop,
                            (mesh_transport_get_server_conn_count() < MESH_MAX_SERVER_CONN)
                                ? (MESH_MAX_SERVER_CONN - mesh_transport_get_server_conn_count()) : 0,
                            (mesh_transport_get_client_conn_count() < MESH_MAX_CLIENT_CONN)
                                ? (MESH_MAX_CLIENT_CONN - mesh_transport_get_client_conn_count()) : 0);
                mesh_transport_force_disconnect(prune_conn_id);
                g_tree_last_switch_ms = now;
            }
        }
    }
}

/* Section 6: SLE Server 回调 (Mesh 版) */

/** Server 读请求回调（当前未使用） */
static void mesh_server_read_cbk(uint8_t server_id, uint16_t conn_id,
                                  ssaps_req_read_cb_t *read_cb_para, errcode_t status)
{
    unused(server_id);
    unused(conn_id);
    unused(read_cb_para);
    unused(status);
}

/** Server 写请求回调 —— SLE 底层数据进入 Mesh 协议栈的入口之一 */
static void mesh_server_write_cbk(uint8_t server_id, uint16_t conn_id,
                                   ssaps_req_write_cb_t *write_cb_para, errcode_t status)
{
    unused(server_id);
    unused(status);
    if (write_cb_para == NULL || write_cb_para->length == 0 || write_cb_para->value == NULL) {
        return;
    }

    /* 将数据拷贝到栈上 —— WHY: SLE 底层共享缓冲区会被下一个回调覆盖 */
    uint16_t len = write_cb_para->length;
    if (len > MESH_SLE_MTU_SIZE) {
        len = MESH_SLE_MTU_SIZE;
    }
    uint8_t local_buf[MESH_SLE_MTU_SIZE];
    (void)memcpy_s(local_buf, sizeof(local_buf), write_cb_para->value, len);

    if (!g_mesh_log_suppress) {
    osal_printk("%s server_write_cbk: conn_id=%d len=%d\r\n",
                MESH_LOG_TAG, conn_id, len);
    }

    mesh_transport_on_data_received(conn_id, local_buf, len);
}

/* Section 7: SLE Client 回调 (Mesh 版) */

/** Client Notification 回调 —— 远端 Server 推送数据 */
static void mesh_notification_cbk(uint8_t client_id, uint16_t conn_id,
                                   ssapc_handle_value_t *data, errcode_t status)
{
    unused(client_id);
    unused(status);
    if (data == NULL || data->data_len == 0 || data->data == NULL) {
        return;
    }

    /* 将数据拷贝到栈上 —— WHY: SLE 底层共享缓冲区会被下一个回调覆盖 */
    uint16_t len = data->data_len;
    if (len > MESH_SLE_MTU_SIZE) {
        len = MESH_SLE_MTU_SIZE;
    }
    uint8_t local_buf[MESH_SLE_MTU_SIZE];
    (void)memcpy_s(local_buf, sizeof(local_buf), data->data, len);

    if (!g_mesh_log_suppress) {
    osal_printk("%s notification_cbk: conn_id=%d len=%d\r\n",
                MESH_LOG_TAG, conn_id, len);
    }

    mesh_transport_on_data_received(conn_id, local_buf, len);
}

/** Client Indication 回调 —— 远端 Server 可靠推送数据 */
static void mesh_indication_cbk(uint8_t client_id, uint16_t conn_id,
                                  ssapc_handle_value_t *data, errcode_t status)
{
    unused(client_id);
    unused(status);
    if (data == NULL || data->data_len == 0 || data->data == NULL) {
        return;
    }

    /* 将数据拷贝到栈上 —— WHY: SLE 底层共享缓冲区被覆盖风险 */
    uint16_t len = data->data_len;
    if (len > MESH_SLE_MTU_SIZE) {
        len = MESH_SLE_MTU_SIZE;
    }
    uint8_t local_buf[MESH_SLE_MTU_SIZE];
    (void)memcpy_s(local_buf, sizeof(local_buf), data->data, len);

    mesh_transport_on_data_received(conn_id, local_buf, len);
}

/* Section 8: Hex Dump 辅助工具 */
static const char hex_chars[] = "0123456789ABCDEF";  /**< 十六进制字符查找表 */

/** 将二进制数据格式化为 hex+ASCII 字符串 */
static void mesh_build_hex_dump(char *buf, uint16_t bufsize, const uint8_t *data, uint16_t len)
{
    uint16_t n = (len > 64) ? 64 : len;
    int pos = 0;

    for (uint16_t i = 0; i < n && pos + 4 < bufsize; i++) {
        buf[pos++] = hex_chars[(data[i] >> 4) & 0x0F];
        buf[pos++] = hex_chars[data[i] & 0x0F];
        buf[pos++] = ' ';
    }
    buf[pos++] = '|';
    buf[pos++] = ' ';
    for (uint16_t i = 0; i < n && pos + 1 < bufsize; i++) {
        buf[pos++] = (data[i] >= 0x20 && data[i] <= 0x7E) ? (char)data[i] : '.';
    }
    buf[pos] = '\0';
}

/* Section 9: 应用层数据接收回调 —— Mesh 解封装后的消息分发中枢 */

/** 应用层数据接收回调 —— Mesh 解封装后调用 */
static void mesh_app_data_received(uint16_t src_addr, const uint8_t *data, uint16_t len)
{
    /* ---- 全网拓扑协议: 0xFE 前缀 (由 BLE 网关发起全网拓扑采集) ---- */
    if (len >= 2 && data[0] == 0xFE) {
        if (data[1] == 0x01) {
            /* TOPO_REQ (0xFE 01 [GW_HI GW_LO]): 收到全网拓扑查询请求 → 回复自己的邻居列表 */
            uint16_t my_addr = mesh_get_my_addr();
            uint16_t gw_addr = (len >= 4) ? (((uint16_t)data[2] << 8) | data[3]) : MESH_ADDR_UNASSIGNED;
            mesh_tree_set_root_addr(gw_addr);
            uint8_t root_hop = (gw_addr != MESH_ADDR_UNASSIGNED) ? mesh_route_get_hop_count(gw_addr) : 0xFF;
            uint8_t free_server = (mesh_transport_get_server_conn_count() < MESH_MAX_SERVER_CONN)
                                  ? (MESH_MAX_SERVER_CONN - mesh_transport_get_server_conn_count()) : 0;
            uint8_t free_client = (mesh_transport_get_client_conn_count() < MESH_MAX_CLIENT_CONN)
                                  ? (MESH_MAX_CLIENT_CONN - mesh_transport_get_client_conn_count()) : 0;

            /* 收集直连邻居 + 路由表, 去重合并 */
            uint16_t all_addrs[24];  /* 5 邻居 + 最多 ~19 路由条目 */
            uint8_t  all_hops[24];
            uint8_t  total = 0;

            /* 先添加直连邻居 (hop=1) */
            uint16_t nbr_addrs[8];
            uint8_t nbr_cnt = mesh_transport_get_all_neighbor_addrs(nbr_addrs, 8);
            for (uint8_t i = 0; i < nbr_cnt && total < 24; i++) {
                all_addrs[total] = nbr_addrs[i];
                all_hops[total] = 1;
                total++;
            }

            /* 再添加路由表中的远端节点 (去重) */
            uint16_t rt_addrs[20];
            uint8_t  rt_hops[20];
            uint8_t  rt_cnt = mesh_route_get_all_destinations(rt_addrs, rt_hops, 20);
            for (uint8_t i = 0; i < rt_cnt && total < 24; i++) {
                /* 跳过已在邻居列表中的 */
                bool dup = false;
                for (uint8_t j = 0; j < nbr_cnt; j++) {
                    if (rt_addrs[i] == nbr_addrs[j]) { dup = true; break; }
                }
                if (!dup) {
                    all_addrs[total] = rt_addrs[i];
                    all_hops[total] = rt_hops[i];
                    total++;
                }
            }

            /* 组建 TOPO_RESP 报文: FE 02 ADDR_HI ADDR_LO ENTRY_CNT ROOT_HOP FREE_SRV FREE_CLI [ADDR_HI ADDR_LO HOP]... */
            uint8_t resp[80];  /* 8 + 24*3 = 80B max */
            resp[0] = 0xFE;
            resp[1] = 0x02;
            resp[2] = (my_addr >> 8) & 0xFF;
            resp[3] = my_addr & 0xFF;
            resp[4] = total;
            resp[5] = root_hop;
            resp[6] = free_server;
            resp[7] = free_client;
            uint8_t pos = 8;
            for (uint8_t i = 0; i < total && pos + 2 < (uint8_t)sizeof(resp); i++) {
                resp[pos++] = (all_addrs[i] >> 8) & 0xFF;
                resp[pos++] = all_addrs[i] & 0xFF;
                resp[pos++] = all_hops[i];
            }

            /* F17: 优先单播回复网关 (更可靠)，旧格式退化为广播 */
            if (len >= 4) {
                uint16_t gw_addr = ((uint16_t)data[2] << 8) | data[3];
                mesh_send(gw_addr, resp, pos);
            } else {
                mesh_broadcast(resp, pos);
            }
            osal_printk("%s topo RESP: self=0x%04X, gw=0x%04X, hop=%d, free_srv=%d, free_cli=%d, nbrs=%d, routes=%d, total=%d\r\n",
                        MESH_LOG_TAG, my_addr,
                        gw_addr,
                        root_hop,
                        free_server,
                        free_client,
                        nbr_cnt, total - nbr_cnt, total);
            return;  /* 拓扑协议包不转发给手机 / 用户回调 */
        }
        if (data[1] == 0x02 && len >= 5) {
            /* TOPO_RESP: 其他节点的拓扑响应, 喂入 BLE 网关收集器 */
            ble_gateway_on_topo_resp(data, len);
            return;  /* 不转发给手机 */
        }
        if ((data[1] == MESH_TOPO_REBUILD_PREPARE_RESP || data[1] == MESH_TOPO_REBUILD_RESULT) && len >= 6) {
            ble_gateway_on_rebuild_ctrl(src_addr, data, len);
            return;
        }
        if (data[1] == MESH_TOPO_REBUILD_PREPARE_REQ && len >= 7) {
            uint8_t session_id = data[2];
            uint16_t gw_addr = ((uint16_t)data[3] << 8) | data[4];
            uint16_t target_addr = ((uint16_t)data[5] << 8) | data[6];
            uint16_t my_addr = mesh_get_my_addr();
            if (target_addr != my_addr) {
                return;
            }
            mesh_tree_set_root_addr(gw_addr);

            if (image_receiver_is_active() || ble_gateway_fc_is_active()) {
                mesh_tree_send_rebuild_prepare_resp(gw_addr, session_id, false,
                                                    MESH_ADDR_UNASSIGNED, 0xFF, 0xFF);
                return;
            }

            uint8_t my_hop = (gw_addr != MESH_ADDR_UNASSIGNED) ? mesh_route_get_hop_count(gw_addr) : 0xFF;
            uint16_t best_parent = MESH_ADDR_UNASSIGNED;
            uint8_t best_hop = 0xFF;
            uint16_t visible[24];
            uint8_t visible_count = sle_uart_client_get_visible_mesh_nodes(visible, 24);
            for (uint8_t i = 0; i < visible_count; i++) {
                uint16_t cand = visible[i];
                if (cand == my_addr || cand == MESH_ADDR_UNASSIGNED) {
                    continue;
                }
                uint8_t cand_hop = mesh_route_get_hop_count(cand);
                if (cand_hop == 0xFF || my_hop == 0xFF || cand_hop >= my_hop) {
                    continue;
                }
                if (best_parent == MESH_ADDR_UNASSIGNED || cand_hop < best_hop ||
                    (cand_hop == best_hop && cand < best_parent)) {
                    best_parent = cand;
                    best_hop = cand_hop;
                }
            }

            bool ok = (best_parent != MESH_ADDR_UNASSIGNED);
            mesh_tree_send_rebuild_prepare_resp(gw_addr, session_id, ok,
                                                best_parent, best_hop, my_hop);
            osal_printk("%s tree rebuild PREPARE: target=0x%04X ok=%d cand=0x%04X cand_hop=%u my_hop=%u\r\n",
                        MESH_LOG_TAG, target_addr, ok ? 1 : 0, best_parent, best_hop, my_hop);
            return;
        }
        if (data[1] == MESH_TOPO_REBUILD_COMMIT_TARGET && len >= 10) {
            uint8_t session_id = data[2];
            uint16_t gw_addr = ((uint16_t)data[3] << 8) | data[4];
            uint16_t target_addr = ((uint16_t)data[5] << 8) | data[6];
            uint16_t new_parent = ((uint16_t)data[7] << 8) | data[8];
            uint8_t window_sec = data[9];
            uint16_t my_addr = mesh_get_my_addr();
            if (target_addr != my_addr) {
                return;
            }
            if (window_sec == 0) {
                window_sec = MESH_REBUILD_CONNECT_WINDOW_SEC;
            }
            mesh_tree_set_root_addr(gw_addr);

            if (image_receiver_is_active() || ble_gateway_fc_is_active()) {
                mesh_tree_send_rebuild_result(gw_addr, session_id,
                                              MESH_REBUILD_RESULT_ABORT, new_parent);
                return;
            }

            g_tree_rebuild_exec.active = true;
            g_tree_rebuild_exec.session_id = session_id;
            g_tree_rebuild_exec.gateway_addr = gw_addr;
            g_tree_rebuild_exec.expected_parent_addr = new_parent;
            g_tree_rebuild_exec.deadline_ms = osal_get_tick_ms() + ((uint32_t)window_sec * 1000);

            if (g_tree_parent_addr != MESH_ADDR_UNASSIGNED && g_tree_parent_addr != new_parent) {
                (void)mesh_tree_disconnect_parent_link();
            }
            g_tree_last_switch_ms = 0;
            g_tree_freeze_until_ms = 0;
            osal_printk("%s tree rebuild COMMIT_TARGET: session=%u new_parent=0x%04X window=%us\r\n",
                        MESH_LOG_TAG, session_id, new_parent, window_sec);
            return;
        }
        if (data[1] == MESH_TOPO_REBUILD_COMMIT_PARENT && len >= 10) {
            uint8_t session_id = data[2];
            uint16_t gw_addr = ((uint16_t)data[3] << 8) | data[4];
            uint16_t target_addr = ((uint16_t)data[5] << 8) | data[6];
            uint16_t parent_addr = ((uint16_t)data[7] << 8) | data[8];
            uint8_t window_sec = data[9];
            if (window_sec == 0) {
                window_sec = MESH_REBUILD_CONNECT_WINDOW_SEC;
            }
            if (parent_addr != mesh_get_my_addr()) {
                return;
            }
            mesh_tree_set_root_addr(gw_addr);
            sle_uart_client_force_connect_target(target_addr, ((uint32_t)window_sec * 1000));
            osal_printk("%s tree rebuild COMMIT_PARENT: session=%u target=0x%04X window=%us\r\n",
                        MESH_LOG_TAG, session_id, target_addr, window_sec);
            return;
        }
    }

    /* ---- O2+F19: Turbo 控制帧 (0xFD 前缀) —— 远端下发快速传输模式开关 ---- */
#if MESH_TURBO_ENABLE
    if (len >= 2 && data[0] == MESH_TURBO_MAGIC) {
        bool turbo_on = (data[1] == MESH_TURBO_ON);

        /* F19: 扩展帧 (4 字节) 含序列号，防止旧 TURBO OFF 覆盖新 TURBO ON */
        if (len >= 4) {
            static uint16_t s_last_turbo_seq = 0;
            uint16_t turbo_seq = ((uint16_t)data[2] << 8) | data[3];
            int diff = (int)turbo_seq - (int)s_last_turbo_seq;
            if (diff <= 0) {
                osal_printk("%s TURBO %s seq=%d STALE (last=%d), skip\r\n",
                            MESH_LOG_TAG, turbo_on ? "ON" : "OFF",
                            turbo_seq, s_last_turbo_seq);
                return;
            }
            s_last_turbo_seq = turbo_seq;
        }

        osal_printk("%s TURBO %s from 0x%04X\r\n",
                    MESH_LOG_TAG, turbo_on ? "ON" : "OFF", src_addr);
        mesh_transport_set_turbo_mode(turbo_on);
        return;  /* 控制帧不转发给用户层 */
    }
#endif

    /* ---- 图片传输命令 (0x04~0x0C) → image_receiver 模块处理 ---- */
    if (len >= 1 && (data[0] >= 0x04 && data[0] <= 0x0C)) {
        if (image_receiver_on_data(src_addr, data, len)) {
            return;  /* 图片命令已处理，不转发给手机/用户回调 */
        }
    }

    static char dump_buf[300];
    mesh_build_hex_dump(dump_buf, sizeof(dump_buf), data, len);
    osal_printk("%s APP recv from 0x%04X, len=%d: %s\r\n", MESH_LOG_TAG, src_addr, len, dump_buf);

    /* ---- 图片传输响应 (0x85~0x88) → BLE 专用上行通道回传手机 ---- */
    if (len >= 2 && (data[0] == 0x85 || data[0] == 0x86 || data[0] == 0x87 || data[0] == 0x88)) {
        if (ble_gateway_is_connected()) {
            ble_gateway_send_image_response(src_addr, data, len);
        }
        return;  /* 不走通用 AA 81 通道 */
    }

    /* 通用数据上行: 通过 BLE 网关桥接转发至手机 */
    if (ble_gateway_is_connected()) {
        ble_gateway_send_to_phone(src_addr, data, len);
    }

    /* 调用用户注册的回调 */
    if (g_user_rx_callback != NULL) {
        g_user_rx_callback(src_addr, data, len);
    }
}

/* Section 10: BLE 网关桥接 —— 手机下行数据注入 Mesh 网络 */

/** 将手机下行数据注入 Mesh 网络 */
void mesh_gateway_inject(uint16_t dst_addr, const uint8_t *data, uint16_t len)
{
    if (!g_mesh_log_suppress) {
        osal_printk("%s [GW] inject: dst=0x%04X len=%d\r\n",
                    MESH_LOG_TAG, dst_addr, len);
    }

    /* 打印数据内容 (图片数据包只打简要信息, 其他打完整 hex) */
    if (len >= 1 && data[0] == 0x05) {
        /* IMG_DATA: 只打 seq, 不 dump 200 字节 payload */
        uint16_t seq = (len >= 3) ? ((uint16_t)data[1] << 8 | data[2]) : 0;
        if (!g_mesh_log_suppress) {
            osal_printk("%s [GW] IMG_DATA seq=%d\r\n", MESH_LOG_TAG, seq);
        }
    } else {
        static char dump_buf[300];
        mesh_build_hex_dump(dump_buf, sizeof(dump_buf), data, len);
        if (!g_mesh_log_suppress) {
            osal_printk("%s [GW] data: %s\r\n", MESH_LOG_TAG, dump_buf);
        }
    }

    if (dst_addr == MESH_ADDR_BROADCAST) {
        mesh_broadcast(data, len);
    } else {
        mesh_send(dst_addr, data, len);
    }
}

/* Section 11: UART 接收处理 */

/** UART 接收回调 —— 串口数据注入 Mesh 网络 */
static void mesh_uart_rx_handler(const void *buffer, uint16_t length, bool error)
{
    unused(error);

    if (buffer == NULL || length == 0) {
        return;
    }

    const char *buf = (const char *)buffer;

    /* 解析单播前缀 "U:XXXX:" */
    if (length > 7 && buf[0] == 'U' && buf[1] == ':' && buf[6] == ':') {
        char addr_str[5] = { buf[2], buf[3], buf[4], buf[5], '\0' };
        uint16_t dst_addr = (uint16_t)strtol(addr_str, NULL, 16);
        if (dst_addr != 0) {
            osal_printk("%s UART unicast to 0x%04X, len=%d\r\n",
                        MESH_LOG_TAG, dst_addr, length - 7);
            mesh_send(dst_addr, (const uint8_t *)(buf + 7), length - 7);
            return;
        }
    }

    /* 默认广播 */
    osal_printk("%s UART broadcast, len=%d\r\n", MESH_LOG_TAG, length);
    mesh_broadcast((const uint8_t *)buffer, length);
}

/* Section 12: 主任务 —— Mesh 协议栈的核心调度循环 */

/** Mesh 主任务入口函数 */
static void *mesh_main_task(const char *arg)
{
    unused(arg);

    /* ---- 0. 确定节点地址 (手动/自动) ---- */
    mesh_init_node_addr();

    if (g_mesh_node_addr != 0) {
        osal_printk("%s ===== Mesh node 0x%04X starting =====\r\n",
                    MESH_LOG_TAG, g_mesh_node_addr);
    } else {
        osal_printk("%s ===== Mesh node starting (auto addr pending) =====\r\n",
                    MESH_LOG_TAG);
    }

    /* ---- 1. 初始化各模块 ---- */
    g_node_state = MESH_NODE_STATE_INIT;
    mesh_transport_init();
    mesh_forward_init();
    mesh_route_init();

    /* 注册转发层回调链: transport -> forward -> app */
    mesh_transport_register_rx_callback(mesh_forward_on_data_received);
    mesh_forward_register_app_rx_callback(mesh_app_data_received);

    /* ---- 2. 启动 Server 角色 ---- */
    g_node_state = MESH_NODE_STATE_SERVER_SETUP;
    osal_printk("%s starting Server role...\r\n", MESH_LOG_TAG);

    sle_uart_server_init(mesh_server_read_cbk, mesh_server_write_cbk);

    /* P11: server_init 内部会启动广播 — 立即抑制! */
    sle_stop_announce(1);
    osal_msleep(100);
    osal_printk("%s P11: advertising suppressed until CLIENT ready\r\n", MESH_LOG_TAG);

    osal_msleep(MESH_SERVER_INIT_DELAY_MS);

    /* ---- 修改5: SLE mesh 就绪后启动 BLE 网关 (parallel mode) ---- */
    osal_printk("%s starting BLE gateway (parallel mode)...\r\n", MESH_LOG_TAG);
    ble_gateway_init();
    image_receiver_init();
    osal_msleep(300);  /* 给 BLE 协议栈注册回调 + 启动广播的时间 (从 800 降至 300: 回调注册是同步的，300ms 足够) */

    /* ---- 3. 启动 Client 角色 ---- */
    g_node_state = MESH_NODE_STATE_CLIENT_SETUP;
    osal_printk("%s starting Client role...\r\n", MESH_LOG_TAG);

    sle_uart_client_init(mesh_notification_cbk, mesh_indication_cbk);
    osal_msleep(500);  /* 从 1000 降至 500: Client 初始化是同步调用，500ms 已足够 */

    /* P11: CLIENT 就绪后才启动 SLE 广播 — 此时 SERVER 和 CLIENT 均已初始化 */
    osal_printk("%s P11: CLIENT ready, starting SLE announce now\r\n", MESH_LOG_TAG);
    sle_start_announce(1);

    /* ---- 4. UART 初始化 ---- */
    mesh_uart_init_pin();
    mesh_uart_init_config();
    uapi_uart_unregister_rx_callback(CONFIG_SLE_UART_BUS);
    errcode_t ret = uapi_uart_register_rx_callback(CONFIG_SLE_UART_BUS,
                                                    UART_RX_CONDITION_FULL_OR_IDLE,
                                                    1, mesh_uart_rx_handler);
    if (ret != ERRCODE_SUCC) {
        osal_printk("%s UART callback register failed: 0x%x\r\n", MESH_LOG_TAG, ret);
    }

    /* ---- 5. 进入活跃状态 ---- */
    g_node_state = MESH_NODE_STATE_ACTIVE;
    osal_printk("%s ===== Mesh node 0x%04X ACTIVE =====\r\n",
                MESH_LOG_TAG, g_mesh_node_addr);

    /* ---- 6. 主循环 ---- */
    uint32_t last_hello_ms = 0;
    uint32_t last_scan_ms = 0;
    uint32_t last_route_cleanup_ms = 0;
    uint32_t last_stats_ms = 0;
    bool img_epaper_triggered = false;  /* 防止同一张图重复触发刷屏 */

    while (1) {
        uint32_t now = osal_get_tick_ms();

        /* 周期性 HELLO */
        if (now - last_hello_ms >= MESH_HELLO_INTERVAL_MS) {
            if (mesh_transport_get_neighbor_count() > 0 && !ble_gateway_fc_is_active()) {
                mesh_forward_send_hello();
            }
            last_hello_ms = now;
        }

        /* 周期性扫描新邻居 —— 自适应间隔策略: */
        uint32_t scan_interval;
        if (mesh_transport_get_neighbor_count() == 0) {
            scan_interval = 2000;
        } else if (mesh_transport_get_client_conn_count() == 0) {
            scan_interval = 2000;
        } else {
            scan_interval = MESH_SCAN_INTERVAL_MS;
        }
        if (now - last_scan_ms >= scan_interval) {
            if (mesh_transport_get_client_conn_count() < MESH_MAX_CLIENT_CONN
                    && !ble_gateway_fc_is_active()) {
                sle_uart_start_scan();
            }
            last_scan_ms = now;
        }

        /* 路由表老化 + P3 重连列表老化 + P6/P7 僵尸连接清理 (每 10s) */
        if (now - last_route_cleanup_ms >= 10000) {
            mesh_route_cleanup();
            sle_uart_client_reconnect_cleanup();
            /* 图传保护: 图片接收进行中时禁止僵尸清理 */
            if (!ble_gateway_fc_is_active() && !image_receiver_is_active()) {
                uint8_t zombie_cleaned = mesh_transport_cleanup_stale();
                if (zombie_cleaned > 0) {
                    osal_printk("%s P7 cleanup: removed %d zombie(s)\r\n",
                                MESH_LOG_TAG, zombie_cleaned);
                }
            }
            last_route_cleanup_ms = now;
        }

        /* P-ECHO: Server notify 通路检测 (每 10s 检查一次) */
        {
            static uint32_t last_echo_check_ms = 0;
            if (now - last_echo_check_ms >= 10000 && !ble_gateway_fc_is_active()) {
                last_echo_check_ms = now;
                for (uint16_t ci = 0; ci < MESH_MAX_CONNECTIONS; ci++) {
                    mesh_conn_entry_t *e = mesh_transport_find_by_conn_id(ci);
                    if (e == NULL) continue;
                    if (e->role != MESH_ROLE_SERVER || e->phase != CONN_ACTIVE) continue;
                    if (e->notify_echo_ok) continue;
                    /* 需要至少 20s 才判定 (4 个 HELLO 周期足够对端收到并反馈) */
                    if (e->last_active_ms == 0 || now - e->last_active_ms > 30000) continue;
                    uint32_t active_duration = now - (e->notify_ready_ms > 3000 ?
                                                      e->notify_ready_ms - 3000 : 0);
                    if (active_duration < 20000) continue;
                    /* 图传保护: 图片接收进行中时禁止P-ECHO检测断连 */
                    if (image_receiver_is_active()) continue;
                    osal_printk("%s P-ECHO: server conn_id=%d addr=0x%04X notify broken "
                                "(no echo in %dms), force disconnect\r\n",
                                MESH_LOG_TAG, ci, e->mesh_addr, active_duration);
                    mesh_transport_force_disconnect(ci);
                    break;  /* 每轮只断开一个, 避免同时大量断连 */
                }
            }
        }

        /* P3: 广播持续化 — 连接建立/断开后重启广播 */
        if (g_need_re_announce) {
            g_need_re_announce = false;
            /* Fix-Cooldown: 若处于冷却期 (P7 僵尸清理后), 延迟 re-announce */
            uint32_t now_ms = osal_get_tick_ms();
            if (g_reannounce_earliest_ms != 0 && now_ms < g_reannounce_earliest_ms) {
                g_need_re_announce = true;  /* 保留标志, 下次循环再检查 */
            } else {
                g_reannounce_earliest_ms = 0;
                osal_msleep(200);  /* 等连接过程稳定 */
                if (mesh_transport_get_server_conn_count() < MESH_MAX_SERVER_CONN) {
                    errcode_t adv_ret = sle_start_announce(1); /* SLE_ADV_HANDLE_DEFAULT = 1 */
                    osal_printk("%s re-announce %s (server_conn=%d)\r\n", MESH_LOG_TAG,
                                (adv_ret == 0) ? "ok" : "fail",
                                mesh_transport_get_server_conn_count());
                }
            }
        }

        /* P22c/d: 网络分裂自愈 — 周期性检查并修复 */
        {
            static uint32_t last_p22_ms = 0;
            static uint32_t p22c_isolation_start_ms = 0;
            static uint32_t p22c_cooldown_until = 0;   /* P22c 冷却截止时间 */
            static uint32_t p22e_zero_conn_start = 0;  /* P22e: 零连接起始时间 */
            if (now - last_p22_ms >= MESH_P22C_HEAL_INTERVAL_MS) {
                uint8_t unique_nbrs = mesh_transport_get_unique_neighbor_count();
                uint8_t total_conns = mesh_transport_get_neighbor_count();

                /* P22e: 完全孤立恢复 — 零连接超过 120s 时重启 SLE 广播. */
                if (total_conns == 0) {
                    if (p22e_zero_conn_start == 0) {
                        p22e_zero_conn_start = now;
                    } else if (now - p22e_zero_conn_start >= 120000) {
                        osal_printk("%s P22e: 0 connections for %lus, force re-announce\r\n",
                                    MESH_LOG_TAG,
                                    (unsigned long)((now - p22e_zero_conn_start) / 1000));
                        sle_start_announce(1);
                        p22e_zero_conn_start = now;  /* 重置, 每 120s 重试一次 */
                    }
                } else {
                    p22e_zero_conn_start = 0;
                }

                /* P22c: 小分区检测 —— 唯一邻居 == 1 且 server 满 且无 client 连接 */
                if (now < p22c_cooldown_until) {
                    /* 冷却期内, 不累积孤立计时 */
                    p22c_isolation_start_ms = 0;
                } else if (unique_nbrs == 1 &&
                    mesh_transport_get_server_conn_count() >= MESH_MAX_SERVER_CONN &&
                    mesh_transport_get_client_conn_count() == 0 &&
                    g_reannounce_earliest_ms == 0 &&  /* Fix-P22c: 僵尸冷却期不触发 */
                    !ble_gateway_is_connected() &&
                    !ble_gateway_fc_is_active() &&
                    image_receiver_get_info()->state != IMG_STATE_RECEIVING) {
                    if (p22c_isolation_start_ms == 0) {
                        p22c_isolation_start_ms = now;
                    }
                    if (now - p22c_isolation_start_ms >= MESH_P22C_ISOLATION_THRESHOLD_MS) {
                        /* 找到 server 连接并断开 */
                        const mesh_conn_pool_t *pool = mesh_transport_get_pool();
                        for (uint8_t i = 0; i < MESH_MAX_CONNECTIONS; i++) {
                            if (pool->entries[i].phase == CONN_ACTIVE &&
                                pool->entries[i].role == MESH_ROLE_SERVER) {
                                osal_printk("%s P22c: isolated (%d unique nbrs for %lus), "
                                            "drop server conn_id=%d to re-advertise\r\n",
                                            MESH_LOG_TAG, unique_nbrs,
                                            (unsigned long)((now - p22c_isolation_start_ms) / 1000),
                                            pool->entries[i].conn_id);
                                mesh_transport_force_disconnect(pool->entries[i].conn_id);
                                p22c_isolation_start_ms = 0;
                                p22c_cooldown_until = now + 180000; /* 3 分钟冷却 */
                                break;
                            }
                        }
                    }
                } else {
                    p22c_isolation_start_ms = 0;  /* 邻居恢复, 重置计时 */
                }

                /* P22d: 环路消除 —— server 连接有替代路径 */
                if (mesh_transport_get_server_conn_count() >= MESH_MAX_SERVER_CONN &&
                    unique_nbrs >= 2) {
                    uint16_t redundant_id = mesh_transport_find_redundant_server();
                    if (redundant_id != 0xFFFF) {
                        osal_printk("%s P22d: breaking cycle, drop redundant server conn_id=%d\r\n",
                                    MESH_LOG_TAG, redundant_id);
                        mesh_transport_force_disconnect(redundant_id);
                    }
                }

                last_p22_ms = now;
            }
        }

        /* 定期打印统计 (每60秒), 含 BLE 网关状态 */
        if (now - last_stats_ms >= 60000) {
            mesh_forward_print_stats();
            osal_printk("%s neighbors=%d (unique=%d), routes=%d, ble_gw=%s\r\n",
                        MESH_LOG_TAG,
                        mesh_transport_get_neighbor_count(),
                        mesh_transport_get_unique_neighbor_count(),
                        mesh_route_get_count(),
                        ble_gateway_is_connected() ? "connected" : "idle");
            last_stats_ms = now;
        }


        /* ---- BLE 断线: 不再暂停 SLE, BLE/SLE 并行广播 ---- */
        if (ble_gateway_needs_reconnect() && !ble_gateway_is_connected()) {
            osal_printk("%s BLE phone lost, SLE continues (parallel mode)\r\n", MESH_LOG_TAG);
            ble_gateway_clear_reconnect();  /* 清除重连标志, BLE 广播已在 disconnect 回调中重启 */
        }

        /* ---- 全网拓扑收集: 检查超时 → 发送结果给手机 ---- */
        ble_gateway_topo_tick();
        mesh_tree_converge_tick();
        image_receiver_tick();
        ble_gateway_img_tick();  /* v2: 流控状态机驱动 */

        /* ---- ePaper: 图片接收完成后触发墨水屏刷新 ---- */
        {
            const img_rx_info_t *img = image_receiver_get_info();
            if (img->state == IMG_STATE_DONE && !img_epaper_triggered) {
                img_epaper_triggered = true;
                epaper_trigger_mesh_image(image_receiver_get_buffer(),
                                          IMG_RX_BUF_SIZE,
                                          img->width, img->height, img->mode,
                                          img->total_bytes);
                /* 注意: 不在此处 reset — ePaper 任务异步解码 JPEG 期间需要缓冲区, */
            } else if (img->state != IMG_STATE_DONE) {
                img_epaper_triggered = false;  /* 新传输开始，清除触发标志 */
            }
        }

        /* P4: 流控活跃时使用快速 tick (MESH_FC_TICK_MS)，减少主循环空等延迟 */
        osal_msleep(ble_gateway_fc_is_active() ? MESH_FC_TICK_MS : MESH_MAIN_LOOP_INTERVAL_MS);
    }

    return NULL;
}

/* Section 13: 对外 API 实现 */

/** 初始化 Mesh 协议栈（预留接口） */
errcode_t mesh_init(void)
{
    return ERRCODE_SUCC;
}

/** 反初始化 Mesh 协议栈，释放所有子模块资源 */
void mesh_deinit(void)
{
    mesh_transport_deinit();
    mesh_forward_deinit();
    mesh_route_deinit();
}

/** 向指定目标节点发送单播数据 */
errcode_t mesh_send(uint16_t dst_addr, const uint8_t *data, uint16_t len)
{
    return mesh_forward_send_unicast(dst_addr, data, len);
}

/** 向全网广播数据 */
errcode_t mesh_broadcast(const uint8_t *data, uint16_t len)
{
    return mesh_forward_send_broadcast(data, len);
}

/** 注册应用层数据接收回调 */
void mesh_register_rx_callback(mesh_rx_callback_t cb)
{
    g_user_rx_callback = cb;
}

/** 获取本节点 Mesh 短地址（mesh_api.h 声明的公开 API 版本） */
uint16_t mesh_get_local_addr(void)
{
    return g_mesh_node_addr;
}

/** 获取当前直连邻居数量 */
uint8_t mesh_get_neighbor_count(void)
{
    return mesh_transport_get_neighbor_count();
}

/** 获取当前路由表条目数 */
uint8_t mesh_get_route_count(void)
{
    return mesh_route_get_count();
}

/** 检查目标节点是否可达（直连邻居或路由表中存在） */
bool mesh_is_reachable(uint16_t dst_addr)
{
    if (mesh_transport_is_direct_neighbor(dst_addr)) {
        return true;
    }
    return mesh_route_is_reachable(dst_addr);
}

/* Section 14: 入口函数 —— OSAL 任务创建 */

/** Mesh 系统入口 —— 创建主任务 OSAL 线程 */
static void sle_mesh_entry(void)
{
    osal_task *task_handle = NULL;
    osal_kthread_lock();
    task_handle = osal_kthread_create((osal_kthread_handler)mesh_main_task,
                                      0, "SLEMeshTask", MESH_TASK_STACK_SIZE);
    if (task_handle != NULL) {
        osal_kthread_set_priority(task_handle, MESH_TASK_PRIO);
    }
    osal_kthread_unlock();
}

/* 注册 Mesh 入口函数为系统启动回调 —— SDK 框架在初始化完成后自动调用 */
app_run(sle_mesh_entry);