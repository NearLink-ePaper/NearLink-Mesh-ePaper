/**
 * @brief SLE Mesh 网络转发层实现
 * Copyright (c) 2026. All rights reserved.
 */

#include "common_def.h"
#include "securec.h"
#include "soc_osal.h"
#include "osal_debug.h"

#include "mesh_types.h"
#include "mesh_config.h"
#include "mesh_transport.h"
#include "mesh_route.h"
#include "mesh_forward.h"

extern uint16_t mesh_get_root_addr(void);

/* 去重缓存（环形缓冲区） */

/** 去重缓存条目结构体 */
typedef struct {
    uint32_t msg_id;    /**< 帧唯一标识：高 16 位 = src_addr，低 16 位 = seq_num */
} mesh_dedup_entry_t;

/** @brief 去重缓存数组，容量由 MESH_DEDUP_CACHE_SIZE 宏定义 */
static mesh_dedup_entry_t g_dedup_cache[MESH_DEDUP_CACHE_SIZE];
/** @brief 环形缓冲区写入头指针，指向下一个将被覆盖的位置 */
static uint16_t g_dedup_head = 0;
/** @brief 环形缓冲区当前有效条目数（最大不超过 MESH_DEDUP_CACHE_SIZE） */
static uint16_t g_dedup_count = 0;

/* 本节点序列号 */
static uint16_t g_local_seq_num = 0;

/* 应用层接收回调指针 */
static mesh_rx_callback_t g_app_rx_callback = NULL;

/* 洪泛流量控制 - 滑动窗口计数器 */

/** @brief 当前流控窗口的起始时间戳（ms，由 osal_get_tick_ms() 获取） */
static uint32_t g_flood_window_start_ms = 0;
/** @brief 当前窗口内已转发的帧计数 */
static uint16_t g_flood_count_in_window = 0;

/* 转发层统计计数器 */
static mesh_forward_stats_t g_stats = { 0 };

/* CRC16-CCITT 校验算法 */

/** 计算 CRC16-CCITT 校验值 */
uint16_t mesh_forward_crc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFF;  /* CRC 初始值为全 1 */
    for (uint16_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;  /* 将当前字节左移到高 8 位，与 CRC 异或 */
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x8000) {
                /* 最高位为 1：左移一位后与多项式 0x1021 异或 */
                crc = (crc << 1) ^ 0x1021;
            } else {
                /* 最高位为 0：仅左移一位 */
                crc <<= 1;
            }
        }
    }
    return crc;
}

/* 去重检查：基于环形缓冲区的帧重复检测 */

/** 检查帧是否重复，若不重复则加入去重缓存 */
static bool dedup_check_and_add(uint16_t src_addr, uint16_t seq_num)
{
    /* 组合源地址和序列号为 32 位唯一标识 */
    uint32_t msg_id = ((uint32_t)src_addr << 16) | seq_num;

    /* 从最新条目向最旧条目遍历，查找是否存在相同 msg_id */
    for (uint16_t i = 0; i < g_dedup_count && i < MESH_DEDUP_CACHE_SIZE; i++) {
        uint16_t idx = (g_dedup_head + MESH_DEDUP_CACHE_SIZE - 1 - i) % MESH_DEDUP_CACHE_SIZE;
        if (g_dedup_cache[idx].msg_id == msg_id) {
            return true;  /* 找到重复，返回 true 指示丢弃 */
        }
    }

    /* 未找到重复，将新条目插入环形缓冲区头指针位置 */
    g_dedup_cache[g_dedup_head].msg_id = msg_id;
    g_dedup_head = (g_dedup_head + 1) % MESH_DEDUP_CACHE_SIZE;  /* 头指针前移，环形回绕 */
    if (g_dedup_count < MESH_DEDUP_CACHE_SIZE) {
        g_dedup_count++;  /* 未满时递增有效计数 */
    }
    return false;  /* 新帧，返回 false 指示继续处理 */
}

/* 洪泛速率限制 - 滑动窗口流量控制 */

/** 检查洪泛速率是否允许继续转发 */
static bool flood_rate_check(void)
{
    uint32_t now = osal_get_tick_ms();

    /* 检查是否进入新窗口：当前时间超出窗口时长则重置 */
    if (now - g_flood_window_start_ms >= MESH_FLOOD_WINDOW_MS) {
        g_flood_window_start_ms = now;      /* 重置窗口起始时间 */
        g_flood_count_in_window = 0;        /* 重置窗口内计数器 */
    }

    if (g_flood_count_in_window >= MESH_FLOOD_RATE_LIMIT) {
        return false; /* 已达速率上限，拒绝转发 */
    }

    g_flood_count_in_window++;  /* 允许转发，计数器 +1 */
    return true;
}

/* 帧封装辅助：计算 CRC16 并填写到帧头 checksum 字段 */

/** 计算帧的 CRC16 并填入 header.checksum */
static void frame_calc_and_set_crc(mesh_frame_t *frame, uint16_t total_len)
{
    frame->header.checksum = 0;  /* 先清零 checksum 字段，避免旧值影响 CRC 计算 */
    frame->header.checksum = mesh_forward_crc16((const uint8_t *)frame, total_len);
}

/* 帧转发辅助：复制帧数据并调整转发字段 */

/** 准备转发帧：复制原始数据、TTL-1、hop_count+1、重算 CRC */
static uint16_t frame_prepare_forward(mesh_frame_t *fwd, const uint8_t *data, uint16_t total_len)
{
    if (total_len > sizeof(mesh_frame_t)) {
        return 0;  /* 超出帧结构体容量，无法复制 */
    }
    (void)memcpy_s(fwd, sizeof(mesh_frame_t), data, total_len);
    fwd->header.ttl--;          /* TTL 递减：每经过一跳减 1 */
    fwd->header.hop_count++;    /* 跳数计数递增：记录已经过的跳数 */
    frame_calc_and_set_crc(fwd, total_len);  /* 重新计算 CRC（因为 TTL 和 hop_count 已变更） */
    return total_len;
}

/* 初始化 / 反初始化 / 回调注册 */

/** 初始化转发层：清零所有内部状态 */
errcode_t mesh_forward_init(void)
{
    (void)memset_s(g_dedup_cache, sizeof(g_dedup_cache), 0, sizeof(g_dedup_cache));
    g_dedup_head = 0;
    g_dedup_count = 0;
    g_local_seq_num = 0;
    g_app_rx_callback = NULL;

    g_flood_window_start_ms = 0;
    g_flood_count_in_window = 0;

    (void)memset_s(&g_stats, sizeof(g_stats), 0, sizeof(g_stats));

    osal_printk("%s forward init ok (DV)\r\n", MESH_LOG_TAG);
    return ERRCODE_SUCC;
}

/** 反初始化转发层：清除应用层回调指针 */
void mesh_forward_deinit(void)
{
    g_app_rx_callback = NULL;
}

/** 注册应用层数据接收回调 */
void mesh_forward_register_app_rx_callback(mesh_rx_callback_t cb)
{
    g_app_rx_callback = cb;
}

/* 构建 Mesh 帧 */

/** 构建完整的 Mesh 帧（帧头 + 载荷 + CRC） */
uint16_t mesh_forward_build_frame(mesh_frame_t *frame,
                                   uint8_t msg_type,
                                   uint16_t dst_addr,
                                   const uint8_t *payload,
                                   uint16_t payload_len)
{
    if (frame == NULL || payload_len > MESH_MAX_PAYLOAD) {
        return 0;
    }

    frame->header.magic = MESH_FRAME_MAGIC;
    frame->header.version = MESH_FRAME_VERSION;
    frame->header.msg_type = msg_type;
    frame->header.ttl = MESH_DEFAULT_TTL;
    frame->header.src_addr = g_mesh_node_addr;
    frame->header.dst_addr = dst_addr;
    frame->header.seq_num = g_local_seq_num++;
    frame->header.payload_len = payload_len;
    frame->header.hop_count = 0;
    frame->header.checksum = 0;

    if (payload != NULL && payload_len > 0) {
        (void)memcpy_s(frame->payload, MESH_MAX_PAYLOAD, payload, payload_len);
    }

    uint16_t total_len = MESH_HEADER_SIZE + payload_len;
    frame_calc_and_set_crc(frame, total_len);
    return total_len;
}

/* 帧头合法性验证 */

/** 验证帧头合法性 */
static bool validate_frame(const mesh_header_t *header, uint16_t data_len)
{
    if (header->magic != MESH_FRAME_MAGIC) {
        return false;   /* 魔数不匹配，非 Mesh 帧 */
    }
    if (header->version != MESH_FRAME_VERSION) {
        return false;   /* 版本号不兼容 */
    }
    if (data_len < MESH_HEADER_SIZE) {
        return false;   /* 数据长度不足一个完整帧头 */
    }
    if (header->payload_len > MESH_MAX_PAYLOAD) {
        return false;   /* 声明的载荷长度超出允许范围 */
    }
    if (data_len < MESH_HEADER_SIZE + header->payload_len) {
        return false;   /* 实际数据不足以包含声明的载荷 */
    }
    return true;
}

/* CRC 校验：将接收到的帧复制到临时缓冲区，清零 checksum 字段后 */

/** 校验帧的 CRC16 完整性 */
static bool verify_crc(const uint8_t *data, uint16_t total_len, uint16_t saved_crc)
{
    static mesh_frame_t tmp;
    if (total_len > sizeof(mesh_frame_t)) {
        return false;
    }
    (void)memcpy_s(&tmp, sizeof(tmp), data, total_len);  /* 复制到临时缓冲区 */
    tmp.header.checksum = 0;  /* 清零 checksum 字段后再计算 CRC */
    uint16_t calc_crc = mesh_forward_crc16((const uint8_t *)&tmp, total_len);
    return (calc_crc == saved_crc);  /* 比对计算值与原始值 */
}

/* HELLO 报文处理：邻居发现 + 两跳路由学习 */

/** 处理接收到的 HELLO 报文 */
static void process_hello(uint16_t conn_id, const uint8_t *payload, uint16_t payload_len)
{
    g_stats.rx_hello++;

    if (payload_len < 3) {
        return;
    }

    /* 解析发送者的 mesh_addr（小端序） */
    uint16_t sender_addr = (uint16_t)(payload[0] | (payload[1] << 8));

    /* 更新 transport 层 conn_id → mesh_addr 映射 */
    mesh_transport_update_mesh_addr(conn_id, sender_addr);

    /* P1-fix + F-A: 验证 conn_id 的已锁定地址. */
    uint16_t locked_addr = mesh_transport_get_mesh_addr(conn_id);
    bool identity_ok = (locked_addr == MESH_ADDR_UNASSIGNED || locked_addr == sender_addr);

    /* 解析 DV 路由条目数量 */
    uint8_t entry_count = payload[2];
    uint16_t root_addr = mesh_get_root_addr();

    /* DV 路由更新：每条 3 字节 [dest_lo, dest_hi, hops] */
    uint16_t dv_data_start = 3;
    uint16_t dv_data_len = payload_len - dv_data_start;
    uint8_t max_entries = dv_data_len / 3;
    if (entry_count > max_entries) {
        entry_count = max_entries;
    }

    if (entry_count > 0) {
        mesh_route_update_from_dv(sender_addr, payload + dv_data_start, entry_count);

        /* 如果 HELLO 中带有当前根节点信息, 记录对端到根的跳数, 供树状收敛使用。 */
        if (root_addr != MESH_ADDR_UNASSIGNED) {
            for (uint8_t i = 0; i < entry_count; i++) {
                uint16_t dest = (uint16_t)(payload[dv_data_start + i * 3] |
                                           (payload[dv_data_start + i * 3 + 1] << 8));
                if (dest == root_addr) {
                    mesh_transport_update_peer_root_hop(conn_id, payload[dv_data_start + i * 3 + 2]);
                    break;
                }
            }
        }

        /* P-ECHO: 检查对端 DV 是否包含本节点地址 —— 验证 Server notify 通路 */
        uint16_t my_addr = g_mesh_node_addr;
        for (uint8_t i = 0; i < entry_count; i++) {
            uint16_t dest = (uint16_t)(payload[dv_data_start + i * 3] |
                                       (payload[dv_data_start + i * 3 + 1] << 8));
            if (dest == my_addr) {
                mesh_conn_entry_t *entry = mesh_transport_find_by_conn_id(conn_id);
                if (entry != NULL && !entry->notify_echo_ok) {
                    entry->notify_echo_ok = true;
                }
                break;
            }
        }
    } else if (identity_ok) {
        /* 无 DV 条目 且 身份匹配时，记录直连邻居 1-hop 路由. */
        mesh_route_update(sender_addr, sender_addr, 1,
                          (uint32_t)MESH_DV_ROUTE_EXPIRE_MULT * MESH_HELLO_INTERVAL_MS);
    }
}

/* 单播转发核心逻辑（内部函数，处理接收到的非本节点单播帧） */

/** 单播帧转发处理 */
static void forward_unicast(const uint8_t *data, uint16_t total_len, uint16_t conn_id)
{
    /* F30: FC 活跃期间暂停单播转发, 避免并发 SLE 发送崩溃 */
    if (mesh_transport_is_tx_locked()) {
        return;
    }
    /* F-C: SLE QoS 背压 — 链路拥塞时暂停转发, 防止写入队列溢出导致内存泄漏 */
    if (mesh_transport_is_sle_busy()) {
        return;
    }

    static mesh_frame_t fwd;
    if (frame_prepare_forward(&fwd, data, total_len) == 0) {
        return;
    }

    if (fwd.header.ttl == 0) {
        return;
    }

    uint16_t dst_addr = fwd.header.dst_addr;

    /* 策略 1: 目标是直连邻居 → 直接发送（优先于路由表查询） */
    uint16_t next_hop = MESH_ADDR_UNASSIGNED;
    if (mesh_transport_is_direct_neighbor(dst_addr)) {
        next_hop = dst_addr;    /* 直连邻居，直接发送 */
    }

    /* 策略 2: 非直连邻居，查询路由表获取下一跳 */
    if (next_hop == MESH_ADDR_UNASSIGNED) {
        next_hop = mesh_route_lookup(dst_addr);
    }

    if (next_hop != MESH_ADDR_UNASSIGNED) {
        /* 定向转发：将帧发送给 next_hop，并刷新路由表中该目标的有效期 */
        errcode_t ret = mesh_transport_send_to_neighbor(next_hop,
                                                         (const uint8_t *)&fwd, total_len);
        if (ret == ERRCODE_SUCC) {
            g_stats.rx_forwarded++;
            if (!g_mesh_log_suppress) {
                osal_printk("%s fwd unicast: dst=0x%04X via next_hop=0x%04X\r\n",
                            MESH_LOG_TAG, dst_addr, next_hop);
            }
        }
        return;
    }

    /* 策略 3: 无路由可用 → 洪泛转发（受流控限制） */
    if (!flood_rate_check()) {
        g_stats.rx_dropped_rate++;
        osal_printk("%s fwd unicast: rate limited, dropping dst=0x%04X\r\n",
                    MESH_LOG_TAG, dst_addr);
        return;
    }

    mesh_transport_send_to_all_neighbors((const uint8_t *)&fwd, total_len, conn_id);
    g_stats.rx_forwarded++;
}

/* 广播转发核心逻辑（内部函数，处理接收到的广播帧拥续转发） */

/** 广播帧转发处理 */
static void forward_broadcast(const uint8_t *data, uint16_t total_len, uint16_t conn_id)
{
    /* F30: FC 活跃期间暂停广播转发, 避免 BT 回调与 Mesh 任务并发调用 SLE 发送 API */
    if (mesh_transport_is_tx_locked()) {
        return;
    }
    /* F-C: SLE QoS 背压 — 链路拥塞时暂停转发, 防止写入队列溢出导致内存泄漏 */
    if (mesh_transport_is_sle_busy()) {
        return;
    }

    static mesh_frame_t fwd;
    if (frame_prepare_forward(&fwd, data, total_len) == 0) {
        return;
    }

    if (fwd.header.ttl == 0) {
        return;
    }

    /* 洪泛速率检查：超过窗口配额则丢弃，防止广播风暴 */
    if (!flood_rate_check()) {
        g_stats.rx_dropped_rate++;
        return;
    }

    mesh_transport_send_to_all_neighbors((const uint8_t *)&fwd, total_len, conn_id);
    g_stats.rx_forwarded++;
}

/* 核心数据接收处理入口 */

/** 数据接收处理入口（由 mesh_transport 层回调） */
void mesh_forward_on_data_received(uint16_t conn_id, const uint8_t *data, uint16_t len)
{
    if (data == NULL || len < MESH_HEADER_SIZE) {
        return;
    }

    const mesh_header_t *header = (const mesh_header_t *)data;

    /* 步骤 1: 验证帧头合法性（魔数、版本、长度） */
    if (!validate_frame(header, len)) {
        return;
    }

    uint16_t total_len = MESH_HEADER_SIZE + header->payload_len;
    g_stats.rx_total++;

    /* 步骤 2: CRC16 完整性校验，检测数据传输中是否发生损坏 */
    if (!verify_crc(data, total_len, header->checksum)) {
        g_stats.rx_dropped_crc++;
        osal_printk("%s fwd: CRC fail from 0x%04X seq=%d\r\n",
                    MESH_LOG_TAG, header->src_addr, header->seq_num);
        return;
    }

    /* 步骤 3: 自环检测：丢弃本节点发出后被其他节点转回的帧 */
    if (header->src_addr == g_mesh_node_addr) {
        return;
    }

    /* 步骤 4: 环形去重缓存检查：通过 (src_addr, seq_num) 组合判重 */
    if (dedup_check_and_add(header->src_addr, header->seq_num)) {
        g_stats.rx_dropped_dup++;
        return;
    }

    /* 步骤 5: TTL 存活检查：TTL 为 0 表示帧已经达到最大传播距离 */
    if (header->ttl == 0) {
        g_stats.rx_dropped_ttl++;
        return;
    }

    const uint8_t *payload = data + MESH_HEADER_SIZE;
    uint16_t payload_len = header->payload_len;

    if (!g_mesh_log_suppress) {
        osal_printk("%s fwd: type=0x%02X src=0x%04X dst=0x%04X seq=%d ttl=%d hop=%d\r\n",
                    MESH_LOG_TAG, header->msg_type, header->src_addr,
                    header->dst_addr, header->seq_num, header->ttl, header->hop_count);
    }

    /* P1-fix: conn_id 身份守卫机制。 */
    uint16_t sender_mesh_addr = mesh_transport_get_mesh_addr(conn_id);

    /* F17 补丁: Server 端连接的 mesh_addr 快速填充。 */
    if (sender_mesh_addr == MESH_ADDR_UNASSIGNED && header->hop_count == 0) {
        mesh_transport_update_mesh_addr(conn_id, header->src_addr);
        sender_mesh_addr = header->src_addr;
        osal_printk("%s F17: fast addr fill conn_id=%d -> 0x%04X\r\n",
                    MESH_LOG_TAG, conn_id, header->src_addr);
    }

    /* P20: 原 P1-fix 在 hop_count==0 且 src_addr != sender_mesh_addr 时直接丢弃。 */
    bool identity_mismatch = false;
    if (header->hop_count == 0 &&
        sender_mesh_addr != MESH_ADDR_UNASSIGNED &&
        header->src_addr != sender_mesh_addr) {
        identity_mismatch = true;
        osal_printk("%s P20: conn_id=%d identity mismatch: locked=0x%04X src=0x%04X (allow)\r\n",
                    MESH_LOG_TAG, conn_id, sender_mesh_addr, header->src_addr);
    }

    /* ---- 反向路由学习：从转发帧中提取路由信息 ---- */
    if (!identity_mismatch &&
        sender_mesh_addr != MESH_ADDR_UNASSIGNED &&
        header->src_addr != sender_mesh_addr) {
        /* src 不是直连邻居，学习反向路由：src_addr 可经 sender_mesh_addr 到达 */
        mesh_route_update(header->src_addr, sender_mesh_addr,
                          header->hop_count + 1,
                          (uint32_t)MESH_DV_ROUTE_EXPIRE_MULT * MESH_HELLO_INTERVAL_MS);
    }

    /* 直连邻居的单播帧：更新/添加 1 跳路由。 */
    if (header->msg_type == MESH_MSG_UNICAST &&
        header->hop_count == 0 &&
        sender_mesh_addr != MESH_ADDR_UNASSIGNED &&
        header->src_addr == sender_mesh_addr) {
        mesh_route_update(header->src_addr, sender_mesh_addr,
                          1,
                          (uint32_t)MESH_DV_ROUTE_EXPIRE_MULT * MESH_HELLO_INTERVAL_MS);
    }

    /* ---- 按消息类型分发处理 ---- */
    switch (header->msg_type) {
        case MESH_MSG_HELLO:
            process_hello(conn_id, payload, payload_len);
            return;

        case MESH_MSG_BROADCAST:
            /* 广播帧：先交给应用层处理本地数据，然后转发给其他邻居 */
            if (g_app_rx_callback != NULL) {
                g_app_rx_callback(header->src_addr, payload, payload_len);
            }
            g_stats.rx_for_me++;
            forward_broadcast(data, total_len, conn_id);
            return;

        case MESH_MSG_UNICAST:
            if (header->dst_addr == g_mesh_node_addr) {
                /* 目标是本节点：交给应用层处理 */
                g_stats.rx_for_me++;
                if (g_app_rx_callback != NULL) {
                    g_app_rx_callback(header->src_addr, payload, payload_len);
                }
            } else {
                /* 目标不是本节点：需要转发给下一跳 */
                forward_unicast(data, total_len, conn_id);
            }
            return;

        default:
            osal_printk("%s fwd: unknown type 0x%02X\r\n",
                        MESH_LOG_TAG, header->msg_type);
            return;
    }
}

/* 应用层单播发送接口 */

/** 发送单播数据（应用层调用） */
errcode_t mesh_forward_send_unicast(uint16_t dst_addr, const uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0 || len > MESH_MAX_PAYLOAD) {
        return ERRCODE_INVALID_PARAM;
    }

    /* 目标地址为本节点时，直接回调应用层（本地回环，无需发送） */
    if (dst_addr == g_mesh_node_addr) {
        if (g_app_rx_callback != NULL) {
            g_app_rx_callback(g_mesh_node_addr, data, len);
        }
        return ERRCODE_SUCC;
    }

    /* static: 避免 520B mesh_frame_t 占用栈空间，单播发送路径栈深度同样很深 */
    static mesh_frame_t frame;
    uint16_t total_len = mesh_forward_build_frame(&frame, MESH_MSG_UNICAST, dst_addr, data, len);
    if (total_len == 0) {
        return ERRCODE_FAIL;
    }

    g_stats.tx_unicast++;

    /* 路径 1: 目标是直连邻居 → 直接发送（最优路径） */
    if (mesh_transport_is_direct_neighbor(dst_addr)) {
        return mesh_transport_send_to_neighbor(dst_addr, (const uint8_t *)&frame, total_len);
    }

    /* 路径 2: 查询路由表获取下一跳 */
    uint16_t next_hop = mesh_route_lookup(dst_addr);
    if (next_hop != MESH_ADDR_UNASSIGNED) {
        return mesh_transport_send_to_neighbor(next_hop, (const uint8_t *)&frame, total_len);
    }

    /* 路径 3: 无可用路由 → DV 协议下路由始终主动维护，无路由即不可达，丢弃 */
    osal_printk("%s send unicast: no route to 0x%04X, drop\r\n",
                MESH_LOG_TAG, dst_addr);

    return ERRCODE_SUCC;
}

/* 应用层广播发送接口 */

/** 发送广播数据（应用层调用） */
errcode_t mesh_forward_send_broadcast(const uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0 || len > MESH_MAX_PAYLOAD) {
        return ERRCODE_INVALID_PARAM;
    }

    /* static: 避免 520B mesh_frame_t 占用栈空间，防止 MCAST FC 广播路径栈溢出 */
    static mesh_frame_t frame;
    uint16_t total_len = mesh_forward_build_frame(&frame, MESH_MSG_BROADCAST,
                                                   MESH_ADDR_BROADCAST, data, len);
    if (total_len == 0) {
        return ERRCODE_FAIL;
    }

    g_stats.tx_broadcast++;
    return mesh_transport_send_to_all_neighbors((const uint8_t *)&frame, total_len, 0xFFFF);
}

/* HELLO 报文发送 */

/** 发送 HELLO 报文（邻居发现 + 两跳路由学习） */
errcode_t mesh_forward_send_hello(void)
{
    /* Poison Reverse: 为每个邻居单独构建 DV-HELLO，poisoned routes hops=0xFF */
    uint16_t nbr_addrs[MESH_HELLO_MAX_NEIGHBORS];
    uint8_t nbr_count = mesh_transport_get_all_neighbor_addrs(nbr_addrs, MESH_HELLO_MAX_NEIGHBORS);
    if (nbr_count == 0) {
        return ERRCODE_SUCC;
    }

    /* DV-HELLO 载荷格式: [own_addr(2B)] [entry_count(1B)] [dest(2B)|hops(1B)] ... */
    uint8_t hello_payload[3 + MESH_ROUTE_TABLE_SIZE * 3];
    static mesh_frame_t frame;

    for (uint8_t n = 0; n < nbr_count; n++) {
        if (nbr_addrs[n] == MESH_ADDR_UNASSIGNED) {
            continue;
        }

        /* 填入本节点 Mesh 地址（小端序） */
        hello_payload[0] = (uint8_t)(g_mesh_node_addr & 0xFF);
        hello_payload[1] = (uint8_t)((g_mesh_node_addr >> 8) & 0xFF);

        /* 构建针对该邻居的 DV 路由摘要（Poison Reverse） */
        uint8_t entry_count = mesh_route_build_dv_summary(hello_payload + 3,
                                                           MESH_ROUTE_TABLE_SIZE,
                                                           nbr_addrs[n]);
        hello_payload[2] = entry_count;
        uint16_t idx = 3 + entry_count * 3;

        /* 构建帧，TTL 强制设为 1（HELLO 仅传播一跳），重新计算 CRC */
        uint16_t total_len = mesh_forward_build_frame(&frame, MESH_MSG_HELLO,
                                                       MESH_ADDR_BROADCAST,
                                                       hello_payload, idx);
        if (total_len == 0) {
            continue;
        }
        frame.header.ttl = 1;
        frame_calc_and_set_crc(&frame, total_len);

        mesh_transport_send_to_neighbor(nbr_addrs[n],
                                        (const uint8_t *)&frame, total_len);
    }

    g_stats.tx_hello++;
    return ERRCODE_SUCC;
}

/* 统计信息接口 */

const mesh_forward_stats_t *mesh_forward_get_stats(void)
{
    return &g_stats;
}

void mesh_forward_reset_stats(void)
{
    (void)memset_s(&g_stats, sizeof(g_stats), 0, sizeof(g_stats));
}

void mesh_forward_print_stats(void)
{
    osal_printk("%s === Forward Stats ===\r\n", MESH_LOG_TAG);
    osal_printk("%s TX: unicast=%d, bcast=%d, hello=%d\r\n", MESH_LOG_TAG,
                g_stats.tx_unicast, g_stats.tx_broadcast, g_stats.tx_hello);
    osal_printk("%s RX: total=%d, for_me=%d, fwd=%d\r\n", MESH_LOG_TAG,
                g_stats.rx_total, g_stats.rx_for_me, g_stats.rx_forwarded);
    osal_printk("%s DROP: dup=%d, ttl=%d, crc=%d, rate=%d\r\n", MESH_LOG_TAG,
                g_stats.rx_dropped_dup, g_stats.rx_dropped_ttl,
                g_stats.rx_dropped_crc, g_stats.rx_dropped_rate);
    osal_printk("%s HELLO rx=%d\r\n", MESH_LOG_TAG, g_stats.rx_hello);
}