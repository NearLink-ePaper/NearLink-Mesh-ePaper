/**
 * @file  mesh_forward.c
 * @brief SLE Mesh 网络转发层实现
 *
 * @details 本文件实现了 SLE Mesh 转发层的全部内部逻辑，包含以下核心功能：
 *   - CRC16-CCITT 校验
 *   - 环形去重缓存
 *   - 广播洪泛 + 流量控制
 *   - 单播转发策略：直连邻居 → 路由表查询 → 丢弃
 *   - HELLO-DV 报文处理：解析 DV 路由摘要，更新全网路由表
 *   - 反向路由学习：从转发帧中提取路由信息
 *   - 统计信息采集与打印
 *
 * @note 关键配置参数均定义在 mesh_config.h 中，可根据实际场景调整：
 *       - MESH_DEDUP_CACHE_SIZE：去重缓存大小，默认 64，网络规模大时建议增大
 *       - MESH_FLOOD_WINDOW_MS / MESH_FLOOD_RATE_LIMIT：洪泛窗口和速率限制
 *       - MESH_DEFAULT_TTL：默认 TTL 跳数，决定帧的最大传播范围
 *       - MESH_HELLO_MAX_NEIGHBORS：HELLO-DV 帧携带的最大路由条目数
 *
 * Copyright (c) 2026. All rights reserved.
 *
 * History:
 * 2026-02-07, 创建文件（P0 基础版本）。
 * 2026-02-07, P1 阶段：新增洪泛速率限制、HELLO 处理、统计信息。
 * 2026-02-08, P2 阶段：替换 AODV 为 DV 主动路由，移除待发送队列。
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

/** @brief 最近一次应用层回调收到的帧的 hop_count */
uint16_t g_last_rx_hop_count = 0;

/* ============================================================
 *  去重缓存（环形缓冲区）
 *
 *  @note 采用环形缓冲区（Ring Buffer）策略存储已处理帧的唯一标识，
 *        用于检测并丢弃重复帧。每个条目由 (src_addr << 16 | seq_num)
 *        组成 32 位唯一标识。当缓存满时，新条目自动覆盖最旧条目，
 *        无需显式清理。缓存大小由 MESH_DEDUP_CACHE_SIZE 宏控制（默认 64），
 *        网络规模大或帧频率高时建议适当增大以降低误判率。
 * ============================================================ */

/**
 * @brief  去重缓存条目结构体
 */
typedef struct {
    uint32_t msg_id;    /**< 帧唯一标识：高 16 位 = src_addr，低 16 位 = seq_num */
} mesh_dedup_entry_t;

/** @brief 去重缓存数组，容量由 MESH_DEDUP_CACHE_SIZE 宏定义 */
static mesh_dedup_entry_t g_dedup_cache[MESH_DEDUP_CACHE_SIZE];
/** @brief 环形缓冲区写入头指针，指向下一个将被覆盖的位置 */
static uint16_t g_dedup_head = 0;
/** @brief 环形缓冲区当前有效条目数（最大不超过 MESH_DEDUP_CACHE_SIZE） */
static uint16_t g_dedup_count = 0;

/* ============================================================
 *  本节点序列号
 *  @note 每发出一个新帧时自动递增，与源地址组合构成全网唯一标识，
 *        用于接收端去重。重启后从 0 开始，不影响去重正确性
 *        （因为去重缓存也会被清零）。
 * ============================================================ */
static uint16_t g_local_seq_num = 0;

/* ============================================================
 *  应用层接收回调指针
 *  @note 当收到目标为本节点的单播帧或广播帧时，通过此回调
 *        将载荷数据递交给应用层。通过 mesh_forward_register_app_rx_callback()
 *        注册，传入 NULL 可取消注册。
 * ============================================================ */
static mesh_rx_callback_t g_app_rx_callback = NULL;

/* ============================================================
 *  洪泛流量控制 - 滑动窗口计数器
 *
 *  @note 采用固定时间窗口的滑动计数器策略：
 *        - 窗口时长由 MESH_FLOOD_WINDOW_MS 宏控制（默认 1000ms）
 *        - 窗口内最大允许转发帧数由 MESH_FLOOD_RATE_LIMIT 宏控制（默认 20）
 *        - 超过限制的帧将被丢弃，计入 rx_dropped_rate 统计
 *        实际部署时可根据网络密度和带宽调整这两个参数：
 *        网络密度高时可降低 MESH_FLOOD_RATE_LIMIT，
 *        带宽充裕时可增大 MESH_FLOOD_RATE_LIMIT 提高吸收率。
 * ============================================================ */

/** @brief 当前流控窗口的起始时间戳（ms，由 osal_get_tick_ms() 获取） */
static uint32_t g_flood_window_start_ms = 0;
/** @brief 当前窗口内已转发的帧计数 */
static uint16_t g_flood_count_in_window = 0;

/* ============================================================
 *  转发层统计计数器
 * ============================================================ */
static mesh_forward_stats_t g_stats = { 0 };

/* ============================================================
 *  CRC16-CCITT 校验算法
 *
 *  @note 算法参数：
 *        - 多项式：0x1021（CRC-CCITT 标准）
 *        - 初始值：0xFFFF
 *        - 处理方式：逐字节，每字节左移 8 位与 CRC 异或，然后逐位处理
 *        - 最高位为 1 时左移并异或多项式，否则仅左移
 *        - 无最终异或操作
 *        此算法广泛用于嵌入式通信协议，能有效检测数据传输中的位错误。
 * ============================================================ */

/**
 * @brief  计算 CRC16-CCITT 校验值
 * @param[in] data  待计算数据的缓冲区指针
 * @param[in] len   数据长度（字节）
 * @return 16 位 CRC 校验值
 */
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

/* ============================================================
 *  去重检查：基于环形缓冲区的帧重复检测
 *
 *  @note 算法原理：
 *        1. 将 (src_addr, seq_num) 组合为 32 位 msg_id 作为帧唯一标识
 *        2. 从环形缓冲区最新位置向前遍历查找是否存在相同 msg_id
 *        3. 若找到则为重复帧（返回 true），不再插入
 *        4. 若未找到则为新帧，将 msg_id 插入头指针位置，头指针前移
 *        5. 缓存满后自动覆盖最旧条目（环形覆盖策略）
 *
 *  @note 性能考量：线性遍历 O(N)，但 N 较小（默认 64），
 *        对于嵌入式场景已足够高效。若网络规模极大，
 *        可考虑改用哈希表实现。
 * ============================================================ */

/**
 * @brief  检查帧是否重复，若不重复则加入去重缓存
 * @param[in] src_addr  帧的源地址
 * @param[in] seq_num   帧的序列号
 * @return true  = 重复帧（已在缓存中找到，应丢弃）
 * @return false = 新帧（已加入缓存，应继续处理）
 */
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

/* ============================================================
 *  洪泛速率限制 - 滑动窗口流量控制
 *
 *  @note 算法原理：
 *        1. 判断当前时间是否超出当前窗口（MESH_FLOOD_WINDOW_MS）
 *        2. 超出则重置窗口起始时间和计数器
 *        3. 判断当前窗口内计数器是否达到上限（MESH_FLOOD_RATE_LIMIT）
 *        4. 达到上限则拒绝转发（返回 false），否则允许并递增计数
 * ============================================================ */

/**
 * @brief  检查洪泛速率是否允许继续转发
 * @return true  = 允许转发（未超过速率限制）
 * @return false = 拒绝转发（已达到当前窗口的最大转发数）
 */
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

/* ============================================================
 *  帧封装辅助：计算 CRC16 并填写到帧头 checksum 字段
 *  @note 计算前先将 checksum 字段置 0，确保 CRC 计算覆盖整个帧内容
 *        （包含帧头 + 载荷），保证校验一致性。
 * ============================================================ */

/**
 * @brief  计算帧的 CRC16 并填入 header.checksum
 * @param[in,out] frame      帧结构体指针，checksum 字段将被更新
 * @param[in]     total_len  帧总长度（MESH_HEADER_SIZE + payload_len）
 */
static void frame_calc_and_set_crc(mesh_frame_t *frame, uint16_t total_len)
{
    frame->header.checksum = 0;  /* 先清零 checksum 字段，避免旧值影响 CRC 计算 */
    frame->header.checksum = mesh_forward_crc16((const uint8_t *)frame, total_len);
}

/* ============================================================
 *  帧转发辅助：复制帧数据并调整转发字段
 *  @note 转发前将 TTL 减 1、hop_count 加 1，然后重新计算 CRC。
 *        这确保每一次转发都会更新帧的转发状态，
 *        接收方可通过 hop_count 区分直连帧和转发帧。
 * ============================================================ */

/**
 * @brief  准备转发帧：复制原始数据、TTL-1、hop_count+1、重算 CRC
 * @param[out] fwd        输出的转发帧结构体
 * @param[in]  data       原始接收到的帧数据
 * @param[in]  total_len  原始帧的总长度（字节）
 * @return 成功返回帧总长度；输入长度超过 mesh_frame_t 大小时返回 0
 */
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

/* ============================================================
 *  初始化 / 反初始化 / 回调注册
 * ============================================================ */

/**
 * @brief  初始化转发层：清零所有内部状态
 * @details 依次清零去重缓存、本地序列号、应用层回调、流控窗口、
 *          统计计数器，以确保转发层从干净状态启动。
 * @return ERRCODE_SUCC 成功
 */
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

/**
 * @brief  反初始化转发层：清除应用层回调指针
 */
void mesh_forward_deinit(void)
{
    g_app_rx_callback = NULL;
}

/**
 * @brief  注册应用层数据接收回调
 * @param[in] cb  回调函数指针，传 NULL 可取消注册
 */
void mesh_forward_register_app_rx_callback(mesh_rx_callback_t cb)
{
    g_app_rx_callback = cb;
}

/* ============================================================
 *  构建 Mesh 帧
 *  @note 填充帧头各字段（魔数、版本、消息类型、TTL、源/目标地址、
 *        序列号、跳数），复制载荷数据，最后计算并填入 CRC16 校验值。
 *        源地址自动使用本节点地址 g_mesh_node_addr，
 *        序列号 g_local_seq_num 在每次调用时自动递增。
 * ============================================================ */

/**
 * @brief  构建完整的 Mesh 帧（帧头 + 载荷 + CRC）
 * @param[out] frame        输出帧结构体指针，不可为 NULL
 * @param[in]  msg_type     消息类型（MESH_MSG_UNICAST / MESH_MSG_BROADCAST 等）
 * @param[in]  dst_addr     目标地址；广播时使用 MESH_ADDR_BROADCAST
 * @param[in]  payload      载荷数据指针，可为 NULL（当 payload_len == 0）
 * @param[in]  payload_len  载荷长度，不超过 MESH_MAX_PAYLOAD
 * @return 帧总长度（字节）；参数非法返回 0
 */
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

/* ============================================================
 *  帧头合法性验证
 *  @note 依次检查：魔数字段、版本号、数据最小长度、载荷长度合理性、
 *        实际数据长度是否足够包含声明的载荷。任一检查失败则返回 false。
 * ============================================================ */

/**
 * @brief  验证帧头合法性
 * @param[in] header    帧头指针
 * @param[in] data_len  接收到的原始数据总长度（字节）
 * @return true = 帧头合法，false = 帧头异常（应丢弃）
 */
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

/* ============================================================
 *  CRC 校验：将接收到的帧复制到临时缓冲区，清零 checksum 字段后
 *  重新计算 CRC16，与原始帧中保存的 checksum 比对。
 *  @note 必须使用临时副本，因为需要将 checksum 字段置 0 再计算，
 *        不能修改原始数据。
 * ============================================================ */

/**
 * @brief  校验帧的 CRC16 完整性
 * @param[in] data       原始帧数据指针
 * @param[in] total_len  帧总长度（字节）
 * @param[in] saved_crc  帧头中保存的 CRC16 值
 * @return true = CRC 校验通过，数据完整；false = 数据损坏
 */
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

/* ============================================================
 *  HELLO 报文处理：邻居发现 + 两跳路由学习
 *
 *  @note HELLO 报文由邻居节点周期发送，TTL=1 仅传播一跳。
 *        载荷格式（小端序）：
 *          [0-1]  发送者的 mesh_addr（2 字节）
 *          [2]    发送者的邻居数量 N（1 字节）
 *          [3..2+2N]  各邻居的 mesh_addr（每个 2 字节）
 *
 *        处理流程：
 *        1. 解析发送者的 mesh_addr，更新 conn_id → mesh_addr 映射
 *        2. 验证 conn_id 的已锁定地址是否匹配（防止 SLE conn_id 复用导致的污染）
 *        3. 解析邻居列表，对每个非本节点、非直连的邻居地址，
 *           学习两跳路由：该地址可经发送者地址作为下一跳到达（跳数 = 2）
 *
 *        两跳路由学习的意义：
 *        假设节点 A 收到节点 B 的 HELLO，其中邻居列表包含节点 C，
 *        则 A 学到：C 可经 B 到达（A → B → C）。
 * ============================================================ */

/**
 * @brief  处理接收到的 HELLO 报文
 * @param[in] conn_id      接收此 HELLO 的 SLE 连接标识符
 * @param[in] payload      HELLO 载荷数据指针
 * @param[in] payload_len  HELLO 载荷长度（字节），最小为 3
 */
static void process_hello(uint16_t conn_id, const uint8_t *payload, uint16_t payload_len)
{
    g_stats.rx_hello++;

    if (payload_len < 4) {
        return;
    }

    /* 解析发送者的 mesh_addr（小端序） */
    uint16_t sender_addr = (uint16_t)(payload[0] | (payload[1] << 8));

    /* 解析发送者的层数 */
    uint8_t sender_layer = payload[2];

    /* 更新 transport 层 conn_id → mesh_addr 映射 */
    mesh_transport_update_mesh_addr(conn_id, sender_addr);

    /* 存储对端层数到连接条目 */
    mesh_conn_entry_t *conn_entry = mesh_transport_find_by_conn_id(conn_id);
    if (conn_entry != NULL) {
        conn_entry->remote_layer = sender_layer;
    }

    /* P1-fix + F-A: 验证 conn_id 的已锁定地址.
     * 身份不匹配时 (SLE 交叉投递), 仍继续处理 DV 路由:
     * - 路由信息来自真实发送者, 有效可用
     * - sender_addr 可通过其他 conn_id 到达, next_hop 按 mesh_addr 匹配 */
    uint16_t locked_addr = mesh_transport_get_mesh_addr(conn_id);
    bool identity_ok = (locked_addr == MESH_ADDR_UNASSIGNED || locked_addr == sender_addr);

    /* 解析 DV 路由条目数量 */
    uint8_t entry_count = payload[3];

    /* DV 路由更新：每条 3 字节 [dest_lo, dest_hi, hops] */
    uint16_t dv_data_start = 4;
    uint16_t dv_data_len = payload_len - dv_data_start;
    uint8_t max_entries = dv_data_len / 3;
    if (entry_count > max_entries) {
        entry_count = max_entries;
    }

    if (entry_count > 0) {
        mesh_route_update_from_dv(sender_addr, payload + dv_data_start, entry_count);

        /* P-ECHO: 检查对端 DV 是否包含本节点地址 —— 验证 Server notify 通路
         * 如果对端的 DV 包含我们的地址, 说明它收到了我们的 HELLO, 即 notify 通路正常 */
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
        /* 无 DV 条目 且 身份匹配时，记录直连邻居 1-hop 路由.
         * 身份不匹配时跳过: sender 不在此 conn_id, 不应添加 1-hop 路由 */
        mesh_route_update(sender_addr, sender_addr, 1,
                          (uint32_t)MESH_DV_ROUTE_EXPIRE_MULT * MESH_HELLO_INTERVAL_MS);
    }

    /* 层数重算: g_my_layer = min(所有 ACTIVE 邻居的 remote_layer) + 1
     * GW 自身固定 layer=0, 不参与重算。
     * g_tree_locked 后跳过: 拓扑已锁定, 保持当前层数不变。
     * 若无任何邻居有有效 layer, 则保持 UNKNOWN。 */
    if (!g_tree_locked &&
        (g_known_gw_addr != g_mesh_node_addr || g_mesh_node_addr == 0)) {
        const mesh_conn_pool_t *pool = mesh_transport_get_pool();
        uint8_t min_nbr_layer = MESH_LAYER_UNKNOWN;
        for (uint8_t i = 0; i < MESH_MAX_CONNECTIONS; i++) {
            if (pool->entries[i].phase == CONN_ACTIVE &&
                pool->entries[i].remote_layer < min_nbr_layer) {
                min_nbr_layer = pool->entries[i].remote_layer;
            }
        }
        uint8_t new_layer = (min_nbr_layer < MESH_LAYER_UNKNOWN - 1) ?
                            (min_nbr_layer + 1) : MESH_LAYER_UNKNOWN;
        /* 上漂保护: 如果新 layer 比当前 layer 更大 (不含 UNKNOWN→已知),
         * 说明失去了上行父节点, 仅剩下行子节点 → 应立即回退 UNKNOWN,
         * 而非缓慢上漂 (否则需 ~250 个 HELLO 周期才能收敛)。
         * 例: L1(layer=1) 失去 GW(layer=0), 仅剩 L2(layer=2) 邻居,
         *     min=2 → new=3, 比当前 1 大 → 判定上漂, 直接 UNKNOWN。 */
        if (new_layer != MESH_LAYER_UNKNOWN &&
            g_my_layer != MESH_LAYER_UNKNOWN &&
            new_layer > g_my_layer) {
            new_layer = MESH_LAYER_UNKNOWN;
        }
        if (new_layer != g_my_layer) {
            osal_printk("[sle mesh] layer: %d -> %d (nbr_min=%d)\r\n",
                        g_my_layer, new_layer, min_nbr_layer);
            uint8_t old_layer = g_my_layer;
            g_my_layer = new_layer;

            /* 级联建树: layer 从 UNKNOWN 变为已知 → 安排 Client 扫描激活。
             * 延迟 = layer * 15s, 确保上层先填满 Client 槽再启动下层。
             * GW (layer=0) 的激活在 ble_gateway.c 中单独处理。 */
            if (old_layer == MESH_LAYER_UNKNOWN && new_layer != MESH_LAYER_UNKNOWN
                    && new_layer != MESH_LAYER_GW) {
                extern uint32_t g_client_activate_at_ms;
                uint32_t delay = (uint32_t)new_layer * MESH_TREE_CLIENT_DELAY_PER_LAYER_MS;
                g_client_activate_at_ms = osal_get_tick_ms() + delay;
                if (g_client_activate_at_ms == 0) g_client_activate_at_ms = 1;
                osal_printk("[sle mesh] Client activation in %lums (layer=%d)\r\n",
                            (unsigned long)delay, new_layer);
            }
            /* layer 从已知变为 UNKNOWN → 停止 Client 扫描 (脱离树) */
            if (old_layer != MESH_LAYER_UNKNOWN && new_layer == MESH_LAYER_UNKNOWN) {
                extern uint32_t g_client_activate_at_ms;
                g_client_activate_at_ms = 0;
                osal_printk("[sle mesh] Client deactivated (left tree)\r\n");
            }
        }
    }
}

/* ============================================================
 *  单播转发核心逻辑（内部函数，处理接收到的非本节点单播帧）
 *
 *  @note 转发策略（P2 阶段改进）：
 *    1. 目标是直连邻居 → 直接发送（优先于路由表，避免过时路由覆盖邻居关系）
 *    2. 查路由表 → 经 next_hop 定向转发，并刷新路由有效期
 *    3. 无路由 → 受流控限制的洪泛转发（因为这是转发别人的帧，
 *       只能尽力洪泛）
 * ============================================================ */

/**
 * @brief  单播帧转发处理
 * @param[in] data       原始接收到的帧数据
 * @param[in] total_len  帧总长度（字节）
 * @param[in] conn_id    接收此帧的 SLE 连接 ID（洪泛时排除该连接）
 */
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

    /* 策略 3: 无路由可用 → 洪泛转发（受流控限制）
     * 注意：这里是转发别人的帧，不是本节点发起的。
     * 我们只能在流控允许的范围内尽力洪泛。
     * 这避免了无流控洪泛带来的广播风暴问题。 */
    if (!flood_rate_check()) {
        g_stats.rx_dropped_rate++;
        osal_printk("%s fwd unicast: rate limited, dropping dst=0x%04X\r\n",
                    MESH_LOG_TAG, dst_addr);
        return;
    }

    mesh_transport_send_to_all_neighbors((const uint8_t *)&fwd, total_len, conn_id);
    g_stats.rx_forwarded++;
}

/* ============================================================
 *  广播转发核心逻辑（内部函数，处理接收到的广播帧拥续转发）
 *  @note TTL 递减、hop_count 递增后，受洪泛速率限制约束，
 *        洪泛至所有邻居（排除接收来源 conn_id）。
 * ============================================================ */

/**
 * @brief  广播帧转发处理
 * @param[in] data       原始接收到的帧数据
 * @param[in] total_len  帧总长度（字节）
 * @param[in] conn_id    接收此帧的 SLE 连接 ID（洪泛时排除该连接以避免回弹）
 */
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

/* ============================================================
 *  核心数据接收处理入口
 *
 *  @note 转发层处理所有入站数据的统一入口，由 mesh_transport 层回调。
 *        内部处理流程严格按顺序执行：
 *        1. 帧头合法性验证（魔数、版本、长度）
 *        2. CRC16 完整性校验
 *        3. 自环检测（丢弃自己发出后被其他节点转回的帧）
 *        4. 环形去重缓存检查（基于 src_addr + seq_num）
 *        5. TTL 存活检查
 *        6. conn_id 身份守卫（对直连帧验证源地址与 conn_id 的绑定关系）
 *        7. 反向路由学习（从转发帧和直连单播帧中提取路由信息）
 *        8. 按消息类型分发：
 *           - MESH_MSG_HELLO:    转 HELLO 处理流程
 *           - MESH_MSG_BROADCAST: 交应用层 + 洪泛转发
 *           - MESH_MSG_UNICAST:  目标为本节点则交应用层，否则转发
 * ============================================================ */

/**
 * @brief  数据接收处理入口（由 mesh_transport 层回调）
 * @param[in] conn_id  SLE 连接标识符
 * @param[in] data     原始数据缓冲区（帧头 + 载荷），不可为 NULL
 * @param[in] len      数据长度（字节），必须 >= MESH_HEADER_SIZE
 */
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

    /* P1-fix: conn_id 身份守卫机制。
     * SLE 协议栈的 server/client 双通道可能复用同一 conn_id，
     * 导致来自不同节点的帧以相同 conn_id 到达。
     * 对于直连帧（hop_count == 0），源地址必须与该 conn_id 的锁定地址一致，
     * 否则丢弃以防止路由表污染。 */
    uint16_t sender_mesh_addr = mesh_transport_get_mesh_addr(conn_id);

    /* F17 补丁: Server 端连接的 mesh_addr 快速填充。
     * P4 补丁让 Server 端的 mesh_addr 初始为 UNASSIGNED，等待 HELLO 到达。
     * 但 HELLO 周期 5 秒，在此窗口内拓扑查询、反向路由学习等均无法工作。
     * 优化: 对于直连帧（hop_count == 0），src_addr 就是直连邻居的真实地址，
     * 可安全地立即填充 mesh_addr，不必等待 HELLO。
     * 此操作受 mesh_transport_update_mesh_addr() 的 P1-fix 锁定机制保护，
     * 一旦设定不会被后续帧覆盖。 */
    if (sender_mesh_addr == MESH_ADDR_UNASSIGNED && header->hop_count == 0) {
        mesh_transport_update_mesh_addr(conn_id, header->src_addr);
        sender_mesh_addr = header->src_addr;
        osal_printk("%s F17: fast addr fill conn_id=%d -> 0x%04X\r\n",
                    MESH_LOG_TAG, conn_id, header->src_addr);
    }

    /* P20: 原 P1-fix 在 hop_count==0 且 src_addr != sender_mesh_addr 时直接丢弃。
     * 但 SLE 协议栈存在 conn_id 路由异常（如 exchange_info 失败后数据被送到
     * 错误的 conn_id），会导致合法帧被误杀，引发 topo 查询 0 回复等问题。
     * 改进: 不再 hard-drop，而是标记 identity_mismatch，
     * 跳过反向路由学习（保留 P1 路由保护），但仍允许帧进入消息分发。
     * HELLO 的 process_hello() 已有独立的身份校验，不受影响。 */
    bool identity_mismatch = false;
    if (header->hop_count == 0 &&
        sender_mesh_addr != MESH_ADDR_UNASSIGNED &&
        header->src_addr != sender_mesh_addr) {
        identity_mismatch = true;
        osal_printk("%s P20: conn_id=%d identity mismatch: locked=0x%04X src=0x%04X (allow)\r\n",
                    MESH_LOG_TAG, conn_id, sender_mesh_addr, header->src_addr);
    }

    /* ---- 反向路由学习：从转发帧中提取路由信息 ----
     * 如果帧的源地址不是直连邻居（即该帧经过了多跳转发），
     * 则可学习到：src_addr 可经 sender_mesh_addr 作为下一跳到达。
     * 路由跳数 = hop_count + 1（因为从本节点到 sender 还需一跳）。
     * P20: 身份不匹配时跳过，避免用错误的 next_hop 污染路由表。 */
    if (!identity_mismatch &&
        sender_mesh_addr != MESH_ADDR_UNASSIGNED &&
        header->src_addr != sender_mesh_addr) {
        /* src 不是直连邻居，学习反向路由：src_addr 可经 sender_mesh_addr 到达 */
        mesh_route_update(header->src_addr, sender_mesh_addr,
                          header->hop_count + 1,
                          (uint32_t)MESH_DV_ROUTE_EXPIRE_MULT * MESH_HELLO_INTERVAL_MS);
    }

    /* 直连邻居的单播帧：更新/添加 1 跳路由。
     * 当直连邻居发来单播帧时（hop_count == 0 且 src == sender），
     * 主动添加/刷新 1 跳路由，替换可能存在的过时多跳条目。 */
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
            /* 广播帧：先转发给邻居，再交给应用层处理。
             * 顺序很重要：应用层回调 (如 GW_CLAIM) 可能断开连接，
             * 若先回调再转发，被断开的邻居收不到广播，导致 GW_CLAIM
             * 无法传播到下游节点。先转发再回调保证全网收到。 */
            g_last_rx_hop_count = header->hop_count;
            g_stats.rx_for_me++;
            forward_broadcast(data, total_len, conn_id);
            if (g_app_rx_callback != NULL) {
                g_app_rx_callback(header->src_addr, payload, payload_len);
            }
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

/* ============================================================
 *  应用层单播发送接口
 *
 *  @note DV 路由模式下，如无路由则直接丢弃并打印日志。
 * ============================================================ */

/**
 * @brief  发送单播数据（应用层调用）
 * @param[in] dst_addr  目标节点 Mesh 地址
 * @param[in] data      待发送的应用层数据，不可为 NULL
 * @param[in] len       数据长度，范围 [1, MESH_MAX_PAYLOAD]
 * @return ERRCODE_SUCC / ERRCODE_INVALID_PARAM / ERRCODE_FAIL
 */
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

/* ============================================================
 *  应用层广播发送接口
 *  @note 构建广播帧并洪泛至所有已连接的邻居节点。
 *        目标地址自动设为 MESH_ADDR_BROADCAST (0xFFFF)。
 * ============================================================ */

/**
 * @brief  发送广播数据（应用层调用）
 * @param[in] data  待发送的应用层数据，不可为 NULL
 * @param[in] len   数据长度，范围 [1, MESH_MAX_PAYLOAD]
 * @return ERRCODE_SUCC / ERRCODE_INVALID_PARAM / ERRCODE_FAIL
 */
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

/* ============================================================
 *  HELLO 报文发送
 *  @note 构建 HELLO 载荷（本节点地址 + 邻居列表），TTL 固定为 1，
 *        广播至所有邻居。接收方通过 process_hello() 处理。
 * ============================================================ */

/**
 * @brief  发送 HELLO 报文（邻居发现 + 两跳路由学习）
 * @return ERRCODE_SUCC / ERRCODE_FAIL
 * @note   应以 MESH_HELLO_INTERVAL_MS 为间隔周期调用
 */
errcode_t mesh_forward_send_hello(void)
{
    /* Poison Reverse: 为每个邻居单独构建 DV-HELLO，poisoned routes hops=0xFF */
    uint16_t nbr_addrs[MESH_HELLO_MAX_NEIGHBORS];
    uint8_t nbr_count = mesh_transport_get_all_neighbor_addrs(nbr_addrs, MESH_HELLO_MAX_NEIGHBORS);
    if (nbr_count == 0) {
        return ERRCODE_SUCC;
    }

    /* DV-HELLO 载荷格式: [own_addr(2B)] [my_layer(1B)] [entry_count(1B)] [dest(2B)|hops(1B)] ... */
    uint8_t hello_payload[4 + MESH_ROUTE_TABLE_SIZE * 3];
    static mesh_frame_t frame;

    for (uint8_t n = 0; n < nbr_count; n++) {
        if (nbr_addrs[n] == MESH_ADDR_UNASSIGNED) {
            continue;
        }

        /* 填入本节点 Mesh 地址（小端序） */
        hello_payload[0] = (uint8_t)(g_mesh_node_addr & 0xFF);
        hello_payload[1] = (uint8_t)((g_mesh_node_addr >> 8) & 0xFF);

        /* 填入本节点层数 */
        hello_payload[2] = g_my_layer;

        /* 构建针对该邻居的 DV 路由摘要（Poison Reverse） */
        uint8_t entry_count = mesh_route_build_dv_summary(hello_payload + 4,
                                                           MESH_ROUTE_TABLE_SIZE,
                                                           nbr_addrs[n]);
        hello_payload[3] = entry_count;
        uint16_t idx = 4 + entry_count * 3;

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

/* ============================================================
 *  统计信息接口
 * ============================================================ */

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