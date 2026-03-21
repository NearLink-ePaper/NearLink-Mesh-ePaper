/**
 * @file  mesh_forward.h
 * @brief SLE Mesh 网络转发层头文件
 *
 * @details 本文件定义了 SLE Mesh 转发层的所有公共接口和数据结构。
 *          转发层是 Mesh 网络的核心数据平面，负责以下功能：
 *          - CRC16-CCITT 校验：保障帧数据完整性（多项式 0x1021，初始值 0xFFFF）
 *          - 环形去重缓存：基于 (src_addr, seq_num) 组合判重，防止重复帧处理
 *          - 洪泛速率限制：滑动窗口计数器，抑制广播风暴
 *          - HELLO-DV 报文处理：周期性广播 DV 路由摘要，维护全网路由表
 *          - 单播转发策略：直连邻居 → 路由表查询 → 丢弃
 *          - 广播转发与洪泛控制（TTL 递减 + 速率限制）
 *          - 帧合法性验证（魔数 MESH_FRAME_MAGIC、版本号、CRC 校验）
 *          - 转发层统计信息采集与打印
 *
 * @note 调用方需在系统启动时先调用 mesh_forward_init() 完成初始化。
 *       如需接收应用层数据，需通过 mesh_forward_register_app_rx_callback() 注册回调。
 *       相关配置宏（如去重缓存大小、洪泛速率等）定义在 mesh_config.h 中，
 *       可根据实际网络规模和硬件资源进行调整。
 *
 * Copyright (c) 2026. All rights reserved.
 *
 * History:
 * 2026-02-07, 创建文件。
 * 2026-02-07, P1 阶段：新增速率限制、HELLO 处理、统计信息。
 * 2026-02-08, P2 阶段：替换 AODV 为 DV 主动路由。
 */

#ifndef MESH_FORWARD_H
#define MESH_FORWARD_H

#include <stdint.h>
#include "mesh_types.h"
#include "errcode.h"

#ifdef __cplusplus
#if __cplusplus
extern "C" {
#endif
#endif

/* ============================================================
 *  初始化 / 反初始化
 *  @note 初始化函数清零所有内部状态（去重缓存、序列号、
 *        流量控制计数器、统计计数器），
 *        必须在使用转发层任何其他接口之前调用。
 *        反初始化函数仅清除应用层回调指针。
 * ============================================================ */

/**
 * @brief  初始化转发层
 * @details 清零去重缓存、本地序列号、流量控制窗口及统计计数器，
 *          使转发层进入就绪状态。
 * @return ERRCODE_SUCC 表示初始化成功
 * @note   必须在调用其他 mesh_forward_xxx 接口之前调用本函数。
 *         如需重新初始化，可直接再次调用。
 */
errcode_t mesh_forward_init(void);

/**
 * @brief  反初始化转发层
 * @details 清除应用层接收回调指针，释放转发层资源。
 * @note   调用后不应再使用转发层的发送/接收功能。
 */
void mesh_forward_deinit(void);

/* ============================================================
 *  数据接收入口
 *  @note 本函数由 mesh_transport 层在收到完整数据帧时回调，
 *        是转发层处理所有入站数据的唯一入口。
 *        内部依次执行：帧验证 → CRC 校验 → 自环检测 → 去重 →
 *        TTL 检查 → 反向路由学习 → 按消息类型分发处理。
 * ============================================================ */

/**
 * @brief  数据接收处理入口（注册给 mesh_transport 的回调函数）
 * @details 从 mesh_transport 层接收原始数据，依次执行以下处理流程：
 *          1. 帧头验证（魔数、版本号、长度合法性）
 *          2. CRC16 完整性校验
 *          3. 自环检测（丢弃源地址为本节点的帧）
 *          4. 环形去重缓存检查（基于 src_addr + seq_num 组合判重）
 *          5. TTL 存活检查
 *          6. conn_id 身份守卫（防止 SLE 双通道复用导致的身份混淆）
 *          7. 反向路由学习（从转发帧中提取路由信息）
 *          8. 按 msg_type 分发：HELLO / 广播 / 单播
 *
 * @param[in] conn_id  SLE 连接标识符，标识数据来源的物理连接，
 *                     用于关联 mesh_addr 和身份验证
 * @param[in] data     接收到的原始数据缓冲区指针，包含完整的 mesh 帧
 *                     （帧头 + 载荷），不可为 NULL
 * @param[in] len      数据缓冲区有效字节数，必须 >= MESH_HEADER_SIZE
 *
 * @note   本函数在 mesh_transport 的接收上下文中被调用，
 *         处理过程中可能触发帧转发（调用 mesh_transport_send_xxx）。
 *         实际部署时需根据系统负载评估是否需要异步化处理。
 */
void mesh_forward_on_data_received(uint16_t conn_id, const uint8_t *data, uint16_t len);

/* ============================================================
 *  帧封装
 *  @note 构建完整的 Mesh 帧，填写帧头各字段并计算 CRC16 校验值。
 *        源地址自动填充为本节点地址（g_mesh_node_addr），
 *        序列号自动递增。
 * ============================================================ */

/**
 * @brief  构建 Mesh 帧（帧头 + 载荷 + CRC16）
 * @details 自动填充以下帧头字段：
 *          - magic: MESH_FRAME_MAGIC（帧起始魔数）
 *          - version: MESH_FRAME_VERSION（协议版本号）
 *          - src_addr: 本节点地址（g_mesh_node_addr）
 *          - seq_num: 本地序列号（自动递增，用于去重）
 *          - ttl: MESH_DEFAULT_TTL（默认生存时间跳数）
 *          - hop_count: 0（初始跳数计数）
 *          - checksum: 基于完整帧数据计算的 CRC16-CCITT 校验值
 *
 * @param[out] frame        输出帧结构体指针，不可为 NULL
 * @param[in]  msg_type     消息类型，取值参见 MESH_MSG_xxx 宏定义
 *                          （如 MESH_MSG_UNICAST / MESH_MSG_BROADCAST / MESH_MSG_HELLO 等）
 * @param[in]  dst_addr     目标地址；广播时使用 MESH_ADDR_BROADCAST (0xFFFF)
 * @param[in]  payload      载荷数据指针，可为 NULL（当 payload_len 为 0 时）
 * @param[in]  payload_len  载荷长度（字节），不可超过 MESH_MAX_PAYLOAD；
 *                          根据实际业务数据大小设置，超过限制将返回 0
 *
 * @return 构建成功返回帧总长度（MESH_HEADER_SIZE + payload_len）；
 *         参数非法时返回 0
 *
 * @note   返回的帧总长度可直接用于后续的 mesh_transport_send_xxx 调用。
 *         如需修改 TTL（例如 HELLO 报文设为 1），需在调用后手动修改
 *         frame->header.ttl 并重新调用 frame_calc_and_set_crc 更新 CRC。
 */
uint16_t mesh_forward_build_frame(mesh_frame_t *frame,
                                   uint8_t msg_type,
                                   uint16_t dst_addr,
                                   const uint8_t *payload,
                                   uint16_t payload_len);

/* ============================================================
 *  发送接口（供应用层和路由层调用）
 *  @note 提供单播、广播和 HELLO 三种发送方式。
 *        单播发送时按以下优先级选择路径：
 *          1. 直连邻居 → 直接发送（跳过路由表查询，避免过时路由覆盖）
 *          2. 路由表命中 → 经 next_hop 定向转发
 *          3. 无路由 → 丢弃（DV 路由通过 HELLO 被动学习）
 *        广播发送时将帧洪泛至所有已连接邻居节点。
 *        HELLO 发送时 TTL 固定为 1，仅传播一跳。
 * ============================================================ */

/**
 * @brief  发送单播数据
 * @details 构建单播帧并按优先级选择发送路径：
 *          1. 目标是直连邻居 → 直接发送（最优路径，零中间跳）
 *          2. 路由表中存在到目标的路由 → 经 next_hop 定向转发
 *          3. 无可用路由 → 丢弃并打印日志（DV 路由通过 HELLO-DV 被动学习）
 *          特殊情况：目标地址为本节点时，直接回调应用层（本地回环）
 *
 * @param[in] dst_addr  目标节点的 Mesh 地址（16 位）；
 *                      根据实际组网地址分配策略设置
 * @param[in] data      待发送的应用层数据指针，不可为 NULL
 * @param[in] len       数据长度（字节），范围 [1, MESH_MAX_PAYLOAD]；
 *                      超出范围返回 ERRCODE_INVALID_PARAM
 *
 * @return ERRCODE_SUCC           发送成功
 * @return ERRCODE_INVALID_PARAM  参数非法（data 为 NULL、len 为 0 或超限）
 * @return ERRCODE_FAIL           帧构建失败或无路由
 *
 * @note   当无路由到达目标时，数据包将被丢弃并打印日志。
 */
errcode_t mesh_forward_send_unicast(uint16_t dst_addr, const uint8_t *data, uint16_t len);

/**
 * @brief  发送广播数据
 * @details 构建广播帧（目标地址自动设为 MESH_ADDR_BROADCAST 0xFFFF）
 *          并洪泛至所有已连接的邻居节点。
 *
 * @param[in] data  待发送的应用层数据指针，不可为 NULL
 * @param[in] len   数据长度（字节），范围 [1, MESH_MAX_PAYLOAD]
 *
 * @return ERRCODE_SUCC           发送成功
 * @return ERRCODE_INVALID_PARAM  参数非法
 * @return ERRCODE_FAIL           帧构建失败
 *
 * @note   广播帧将被所有收到的节点转发（受 TTL 和洪泛速率限制约束），
 *         使用时需注意控制广播频率以避免网络拥塞。
 */
errcode_t mesh_forward_send_broadcast(const uint8_t *data, uint16_t len);

/**
 * @brief  发送 HELLO-DV 报文（携带距离向量路由摘要）
 * @details TTL 固定为 1，仅传播一跳。
 *          载荷格式：[own_addr(2B)] [entry_count(1B)] [dest(2B)|hops(1B)] ...
 *
 * @return ERRCODE_SUCC / ERRCODE_FAIL
 */
errcode_t mesh_forward_send_hello(void);



/* ============================================================
 *  统计信息
 *  @note 用于监控转发层的运行状态，包括各类帧的收发计数、
 *        丢弃原因分布以及 HELLO-DV 收发统计。
 *        可通过 mesh_forward_print_stats() 在串口输出所有统计信息。
 * ============================================================ */

/**
 * @brief  转发层统计信息结构体
 * @details 记录转发层运行过程中的各项计数器，用于性能监控和问题诊断。
 *          各字段在 mesh_forward_init() 或 mesh_forward_reset_stats() 时清零。
 */
typedef struct {
    uint32_t tx_unicast;        /**< 发送的单播帧总数（含直连发送、路由转发） */
    uint32_t tx_broadcast;      /**< 发送的广播帧总数 */
    uint32_t tx_hello;          /**< 发送的 HELLO 报文总数 */
    uint32_t rx_total;          /**< 接收到的有效帧总数（通过帧头验证后计入） */
    uint32_t rx_for_me;         /**< 目标为本节点的帧数（含广播帧和寻址到本节点的单播帧） */
    uint32_t rx_forwarded;      /**< 成功转发的帧数（单播定向转发 + 广播洪泛转发） */
    uint32_t rx_dropped_dup;    /**< 因重复而丢弃的帧数（环形去重缓存命中） */
    uint32_t rx_dropped_ttl;    /**< 因 TTL 耗尽而丢弃的帧数（TTL == 0） */
    uint32_t rx_dropped_crc;    /**< 因 CRC16 校验失败而丢弃的帧数（数据损坏） */
    uint32_t rx_dropped_rate;   /**< 因洪泛速率限制而丢弃的帧数（超出窗口配额） */
    uint32_t rx_hello;          /**< 接收到的 HELLO 报文总数 */
} mesh_forward_stats_t;

/**
 * @brief  获取转发层统计信息（只读）
 * @return 指向内部统计结构体的常量指针，始终有效（非 NULL）
 * @note   返回的指针指向模块内部静态变量，调用方不应长期缓存，
 *         因为统计值可能在中断或其他任务上下文中被更新。
 */
const mesh_forward_stats_t *mesh_forward_get_stats(void);

/**
 * @brief  重置转发层统计信息（所有计数器清零）
 * @note   常用于测试场景或周期性统计采集后重置基准值。
 */
void mesh_forward_reset_stats(void);

/**
 * @brief  打印转发层统计信息到调试串口
 * @details 以格式化文本输出所有统计计数器的当前值，包括：
 *          TX（单播/广播/HELLO）、RX（总数/本节点/转发）、
 *          DROP（重复/TTL/CRC/速率限制）、PENDING（入队/发送/过期）、
 *          HELLO-DV（收发计数）
 * @note   输出通过 osal_printk 发送至调试串口，适用于开发调试阶段。
 */
void mesh_forward_print_stats(void);

/* ============================================================
 *  应用层回调注册
 *  @note 注册应用层的数据接收回调函数。当转发层收到目标为本节点的
 *        单播帧或广播帧时，会调用此回调将载荷数据递交给应用层。
 *        同一时间仅支持一个回调函数，重复注册会覆盖前一个。
 * ============================================================ */

/**
 * @brief  注册应用层数据接收回调
 * @param[in] cb  回调函数指针，类型为 mesh_rx_callback_t；
 *                传入 NULL 可取消注册
 * @note   回调函数在转发层处理上下文中同步调用，
 *         应用层应避免在回调中执行耗时操作以免阻塞转发处理。
 */
void mesh_forward_register_app_rx_callback(mesh_rx_callback_t cb);

/* ============================================================
 *  CRC16-CCITT 校验接口
 *  @note 采用 CRC16-CCITT 标准算法（多项式 0x1021，初始值 0xFFFF），
 *        用于 Mesh 帧数据完整性校验。对外暴露供其他模块复用。
 * ============================================================ */

/**
 * @brief  计算 CRC16-CCITT 校验值
 * @details 算法参数：多项式 = 0x1021，初始值 = 0xFFFF，
 *          逐字节高位在前（MSB first）处理，不进行最终异或。
 *
 * @param[in] data  待计算数据的缓冲区指针
 * @param[in] len   数据长度（字节）
 *
 * @return 16 位 CRC 校验值
 */
uint16_t mesh_forward_crc16(const uint8_t *data, uint16_t len);

#ifdef __cplusplus
#if __cplusplus
}
#endif
#endif

#endif /* MESH_FORWARD_H */