/** BLE 网关模块 —— SLE Mesh 图片传输系统的手机通信桥梁 */
#include "osal_addr.h"
#include "osal_debug.h"
#include "soc_osal.h"
#include "securec.h"
#include "errcode.h"
#include "bts_def.h"
#include "bts_gatt_stru.h"
#include "bts_gatt_server.h"
#include "bts_le_gap.h"
#include "ble_gateway.h"
#include "mesh_api.h"
#include "mesh_config.h"
#include "mesh_route.h"
#include "mesh_transport.h"
#include "sle_uart_client.h"   /* P3: sle_uart_pause_scan / sle_uart_start_scan */
#include "epaper.h"            /* epaper_trigger_mesh_image() for gateway self display */
#include "image_receiver.h"    /* image_receiver_load_direct() for O10 self-send */

/* P1: 日志抑制全局标志 */
volatile bool g_mesh_log_suppress = false;

/* 基础配置宏定义 */
#define BLE_GW_LOG              "[ble gw]"   /**< 日志前缀标签，便于过滤网关相关日志 */
#define BLE_GW_SERVER_ID        2             /**< GATT Server ID，SDK 内部标识 */
#define BLE_GW_ADV_HANDLE       0x01          /**< BLE 广播句柄，单广播实例使用 0x01 */
#define BLE_GW_ADV_MIN_INTERVAL 0x60          /**< 广播最小间隔 (单位: 0.625ms)，0x60=60ms。缩小可加快被扫描发现的速度，但增加功耗 */
#define BLE_GW_ADV_MAX_INTERVAL 0xA0          /**< 广播最大间隔 (单位: 0.625ms)，0xA0=100ms。实际间隔在 [min, max] 间随机 */
#define BLE_GW_SERVICE_NUM      3             /**< 注册的 GATT 服务数量 (通用访问 + 通用属性 + 自定义FFE0)，全部启动后才开始广播 */

/* GATT UUID 定义 —— 自定义 16-bit UUID，手机端需匹配相同 UUID 才能通信 */
#define BLE_GW_UUID_SERVICE     0xFFE0        /**< 自定义服务 UUID */
#define BLE_GW_UUID_TX          0xFFE1        /**< TX 特征 UUID (网关→手机, Notify) */
#define BLE_GW_UUID_RX          0xFFE2        /**< RX 特征 UUID (手机→网关, Write/WriteNoRsp) */
#define BLE_GW_UUID_CCC         0x2902        /**< 客户端特征配置描述符 UUID (标准 CCCD) */

#define UART16_LEN              2             /**< 16-bit UUID 字节长度 */
#define BD_ADDR_LEN_LOCAL       6             /**< BLE MAC 地址长度 (6 字节) */
#define MAX_NAME_LENGTH         20            /**< BLE 广播名称最大长度 (字节) */
#define EXT_ADV_DATA_LEN        251           /**< 扩展广播数据最大长度 (BLE 5.0 规范) */

/* BLE 网关全局状态 */
static uint8_t  g_gw_server_id = 0;           /**< GATTS 注册后返回的 Server ID */
static uint16_t g_gw_conn_id = 0;             /**< 当前 BLE 连接的 Connection ID */
static uint8_t  g_gw_connected = 0;           /**< BLE 连接状态: 0=未连接, 1=已连接 */
static uint16_t g_gw_notify_handle = 0;       /**< TX 特征 (0xFFE1) 的值句柄，用于发送 Notify */
static uint8_t  g_gw_service_start_count = 0; /**< 已启动的 GATT 服务计数，达到 BLE_GW_SERVICE_NUM 后开始广播 */
static uint16_t g_gw_mtu = 23;                /**< 当前协商的 BLE MTU 大小 (默认 23, 连接后协商为 512) */
static uint8_t  g_gw_needs_reconnect = 0;     /**< 断连标记: 1=需要重新连接 (供外部模块查询) */

static uint8_t g_gw_adv_name[MAX_NAME_LENGTH] = "sle_gw_test";  /**< BLE 广播设备名称 (初始化时会改为 sle_gw_XXXX) */
static uint8_t g_gw_adv_name_len = 11;        /**< 广播名称当前长度 */
static uint8_t g_gw_ble_addr[] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0xAA }; /**< BLE MAC 地址 (初始化时根据 mesh 地址生成) */
static uint8_t g_gw_app_uuid[] = { 0xFF, 0xE0 }; /**< GATT 应用 UUID，与服务 UUID 对应 */

/* Mesh 层外部函数前向声明 */
extern uint16_t mesh_get_my_addr(void);       /**< 获取本节点的 Mesh 地址 (16-bit) */
extern void mesh_gateway_inject(uint16_t dst_addr, const uint8_t *data, uint16_t len); /**< 向 Mesh 注入数据帧，dst_addr=0xFFFF 为广播 */
extern uint8_t mesh_transport_get_all_neighbor_addrs(uint16_t *addrs, uint8_t max_count); /**< 获取所有直连邻居地址 */
extern uint8_t mesh_route_get_all_destinations(uint16_t *addrs, uint8_t *hops, uint8_t max_count); /**< 获取路由表中所有目的地及其跳数 */
extern errcode_t mesh_broadcast(const uint8_t *data, uint16_t len); /**< 向全网广播数据帧 */
extern void mesh_transport_set_turbo_mode(bool enable); /**< 设置 Turbo 模式 (快速连接间隔) */

/* 全网拓扑收集模块 */
#define TOPO_COLLECT_TIMEOUT_MS   MESH_TOPO_COLLECT_TIMEOUT_MS  /** < 拓扑收集超时时间 (ms)。 */
#define TOPO_MAX_NODES            MESH_TOPO_MAX_NODES           /**< 最大可记录的拓扑节点数。支持 64 节点组网 */
#define TOPO_MAGIC                0xFE   /**< 拓扑广播帧的魔术字节，用于区分拓扑命令与普通数据 */
#define TOPO_REQ_CMD              0x01   /**< 拓扑请求命令码 */
#define TOPO_RESP_CMD             0x02   /**< 拓扑响应命令码 */
#define TOPO_REBUILD_PREPARE_REQ  MESH_TOPO_REBUILD_PREPARE_REQ
#define TOPO_REBUILD_PREPARE_RESP MESH_TOPO_REBUILD_PREPARE_RESP
#define TOPO_REBUILD_COMMIT_TARGET MESH_TOPO_REBUILD_COMMIT_TARGET
#define TOPO_REBUILD_COMMIT_PARENT MESH_TOPO_REBUILD_COMMIT_PARENT
#define TOPO_REBUILD_RESULT       MESH_TOPO_REBUILD_RESULT

/** 拓扑收集状态结构体 */
static struct {
    uint8_t  active;                         /**< 收集是否活跃: 0=空闲, 1=正在收集 */
    uint32_t start_time;                     /**< 收集开始时间戳 (ms) */
    uint32_t last_resp_tick;                 /**< O11: 最后一次收到 TOPO_RESP 的时间戳 (ms) */
    uint16_t nodes[TOPO_MAX_NODES];          /**< 已发现节点地址列表 */
    uint8_t  hops[TOPO_MAX_NODES];           /**< 各节点到网关的跳数 */
    uint8_t  server_free[TOPO_MAX_NODES];    /**< 各节点剩余 Server 空位，0xFF 表示未知 */
    uint8_t  client_free[TOPO_MAX_NODES];    /**< 各节点剩余 Client 空位，0xFF 表示未知 */
    uint8_t  count;                          /**< 已发现节点总数 */
    uint16_t resp_src[TOPO_MAX_NODES];       /**< 已收到响应的节点地址 (去重用) */
    uint8_t  resp_count;                     /**< 已收到的响应数量 */
    uint8_t  retry_done;                     /**< F17: 自动重试标记 (0=未重试, 1=已重试过) */
} g_topo_collect = {0};

/* 全局重构（网关编排）状态 */
typedef enum {
    GW_REBUILD_IDLE = 0,
    GW_REBUILD_WAIT_TOPO,
    GW_REBUILD_WAIT_PREPARE,
    GW_REBUILD_WAIT_RESULT
} gw_rebuild_state_t;

static struct {
    uint8_t requested;
    uint8_t active;
    uint8_t session_id;
    gw_rebuild_state_t state;
    uint16_t root_addr;
    uint16_t current_target;
    uint8_t current_target_hop;
    uint16_t current_candidate_parent;
    uint8_t current_candidate_hop;
    uint32_t wait_deadline_ms;
    uint16_t processed_nodes[TOPO_MAX_NODES];
    uint8_t processed_count;
    uint8_t phase_window_sec;
} g_global_rebuild = {0};

static void gw_global_rebuild_start_from_topology(void);
static void gw_global_rebuild_tick(void);
static void gw_global_rebuild_request_next_topology(void);

/* 图片传输: 网关本地缓存 */
#define IMG_GW_CACHE_SIZE     50000  /** < 图片缓存 ~49KB: 支持 480×800 1bpp(48000B) 及大多数 JPEG(~40KB). */
#define IMG_GW_PKT_PAYLOAD    237    /**< APP 端每包的原始负载大小 (字节)，与 Qt 端 IMG_PKT_PAYLOAD 保持一致 */
#define IMG_GW_MAX_RETRY      3      /** < 单播流控补包最大轮次。5+ 跳网络中 3 轮 × 8s = 24s 已足够。 */
#define FC_MCAST_LIGHT_ROUND  2      /** < 组播 WAIT_RESULT 轻量重试轮次上限 (仅重发 END). */
#define FC_MCAST_MAX_ROUND    4      /** < 组播 WAIT_RESULT 总轮次上限. */
#define IMG_GW_BITMAP_BYTES   ((IMG_GW_CACHE_SIZE / IMG_FC_PKT_PAYLOAD + 7) / 8)  /**< O4: 缺包位图字节数，每 bit 表示一个 FC 大包是否缺失 */

/** 图片缓存结构体 */
static struct {
    uint8_t  active;              /**< 传输是否活跃: 0=空闲, 1=正在传输 */
    uint16_t dst_addr;            /**< 目标节点 Mesh 地址 */
    uint16_t total_bytes;         /**< 图片数据总字节数 */
    uint16_t pkt_count;           /**< APP 端原始分包数 (每包 200B) */
    uint16_t crc16;               /**< 图片整体 CRC16 校验值，由 APP 在 END 帧中提供 */
    uint8_t  xfer_mode;           /** < v2.1 传输模式: 0=FAST(流控模式), 1=ACK(代理ACK模式) */
    uint8_t  start_payload[12];   /**< START 帧的原始负载备份 (用于重传场景) */
    uint8_t  start_len;           /**< start_payload 的实际长度 */
    uint16_t fc_pkt_count;        /** < O4: Mesh FC 大包分包数 (负载为 IMG_FC_PKT_PAYLOAD， */
    /* --- v3: 组播支持 --- */
    uint8_t  is_multicast;        /**< 是否为组播传输: 0=单播, 1=组播 */
    uint8_t  target_count;        /**< 组播目标节点数量 (1~MESH_MCAST_MAX_TARGETS) */
    uint16_t target_addrs[MESH_MCAST_MAX_TARGETS]; /**< 组播目标地址列表 */
    uint8_t  target_done[MESH_MCAST_MAX_TARGETS];  /**< 每个目标的完成状态: 0=待定, 1=OK, 2=CRC_ERR, 3=超时 */
    uint8_t  completed_count;     /**< 已完成（包括成功和失败）的目标数 */
    uint16_t img_width;           /**< 图片宽度（像素），MCAST_START 时保存 */
    uint16_t img_height;          /**< 图片高度（像素），MCAST_START 时保存 */
    uint8_t  img_mode;            /**< 图片模式 (0=1bpp, 1=RLE, 2=JPEG) */
    uint8_t  gw_epaper_pending;   /**< 网关自身墨水屏刷新挂起: 1=待刷新(IMG_END后设置，ALL DONE时触发) */
    /* F23: 保存 MCAST_START 帧用于重播，确保后加入的节点也能收到 */
    uint8_t  mcast_start_frame[80]; /**< MCAST_START 帧内容缓存 (最大: 2+16*2+10=44B) */
    uint16_t mcast_start_len;        /**< MCAST_START 帧长度 */
    /* --- 组播失败→单播回退 --- */
    uint8_t  unicast_fallback;    /**< 组播失败后逐节点单播重试: 0=off, 1=pending */
    uint8_t  buf[IMG_GW_CACHE_SIZE]; /**< 图片原始数据缓存区 */
} g_img_cache = {0};

/* 流控状态机 (Flow Control State Machine) —— v2 核心模块 */

/* 流控参数定义 (Flow Control Parameters) */
#define FC_W_INIT           30      /** < 初始窗口大小 (包数)。实际由 fc_start() 根据跳数动态设置: */
#define FC_W_MIN            8       /**< 最小窗口大小 (包数)。拥塞严重时窗口不会低于此值 */
#define FC_W_MAX            80      /**< 最大窗口大小 (包数)。防止窗口无限增长淡没接收端 */
#define FC_D_INIT           5       /** < 初始包间延时 (ms)。实际由 fc_start() 动态设置: */
#define FC_D_MIN            0       /**< 最小包间延时 (ms)。0=无延时连发, 适合直连场景 */
#define FC_D_MAX            50      /**< 最大包间延时 (ms)。严重拥塞时延时不超过此值 */
#define FC_SS_INIT          60      /** < 初始慢启动阈值 (ssthresh)。实际由 fc_start() 动态设置: */
#define FC_PKTS_PER_TICK    5       /**< O8: 每 tick 批量发送包数。3→5，配合 5ms tick 充分利用 SLE TX 缓冲区 */
#define FC_CHKPT_TIMEOUT_1HOP  1500  /** < O8: 1跳 CHECKPOINT 初始超时 (ms)。从 2500 降至 1500， */
#define FC_CHKPT_TIMEOUT_2HOP  3000  /**< O8: 2跳 CHECKPOINT 初始超时 (ms)。从 5000 降至 3000 */
#define FC_CHKPT_TIMEOUT_3HOP  5000  /**< 3-4 跳 CHECKPOINT 初始超时 (ms)。还原至 5000 保证多跳稳定 */
#define FC_CHKPT_TIMEOUT_5HOP  10000 /** < 5+ 跳 CHECKPOINT 初始超时 (ms)。16 节点网络跳数更深, */
#define FC_CHKPT_TIMEOUT_DEF   2500  /**< 路由未知时默认 CHECKPOINT 超时 (ms) */
#define FC_CHKPT_MAX_RETRY  2       /**< 单播 CHECKPOINT 最多重发次数。超过后视为严重拥塞，重发整段 */
#define FC_CHKPT_MAX_RETRY_MCAST 4 /** < 组播 CHECKPOINT 最多重发次数。5+ 跳网络 ACK 往返可达 10-15s， */
#define FC_RTO_MIN          500     /**< 自适应超时全局下限 (ms)。具体按跳数见 fc_rto_min_for_hops() */
#define FC_RTO_MIN_1HOP     600     /**< O8: 1跳 RTO 下限 (ms)。从 1000 降至 600，配合 7.5ms Turbo */
#define FC_RTO_MIN_2HOP     1200    /**< O8: 2跳 RTO 下限 (ms)。从 2000 降至 1200 */
#define FC_RTO_MIN_3HOP     2000    /**< 3-4 跳 RTO 下限 (ms)。从 3000 降至 2000 */
#define FC_RTO_MIN_5HOP     3500    /**< 5+ 跳 RTO 下限 (ms)。4+ 中继节点 RTT 长，需更大下限 */
#define FC_RTO_MIN_MCAST    5000    /** < MCAST RTO 下限 (ms)。16 节点组播, 15 个 ACK 回程 */
#define FC_RTO_MAX          10000   /**< 自适应超时上限 (ms)。防止指数退避后 RTO 无限增长 */
#define FC_SRTT_ALPHA_SHIFT  3      /**< SRTT 平滑因子 α = 1/8 (RFC 6298)。右移 3 位实现定点除法 */
#define FC_RTTVAR_BETA_SHIFT 2      /**< RTTVAR 平滑因子 β = 1/4 (RFC 6298)。右移 2 位实现定点除法 */
#define FC_RESULT_TIMEOUT_MS 12000  /** < END 发送后等待 RESULT/MISSING 最大超时 (ms)。 */
#define FC_RETX_DELAY_MS    8       /**< O8: 补包固定包间延时 (ms)。15→8，配合 Turbo 7.5ms 加快重传 */
#define FC_SEND_FAIL_PAUSE  5       /** < 连续发送失败暂停阈值。mesh_broadcast 连续 5 次返回错误 */
#define FC_SEND_FAIL_PAUSE_MS 2000  /**< 发送失败暂停等待时长 (ms) */
#define FC_LOSS_NONE        0       /**< 丢包率阈值: 0% (无丢包，加速) */
#define FC_LOSS_LIGHT       15      /**< 丢包率阈值: <15% (轻微丢包，保持不变) */
#define FC_LOSS_MEDIUM      40      /**< 丢包率阈值: <40% (中度拥塞，乘性减半窗口) */

/** F8: 根据跳数获取 RTO (Retransmission Timeout) 下限 */
static inline uint16_t fc_rto_min_for_hops(uint8_t hops)
{
    if (hops <= 1) return FC_RTO_MIN_1HOP;
    if (hops == 2) return FC_RTO_MIN_2HOP;
    if (hops <= 4) return FC_RTO_MIN_3HOP;
    return FC_RTO_MIN_5HOP;  /* 5+ 跳: 更大的 RTO 下限防止假超时 */
}


/** 流控状态机状态枚举 */
typedef enum {
    FC_IDLE = 0,        /**< 空闲状态，无传输在进行 */
    FC_START_WAIT,      /**< 等待 START 帧在 Mesh 网络中传播 (延时 start_delay ms) */
    FC_SENDING,         /**< 正在发送当前段的数据包 (window 个包为一段) */
    FC_WAIT_CHKPT,      /**< 已发送 CHECKPOINT，等待目标节点的 CHECKPOINT_ACK (0x88) */
    FC_SEND_END,        /**< 所有段发完，发送 END 帧通知目标节点数据传输结束 */
    FC_WAIT_RESULT,     /**< 等待目标节点的 RESULT(0x86) 或 MISSING(0x87) 响应 */
    FC_RETRANSMIT,      /**< 根据 MISSING 位图补发缺失的数据包 */
} fc_state_t;

/** 流控引擎状态结构体 */
static struct {
    fc_state_t state;           /**< 当前流控状态 */

    /* --- AIMD 自适应参数 --- */
    uint16_t window;            /**< 当前段大小/窗口大小 (包数)。每段发送 window 个包后发 CHECKPOINT */
    uint16_t delay_ms;          /**< 包间延时 (ms)。每发送一包后等待此时间再发下一包 */
    uint16_t chkpt_timeout;     /**< P2: 自适应 CHECKPOINT 超时 (ms)，由 RTT 测量动态调整 */
    uint16_t ssthresh;          /**< 慢启动阈值。窗口达到此值后从慢启动切换为拥塞避免 */
    uint8_t  phase;             /**< AIMD 阶段: 0=慢启动 (窗口翻倍), 1=拥塞避免 (窗口线性增) */

    /* --- 段管理 --- */
    uint8_t  seg_id;            /**< 当前段编号 (0 开始递增)，用于 CHECKPOINT 匹配 ACK */
    uint16_t seg_start;         /**< 当前段的起始包序号 (seq)，即本段第一个包的序号 */
    uint16_t next_seq;          /**< 下一个待发送包的 seq，范围 [seg_start, seg_start+window) */
    uint16_t prev_rx;           /**< 本段发送前目标节点已累计收到的包数，用于计算本段丢包率 */

    /* --- 时间戳 --- */
    uint32_t last_pkt_tick;     /**< 上一包发送时刻 (ms)，用于包间延时控制 */
    uint32_t state_tick;        /**< 当前状态进入时刻 (ms)，用于超时判断 */
    uint32_t chkpt_send_tick;   /**< CHECKPOINT 发送时刻 (ms)，用于 RTT 测量 */

    /* --- RTT 自适应超时 (单位 ms, 定点运算) --- */
    int32_t  srtt;              /** < 平滑 RTT (Smoothed RTT)。初始 -1 表示尚未测量， */
    int32_t  rttvar;            /**< RTT 方差 (RTT Variance)，用于计算 RTO = SRTT + 4*RTTVAR */
    uint8_t  rtt_valid;         /**< 是否已有有效 RTT 样本: 0=未测量, 1=已有样本 */

    /* --- CHECKPOINT_ACK 结果 --- */
    uint8_t  ack_arrived;       /**< 是否收到当前 CHECKPOINT 的 ACK: 0=未收到, 1=已收到 */
    uint16_t ack_rx_count;      /**< 目标节点累计已收到的包数 (来自 ACK 报告) */
    uint8_t  chkpt_retry;       /**< 当前 CHECKPOINT 的重发次数 (最多 FC_CHKPT_MAX_RETRY) */

    /* --- O6: 动态 START 延时 --- */
    uint16_t start_delay;       /** < FC_START_WAIT 状态的等待时长 (ms)。根据跳数自适应: */

    /* --- O1: 滑动窗口流水线 --- */
    uint16_t pipeline_seq;      /** < WAIT_CHKPT 期间预发到的最远 seq。 */

    /* --- 传输元信息 --- */
    uint8_t  transfer_hops;     /**< 传输开始时的跳数 (用于 O7 缓存保存，不受中途路由变化影响) */
    uint8_t  noprogress_count;  /** < 连续无进展 ACK 计数 (Fix B)。ACK 报告的 rx_count 连续未增加时累加， */

    /* --- 补包位图 --- */
    uint8_t  miss_bitmap[IMG_GW_BITMAP_BYTES]; /** < 缺包位图 (从目标节点 0x87 MISSING 复制)， */
    uint16_t miss_count;        /**< 缺失的总包数 */
    uint16_t miss_scan_pos;     /**< 位图扫描位置 (当前扫描到的 seq) */
    uint16_t retx_sent;         /**< 本轮补包已发送的包数 */
    uint8_t  retry_round;       /**< 补包轮次计数 (最多 IMG_GW_MAX_RETRY 轮) */

    /* --- 进度统计 --- */
    uint16_t total_injected;    /**< 网关已注入 Mesh 的总包数 (含所有重传)，用于统计日志 */

    /* --- v3: 组播支持 --- */
    uint8_t  mcast_missing_received; /**< 组播模式：是否有目标发送了 MISSING 位图 */
    uint8_t  mcast_ack_count;        /**< 组播 CHKPT_ACK 累计：当前段已收到多少个不同目标的 ACK */
    uint16_t mcast_min_rx;           /**< 组播 CHKPT_ACK 累计：所有应答中最小的 rx_count */
    uint8_t  mcast_expected_acks;    /**< 组播 CHKPT_ACK 累计：期望收到的 ACK 数 (非网关且未完成的目标数) */
    uint8_t  mcast_quorum;           /**< 方案E：当前段需要的最小 ACK 数 (动态自适应阈值) */
    uint8_t  mcast_slow_detected;    /**< 方案E：是否检测到慢节点 (0=全部及时, 1=有超时/掉队) */
    uint16_t mcast_ack_sources[MESH_MCAST_MAX_TARGETS]; /**< 组播 CHKPT_ACK 去重：已响应当前 CHKPT 的节点地址列表 */

    /* --- 发送失败感知 --- */
    uint8_t  send_fail_streak;  /** < 连续发送失败计数。当 mesh_broadcast 返回错误或无邻居时累加， */
    uint8_t  mcast_full_resend_count; /** < 组播全量重发计数。每次 full resend from seg=0 时递增， */
} g_fc = {0};

/* 前向声明 */
static void fc_start(void);

/* 工具函数 */

/** 将 16-bit UUID 转换为 SDK 所需的 bt_uuid_t 结构 */
static void uuid16_to_bt_uuid(uint16_t uuid16, bt_uuid_t *out)
{
    out->uuid_len = UART16_LEN;
    out->uuid[0] = (uint8_t)(uuid16 >> 8);
    out->uuid[1] = (uint8_t)(uuid16);
}

/** 判断指定地址是否为当前组播目标之一 */
static bool is_mcast_target(uint16_t addr)
{
    if (!g_img_cache.is_multicast) return false;
    for (uint8_t i = 0; i < g_img_cache.target_count; i++) {
        if (g_img_cache.target_addrs[i] == addr) return true;
    }
    return false;
}

/** 重置 MCAST CHKPT_ACK 累计状态 (每次发新 CHKPT 前调用) */
static void mcast_reset_ack_tracking(void)
{
    g_fc.mcast_ack_count = 0;
    g_fc.mcast_min_rx    = 0xFFFF;
    (void)memset_s(g_fc.mcast_ack_sources, sizeof(g_fc.mcast_ack_sources), 0,
                   sizeof(g_fc.mcast_ack_sources));
    /* 计算期望 ACK 数: 排除网关自身 + 已完成的目标 */
    uint16_t my_addr = mesh_get_my_addr();
    uint8_t expected = 0;
    for (uint8_t i = 0; i < g_img_cache.target_count; i++) {
        if (g_img_cache.target_addrs[i] != my_addr && g_img_cache.target_done[i] == 0) {
            expected++;
        }
    }
    g_fc.mcast_expected_acks = expected;

    /* 方案E-v3: 自适应 quorum (稳定性与速度兼顾) */
    if (expected == 0) {
        g_fc.mcast_quorum = 0;
    } else if (!g_fc.mcast_slow_detected) {
        /* 正常模式: 等待所有活跃目标 */
        g_fc.mcast_quorum = expected;
    } else {
        /* 降级模式: 最多跳过 1 个最慢节点 (quorum = expected - 1) */
        uint8_t q = (expected >= 2) ? (expected - 1) : 1;
        g_fc.mcast_quorum = q;
    }
}

/** 向手机 APP 发送组播进度通知 */
static void mcast_notify_progress(uint16_t latest_addr, uint8_t latest_status)
{
    if (!g_gw_connected || g_gw_notify_handle == 0) return;

    uint8_t frame[7];
    frame[0] = 0xAA;
    frame[1] = 0x8A;  /* CMD_IMG_MCAST_PROGRESS */
    frame[2] = g_img_cache.completed_count;
    frame[3] = g_img_cache.target_count;
    frame[4] = (latest_addr >> 8) & 0xFF;
    frame[5] = latest_addr & 0xFF;
    frame[6] = latest_status;

    gatts_ntf_ind_t param = { 0 };
    param.attr_handle = g_gw_notify_handle;
    param.value_len = sizeof(frame);
    param.value = frame;
    gatts_notify_indicate(g_gw_server_id, g_gw_conn_id, &param);

    osal_printk("%s MCAST progress: %d/%d done, latest=0x%04X status=%d\r\n",
                BLE_GW_LOG, g_img_cache.completed_count, g_img_cache.target_count,
                latest_addr, latest_status);
}

/* 组播失败→单播回退 (Unicast Fallback) */

/** 更新当前单播回退目标的完成状态 */
static void mcast_fallback_on_fc_done(uint8_t fc_status)
{
    for (uint8_t i = 0; i < g_img_cache.target_count; i++) {
        if (g_img_cache.target_addrs[i] == g_img_cache.dst_addr &&
            g_img_cache.target_done[i] == 0) {
            g_img_cache.target_done[i] = (fc_status == 0x00) ? 1 : 3; /* 3=单播回退失败 */
            mcast_notify_progress(g_img_cache.dst_addr, fc_status);
            osal_printk("%s FALLBACK: 0x%04X result=%d\r\n",
                        BLE_GW_LOG, g_img_cache.dst_addr, fc_status);
            break;
        }
    }
}

/** 尝试启动下一个失败节点的单播 FC */
static bool mcast_start_unicast_fallback(void)
{
    uint16_t my_addr = mesh_get_my_addr();
    uint8_t fail_remaining = 0;
    for (uint8_t i = 0; i < g_img_cache.target_count; i++) {
        if (g_img_cache.target_addrs[i] == my_addr) continue;
        if (g_img_cache.target_done[i] == 1) continue;  /* 已 OK */
        if (g_img_cache.target_done[i] == 3) continue;  /* 单播回退已失败, 不再重试 */

        /* O16: 无路由节点直接标记失败, 避免浪费整个超时周期 */
        uint8_t hop = mesh_route_get_hop_count(g_img_cache.target_addrs[i]);
        if (hop == 0xFF) {
            g_img_cache.target_done[i] = 3;
            mcast_notify_progress(g_img_cache.target_addrs[i], 0x02);
            osal_printk("%s FALLBACK: skip 0x%04X (no route)\r\n",
                        BLE_GW_LOG, g_img_cache.target_addrs[i]);
            continue;
        }

        fail_remaining++;
        uint16_t target = g_img_cache.target_addrs[i];
        osal_printk("%s FALLBACK: unicast retry #%d for 0x%04X (prev=%d)\r\n",
                    BLE_GW_LOG, fail_remaining, target, g_img_cache.target_done[i]);

        /* 标记为重试中 */
        g_img_cache.target_done[i] = 0;

        /* 切换为单播模式 */
        g_img_cache.is_multicast = 0;
        g_img_cache.dst_addr = target;
        g_img_cache.active = 1;

        /* 构造单播 START payload (fc_start → START_WAIT 会用 F29a 发送) */
        g_img_cache.start_payload[0] = (g_img_cache.total_bytes >> 8) & 0xFF;
        g_img_cache.start_payload[1] = g_img_cache.total_bytes & 0xFF;
        g_img_cache.start_payload[2] = (g_img_cache.fc_pkt_count >> 8) & 0xFF;
        g_img_cache.start_payload[3] = g_img_cache.fc_pkt_count & 0xFF;
        g_img_cache.start_payload[4] = (g_img_cache.img_width >> 8) & 0xFF;
        g_img_cache.start_payload[5] = g_img_cache.img_width & 0xFF;
        g_img_cache.start_payload[6] = (g_img_cache.img_height >> 8) & 0xFF;
        g_img_cache.start_payload[7] = g_img_cache.img_height & 0xFF;
        g_img_cache.start_payload[8] = g_img_cache.img_mode;
        g_img_cache.start_payload[9] = 0x00;  /* FAST */
        g_img_cache.start_len = 10;
        g_img_cache.xfer_mode = 0;

        fc_start();
        return true;
    }
    return false;
}

/** 组播结束后检查是否需要启动单播回退 */
static bool mcast_check_and_start_fallback(void)
{
    uint16_t my_addr = mesh_get_my_addr();
    uint8_t fail_count = 0;
    for (uint8_t i = 0; i < g_img_cache.target_count; i++) {
        if (g_img_cache.target_addrs[i] == my_addr) continue;
        if (g_img_cache.target_done[i] != 1) fail_count++;
    }
    if (fail_count == 0) return false;

    osal_printk("%s MCAST→UNICAST fallback: %d targets need retry\r\n",
                BLE_GW_LOG, fail_count);
    g_img_cache.unicast_fallback = 1;
    g_img_cache.active = 1;  /* keep active for tick loop */
    return true;
}

/* BLE 广播模块 */
/** 构建 BLE 广播数据包 */
static uint16_t gw_build_adv_data(uint8_t *buf, uint8_t max_len)
{
    uint8_t idx = 0;
    buf[idx++] = 0x02;   /* Flags 字段长度 */
    buf[idx++] = 0x01;   /* AD Type: Flags */
    buf[idx++] = 0x06;   /* Flags: LE General Discoverable + BR/EDR Not Supported */
    buf[idx++] = g_gw_adv_name_len + 1;
    buf[idx++] = 0x09;   /* AD Type: Complete Local Name */
    if (memcpy_s(&buf[idx], max_len - idx, g_gw_adv_name, g_gw_adv_name_len) != EOK) {
        return 0;
    }
    idx += g_gw_adv_name_len;
    return idx;
}

/** 设置 BLE 广播数据和扫描响应数据 */
static void gw_set_adv_data(void)
{
    uint8_t adv_data[EXT_ADV_DATA_LEN] = { 0 };
    uint8_t scan_rsp[EXT_ADV_DATA_LEN] = { 0 };
    gap_ble_config_adv_data_t cfg = { 0 };
    uint16_t adv_len = gw_build_adv_data(adv_data, EXT_ADV_DATA_LEN);
    uint16_t rsp_len = gw_build_adv_data(scan_rsp, EXT_ADV_DATA_LEN);
    cfg.adv_data = adv_data;
    cfg.adv_length = adv_len;
    cfg.scan_rsp_data = scan_rsp;
    cfg.scan_rsp_length = rsp_len;
    gap_ble_set_adv_data(BLE_GW_ADV_HANDLE, &cfg);
}

/** 配置广播参数并启动 BLE 广播 */
static void gw_start_adv(void)
{
    gap_ble_adv_params_t params = { 0 };
    params.min_interval = BLE_GW_ADV_MIN_INTERVAL;
    params.max_interval = BLE_GW_ADV_MAX_INTERVAL;
    params.duration = 0;
    params.channel_map = 0x07;
    params.adv_type = 0x00;
    params.adv_filter_policy = 0x00;
    params.peer_addr.type = 0;
    (void)memset_s(params.peer_addr.addr, BD_ADDR_LEN_LOCAL, 0, BD_ADDR_LEN_LOCAL);
    gap_ble_set_adv_param(BLE_GW_ADV_HANDLE, &params);
    gap_ble_start_adv(BLE_GW_ADV_HANDLE);
    osal_printk("%s BLE advertising started: %s\r\n", BLE_GW_LOG, g_gw_adv_name);
}

/* GATT 服务回调函数 */

/** GATT 服务添加完成回调 */
static void gw_service_add_cbk(uint8_t server_id, bt_uuid_t *uuid,
                                uint16_t handle, errcode_t status)
{
    osal_printk("%s service added srv_id=%d handle=%d status=%d\r\n",
                BLE_GW_LOG, server_id, handle, status);

    bt_uuid_t tx_uuid = { 0 };
    uuid16_to_bt_uuid(BLE_GW_UUID_TX, &tx_uuid);
    uint8_t tx_val[] = { 0x00 };
    gatts_add_chara_info_t tx_char = { 0 };
    tx_char.chara_uuid = tx_uuid;
    tx_char.properties = GATT_CHARACTER_PROPERTY_BIT_NOTIFY | GATT_CHARACTER_PROPERTY_BIT_READ;
    tx_char.permissions = GATT_ATTRIBUTE_PERMISSION_READ;
    tx_char.value_len = sizeof(tx_val);
    tx_char.value = tx_val;
    gatts_add_characteristic(server_id, handle, &tx_char);

    bt_uuid_t cccd_uuid = { 0 };
    uuid16_to_bt_uuid(0x2902, &cccd_uuid);
    uint8_t cccd_val[2] = { 0x00, 0x00 };
    gatts_add_desc_info_t cccd_desc = { 0 };
    cccd_desc.desc_uuid = cccd_uuid;
    cccd_desc.permissions = GATT_ATTRIBUTE_PERMISSION_READ | GATT_ATTRIBUTE_PERMISSION_WRITE;
    cccd_desc.value_len = sizeof(cccd_val);
    cccd_desc.value = cccd_val;
    gatts_add_descriptor(server_id, handle, &cccd_desc);

    bt_uuid_t rx_uuid = { 0 };
    uuid16_to_bt_uuid(BLE_GW_UUID_RX, &rx_uuid);
    uint8_t rx_val[] = { 0x00 };
    gatts_add_chara_info_t rx_char = { 0 };
    rx_char.chara_uuid = rx_uuid;
    rx_char.properties = GATT_CHARACTER_PROPERTY_BIT_WRITE |
                         GATT_CHARACTER_PROPERTY_BIT_WRITE_NO_RSP;
    rx_char.permissions = GATT_ATTRIBUTE_PERMISSION_READ |
                          GATT_ATTRIBUTE_PERMISSION_WRITE;
    rx_char.value_len = sizeof(rx_val);
    rx_char.value = rx_val;
    gatts_add_characteristic(server_id, handle, &rx_char);

    gatts_start_service(server_id, handle);
}

/** GATT 特征添加完成回调 */
static void gw_char_add_cbk(uint8_t server_id, bt_uuid_t *uuid,
                              uint16_t service_handle,
                              gatts_add_character_result_t *result,
                              errcode_t status)
{
    bt_uuid_t tx_uuid = { 0 };
    uuid16_to_bt_uuid(BLE_GW_UUID_TX, &tx_uuid);
    if (uuid->uuid_len == tx_uuid.uuid_len &&
        memcmp(uuid->uuid, tx_uuid.uuid, uuid->uuid_len) == 0) {
        g_gw_notify_handle = result->value_handle;
        osal_printk("%s TX notify handle = %d\r\n", BLE_GW_LOG, g_gw_notify_handle);
    }
    (void)server_id;
    (void)service_handle;
    (void)status;
}

/** GATT 描述符添加完成回调 (当前无额外处理) */
static void gw_desc_add_cbk(uint8_t server_id, bt_uuid_t *uuid,
                              uint16_t service_handle, uint16_t handle,
                              errcode_t status)
{
    (void)server_id; (void)uuid; (void)service_handle; (void)handle; (void)status;
}

/** GATT 服务启动完成回调 */
static void gw_service_start_cbk(uint8_t server_id, uint16_t handle, errcode_t status)
{
    g_gw_service_start_count++;
    osal_printk("%s service started #%d (srv=%d handle=%d status=%d)\r\n",
                BLE_GW_LOG, g_gw_service_start_count, server_id, handle, status);
    if (g_gw_service_start_count >= BLE_GW_SERVICE_NUM && status == 0) {
        osal_printk("%s all services ready, starting adv\r\n", BLE_GW_LOG);
        gw_set_adv_data();
        gw_start_adv();
    }
}

/* 全网拓扑查询模块 */

/** 向拓扑收集列表中添加节点 (去重 + 取最小跳数 + 记录剩余空位) */
static bool topo_collect_add(uint16_t addr, uint8_t hop, uint8_t server_free, uint8_t client_free)
{
    if (addr == 0 || addr == 0xFFFF) return false;
    for (uint8_t i = 0; i < g_topo_collect.count; i++) {
        if (g_topo_collect.nodes[i] == addr) {
            if (hop < g_topo_collect.hops[i]) g_topo_collect.hops[i] = hop;
            if (server_free != 0xFF) g_topo_collect.server_free[i] = server_free;
            if (client_free != 0xFF) g_topo_collect.client_free[i] = client_free;
            return false;
        }
    }
    if (g_topo_collect.count < TOPO_MAX_NODES) {
        g_topo_collect.nodes[g_topo_collect.count] = addr;
        g_topo_collect.hops[g_topo_collect.count] = hop;
        g_topo_collect.server_free[g_topo_collect.count] = server_free;
        g_topo_collect.client_free[g_topo_collect.count] = client_free;
        g_topo_collect.count++;
        return true;
    }
    return false;
}

/** 将拓扑收集结果通过 BLE Notify 发送给手机 APP */
static void topo_collect_send_result(void)
{
    uint16_t self_addr = mesh_get_my_addr();
    uint8_t frame[256];  /* 64 nodes × 3B + 5B header = 197B, 兼容旧 APP 解析 */
    frame[0] = 0xAA;
    frame[1] = 0x83;
    frame[2] = (self_addr >> 8) & 0xFF;
    frame[3] = self_addr & 0xFF;
    uint16_t pos = 5;
    uint8_t total_nodes = 0;
    for (uint8_t i = 0; i < g_topo_collect.count && pos + 3 <= (uint16_t)sizeof(frame); i++) {
        if (g_topo_collect.nodes[i] == self_addr) continue;
        frame[pos++] = (g_topo_collect.nodes[i] >> 8) & 0xFF;
        frame[pos++] = g_topo_collect.nodes[i] & 0xFF;
        frame[pos++] = g_topo_collect.hops[i];
        total_nodes++;
    }
    frame[4] = total_nodes;
    if (g_gw_connected && g_gw_notify_handle != 0) {
        gatts_ntf_ind_t param = { 0 };
        param.attr_handle = g_gw_notify_handle;
        param.value_len = pos;
        param.value = frame;
        gatts_notify_indicate(g_gw_server_id, g_gw_conn_id, &param);
    }
    osal_printk("%s topology: self=0x%04X, nodes=%d\r\n", BLE_GW_LOG, self_addr, total_nodes);
}

/** 发送拓扑扩展信息（0x8D），包含 root hop 与剩余空位，供新协议使用 */
static void topo_collect_send_detail(void)
{
    uint16_t self_addr = mesh_get_my_addr();
    uint8_t frame[384];  /* 扩展帧 5B/节点，保留足够空间 */
    frame[0] = 0xAA;
    frame[1] = 0x8D;
    frame[2] = (self_addr >> 8) & 0xFF;
    frame[3] = self_addr & 0xFF;
    uint16_t pos = 5;
    uint8_t total_nodes = 0;
    for (uint8_t i = 0; i < g_topo_collect.count && pos + 5 <= (uint16_t)sizeof(frame); i++) {
        if (g_topo_collect.nodes[i] == self_addr) continue;
        osal_printk("%s topo detail: self=0x%04X node=0x%04X hop=%u free_srv=%u free_cli=%u\r\n",
                    BLE_GW_LOG,
                    self_addr,
                    g_topo_collect.nodes[i],
                    g_topo_collect.hops[i],
                    g_topo_collect.server_free[i],
                    g_topo_collect.client_free[i]);
        frame[pos++] = (g_topo_collect.nodes[i] >> 8) & 0xFF;
        frame[pos++] = g_topo_collect.nodes[i] & 0xFF;
        frame[pos++] = g_topo_collect.hops[i];
        frame[pos++] = g_topo_collect.server_free[i];
        frame[pos++] = g_topo_collect.client_free[i];
        total_nodes++;
    }
    frame[4] = total_nodes;
    if (g_gw_connected && g_gw_notify_handle != 0) {
        gatts_ntf_ind_t param = { 0 };
        param.attr_handle = g_gw_notify_handle;
        param.value_len = pos;
        param.value = frame;
        gatts_notify_indicate(g_gw_server_id, g_gw_conn_id, &param);
    }
}

/** 通知 APP 拓扑收集已结束 (不再有更多节点上报) */
static void topo_collect_send_complete(void)
{
    if (!g_gw_connected || g_gw_notify_handle == 0) return;
    /* 统计实际上报的节点数 (排除网关自身) */
    uint16_t self_addr = mesh_get_my_addr();
    uint8_t total = 0;
    for (uint8_t i = 0; i < g_topo_collect.count; i++) {
        if (g_topo_collect.nodes[i] != self_addr) total++;
    }
    uint8_t frame[3] = { 0xAA, 0x84, total };
    gatts_ntf_ind_t param = { 0 };
    param.attr_handle = g_gw_notify_handle;
    param.value_len = sizeof(frame);
    param.value = frame;
    gatts_notify_indicate(g_gw_server_id, g_gw_conn_id, &param);
    osal_printk("%s topo COMPLETE sent: %d nodes\r\n", BLE_GW_LOG, total);
}

/** 处理手机 APP 的拓扑查询请求 (cmd=0x03) */
static void gw_handle_topology_query(void)
{
    /* 若上次收集仍在进行, 强制完成并将当前结果发给 APP, 然后重新开始 */
    if (g_topo_collect.active) {
        osal_printk("%s topo: cancel prev (resp=%d, nodes=%d), restart\r\n",
                    BLE_GW_LOG, g_topo_collect.resp_count, g_topo_collect.count);
        g_topo_collect.active = 0;
    }
    g_topo_collect.count = 0;
    uint16_t nbr_addrs[16];
    uint8_t nbr_count = mesh_transport_get_all_neighbor_addrs(nbr_addrs, 16);
    for (uint8_t i = 0; i < nbr_count; i++) topo_collect_add(nbr_addrs[i], 1, 0xFF, 0xFF);
    uint16_t rt_addrs[128];
    uint8_t  rt_hops[128];
    uint8_t  rt_count = mesh_route_get_all_destinations(rt_addrs, rt_hops, 128);
    for (uint8_t i = 0; i < rt_count; i++) topo_collect_add(rt_addrs[i], rt_hops[i], 0xFF, 0xFF);

    /* F17: TOPO_REQ 中携带网关地址，允许远端节点单播回复。 */
    uint16_t self_addr = mesh_get_my_addr();
    /* 网关本地也应立即设置根，避免本节点树收敛长期处于 no-root。 */
    mesh_set_tree_root_addr(self_addr);
    uint8_t topo_req[4] = { TOPO_MAGIC, TOPO_REQ_CMD,
                            (uint8_t)(self_addr >> 8), (uint8_t)(self_addr & 0xFF) };
    /* 冗余三发: 16 节点多跳网络中, 网关可能只有 1 个直连邻居, */
    mesh_broadcast(topo_req, sizeof(topo_req));
    osal_msleep(50);
    mesh_broadcast(topo_req, sizeof(topo_req));
    osal_msleep(50);
    mesh_broadcast(topo_req, sizeof(topo_req));
    g_topo_collect.active = 1;
    g_topo_collect.start_time = osal_get_tick_ms();
    g_topo_collect.last_resp_tick = 0;  /* O11: 尚无响应 */
    g_topo_collect.resp_count = 0;
    g_topo_collect.retry_done = 0;

    /* 实时推送: 预采集阶段（邻居表+路由表）已有节点, 立即发给 APP, */
    if (g_topo_collect.count > 0) {
        topo_collect_send_result();
        topo_collect_send_detail();
    }

    osal_printk("%s topo REQ broadcast x3, pre-discovered %d nodes, nbrs=%d, conns=%d\r\n",
                BLE_GW_LOG, g_topo_collect.count, nbr_count,
                mesh_transport_get_neighbor_count());
}

static void gw_global_rebuild_start_from_topology(void)
{
    if (!g_global_rebuild.active && !g_global_rebuild.requested) {
        return;
    }

    if (ble_gateway_fc_is_active() || image_receiver_is_active()) {
        osal_printk("%s global rebuild deferred: fc=%d img=%d\r\n",
                    BLE_GW_LOG, ble_gateway_fc_is_active() ? 1 : 0,
                    image_receiver_is_active() ? 1 : 0);
        return;
    }

    uint16_t self_addr = mesh_get_my_addr();
    if (!g_global_rebuild.active) {
        g_global_rebuild.active = 1;
        g_global_rebuild.requested = 0;
        g_global_rebuild.state = GW_REBUILD_WAIT_TOPO;
        g_global_rebuild.root_addr = self_addr;
        g_global_rebuild.current_target = MESH_ADDR_UNASSIGNED;
        g_global_rebuild.current_target_hop = 0xFF;
        g_global_rebuild.current_candidate_parent = MESH_ADDR_UNASSIGNED;
        g_global_rebuild.current_candidate_hop = 0xFF;
        g_global_rebuild.wait_deadline_ms = 0;
        g_global_rebuild.processed_count = 0;
        if (g_global_rebuild.session_id == 0xFF) {
            g_global_rebuild.session_id = 1;
        } else {
            g_global_rebuild.session_id++;
            if (g_global_rebuild.session_id == 0) {
                g_global_rebuild.session_id = 1;
            }
        }
        if (g_global_rebuild.phase_window_sec == 0) {
            g_global_rebuild.phase_window_sec = MESH_REBUILD_CONNECT_WINDOW_SEC;
        }
        osal_printk("%s global rebuild start: session=%u root=0x%04X\r\n",
                    BLE_GW_LOG, g_global_rebuild.session_id, g_global_rebuild.root_addr);
    }

    bool already_processed = false;
    uint16_t next_target = MESH_ADDR_UNASSIGNED;
    uint8_t next_hop = 0xFF;
    for (uint8_t i = 0; i < g_topo_collect.count; i++) {
        uint16_t node = g_topo_collect.nodes[i];
        uint8_t hop = g_topo_collect.hops[i];
        if (node == self_addr || hop == 0xFF || hop <= 1) {
            continue;
        }
        already_processed = false;
        for (uint8_t j = 0; j < g_global_rebuild.processed_count; j++) {
            if (g_global_rebuild.processed_nodes[j] == node) {
                already_processed = true;
                break;
            }
        }
        if (already_processed) {
            continue;
        }
        if (next_target == MESH_ADDR_UNASSIGNED || hop > next_hop ||
            (hop == next_hop && node < next_target)) {
            next_target = node;
            next_hop = hop;
        }
    }

    if (next_target == MESH_ADDR_UNASSIGNED) {
        g_global_rebuild.active = 0;
        g_global_rebuild.state = GW_REBUILD_IDLE;
        osal_printk("%s global rebuild complete: session=%u\r\n",
                    BLE_GW_LOG, g_global_rebuild.session_id);
        return;
    }

    uint8_t prepare[7] = {
        TOPO_MAGIC,
        TOPO_REBUILD_PREPARE_REQ,
        g_global_rebuild.session_id,
        (uint8_t)(self_addr >> 8),
        (uint8_t)(self_addr & 0xFF),
        (uint8_t)(next_target >> 8),
        (uint8_t)(next_target & 0xFF)
    };
    (void)mesh_send(next_target, prepare, sizeof(prepare));

    g_global_rebuild.current_target = next_target;
    g_global_rebuild.current_target_hop = next_hop;
    g_global_rebuild.current_candidate_parent = MESH_ADDR_UNASSIGNED;
    g_global_rebuild.current_candidate_hop = 0xFF;
    g_global_rebuild.state = GW_REBUILD_WAIT_PREPARE;
    g_global_rebuild.wait_deadline_ms = osal_get_tick_ms() + MESH_REBUILD_PREPARE_TIMEOUT_MS;

    osal_printk("%s global rebuild PREPARE -> target=0x%04X hop=%u session=%u\r\n",
                BLE_GW_LOG, next_target, next_hop, g_global_rebuild.session_id);
}

static void gw_global_rebuild_tick(void)
{
    if (!g_global_rebuild.active) {
        return;
    }
    uint32_t now = osal_get_tick_ms();

    if ((g_global_rebuild.state == GW_REBUILD_WAIT_PREPARE ||
         g_global_rebuild.state == GW_REBUILD_WAIT_RESULT) &&
        g_global_rebuild.wait_deadline_ms > 0 && now >= g_global_rebuild.wait_deadline_ms) {
        osal_printk("%s global rebuild timeout: state=%u target=0x%04X session=%u\r\n",
                    BLE_GW_LOG,
                    (uint8_t)g_global_rebuild.state,
                    g_global_rebuild.current_target,
                    g_global_rebuild.session_id);

        if (g_global_rebuild.processed_count < TOPO_MAX_NODES &&
            g_global_rebuild.current_target != MESH_ADDR_UNASSIGNED) {
            g_global_rebuild.processed_nodes[g_global_rebuild.processed_count++] =
                g_global_rebuild.current_target;
        }

        g_global_rebuild.state = GW_REBUILD_WAIT_TOPO;
        gw_global_rebuild_request_next_topology();
    }
}

static void gw_global_rebuild_request_next_topology(void)
{
    if (!g_global_rebuild.active) {
        return;
    }
    g_global_rebuild.state = GW_REBUILD_WAIT_TOPO;
    gw_handle_topology_query();
}

void ble_gateway_on_rebuild_ctrl(uint16_t src_addr, const uint8_t *data, uint16_t len)
{
    if (!g_global_rebuild.active || data == NULL || len < 6) {
        return;
    }
    if (data[0] != TOPO_MAGIC || data[2] != g_global_rebuild.session_id) {
        return;
    }

    if (data[1] == TOPO_REBUILD_PREPARE_RESP && len >= 10) {
        if (g_global_rebuild.state != GW_REBUILD_WAIT_PREPARE) {
            return;
        }
        uint16_t target = ((uint16_t)data[3] << 8) | data[4];
        uint8_t ok = data[5];
        uint16_t parent = ((uint16_t)data[6] << 8) | data[7];
        uint8_t parent_hop = data[8];
        uint8_t my_hop = data[9];
        if (target != g_global_rebuild.current_target || src_addr != target) {
            return;
        }

        bool feasible = (ok != 0) && (parent != MESH_ADDR_UNASSIGNED) &&
                        (my_hop != 0xFF) && (parent_hop < my_hop);
        if (feasible) {
            for (uint8_t i = 0; i < g_topo_collect.count; i++) {
                if (g_topo_collect.nodes[i] == parent) {
                    if (g_topo_collect.client_free[i] != 0xFF &&
                        g_topo_collect.client_free[i] == 0) {
                        feasible = false;
                    }
                    break;
                }
            }
        }

        if (!feasible) {
            osal_printk("%s global rebuild PREPARE reject: target=0x%04X cand=0x%04X\r\n",
                        BLE_GW_LOG, target, parent);
            if (g_global_rebuild.processed_count < TOPO_MAX_NODES) {
                g_global_rebuild.processed_nodes[g_global_rebuild.processed_count++] = target;
            }
            gw_global_rebuild_request_next_topology();
            return;
        }

        uint8_t window_sec = g_global_rebuild.phase_window_sec;
        if (window_sec == 0) {
            window_sec = MESH_REBUILD_CONNECT_WINDOW_SEC;
        }

        uint8_t commit_target[10] = {
            TOPO_MAGIC,
            TOPO_REBUILD_COMMIT_TARGET,
            g_global_rebuild.session_id,
            (uint8_t)(g_global_rebuild.root_addr >> 8),
            (uint8_t)(g_global_rebuild.root_addr & 0xFF),
            (uint8_t)(target >> 8),
            (uint8_t)(target & 0xFF),
            (uint8_t)(parent >> 8),
            (uint8_t)(parent & 0xFF),
            window_sec
        };
        uint8_t commit_parent[10] = {
            TOPO_MAGIC,
            TOPO_REBUILD_COMMIT_PARENT,
            g_global_rebuild.session_id,
            (uint8_t)(g_global_rebuild.root_addr >> 8),
            (uint8_t)(g_global_rebuild.root_addr & 0xFF),
            (uint8_t)(target >> 8),
            (uint8_t)(target & 0xFF),
            (uint8_t)(parent >> 8),
            (uint8_t)(parent & 0xFF),
            window_sec
        };
        (void)mesh_send(target, commit_target, sizeof(commit_target));
        (void)mesh_send(parent, commit_parent, sizeof(commit_parent));

        g_global_rebuild.current_candidate_parent = parent;
        g_global_rebuild.current_candidate_hop = parent_hop;
        g_global_rebuild.state = GW_REBUILD_WAIT_RESULT;
        g_global_rebuild.wait_deadline_ms = osal_get_tick_ms() + MESH_REBUILD_COMMIT_TIMEOUT_MS;

        osal_printk("%s global rebuild COMMIT: target=0x%04X parent=0x%04X session=%u\r\n",
                    BLE_GW_LOG, target, parent, g_global_rebuild.session_id);
        return;
    }

    if (data[1] == TOPO_REBUILD_RESULT && len >= 8) {
        if (g_global_rebuild.state != GW_REBUILD_WAIT_RESULT) {
            return;
        }
        uint16_t target = ((uint16_t)data[3] << 8) | data[4];
        uint8_t status = data[5];
        uint16_t parent = ((uint16_t)data[6] << 8) | data[7];
        if (target != g_global_rebuild.current_target || src_addr != target) {
            return;
        }

        if (g_global_rebuild.processed_count < TOPO_MAX_NODES) {
            g_global_rebuild.processed_nodes[g_global_rebuild.processed_count++] = target;
        }
        osal_printk("%s global rebuild RESULT: target=0x%04X status=%u parent=0x%04X\r\n",
                    BLE_GW_LOG, target, status, parent);
        gw_global_rebuild_request_next_topology();
    }
}

/** 处理其他节点的拓扑响应 (TOPO_RESP) */
void ble_gateway_on_topo_resp(const uint8_t *data, uint16_t len)
{
    if (!g_topo_collect.active) return;
    if (len < 8) return;
    uint16_t resp_addr = ((uint16_t)data[2] << 8) | data[3];
    uint8_t  nbr_cnt   = data[4];
    uint8_t  root_hop  = data[5];
    uint8_t  free_server = data[6];
    uint8_t  free_client = data[7];

    /* 记录处理前的节点数, 用于检测是否有新增 */
    uint8_t old_count = g_topo_collect.count;

    /* 使用路由表/邻居表查询响应者的实际跳数, 而不是硬编码 2 */
    uint8_t resp_hop = mesh_route_get_hop_count(resp_addr);
    if (resp_hop == 0xFF) {
        resp_hop = 2; /* 路由表中无记录时保守估计 */
    }
    topo_collect_add(resp_addr, resp_hop, free_server, free_client);

    /* v2 格式: 3字节/条目 [ADDR_HI, ADDR_LO, HOP]，兼容 v1 的 2字节/条目 */
    uint8_t entry_size = (nbr_cnt > 0 && (len - 8) >= nbr_cnt * 3) ? 3 : 2;
    uint16_t idx = 8;
    for (uint8_t i = 0; i < nbr_cnt && idx + entry_size - 1 < len; i++) {
        uint16_t nbr = ((uint16_t)data[idx] << 8) | data[idx + 1];
        uint8_t hop_est;
        if (entry_size >= 3) {
            /* v2: 条目自带跳数, 网关到该节点 = 网关到响应者 + 响应者到该节点 */
            uint8_t base_hop = (root_hop == 0xFF) ? resp_hop : root_hop;
            if (base_hop == 0xFF) {
                base_hop = 2;
            }
            hop_est = base_hop + data[idx + 2];
        } else {
            /* v1 兼容: 无跳数信息, 先查本地路由表, 找不到则用 resp_hop+1 保守估计 */
            hop_est = mesh_route_get_hop_count(nbr);
            if (hop_est == 0xFF) hop_est = resp_hop + 1;
        }
        if (hop_est > 15) hop_est = 15;
        topo_collect_add(nbr, hop_est, 0xFF, 0xFF);
        idx += entry_size;
    }

    /* 响应去重记录 (仅用于日志统计) */
    uint8_t already = 0;
    for (uint8_t i = 0; i < g_topo_collect.resp_count; i++) {
        if (g_topo_collect.resp_src[i] == resp_addr) { already = 1; break; }
    }
    if (!already && g_topo_collect.resp_count < TOPO_MAX_NODES) {
        g_topo_collect.resp_src[g_topo_collect.resp_count++] = resp_addr;
    }
    g_topo_collect.last_resp_tick = osal_get_tick_ms();  /* O11: 记录最后响应时间 */

    /* 实时推送: 每收到新节点的 TOPO_RESP, 立即将当前已收集的完整列表发给 APP. */
    if (g_topo_collect.count != old_count) {
        topo_collect_send_result();
    }

    osal_printk("%s topo resp detail: node=0x%04X hop=%u root_hop=%u free_srv=%u free_cli=%u neighbors=%u total=%u\r\n",
                BLE_GW_LOG,
                resp_addr,
                resp_hop,
                root_hop,
                free_server,
                free_client,
                nbr_cnt,
                g_topo_collect.count);
}

/** 拓扑收集超时检测，在主循环中周期性调用 */
void ble_gateway_topo_tick(void)
{
    if (!g_topo_collect.active) {
        gw_global_rebuild_tick();
        return;
    }
    uint32_t elapsed = osal_get_tick_ms() - g_topo_collect.start_time;
    /* O11: 静默期早期终止 —— 已有响应且静默一段时间后，视为全网已回复。 */
    if (g_topo_collect.resp_count > 0 && elapsed >= 3000 &&
        g_topo_collect.last_resp_tick > 0 &&
        (osal_get_tick_ms() - g_topo_collect.last_resp_tick) >= 3000 &&
        (g_topo_collect.resp_count * 10 >= g_topo_collect.count * 8 ||
         g_topo_collect.resp_count >= 14)) {
        osal_printk("%s topo early finish: %d RESPs, quiet 3000ms\r\n",
                    BLE_GW_LOG, g_topo_collect.resp_count);
        g_topo_collect.active = 0;
        topo_collect_send_result();
        topo_collect_send_detail();
        topo_collect_send_complete();
        gw_global_rebuild_start_from_topology();
        return;
    }
    if (elapsed >= TOPO_COLLECT_TIMEOUT_MS) {
        /* F17: 自动重试 — 首次 0 结果且有活跃连接时再试一次 */
        /* F17-v2: 当收到的响应数 < 预采集(邻居+路由表)节点数时也重试, */
        if (!g_topo_collect.retry_done &&
            mesh_transport_get_neighbor_count() > 0 &&
            (g_topo_collect.count == 0 ||
             g_topo_collect.resp_count < g_topo_collect.count)) {
            osal_printk("%s topo retry: %d/%d RESPs, %d conns, re-querying...\r\n",
                        BLE_GW_LOG, g_topo_collect.resp_count, g_topo_collect.count,
                        mesh_transport_get_neighbor_count());
            g_topo_collect.retry_done = 1;
            /* 重新预采集（mesh_addr 可能已通过 F17 快速填充） */
            uint16_t nbr_addrs[16];
            uint8_t nbr_count = mesh_transport_get_all_neighbor_addrs(nbr_addrs, 16);
            for (uint8_t i = 0; i < nbr_count; i++) topo_collect_add(nbr_addrs[i], 1, 0xFF, 0xFF);
            uint16_t rt_addrs[64];
            uint8_t rt_hops[64];
            uint8_t rt_count = mesh_route_get_all_destinations(rt_addrs, rt_hops, 64);
            for (uint8_t i = 0; i < rt_count; i++) topo_collect_add(rt_addrs[i], rt_hops[i], 0xFF, 0xFF);
            /* 重新广播 TOPO_REQ */
            uint16_t self_addr = mesh_get_my_addr();
            uint8_t topo_req[4] = { 0xFE, 0x01,
                                    (uint8_t)(self_addr >> 8), (uint8_t)(self_addr & 0xFF) };
            mesh_broadcast(topo_req, sizeof(topo_req));
            osal_msleep(50);
            mesh_broadcast(topo_req, sizeof(topo_req));
            osal_msleep(50);
            mesh_broadcast(topo_req, sizeof(topo_req));
            g_topo_collect.start_time = osal_get_tick_ms();
            osal_printk("%s topo retry broadcast x3, pre-discovered %d nodes\r\n",
                        BLE_GW_LOG, g_topo_collect.count);
            return;
        }
        osal_printk("%s topo timeout: %d RESPs, %d nodes%s\r\n",
                    BLE_GW_LOG, g_topo_collect.resp_count, g_topo_collect.count,
                    g_topo_collect.retry_done ? " (after retry)" : "");
        g_topo_collect.active = 0;
        topo_collect_send_result();
        topo_collect_send_detail();
        topo_collect_send_complete();
        gw_global_rebuild_start_from_topology();
    }
}

/* ════════════════════════════════════════════════════════════ */

/** 从网关缓存中提取指定 seq 的数据包并注入 Mesh 网络 */
static bool fc_inject_data_pkt(uint16_t seq)
{
    if (seq >= g_img_cache.fc_pkt_count) return false;

    uint32_t offset = (uint32_t)seq * IMG_FC_PKT_PAYLOAD;
    if (offset >= g_img_cache.total_bytes) return false;

    uint16_t remaining = g_img_cache.total_bytes - (uint16_t)offset;
    uint16_t pkt_len = (remaining >= IMG_FC_PKT_PAYLOAD) ?
                       IMG_FC_PKT_PAYLOAD : remaining;

    /* static: 避免 485B 局部缓冲占用栈空间，MCAST 广播路径叠加 mesh_frame_t(520B) */
    static uint8_t mesh_buf[5 + IMG_FC_PKT_PAYLOAD];
    mesh_buf[0] = 0x05;  /* IMG_CMD_DATA: 图片数据包命令码 */
    mesh_buf[1] = (seq >> 8) & 0xFF;        /* 序号高字节 */
    mesh_buf[2] = seq & 0xFF;               /* 序号低字节 */
    mesh_buf[3] = (pkt_len >> 8) & 0xFF;    /* O4: 16-bit 长度高字节 */
    mesh_buf[4] = pkt_len & 0xFF;           /* O4: 16-bit 长度低字节 */
    (void)memcpy_s(&mesh_buf[5], sizeof(mesh_buf) - 5,
                   &g_img_cache.buf[offset], pkt_len);

    /* v3: 组播模式使用广播发送，单播使用定向注入 */
    errcode_t ret;
    if (g_img_cache.is_multicast) {
        /* 预检: 无邻居时广播必定失败，提前返回避免无意义的底层调用 */
        if (mesh_transport_get_neighbor_count() == 0) return false;
        ret = mesh_broadcast(mesh_buf, 5 + pkt_len);
    } else {
        mesh_gateway_inject(g_img_cache.dst_addr, mesh_buf, 5 + pkt_len);
        ret = ERRCODE_SUCC;  /* 单播错误由路由层重试处理 */
    }
    g_fc.total_injected++;
    return (ret == ERRCODE_SUCC);
}

/** 发送 CHECKPOINT 帧到目标节点，请求报告已接收包数 */
static void fc_send_checkpoint(void)
{
    uint8_t mesh_buf[2];
    mesh_buf[0] = 0x08;  /* IMG_CMD_CHECKPOINT: 节点收到后回复已接收包数 */
    mesh_buf[1] = g_fc.seg_id;
    /* v3: 组播模式广播 CHECKPOINT，单播定向发送 */
    if (g_img_cache.is_multicast) {
        /* 冗余双发: 广播 fire-and-forget 可能失败, 双发提高可靠性. */
        mesh_broadcast(mesh_buf, 2);
        osal_msleep(30);
        mesh_broadcast(mesh_buf, 2);
    } else {
        mesh_gateway_inject(g_img_cache.dst_addr, mesh_buf, 2);
    }
    g_fc.chkpt_send_tick = osal_get_tick_ms();  /* 记录发送时刻，用于计算 RTT 样本 */
    osal_printk("%s FC CHKPT seg=%d sent (W=%d D=%d TO=%d)%s\r\n",
                BLE_GW_LOG, g_fc.seg_id, g_fc.window, g_fc.delay_ms,
                g_fc.chkpt_timeout, g_img_cache.is_multicast ? " [MCAST]" : "");
}

/** 发送 END 帧到目标节点，通知数据传输结束 */
static void fc_send_end(void)
{
    uint8_t mesh_buf[3];
    mesh_buf[0] = 0x06;  /* IMG_CMD_END: 图片传输结束命令 */
    mesh_buf[1] = (g_img_cache.crc16 >> 8) & 0xFF;
    mesh_buf[2] = g_img_cache.crc16 & 0xFF;
    /* v3: 组播模式广播 END，单播定向发送 */
    if (g_img_cache.is_multicast) {
        /* 冗余双发: END 是关键帧, 丢失会导致目标节点永远不回复 RESULT. */
        mesh_broadcast(mesh_buf, 3);
        osal_msleep(30);
        mesh_broadcast(mesh_buf, 3);
    } else {
        mesh_gateway_inject(g_img_cache.dst_addr, mesh_buf, 3);
    }
    osal_printk("%s FC END sent crc=0x%04X%s\r\n", BLE_GW_LOG, g_img_cache.crc16,
                g_img_cache.is_multicast ? " [MCAST]" : "");
}

/** F19: Turbo 控制帧全局序列号 */
#if MESH_TURBO_ENABLE
static uint16_t g_turbo_seq = 0;

/** @brief  O9: 延迟 TURBO OFF 广播的调度时间戳 (0=无待发) */
static uint32_t g_turbo_off_scheduled_tick = 0;
#define TURBO_OFF_COOLDOWN_MS  1000  /* O9: TURBO OFF 冷却期 (ms)，避免连续传输间的快速 ON/OFF 切换 */
#endif

/** O2: 关闭 Turbo 模式，恢复正常 SLE 连接间隔 */
static void fc_stop_turbo(void)
{
#if MESH_TURBO_ENABLE
    /* F18: 自发自收时未开启 Turbo，无需关闭 */
    if (g_fc.transfer_hops == 0) {
        return;
    }
    /* O9: 本地立即恢复正常间隔，广播 OFF 延迟发出 */
    mesh_transport_set_turbo_mode(false);
    g_turbo_off_scheduled_tick = osal_get_tick_ms();
    if (g_turbo_off_scheduled_tick == 0) g_turbo_off_scheduled_tick = 1; /* 避免 0 误判为"无待发" */
#endif
}

/** 紧急关闭 Turbo: 断连/取消/超限时立即广播 TURBO OFF */
static void fc_stop_turbo_now(void)
{
#if MESH_TURBO_ENABLE
    g_turbo_off_scheduled_tick = 0;  /* O9: 取消任何待发的延迟 OFF */
    if (g_fc.transfer_hops == 0) {
        return;  /* F18: 自发自收未开启 Turbo */
    }
    mesh_transport_set_turbo_mode(false);
    g_turbo_seq++;
    uint8_t cmd[4] = { MESH_TURBO_MAGIC, MESH_TURBO_OFF,
                        (uint8_t)(g_turbo_seq >> 8), (uint8_t)(g_turbo_seq & 0xFF) };
    mesh_gateway_inject(0xFFFF, cmd, sizeof(cmd));
    osal_printk("%s O2 turbo OFF (seq=%d)\r\n", BLE_GW_LOG, g_turbo_seq);
#endif
}

/** 发送传输进度通知给手机 APP */
static void fc_notify_progress(uint8_t phase, uint16_t rx_count)
{
    if (!g_gw_connected || g_gw_notify_handle == 0) return;
    /* v3: 组播模式不发送逐包进度 (0x89)，改用 0x8A 节点完成进度 */
    if (g_img_cache.is_multicast) return;

    uint8_t frame[9];
    frame[0] = 0xAA;
    frame[1] = 0x89;  /* CMD_IMG_PROGRESS: 图片传输进度命令码 */
    frame[2] = (g_img_cache.dst_addr >> 8) & 0xFF;
    frame[3] = g_img_cache.dst_addr & 0xFF;
    frame[4] = phase;  /* 0=首轮发送阶段, 1=补包阶段 */
    frame[5] = (rx_count >> 8) & 0xFF;
    frame[6] = rx_count & 0xFF;
    frame[7] = (g_img_cache.fc_pkt_count >> 8) & 0xFF;
    frame[8] = g_img_cache.fc_pkt_count & 0xFF;

    gatts_ntf_ind_t param = { 0 };
    param.attr_handle = g_gw_notify_handle;
    param.value_len = sizeof(frame);
    param.value = frame;
    gatts_notify_indicate(g_gw_server_id, g_gw_conn_id, &param);
}

/** 根据丢包率调整流控窗口和延时 (AIMD 拥塞控制算法) */
static void fc_adjust(uint16_t seg_sent, uint16_t seg_rx)
{
    if (seg_sent == 0) return;

    uint16_t loss_pct = ((seg_sent - seg_rx) * 100) / seg_sent;

    osal_printk("%s FC adjust: sent=%d rx=%d loss=%d%% W=%d D=%d phase=%d\r\n",
                BLE_GW_LOG, seg_sent, seg_rx, loss_pct,
                g_fc.window, g_fc.delay_ms, g_fc.phase);

    if (loss_pct == FC_LOSS_NONE) {
        /* 完美传输 (0% 丢包): 加速 —— 增大窗口，降低延时 */
        if (g_fc.phase == 0) {
            /* 慢启动阶段: 窗口翻倍，直到达到 ssthresh 后转入拥塞避免 */
            g_fc.window = g_fc.window * 2;
            if (g_fc.window >= g_fc.ssthresh) {
                g_fc.window = g_fc.ssthresh;
                g_fc.phase = 1;  /* 达到慢启动阈值，转入拥塞避免阶段 */
            }
        } else {
            /* O5+F10: 拥塞避免阶段: 窗口线性增加，增量按跳数缩放 */
            uint16_t ca_inc = (g_fc.transfer_hops <= 1) ? 8 :
                              (g_fc.transfer_hops == 2) ? 5 : 3;
            g_fc.window += ca_inc;
        }
        /* 降低包间延时 (每次减 2ms，空间充足时加速发送) */
        if (g_fc.delay_ms > FC_D_MIN + 2) {
            g_fc.delay_ms -= 2;
        } else {
            g_fc.delay_ms = FC_D_MIN;
        }
    } else if (loss_pct < FC_LOSS_LIGHT) {
        /* 轻微丢包 (<15%): 网络状态还行，维持当前参数不变 */
        /* 不做任何调整 */
    } else if (loss_pct < FC_LOSS_MEDIUM) {
        /* 中度拥塞 (15%-40%): 乘性减半窗口 (Multiplicative Decrease) */
        g_fc.ssthresh = g_fc.window / 2;
        if (g_fc.ssthresh < FC_W_MIN) g_fc.ssthresh = FC_W_MIN;
        g_fc.window = g_fc.window / 2;
        g_fc.delay_ms += 10;     /* 增加包间延时 10ms，降低发送速率 */
        g_fc.phase = 1;  /* 切换到拥塞避免阶段 */
    } else {
        /* 严重拥塞 (>40%): 重置为最保守参数，重新开始慢启动 */
        g_fc.ssthresh = g_fc.window / 2;
        if (g_fc.ssthresh < FC_W_MIN) g_fc.ssthresh = FC_W_MIN;
        g_fc.window = FC_W_MIN;
        g_fc.delay_ms = FC_D_MAX;
        g_fc.phase = 0;  /* 回到慢启动阶段，窗口从最小值重新开始增长 */
    }

    /* 参数边界检查: 确保不超出安全范围 */
    if (g_fc.window < FC_W_MIN) g_fc.window = FC_W_MIN;
    if (g_fc.window > FC_W_MAX) g_fc.window = FC_W_MAX;
    if (g_fc.delay_ms > FC_D_MAX) g_fc.delay_ms = FC_D_MAX;

    osal_printk("%s FC adjusted: W=%d D=%d ss=%d phase=%d\r\n",
                BLE_GW_LOG, g_fc.window, g_fc.delay_ms,
                g_fc.ssthresh, g_fc.phase);
}

/** 初始化并启动流控注入引擎 */
static void fc_start(void)
{
    /* ── FC 预检: 检测网络就绪状态 ── */
    bool net_unstable = !mesh_route_is_network_stable();
    uint8_t nbr_count = mesh_transport_get_neighbor_count();
    if (net_unstable || nbr_count == 0) {
        osal_printk("%s FC preflight: net_stable=%d neighbors=%d → add 3s stabilization delay\r\n",
                    BLE_GW_LOG, !net_unstable, nbr_count);
    }

    (void)memset_s(&g_fc, sizeof(g_fc), 0, sizeof(g_fc));

    /* ---- v3: 组播模式使用保守参数 (广播到多节点，无法精确测跳数) ---- */
    uint8_t hops;
    uint16_t w_init;
    uint16_t d_init;
    uint16_t ss_init;
    uint16_t chkpt_to;

    if (g_img_cache.is_multicast) {
        /* 组播: 不使用 Turbo (连接间隔保持 50ms)，参数面向 5+ 跳深度网络 */
        hops = 5;
        w_init = 10;
        d_init = 20;
        ss_init = 15;
        chkpt_to = 8000;  /* 5+ 跳网络中广播回复可能需要 3-5s，留足余量确保可靠 */
        osal_printk("%s FC MCAST mode: %d targets, using conservative params\r\n",
                    BLE_GW_LOG, g_img_cache.target_count);
    } else {
    /* ---- P0: 根据目标节点跳数自适应初始参数 (单播) ---- */
    hops = mesh_route_get_hop_count(g_img_cache.dst_addr);

    /* F13+F20: 自发自收检测 —— 仅当目标地址等于本节点时才走本地快速路径 */
    uint16_t my_addr = mesh_get_my_addr();
    if (g_img_cache.dst_addr == my_addr) {
        hops = 0;
        w_init = g_img_cache.fc_pkt_count;  /* 本地处理，一次发完所有包 */
        d_init = 0;
        ss_init = 99;
        chkpt_to = 2000;
        osal_printk("%s FC self-send detected (dst=0x%04X), using fast local params\r\n",
                    BLE_GW_LOG, g_img_cache.dst_addr);
    } else if (hops == 1) {
        /* 直连邻居 —— 需检测 P3 fallback (远距离弱信号直连，应用多跳参数) */
        uint8_t table_hops = mesh_route_get_table_hop_count(g_img_cache.dst_addr);
        bool is_p3 = mesh_transport_is_p3_neighbor(g_img_cache.dst_addr);
        uint8_t p3_hops = is_p3 ? mesh_transport_get_p3_original_hops(g_img_cache.dst_addr) : 0;

        if (table_hops >= 2 && table_hops != 0xFF) {
            /* P3 fallback: 路由表仍显示多跳 (首次检测到直连但路由未更新的情况) */
            hops = table_hops;
            w_init = 10;  d_init = 30;  ss_init = 10;
            chkpt_to = FC_CHKPT_TIMEOUT_3HOP;
            osal_printk("%s FC P3 fallback detected: neighbor hops=1 but table_hops=%d, "
                        "using conservative params\r\n", BLE_GW_LOG, table_hops);
        } else if (is_p3 && p3_hops >= 2) {
            /* P3 fallback: 路由表已被污染为 hops=1, 但邻居标记仍记住原始多跳数 */
            hops = p3_hops;
            w_init = 10;  d_init = 30;  ss_init = 10;
            chkpt_to = FC_CHKPT_TIMEOUT_3HOP;
            osal_printk("%s FC P3 fallback (persistent): neighbor flag p3_hops=%d, "
                        "using conservative params\r\n", BLE_GW_LOG, p3_hops);
        } else {
            /* O8: 真正的近距离邻居 (Turbo 7.5ms，可用更激进参数) */
            w_init = 25;  d_init = 5;   ss_init = 50;
            chkpt_to = FC_CHKPT_TIMEOUT_1HOP;
        }
    } else if (hops == 2) {
        /* O8: 2 跳 (1 个中继): Turbo 7.5ms 允许更高吞吐 */
        w_init = 20;  d_init = 7;   ss_init = 30;
        chkpt_to = FC_CHKPT_TIMEOUT_2HOP;
    } else if (hops >= 3 && hops <= 4) {
        /* 3-4 跳 (2-3 个中继): Turbo 7.5ms + 5ms tick */
        w_init = 15;  d_init = 10;  ss_init = 30;
        chkpt_to = FC_CHKPT_TIMEOUT_3HOP;
    } else if (hops >= 5 && hops != 0xFF) {
        /* 5+ 跳 (4+ 个中继): 稳定性优先，更保守参数 */
        w_init = 12;  d_init = 15;  ss_init = 20;
        chkpt_to = FC_CHKPT_TIMEOUT_5HOP;
    } else {
        /* O8+F29b: 路由未知 (hops=0xFF): 使用 5+ 跳最保守参数 */
        w_init = 12;  d_init = 15;  ss_init = 20;
        chkpt_to = FC_CHKPT_TIMEOUT_5HOP;
    }
    } /* end of: if (g_img_cache.is_multicast) ... else { ... } */

    /* O8: 根据跳数动态设置 START 延时 (O6+F16 基础上缩短) */
    uint16_t start_delay = (hops <= 1) ? 200 : (hops == 2) ? 300 : (hops <= 4) ? 500 : 800;

    /* FC 预检: 网络不稳定时追加 3s 等待，让路由和邻居连接恢复 */
    if (net_unstable || nbr_count == 0) {
        start_delay += 3000;
    }

    g_fc.state        = FC_START_WAIT;
    g_fc.window       = w_init;
    g_fc.delay_ms     = d_init;
    g_fc.chkpt_timeout = chkpt_to;
    g_fc.ssthresh     = ss_init;
    g_fc.phase        = 0;  /* 慢启动阶段: 窗口翻倍增长 */
    g_fc.seg_id       = 0;  /* 段编号从 0 开始 */
    g_fc.seg_start    = 0;
    g_fc.next_seq     = 0;
    g_fc.prev_rx      = 0;
    g_fc.start_delay  = start_delay;  /* O6: 保存到 FC 结构，FC_START_WAIT 读取此值 */
    g_fc.state_tick   = osal_get_tick_ms();
    g_fc.last_pkt_tick = 0;
    g_fc.chkpt_send_tick = 0;
    g_fc.retry_round  = 0;
    g_fc.total_injected = 0;
    g_fc.pipeline_seq = 0;   /* O1: 滑动窗口流水线初始化 */
    g_fc.transfer_hops = hops; /* 记录传输开始时的跳数 (不受中途路由变化影响) */
    /* RTT 测量初始化: srtt=-1 表示尚未有有效样本 */
    g_fc.srtt       = -1;
    g_fc.rttvar     = 0;
    g_fc.rtt_valid  = 0;

    /* v3: MCAST CHKPT_ACK 累计初始化 */
    if (g_img_cache.is_multicast) {
        g_fc.mcast_slow_detected = 0;  /* 方案E: 每次新传输重置慢节点标志 */
        g_fc.mcast_full_resend_count = 0;
        mcast_reset_ack_tracking();
    }

    g_mesh_log_suppress = true;     /* P1: 抑制 Mesh 层冗余日志，减少串口占用 */
    sle_uart_pause_scan();           /* P3: 暂停 SLE 扫描，减少射频干扰提高传输可靠性 */

    /* O2: Turbo 模式已禁用，保持常规连接间隔传输 */
#if MESH_TURBO_ENABLE
    g_turbo_off_scheduled_tick = 0;  /* O9: 取消待发的延迟 OFF */
    if (hops != 0 && !g_img_cache.is_multicast) {
        mesh_transport_set_turbo_mode(true);
        g_turbo_seq++;
        uint8_t turbo_cmd[4] = { MESH_TURBO_MAGIC, MESH_TURBO_ON,
                                  (uint8_t)(g_turbo_seq >> 8), (uint8_t)(g_turbo_seq & 0xFF) };
        mesh_broadcast(turbo_cmd, 4);
    }
#endif

    osal_printk("%s FC start: %d pkts, hops=%d W=%d D=%d SS=%d TO=%d startDelay=%d\r\n",
                BLE_GW_LOG, g_img_cache.fc_pkt_count, hops,
                g_fc.window, g_fc.delay_ms, g_fc.ssthresh, g_fc.chkpt_timeout,
                start_delay);

    /* O10: 自发自收直接路径 —— 跳过逐包 mesh 回环，直接 memcpy + CRC 校验 */
    if (hops == 0) {
        /* 从 start_payload 解析图片参数 */
        uint16_t img_w = 0, img_h = 0;
        uint8_t  img_m = 0;
        if (g_img_cache.start_len >= 9) {
            img_w = ((uint16_t)g_img_cache.start_payload[4] << 8) | g_img_cache.start_payload[5];
            img_h = ((uint16_t)g_img_cache.start_payload[6] << 8) | g_img_cache.start_payload[7];
            img_m = g_img_cache.start_payload[8];
        }

        uint8_t result = image_receiver_load_direct(
            g_img_cache.buf, g_img_cache.total_bytes,
            g_img_cache.fc_pkt_count, img_w, img_h, img_m, g_img_cache.crc16);

        /* 构造 RESULT 帧通知 APP */
        uint8_t resp_frame[5] = { 0xAA, 0x86,
            (uint8_t)(g_img_cache.dst_addr >> 8),
            (uint8_t)(g_img_cache.dst_addr & 0xFF), result };

        osal_printk("%s IMG DONE: src=0x%04X status=%d fc_rounds=0 injected=%d\r\n",
                    BLE_GW_LOG, g_img_cache.dst_addr, result, g_img_cache.fc_pkt_count);

        if (g_gw_connected && g_gw_notify_handle != 0) {
            gatts_ntf_ind_t ntf = { 0 };
            ntf.attr_handle = g_gw_notify_handle;
            ntf.value_len   = sizeof(resp_frame);
            ntf.value       = resp_frame;
            gatts_notify_indicate(g_gw_server_id, g_gw_conn_id, &ntf);
            osal_printk("%s IMG resp: cmd=0x86 src=0x%04X len=%d\r\n",
                        BLE_GW_LOG, g_img_cache.dst_addr, (int)sizeof(resp_frame));
        }

        g_fc.state = FC_IDLE;
        g_mesh_log_suppress = false;
        sle_uart_resume_scan();
        g_img_cache.active = 0;

        osal_printk("%s FC self-send complete (O10 direct path)\r\n", BLE_GW_LOG);
        return;
    }
}

/** 查询流控引擎是否活跃 */
bool ble_gateway_fc_is_active(void)
{
    return g_fc.state != FC_IDLE;
}

/** 流控状态机 tick 函数 —— 在主循环中周期性调用 */
void ble_gateway_img_tick(void)
{
    /* O9: Turbo 模式已禁用，无需延迟 OFF 广播 */
#if MESH_TURBO_ENABLE
    if (g_turbo_off_scheduled_tick != 0 && g_fc.state == FC_IDLE) {
        uint32_t elapsed = osal_get_tick_ms() - g_turbo_off_scheduled_tick;
        if (elapsed >= TURBO_OFF_COOLDOWN_MS) {
            g_turbo_off_scheduled_tick = 0;
            g_turbo_seq++;
            uint8_t cmd[4] = { MESH_TURBO_MAGIC, MESH_TURBO_OFF,
                                (uint8_t)(g_turbo_seq >> 8), (uint8_t)(g_turbo_seq & 0xFF) };
            mesh_gateway_inject(0xFFFF, cmd, sizeof(cmd));
            osal_printk("%s O9 deferred turbo OFF (seq=%d)\r\n", BLE_GW_LOG, g_turbo_seq);
        }
    }
#endif

    /* 组播失败→单播回退: FC 空闲时启动下一个失败节点的单播重试 */
    if (g_fc.state == FC_IDLE && g_img_cache.unicast_fallback && g_img_cache.active) {
        if (!mcast_start_unicast_fallback()) {
            /* 所有失败节点已重试完毕 */
            g_img_cache.unicast_fallback = 0;
            g_img_cache.active = 0;
            /* 最终统计 */
            uint8_t ok = 0, fail = 0;
            for (uint8_t i = 0; i < g_img_cache.target_count; i++) {
                if (g_img_cache.target_done[i] == 1) ok++; else fail++;
            }
            osal_printk("%s FALLBACK complete: %d/%d OK, %d failed\r\n",
                        BLE_GW_LOG, ok, g_img_cache.target_count, fail);
            /* 回退全部完成后触发网关自身墨水屏刷新 */
            if (g_img_cache.gw_epaper_pending && g_img_cache.total_bytes > 0) {
                g_img_cache.gw_epaper_pending = 0;
                epaper_trigger_mesh_image(g_img_cache.buf, IMG_GW_CACHE_SIZE,
                                          g_img_cache.img_width, g_img_cache.img_height,
                                          g_img_cache.img_mode, g_img_cache.total_bytes);
            }
        }
        return;
    }

    if (g_fc.state == FC_IDLE) return;

    /* F30: 锁定 SLE TX, 防止 BT 回调的 forward_broadcast 并发调用 SLE 发送 API */
    mesh_transport_tx_lock();

    uint32_t now = osal_get_tick_ms();

    switch (g_fc.state) {

    /* ── 等待 START 传播: 延时 start_delay ms 让目标节点和中继做好准备 ── */
    case FC_START_WAIT:
        if (now - g_fc.state_tick >= g_fc.start_delay) {
            /* F23: 组播模式下，在开始发数据前重播 MCAST_START */
            if (g_img_cache.is_multicast && g_img_cache.mcast_start_len > 0) {
                /* 冗余双发确保深层节点收到 */
                mesh_broadcast(g_img_cache.mcast_start_frame, g_img_cache.mcast_start_len);
                osal_msleep(30);
                mesh_broadcast(g_img_cache.mcast_start_frame, g_img_cache.mcast_start_len);
                osal_printk("%s FC MCAST_START re-broadcast x2 before data\r\n", BLE_GW_LOG);
            }
            /* F29a: 单播模式下重新注入 START 命令 */
            if (!g_img_cache.is_multicast && g_img_cache.start_len > 0) {
                uint8_t sbuf[16];
                sbuf[0] = 0x04;
                (void)memcpy_s(&sbuf[1], sizeof(sbuf) - 1,
                               g_img_cache.start_payload, g_img_cache.start_len);
                uint8_t slen = 1 + g_img_cache.start_len;
                /* O4: 覆盖 pkt_count 为 FC 大包数 */
                if (slen >= 5) {
                    sbuf[3] = (g_img_cache.fc_pkt_count >> 8) & 0xFF;
                    sbuf[4] = g_img_cache.fc_pkt_count & 0xFF;
                }
                mesh_gateway_inject(g_img_cache.dst_addr, sbuf, slen);
                osal_printk("%s FC F29: re-inject START to 0x%04X\r\n",
                            BLE_GW_LOG, g_img_cache.dst_addr);
            }
            /* START 已传播完成，开始发送首段数据 */
            g_fc.state = FC_SENDING;
            g_fc.seg_start = 0;
            g_fc.next_seq  = 0;
            g_fc.last_pkt_tick = now;
            osal_printk("%s FC → SENDING seg=%d [%d ~ %d)\r\n",
                        BLE_GW_LOG, g_fc.seg_id, g_fc.seg_start,
                        g_fc.seg_start + g_fc.window);
        }
        break;

    /* ── 发送当前段数据包: 按包间延时逐批发送，段发完后发 CHECKPOINT ── */
    case FC_SENDING: {
        /* 发送失败暂停: 连续多次广播失败 (无邻居/SLE 断连)，等待网络恢复 */
        if (g_fc.send_fail_streak >= FC_SEND_FAIL_PAUSE) {
            if ((now - g_fc.last_pkt_tick) < FC_SEND_FAIL_PAUSE_MS) {
                break;  /* 暂停中，等待 2s */
            }
            /* 暂停到期，尝试恢复。如果仍无邻居则继续暂停 */
            if (mesh_transport_get_neighbor_count() == 0) {
                g_fc.last_pkt_tick = now;  /* 重置暂停计时 */
                osal_printk("%s FC send-fail pause: still no neighbors, continue waiting\r\n",
                            BLE_GW_LOG);
                break;
            }
            osal_printk("%s FC send-fail pause ended, resuming (neighbors=%d)\r\n",
                        BLE_GW_LOG, mesh_transport_get_neighbor_count());
            g_fc.send_fail_streak = 0;
        }

        /* P4: 包间延时门控 —— 距上次发包未达 delay_ms 则不发送 */
        if (g_fc.delay_ms > 0 && (now - g_fc.last_pkt_tick) < g_fc.delay_ms) {
            break;
        }
        /* O13: SLE QoS 拥塞感知 — 链路 BUSY/FLOWCTRL 时暂停发送, 避免数据积压 */
        if (mesh_transport_is_sle_busy()) {
            break;
        }

        uint16_t seg_end = g_fc.seg_start + g_fc.window;
        if (seg_end > g_img_cache.fc_pkt_count) {
            seg_end = g_img_cache.fc_pkt_count;
        }

        if (g_fc.next_seq < seg_end) {
            /* O3: 每 tick 批量发送多包 */
            uint8_t burst = g_img_cache.is_multicast ? 1 : FC_PKTS_PER_TICK;
            while (burst > 0 && g_fc.next_seq < seg_end) {
                if (mesh_transport_is_sle_busy()) break;  /* F30: 每包前检查拥塞 */
                bool ok = fc_inject_data_pkt(g_fc.next_seq);
                if (ok) {
                    g_fc.send_fail_streak = 0;
                } else {
                    g_fc.send_fail_streak++;
                    if (g_fc.send_fail_streak >= FC_SEND_FAIL_PAUSE) {
                        osal_printk("%s FC send-fail streak=%d, pausing %dms\r\n",
                                    BLE_GW_LOG, g_fc.send_fail_streak, FC_SEND_FAIL_PAUSE_MS);
                        g_fc.last_pkt_tick = now;
                        break;  /* 跳出 burst 循环，进入暂停 */
                    }
                }
                g_fc.next_seq++;
                burst--;
            }
            g_fc.last_pkt_tick = now;
        }

        if (g_fc.next_seq >= seg_end) {
            /* F21: 自发自收时 ACK 可能已在 SENDING 期间到达并暂存 */
            if (g_fc.ack_arrived && g_fc.transfer_hops == 0) {
                g_fc.chkpt_retry = 0;
                g_fc.state = FC_WAIT_CHKPT;
                g_fc.state_tick = now;
                g_fc.chkpt_send_tick = now;  /* RTT 0ms 表示本地 */
                g_fc.pipeline_seq = g_fc.next_seq;
                /* ack_arrived 保留为 1，tick 函数立即处理 */
            } else {
                /* 本段发完 → 发送 CHECKPOINT 请求目标报告已收包数 */
                g_fc.ack_arrived = 0;
                if (g_img_cache.is_multicast) {
                    mcast_reset_ack_tracking();
                    if (g_fc.mcast_expected_acks == 0) {
                        /* 所有非网关目标已完成 → 跳过 CHKPT 直接发 END */
                        g_fc.state = FC_SEND_END;
                        g_fc.state_tick = now;
                        break;
                    }
                }
                fc_send_checkpoint();
                g_fc.chkpt_retry = 0;
                g_fc.state = FC_WAIT_CHKPT;
                g_fc.state_tick = now;
                g_fc.pipeline_seq = g_fc.next_seq;  /* O1: 缓存当前发送位置，启动流水线预发 */
            }
        }
        break;
    }

    /* ── 等待 CHECKPOINT_ACK: O1 流水线模式，等待 ACK 期间继续预发下一段数据 ── */
    case FC_WAIT_CHKPT:
        /* O1: Pipeline —— 在等待 ACK 的同时预发下一段数据，消除空等时间 */
        {
            uint16_t pipe_limit = g_fc.next_seq + g_fc.window;
            if (pipe_limit > g_img_cache.fc_pkt_count) pipe_limit = g_img_cache.fc_pkt_count;
            if (g_fc.pipeline_seq < pipe_limit &&
                g_fc.send_fail_streak < FC_SEND_FAIL_PAUSE &&
                (g_fc.delay_ms == 0 || (now - g_fc.last_pkt_tick) >= g_fc.delay_ms)) {
                uint8_t burst = g_img_cache.is_multicast ? 1 : FC_PKTS_PER_TICK;
                while (burst > 0 && g_fc.pipeline_seq < pipe_limit) {
                    if (mesh_transport_is_sle_busy()) break;
                    if (!fc_inject_data_pkt(g_fc.pipeline_seq)) {
                        g_fc.send_fail_streak++;
                        break;  /* 发送失败，停止预发 */
                    }
                    g_fc.send_fail_streak = 0;
                    g_fc.pipeline_seq++;
                    burst--;
                }
                g_fc.last_pkt_tick = now;
            }
        }

        if (g_fc.ack_arrived) {
            /* ── RTT 测量 & 自适应超时更新 (RFC 6298 算法) ── */
            if (g_fc.chkpt_retry == 0) {
                /* 仅首次 CHKPT 的 ACK 才是干净的 RTT 样本 (Karn 算法: 重发的包有歧义) */
                int32_t rtt_sample = (int32_t)(now - g_fc.chkpt_send_tick);
                if (rtt_sample < 0) rtt_sample = 0;

                if (!g_fc.rtt_valid) {
                    /* 首个 RTT 样本: 直接赋值为初始 SRTT，方差取半 */
                    g_fc.srtt    = rtt_sample;
                    g_fc.rttvar  = rtt_sample / 2;
                    g_fc.rtt_valid = 1;
                } else {
                    /* RFC 6298 EWMA (Exponentially Weighted Moving Average) 更新: */
                    int32_t delta = rtt_sample - g_fc.srtt;
                    if (delta < 0) delta = -delta;
                    g_fc.rttvar = g_fc.rttvar
                                  - (g_fc.rttvar >> FC_RTTVAR_BETA_SHIFT)
                                  + (delta >> FC_RTTVAR_BETA_SHIFT);
                    g_fc.srtt = g_fc.srtt
                                - (g_fc.srtt >> FC_SRTT_ALPHA_SHIFT)
                                + (rtt_sample >> FC_SRTT_ALPHA_SHIFT);
                }
                /* F8: RTO = SRTT + 4 * RTTVAR，按跳数设定下限，避免过小导致假超时 */
                int32_t rto = g_fc.srtt + 4 * g_fc.rttvar;
                int32_t rto_min = (int32_t)fc_rto_min_for_hops(g_fc.transfer_hops);
                if (g_img_cache.is_multicast && rto_min < FC_RTO_MIN_MCAST) {
                    rto_min = FC_RTO_MIN_MCAST;
                }
                if (rto < rto_min) rto = rto_min;
                if (rto > FC_RTO_MAX) rto = FC_RTO_MAX;
                g_fc.chkpt_timeout = (uint16_t)rto;

                osal_printk("%s FC RTT: sample=%d srtt=%d var=%d → TO=%d\r\n",
                            BLE_GW_LOG, rtt_sample, g_fc.srtt,
                            g_fc.rttvar, g_fc.chkpt_timeout);
            }

            /* 收到 ACK，计算本段丢包率并调用 AIMD 算法调整参数 */
            uint16_t seg_sent = g_fc.next_seq - g_fc.seg_start;
            uint16_t seg_rx = g_fc.ack_rx_count - g_fc.prev_rx;
            /* seg_rx 可能超过 seg_sent (之前丢的包延迟到达被计入)，必须截断避免负丢包率 */
            if (seg_rx > seg_sent) seg_rx = seg_sent;

            fc_adjust(seg_sent, seg_rx);

            /* 通知 APP 进度 */
            fc_notify_progress(0, g_fc.ack_rx_count);

            /* F24: 接收方已收齐全部数据时，跳过剩余段直接发 END */
            if (g_fc.ack_rx_count >= g_img_cache.fc_pkt_count &&
                g_fc.ack_rx_count <= g_img_cache.fc_pkt_count + 5) {
                g_fc.state = FC_SEND_END;
                g_fc.state_tick = now;
                osal_printk("%s FC F24: rx=%d == total, fast-forward to END\r\n",
                            BLE_GW_LOG, g_fc.ack_rx_count);
            } else {
            /* O1: 准备下一段 —— 利用流水线已预发的包，跳过已发过的 seq */
            g_fc.prev_rx = g_fc.ack_rx_count;
            g_fc.seg_start = g_fc.next_seq;
            g_fc.next_seq = g_fc.pipeline_seq;  /* O1: 跳过流水线已预发的包，避免重复发送 */
            g_fc.seg_id++;

            if (g_fc.seg_start >= g_img_cache.fc_pkt_count) {
                /* 全部段已发完 → 发 END 帧通知目标节点传输结束 */
                g_fc.state = FC_SEND_END;
                g_fc.state_tick = now;
                osal_printk("%s FC all segments done, sending END\r\n", BLE_GW_LOG);
            } else {
                uint16_t seg_end = g_fc.seg_start + g_fc.window;
                if (seg_end > g_img_cache.fc_pkt_count) seg_end = g_img_cache.fc_pkt_count;

                if (g_fc.next_seq >= seg_end) {
                    /* O1: 流水线已覆盖整段 → 直接发 CHKPT，无需切换到 SENDING 状态 */
                    g_fc.ack_arrived = 0;
                    if (g_img_cache.is_multicast) {
                        mcast_reset_ack_tracking();
                        if (g_fc.mcast_expected_acks == 0) {
                            g_fc.state = FC_SEND_END;
                            g_fc.state_tick = now;
                            break;
                        }
                    }
                    fc_send_checkpoint();
                    g_fc.chkpt_retry = 0;
                    g_fc.state_tick = now;
                    g_fc.pipeline_seq = g_fc.next_seq;
                    osal_printk("%s FC O1 pipeline: seg=%d pre-sent [%d ~ %d)\r\n",
                                BLE_GW_LOG, g_fc.seg_id, g_fc.seg_start, seg_end);
                } else {
                    /* 新段还有包未发送 → 切换回 SENDING 状态继续发送 */
                    g_fc.state = FC_SENDING;
                    g_fc.last_pkt_tick = now;
                    osal_printk("%s FC → SENDING seg=%d [%d ~ %d)\r\n",
                                BLE_GW_LOG, g_fc.seg_id, g_fc.seg_start,
                                g_fc.seg_start + g_fc.window);
                }
            }
            }  /* end F24 else (not all received) */
        } else if (now - g_fc.state_tick >= g_fc.chkpt_timeout) {
            /* MCAST: 超时前已有部分节点响应 → 直接使用部分响应数据推进 FC */
            if (g_img_cache.is_multicast && g_fc.mcast_ack_count > 0 && !g_fc.ack_arrived) {
                g_fc.mcast_slow_detected = 1;
                g_fc.chkpt_retry = 1;  /* P0: 标记为重传，使 Karn 算法跳过此次 RTT 样本， */
                osal_printk("%s FC MCAST CHKPT timeout: %d/%d responded, min_rx=%d → advance with partial\r\n",
                            BLE_GW_LOG, g_fc.mcast_ack_count, g_fc.mcast_expected_acks,
                            g_fc.mcast_min_rx);
                g_fc.noprogress_count = 0;
                g_fc.ack_arrived  = 1;
                g_fc.ack_rx_count = g_fc.mcast_min_rx;
                g_fc.retry_round = 0;  /* 有部分响应 = 有进展，重置放弃计数器 */
                /* 下次 tick 的 ack_arrived 分支会处理 ACK 进展 */
                break;
            }

            g_fc.chkpt_retry++;
            uint8_t chkpt_max = g_img_cache.is_multicast ? FC_CHKPT_MAX_RETRY_MCAST : FC_CHKPT_MAX_RETRY;
            osal_printk("%s FC CHKPT timeout seg=%d retry=%d/%d (TO=%d)\r\n",
                        BLE_GW_LOG, g_fc.seg_id, g_fc.chkpt_retry,
                        chkpt_max, g_fc.chkpt_timeout);

            if (g_fc.chkpt_retry <= chkpt_max) {
                /* 指数退避: 每次超时 RTO 翻倍 (TCP Karn 算法)，避免持续假超时 */
                uint16_t new_to = g_fc.chkpt_timeout * 2;
                if (new_to > FC_RTO_MAX) new_to = FC_RTO_MAX;
                g_fc.chkpt_timeout = new_to;
                /* 重发 CHECKPOINT (可能是 CHKPT 或 ACK 丢失了) */
                if (g_img_cache.is_multicast) mcast_reset_ack_tracking();
                fc_send_checkpoint();
                g_fc.state_tick = now;  /* 重置超时计时器 */
            } else {
                /* CHECKPOINT 多次无响应 —— 视为严重拥塞，重置参数并重发整段 */
                g_fc.retry_round++;
                /* O16: MCAST 时若所有未完成节点均无路由，加速放弃避免无意义重试 */
                if (g_img_cache.is_multicast && g_fc.retry_round <= IMG_GW_MAX_RETRY) {
                    bool all_undone_unreachable = true;
                    uint16_t my_addr_chk = mesh_get_my_addr();
                    for (uint8_t ui = 0; ui < g_img_cache.target_count; ui++) {
                        if (g_img_cache.target_done[ui] != 0) continue;
                        if (g_img_cache.target_addrs[ui] == my_addr_chk) continue;
                        uint8_t hop = mesh_route_get_hop_count(g_img_cache.target_addrs[ui]);
                        if (hop != 0xFF) { all_undone_unreachable = false; break; }
                    }
                    if (all_undone_unreachable) {
                        osal_printk("%s FC MCAST CHKPT: all undone nodes unreachable, fast give-up\r\n",
                                    BLE_GW_LOG);
                        g_fc.retry_round = IMG_GW_MAX_RETRY + 1;
                    }
                }
                /* F29c: 总重置次数限制防止 FC 无限卡死 */
                if (g_fc.retry_round > IMG_GW_MAX_RETRY) {
                    osal_printk("%s FC give up: %d CHKPT resets without progress\r\n",
                                BLE_GW_LOG, g_fc.retry_round);
                    g_fc.state = FC_IDLE;
                    g_mesh_log_suppress = false;
                    sle_uart_resume_scan();
                    fc_stop_turbo_now();
                    if (g_img_cache.unicast_fallback) {
                        mcast_fallback_on_fc_done(0x02);
                        break;
                    }
                    /* O16: MCAST CHKPT 放弃 → 标记未完成节点为失败并触发单播回退 */
                    if (g_img_cache.is_multicast) {
                        for (uint8_t fi = 0; fi < g_img_cache.target_count; fi++) {
                            if (g_img_cache.target_done[fi] == 0) {
                                g_img_cache.target_done[fi] = 2;
                                g_img_cache.completed_count++;
                                mcast_notify_progress(g_img_cache.target_addrs[fi], 0x02);
                            }
                        }
                        if (mcast_check_and_start_fallback()) {
                            break;
                        }
                    }
                    g_img_cache.active = 0;
                    /* F29d: 通知 APP 传输超时，防止 APP 永久等待 RESULT */
                    if (g_gw_connected && g_gw_notify_handle != 0) {
                        uint8_t fail_frame[5] = { 0xAA, 0x86,
                            (uint8_t)(g_img_cache.dst_addr >> 8),
                            (uint8_t)(g_img_cache.dst_addr & 0xFF), 0x02 };
                        gatts_ntf_ind_t ntf = { 0 };
                        ntf.attr_handle = g_gw_notify_handle;
                        ntf.value_len   = sizeof(fail_frame);
                        ntf.value       = fail_frame;
                        gatts_notify_indicate(g_gw_server_id, g_gw_conn_id, &ntf);
                    }
                    break;
                }
                g_fc.ssthresh = g_fc.window / 2;
                if (g_fc.ssthresh < FC_W_MIN) g_fc.ssthresh = FC_W_MIN;
                g_fc.window = FC_W_MIN;
                g_fc.delay_ms = FC_D_MAX;
                g_fc.phase = 0;
                g_fc.chkpt_retry = 0;  /* F29c: 重置 per-segment 计数器 */

                /* P21: CHKPT 耗尽可能是 START 丢失导致目标不在接收状态， */
                if (!g_img_cache.is_multicast && g_img_cache.start_len > 0) {
                    uint8_t sbuf[16];
                    sbuf[0] = 0x04;
                    (void)memcpy_s(&sbuf[1], sizeof(sbuf) - 1,
                                   g_img_cache.start_payload, g_img_cache.start_len);
                    uint8_t slen = 1 + g_img_cache.start_len;
                    if (slen >= 5) {
                        sbuf[3] = (g_img_cache.fc_pkt_count >> 8) & 0xFF;
                        sbuf[4] = g_img_cache.fc_pkt_count & 0xFF;
                    }
                    mesh_gateway_inject(g_img_cache.dst_addr, sbuf, slen);
                    osal_printk("%s FC P21: re-inject START (CHKPT exhausted)\r\n", BLE_GW_LOG);
                }

                /* 回到段起点重发 */
                g_fc.next_seq = g_fc.seg_start;
                g_fc.pipeline_seq = g_fc.seg_start;  /* O1: 重置流水线 */
                /* g_fc.seg_id++ 已移除: 重发同一段不应改变段编号 */
                g_fc.state = FC_SENDING;
                g_fc.last_pkt_tick = now;

                osal_printk("%s FC resend seg from %d, W=%d D=%d (seg_id=%d keep)\r\n",
                            BLE_GW_LOG, g_fc.seg_start, g_fc.window, g_fc.delay_ms,
                            g_fc.seg_id);
            }
        }
        break;

    /* ── 发送 END 帧: 通知目标节点所有数据已发送完毕 ── */
    case FC_SEND_END:
        fc_send_end();
        g_fc.state = FC_WAIT_RESULT;
        g_fc.state_tick = now;
        osal_printk("%s FC → WAIT_RESULT\r\n", BLE_GW_LOG);
        break;

    /* ── 等待 RESULT(0x86) 或 MISSING(0x87): 目标节点验证后回复结果 ── */
    case FC_WAIT_RESULT:
        if (g_img_cache.is_multicast) {
            /* ── v3: 组播模式 WAIT_RESULT ── */
            if (g_img_cache.completed_count >= g_img_cache.target_count) {
                /* 所有目标已完成（在 send_image_response 中已处理清理）*/
                break;
            }
            if (now - g_fc.state_tick >= FC_RESULT_TIMEOUT_MS) {
                if (g_fc.mcast_missing_received && g_fc.miss_count > 0) {
                    /* 有目标报告缺包 → 补包 */
                    osal_printk("%s FC MCAST: retransmit %d missing pkts\r\n",
                                BLE_GW_LOG, g_fc.miss_count);
                    g_fc.mcast_missing_received = 0;
                    g_fc.state = FC_RETRANSMIT;
                    g_fc.retx_sent = 0;
                    g_fc.miss_scan_pos = 0;
                    g_fc.last_pkt_tick = now;
                } else {
                    /* 超时：重发 END 或放弃 */
                    g_fc.retry_round++;
                    osal_printk("%s FC MCAST RESULT timeout, round=%d (%d/%d done)\r\n",
                                BLE_GW_LOG, g_fc.retry_round,
                                g_img_cache.completed_count, g_img_cache.target_count);

                    /* 快速放弃检查: 若所有未完成节点均无路由 (连接已断/僵尸已清理), */
                    {
                        bool all_undone_unreachable = true;
                        uint16_t my_addr = mesh_get_my_addr();
                        for (uint8_t ui = 0; ui < g_img_cache.target_count; ui++) {
                            if (g_img_cache.target_done[ui] != 0) continue;
                            if (g_img_cache.target_addrs[ui] == my_addr) continue;
                            uint8_t hop = mesh_route_get_hop_count(g_img_cache.target_addrs[ui]);
                            if (hop != 0xFF) { all_undone_unreachable = false; break; }
                        }
                        if (all_undone_unreachable && g_fc.retry_round <= FC_MCAST_MAX_ROUND) {
                            osal_printk("%s FC MCAST: all undone nodes unreachable, fast give-up\r\n",
                                        BLE_GW_LOG);
                            g_fc.retry_round = FC_MCAST_MAX_ROUND + 1;
                        }
                    }

                    if (g_fc.retry_round > FC_MCAST_MAX_ROUND) {
                        /* 放弃：将未完成的目标标记为 MCAST 失败 (done=2, 而非 3) */
                        for (uint8_t i = 0; i < g_img_cache.target_count; i++) {
                            if (g_img_cache.target_done[i] == 0) {
                                g_img_cache.target_done[i] = 2; /* MCAST 失败 */
                                g_img_cache.completed_count++;
                                mcast_notify_progress(g_img_cache.target_addrs[i], 0x02);
                            }
                        }
                        g_fc.state = FC_IDLE;
                        g_mesh_log_suppress = false;
                        sle_uart_resume_scan();
                        fc_stop_turbo_now();
                        /* 尝试单播回退: 对失败/超时节点逐个重试 */
                        if (mcast_check_and_start_fallback()) {
                            break;  /* fallback 激活，tick loop 接管 */
                        }
                        /* 无需回退或全部成功，正常清理 */
                        /* 传输放弃但数据完整，仍触发网关自身墨水屏刷新 */
                        if (g_img_cache.gw_epaper_pending && g_img_cache.total_bytes > 0) {
                            g_img_cache.gw_epaper_pending = 0;
                            osal_printk("%s FC abort: triggering gateway self ePaper\r\n", BLE_GW_LOG);
                            epaper_trigger_mesh_image(g_img_cache.buf,
                                                      IMG_GW_CACHE_SIZE,
                                                      g_img_cache.img_width, g_img_cache.img_height,
                                                      g_img_cache.img_mode, g_img_cache.total_bytes);
                        }
                        g_img_cache.active = 0;
                    } else if (g_fc.retry_round <= FC_MCAST_LIGHT_ROUND) {
                        /* O15: 轻量重试 - 仅重发 END，避免不必要的全量重发 */
                        fc_send_end();
                        g_fc.state_tick = now;
                        osal_printk("%s FC MCAST: light retry (END only), round %d\r\n",
                                    BLE_GW_LOG, g_fc.retry_round);
                    } else {
                        /* F23: 重播 MCAST_START + 重发全部数据 */
                        if (g_img_cache.mcast_start_len > 0) {
                            mesh_broadcast(g_img_cache.mcast_start_frame,
                                           g_img_cache.mcast_start_len);
                            osal_printk("%s FC MCAST_START re-broadcast (retry round %d)\r\n",
                                        BLE_GW_LOG, g_fc.retry_round);
                        }
                        /* 全量重发上限检查: 防止因持续无应答节点导致无限循环 */
                        g_fc.mcast_full_resend_count++;
                        if (g_fc.mcast_full_resend_count > 3) {
                            osal_printk("%s FC MCAST: give up after %d full resends (%d/%d done)\r\n",
                                        BLE_GW_LOG, g_fc.mcast_full_resend_count,
                                        g_img_cache.completed_count, g_img_cache.target_count);
                            for (uint8_t fi = 0; fi < g_img_cache.target_count; fi++) {
                                if (g_img_cache.target_done[fi] == 0) {
                                    g_img_cache.target_done[fi] = 2; /* MCAST 失败, 等待单播回退 */
                                    g_img_cache.completed_count++;
                                    mcast_notify_progress(g_img_cache.target_addrs[fi], 0x02);
                                }
                            }
                            g_fc.state = FC_IDLE;
                            g_mesh_log_suppress = false;
                            sle_uart_resume_scan();
                            fc_stop_turbo_now();
                            if (mcast_check_and_start_fallback()) {
                                break;
                            }
                            if (g_img_cache.gw_epaper_pending && g_img_cache.total_bytes > 0) {
                                g_img_cache.gw_epaper_pending = 0;
                                epaper_trigger_mesh_image(g_img_cache.buf,
                                                          IMG_GW_CACHE_SIZE,
                                                          g_img_cache.img_width, g_img_cache.img_height,
                                                          g_img_cache.img_mode, g_img_cache.total_bytes);
                            }
                            g_img_cache.active = 0;
                            break;
                        }
                        /* 重置 FC 为全量重发: 从 seg=0 开始，使用保守参数 */
                        g_fc.seg_id = 0;
                        g_fc.seg_start = 0;
                        g_fc.next_seq = 0;
                        g_fc.pipeline_seq = 0;
                        g_fc.prev_rx = 0;
                        g_fc.ack_arrived = 0;
                        g_fc.noprogress_count = 0;
                        if (g_img_cache.is_multicast) mcast_reset_ack_tracking();
                        g_fc.window = 10;
                        g_fc.delay_ms = 20;   /* 组播重发用更保守的间隔 */
                        g_fc.start_delay = 800; /* 5+ 跳网络 MCAST_START 传播需要更长时间 */
                        g_fc.state = FC_START_WAIT;
                        g_fc.state_tick = now;
                        osal_printk("%s FC MCAST: full resend from seg=0 (count=%d)\r\n",
                                    BLE_GW_LOG, g_fc.mcast_full_resend_count);
                    }
                }
            }
        } else {
            /* ── 单播模式 WAIT_RESULT (原有逻辑) ── */
            if (now - g_fc.state_tick >= FC_RESULT_TIMEOUT_MS) {
                osal_printk("%s FC RESULT timeout, resend END\r\n", BLE_GW_LOG);
                g_fc.retry_round++;
                if (g_fc.retry_round > IMG_GW_MAX_RETRY) {
                    osal_printk("%s FC give up after %d rounds\r\n",
                            BLE_GW_LOG, g_fc.retry_round);
                    g_fc.state = FC_IDLE;
                    g_mesh_log_suppress = false;
                    sle_uart_resume_scan();
                    fc_stop_turbo_now();
                    if (g_img_cache.unicast_fallback) {
                        mcast_fallback_on_fc_done(0x02);
                        break;
                    }
                    g_img_cache.active = 0;
                    /* BUG-FIX: 通知 APP 传输失败, 防止 APP 永久等待 RESULT */
                    if (g_gw_connected && g_gw_notify_handle != 0) {
                        uint8_t fail_frame[5] = { 0xAA, 0x86,
                            (uint8_t)(g_img_cache.dst_addr >> 8),
                            (uint8_t)(g_img_cache.dst_addr & 0xFF), 0x02 };
                        gatts_ntf_ind_t ntf = { 0 };
                        ntf.attr_handle = g_gw_notify_handle;
                        ntf.value_len   = sizeof(fail_frame);
                        ntf.value       = fail_frame;
                        gatts_notify_indicate(g_gw_server_id, g_gw_conn_id, &ntf);
                    }
                } else {
                    g_fc.state = FC_SEND_END;
                    g_fc.state_tick = now;
                }
            }
        }
        break;

    /* ── 补包模式: 扫描 MISSING 位图，逐个补发缺失的数据包 ── */
    case FC_RETRANSMIT: {
        /* P4: 补包延时门控，使用较保守的延时 (delay_ms 和 FC_RETX_DELAY_MS 取大值) */
        uint16_t retx_delay = (g_fc.delay_ms > FC_RETX_DELAY_MS) ?
                               g_fc.delay_ms : FC_RETX_DELAY_MS;
        if ((now - g_fc.last_pkt_tick) < retx_delay) {
            break;
        }

        /* O3: 补包也采用批量发送 */
        uint8_t retx_burst = g_img_cache.is_multicast ? 1 : FC_PKTS_PER_TICK;
        while (retx_burst > 0 && g_fc.miss_scan_pos < g_img_cache.fc_pkt_count) {
            if (mesh_transport_is_sle_busy()) break;
            uint16_t seq = g_fc.miss_scan_pos;
            g_fc.miss_scan_pos++;
            /* miss_bitmap 中 bit=1 表示对应 seq 的包缺失，需要补发 */
            if (g_fc.miss_bitmap[seq >> 3] & (1 << (seq & 7))) {
                fc_inject_data_pkt(seq);
                g_fc.retx_sent++;
                retx_burst--;
                /* 每补发 10 包报告一次进度，避免 APP 无响应 */
                if (g_fc.retx_sent % 10 == 0) {
                    fc_notify_progress(1, g_fc.ack_rx_count + g_fc.retx_sent);
                }
            }
        }
        g_fc.last_pkt_tick = now;

        if (g_fc.miss_scan_pos < g_img_cache.fc_pkt_count) {
            break;  /* 位图未扫完，还有缺包待补发，下次 tick 继续 */
        }

        /* 位图扫描完毕 → 所有缺包已补发，发 END 帧给目标节点重新验证 */
        osal_printk("%s FC retransmit done (%d/%d pkts), sending END\r\n",
                    BLE_GW_LOG, g_fc.retx_sent, g_fc.miss_count);
        fc_notify_progress(1, g_fc.ack_rx_count + g_fc.retx_sent);
        g_fc.state = FC_SEND_END;
        g_fc.state_tick = now;
        break;
    }

    default:
        break;
    }

    /* F30: 解锁 SLE TX, 允许 BT 回调恢复转发 */
    mesh_transport_tx_unlock();
}

/** 处理目标节点返回的 CHECKPOINT_ACK (0x88) */
static void fc_on_checkpoint_ack(uint16_t src_addr, const uint8_t *data, uint16_t len)
{
    if (len < 4) return;
    /* F21: 自发自收时 D=0 全量发送，ACK 可能在 FC_SENDING 状态到达 */
    if (g_fc.state == FC_SENDING && g_fc.transfer_hops == 0) {
        /* 自发自收: 将 ACK 暂存，切到 WAIT_CHKPT 后由 tick 函数处理 */
        uint8_t  seg_id   = data[1];
        uint16_t rx_count = ((uint16_t)data[2] << 8) | data[3];
        g_fc.ack_arrived  = 1;
        g_fc.ack_rx_count = rx_count;
        osal_printk("%s FC CHKPT_ACK (self-send fast): seg=%d rx=%d/%d\r\n",
                    BLE_GW_LOG, seg_id, rx_count, g_img_cache.fc_pkt_count);
        return;
    }
    if (g_fc.state != FC_WAIT_CHKPT) {
        osal_printk("%s FC CHKPT_ACK ignored (state=%d)\r\n", BLE_GW_LOG, g_fc.state);
        return;
    }

    uint8_t  seg_id   = data[1];
    uint16_t rx_count = ((uint16_t)data[2] << 8) | data[3];

    osal_printk("%s FC CHKPT_ACK: seg=%d rx=%d/%d\r\n",
                BLE_GW_LOG, seg_id, rx_count, g_img_cache.fc_pkt_count);

    /* P21: rx_count 哨兵值处理: */
    if (rx_count >= 0xFFFE) {
        if (g_img_cache.is_multicast) {
            for (uint8_t i = 0; i < g_img_cache.target_count; i++) {
                if (g_img_cache.target_addrs[i] != src_addr) continue;
                if (g_img_cache.target_done[i] == 0) {
                    if (rx_count == 0xFFFE) {
                        /* 0xFFFE: 节点已完成+冷却中 → 标记为成功 */
                        g_img_cache.target_done[i] = 1;
                        g_img_cache.completed_count++;
                        osal_printk("%s FC MCAST: node 0x%04X DONE (cooldown ACK), "
                                    "auto-complete (%d/%d)\r\n", BLE_GW_LOG, src_addr,
                                    g_img_cache.completed_count, g_img_cache.target_count);
                        mcast_notify_progress(src_addr, 0x00);  /* 通知 APP 该节点成功 */
                    } else {
                        /* 0xFFFF: 节点未参与 → 标记为失败 */
                        g_img_cache.target_done[i] = 2;  /* 2 = not receiving */
                        g_img_cache.completed_count++;
                        osal_printk("%s FC MCAST: node 0x%04X NOT_RECEIVING, marked done "
                                    "(%d/%d)\r\n", BLE_GW_LOG, src_addr,
                                    g_img_cache.completed_count, g_img_cache.target_count);
                        mcast_notify_progress(src_addr, 0x02);  /* 通知 APP 该节点失败 */
                    }
                    /* 立即更新当前段 quorum (不必等下次 reset) */
                    if (g_fc.mcast_expected_acks > 0) {
                        g_fc.mcast_expected_acks--;
                        uint8_t exp = g_fc.mcast_expected_acks;
                        if (exp == 0) {
                            g_fc.mcast_quorum = 0;
                        } else if (!g_fc.mcast_slow_detected) {
                            g_fc.mcast_quorum = exp;
                        } else {
                            g_fc.mcast_quorum = (exp >= 2) ? (exp - 1) : 1;
                        }
                    }
                } else if (g_img_cache.target_done[i] == 2 && rx_count == 0xFFFE) {
                    /* O16: 节点曾被标记 NOT_RECEIVING (done=2), */
                    g_img_cache.target_done[i] = 1;
                    osal_printk("%s FC MCAST: node 0x%04X re-promoted DONE "
                                "(was NOT_RX, now cooldown) (%d/%d)\r\n",
                                BLE_GW_LOG, src_addr,
                                g_img_cache.completed_count, g_img_cache.target_count);
                    mcast_notify_progress(src_addr, 0x00);
                    /* expected_acks 不含 done=2 节点, 无需更新 quorum */
                }
                break;
            }
            /* 检查是否所有目标已完成 */
            if (g_img_cache.completed_count >= g_img_cache.target_count) {
                osal_printk("%s FC MCAST: all targets done via ACK sentinel (%d/%d)\r\n",
                            BLE_GW_LOG, g_img_cache.completed_count, g_img_cache.target_count);
                if (g_fc.state != FC_IDLE) {
                    g_fc.state = FC_IDLE;
                    g_mesh_log_suppress = false;
                    sle_uart_resume_scan();
                    fc_stop_turbo_now();
                }
                if (mcast_check_and_start_fallback()) {
                    return;
                }
                if (g_img_cache.gw_epaper_pending && g_img_cache.total_bytes > 0) {
                    g_img_cache.gw_epaper_pending = 0;
                    osal_printk("%s MCAST ALL DONE: triggering gateway self ePaper (%ux%u mode=%d)\r\n",
                                BLE_GW_LOG, g_img_cache.img_width, g_img_cache.img_height,
                                g_img_cache.img_mode);
                    epaper_trigger_mesh_image(g_img_cache.buf,
                                              IMG_GW_CACHE_SIZE,
                                              g_img_cache.img_width, g_img_cache.img_height,
                                              g_img_cache.img_mode, g_img_cache.total_bytes);
                }
            }
            return;
        }
        osal_printk("%s FC P21: target NOT_RECEIVING, re-inject START to 0x%04X\r\n",
                    BLE_GW_LOG, g_img_cache.dst_addr);
        if (g_img_cache.start_len > 0) {
            uint8_t sbuf[16];
            sbuf[0] = 0x04;
            (void)memcpy_s(&sbuf[1], sizeof(sbuf) - 1,
                           g_img_cache.start_payload, g_img_cache.start_len);
            uint8_t slen = 1 + g_img_cache.start_len;
            if (slen >= 5) {
                sbuf[3] = (g_img_cache.fc_pkt_count >> 8) & 0xFF;
                sbuf[4] = g_img_cache.fc_pkt_count & 0xFF;
            }
            mesh_gateway_inject(g_img_cache.dst_addr, sbuf, slen);
        }
        /* 重置当前段，留 800ms 等 START 多跳传播后自动重发 CHKPT */
        g_fc.next_seq = g_fc.seg_start;
        g_fc.pipeline_seq = g_fc.seg_start;
        g_fc.chkpt_retry = 0;
        g_fc.noprogress_count = 0;
        g_fc.state_tick = osal_get_tick_ms();
        g_fc.chkpt_timeout = 800;
        return;
    }

    /* Fix: 过滤过期 ACK —— 只接受当前段或比当前段新的 ACK，丢弃旧 ACK */
    if (seg_id < g_fc.seg_id) {
        osal_printk("%s FC CHKPT_ACK stale seg=%d (cur=%d), ignored\r\n",
                    BLE_GW_LOG, seg_id, g_fc.seg_id);
        return;
    }

    /* ═══ v3 MCAST: 累积所有活跃目标的 ACK，使用最慢节点的 rx_count ═══ */
    if (g_img_cache.is_multicast) {
        /* 去重: 检查此 src_addr 是否已在当前 CHKPT 中计入 */
        bool dup = false;
        for (uint8_t i = 0; i < g_fc.mcast_ack_count; i++) {
            if (g_fc.mcast_ack_sources[i] == src_addr) { dup = true; break; }
        }
        if (dup) {
            osal_printk("%s FC MCAST CHKPT_ACK: dup from 0x%04X seg=%d, ignored\r\n",
                        BLE_GW_LOG, src_addr, seg_id);
            return;
        }
        if (g_fc.mcast_ack_count < MESH_MCAST_MAX_TARGETS) {
            g_fc.mcast_ack_sources[g_fc.mcast_ack_count] = src_addr;
            g_fc.mcast_ack_count++;
        } else {
            /* 安全保护: 超出数组容量时不再自增, */
            osal_printk("%s FC MCAST CHKPT_ACK: ack_count overflow, ignored\r\n", BLE_GW_LOG);
            return;
        }
        /* 安全钳位: rx_count 超过总包数过多时截断, 防止异常值污染 mcast_min_rx */
        if (rx_count > g_img_cache.fc_pkt_count + 5) {
            osal_printk("%s FC MCAST CHKPT_ACK: rx=%d > total+5, clamped\r\n",
                        BLE_GW_LOG, rx_count);
            rx_count = 0;  /* 视为该节点尚未收到任何数据 */
        }
        if (rx_count < g_fc.mcast_min_rx) {
            g_fc.mcast_min_rx = rx_count;
        }
        osal_printk("%s FC MCAST CHKPT_ACK: seg=%d rx=%d, %d/%d nodes (quorum=%d), min_rx=%d\r\n",
                    BLE_GW_LOG, seg_id, rx_count,
                    g_fc.mcast_ack_count, g_fc.mcast_expected_acks,
                    g_fc.mcast_quorum, g_fc.mcast_min_rx);
        /* 方案E: 达到 quorum 阈值即推进 FC (自适应: 严格/降级模式取决于 mcast_quorum) */
        bool quorum_met = (g_fc.mcast_quorum > 0 &&
                           g_fc.mcast_ack_count >= g_fc.mcast_quorum);
        bool all_data_received = (g_fc.mcast_ack_count > 0 &&
                                  g_fc.mcast_min_rx >= g_img_cache.fc_pkt_count &&
                                  g_fc.mcast_min_rx <= g_img_cache.fc_pkt_count + 5);
        if (quorum_met || all_data_received) {
            g_fc.noprogress_count = 0;
            g_fc.ack_arrived  = 1;
            g_fc.ack_rx_count = g_fc.mcast_min_rx;
            if (quorum_met) {
                /* quorum 达成说明数据确实在传输，重置 retry_round */
                g_fc.retry_round = 0;
            }
        }
        return;  /* MCAST: 不走单播 ACK 逻辑 */
    }

    /* ═══ 单播 CHKPT_ACK 处理 (原有逻辑不变) ═══ */

    /* F22: 若 rx_count 已等于总包数，说明目标已收齐全部数据，直接跳过无进展检测 */
    if (rx_count >= g_img_cache.fc_pkt_count && rx_count <= g_img_cache.fc_pkt_count + 5) {
        g_fc.noprogress_count = 0;
        g_fc.ack_arrived  = 1;
        g_fc.ack_rx_count = rx_count;
        osal_printk("%s FC CHKPT_ACK: rx=%d == total, transfer complete\r\n",
                    BLE_GW_LOG, rx_count);
        return;
    }

    /* Fix B 增强: 检测无进展 ACK */
    if (rx_count <= g_fc.prev_rx && g_fc.prev_rx > 0) {
        g_fc.noprogress_count++;
        osal_printk("%s FC CHKPT_ACK seg=%d: no progress #%d (rx=%d prev=%d)\r\n",
                    BLE_GW_LOG, seg_id, g_fc.noprogress_count, rx_count, g_fc.prev_rx);
        if (g_fc.noprogress_count <= 3) {
            /* 数据可能还在慢路径上 —— 设置 2s 短超时，让超时机制快速重发 CHKPT */
            g_fc.state_tick = osal_get_tick_ms();
            g_fc.chkpt_timeout = 2000;
            return;  /* 不设置 ack_arrived，等待下次超时重新轮询 */
        }
        /* 超过 3 次无进展 (共等待 ~6s)，视为真实丢包，继续正常 AIMD 处理 */
        osal_printk("%s FC no-progress limit reached, accepting as loss\r\n", BLE_GW_LOG);
    }

    g_fc.noprogress_count = 0;
    g_fc.ack_arrived  = 1;
    g_fc.ack_rx_count = rx_count;
}

/** 处理目标节点返回的 MISSING 位图 (0x87) */
static void fc_on_missing_bitmap(const uint8_t *data, uint16_t len)
{
    if (len < 3 + IMG_GW_BITMAP_BYTES) {
        osal_printk("%s FC MISSING too short %d\r\n", BLE_GW_LOG, len);
        return;
    }

    uint16_t miss_count = ((uint16_t)data[1] << 8) | data[2];

    /* 复制缺包位图到流控结构 */
    (void)memcpy_s(g_fc.miss_bitmap, IMG_GW_BITMAP_BYTES,
                   &data[3], IMG_GW_BITMAP_BYTES);
    g_fc.miss_count = miss_count;
    g_fc.miss_scan_pos = 0;
    g_fc.retry_round++;

    osal_printk("%s FC MISSING bitmap: %d missing, round=%d\r\n",
                BLE_GW_LOG, miss_count, g_fc.retry_round);

    if (g_fc.retry_round > IMG_GW_MAX_RETRY) {
        osal_printk("%s FC max retries exceeded, give up\r\n", BLE_GW_LOG);
        g_fc.state = FC_IDLE;
        g_mesh_log_suppress = false;
        sle_uart_resume_scan();  /* P5: 传输失败，恢复 SLE 扫描 */
        fc_stop_turbo_now();     /* O2: 恢复正常连接间隔 (立即) */
        if (g_img_cache.unicast_fallback) {
            mcast_fallback_on_fc_done(0x02);
            return;
        }
        g_img_cache.active = 0;
        /* BUG-FIX: 通知 APP 传输失败, 防止 APP 永久等待 RESULT */
        if (g_gw_connected && g_gw_notify_handle != 0) {
            uint8_t fail_frame[5] = { 0xAA, 0x86,
                (uint8_t)(g_img_cache.dst_addr >> 8),
                (uint8_t)(g_img_cache.dst_addr & 0xFF), 0x02 };
            gatts_ntf_ind_t ntf = { 0 };
            ntf.attr_handle = g_gw_notify_handle;
            ntf.value_len   = sizeof(fail_frame);
            ntf.value       = fail_frame;
            gatts_notify_indicate(g_gw_server_id, g_gw_conn_id, &ntf);
        }
        return;
    }

    /* 进入补包状态: 扫描位图逐个补发缺失包 */
    g_fc.state = FC_RETRANSMIT;
    g_fc.retx_sent = 0;
    g_fc.last_pkt_tick = osal_get_tick_ms();
}

/* ═══════════════════════════════════════════════════ */

/** 处理目标节点的图片传输上行消息，并转发给手机 APP */
int ble_gateway_send_image_response(uint16_t src_addr, const uint8_t *data, uint16_t len)
{
    if (!g_gw_connected || g_gw_notify_handle == 0) return -1;
    if (len < 2 || data == NULL) return -2;

    uint8_t cmd = data[0];

    /* ═══════════════════════════════════════════════════ */
    if (g_img_cache.is_multicast && g_img_cache.active) {

        /* ── 0x88 CHECKPOINT_ACK: 累积所有目标节点的 ACK，等待最慢节点 ── */
        if (cmd == 0x88 && is_mcast_target(src_addr)) {
            fc_on_checkpoint_ack(src_addr, data, len);
            return 0;
        }

        /* ── 0x87 MISSING: OR 合并所有目标的缺包位图 ── */
        if (cmd == 0x87 && is_mcast_target(src_addr)) {
            if (len >= 3 + IMG_GW_BITMAP_BYTES) {
                /* 首次收到 MISSING 时清零位图，后续 OR 合并 */
                if (!g_fc.mcast_missing_received) {
                    (void)memset_s(g_fc.miss_bitmap, IMG_GW_BITMAP_BYTES, 0, IMG_GW_BITMAP_BYTES);
                }
                /* OR 合并: 将此目标的缺包位图并入全局位图 */
                for (uint8_t i = 0; i < IMG_GW_BITMAP_BYTES; i++) {
                    g_fc.miss_bitmap[i] |= data[3 + i];
                }
                g_fc.mcast_missing_received = 1;
                /* 重新计算合并后的缺包总数 */
                uint16_t total_miss = 0;
                for (uint8_t i = 0; i < IMG_GW_BITMAP_BYTES; i++) {
                    uint8_t b = g_fc.miss_bitmap[i];
                    while (b) { total_miss += (b & 1); b >>= 1; }
                }
                g_fc.miss_count = total_miss;
                osal_printk("%s MCAST MISSING from 0x%04X, merged total=%d\r\n",
                            BLE_GW_LOG, src_addr, total_miss);
            }
            return 0;  /* 不转发给 APP */
        }

        /* ── 0x85 ACK: 组播模式下忽略逐包 ACK ── */
        if (cmd == 0x85 && is_mcast_target(src_addr)) {
            return 0;
        }

        /* ── 0x86 RESULT: 逐节点跟踪完成状态 ── */
        if (cmd == 0x86 && is_mcast_target(src_addr)) {
            uint8_t status = (len >= 2) ? data[1] : 0xFF;
            /* 查找目标并标记完成（去重：已标记的不再重复计数） */
            for (uint8_t i = 0; i < g_img_cache.target_count; i++) {
                if (g_img_cache.target_addrs[i] != src_addr) continue;
                if (g_img_cache.target_done[i] == 0) {
                    g_img_cache.target_done[i] = (status == 0x00) ? 1 : 2;
                    g_img_cache.completed_count++;
                    osal_printk("%s MCAST RESULT from 0x%04X: status=%d (%d/%d done)\r\n",
                                BLE_GW_LOG, src_addr, status,
                                g_img_cache.completed_count, g_img_cache.target_count);
                    mcast_notify_progress(src_addr, status);
                } else if (g_img_cache.target_done[i] == 2 && status == 0x00) {
                    /* O16: 节点曾被标记 NOT_RECEIVING/失败 (done=2), */
                    g_img_cache.target_done[i] = 1;
                    osal_printk("%s MCAST RESULT from 0x%04X: re-promoted DONE "
                                "(was fail/NR) (%d/%d)\r\n",
                                BLE_GW_LOG, src_addr,
                                g_img_cache.completed_count, g_img_cache.target_count);
                    mcast_notify_progress(src_addr, 0x00);
                }
                break;
            }
            /* 如果全部目标完成 → 停止 FC，清理状态 */
            if (g_img_cache.completed_count >= g_img_cache.target_count) {
                osal_printk("%s MCAST ALL DONE: %d/%d targets completed\r\n",
                            BLE_GW_LOG, g_img_cache.completed_count, g_img_cache.target_count);
                if (g_fc.state != FC_IDLE) {
                    g_fc.state = FC_IDLE;
                    g_mesh_log_suppress = false;
                    sle_uart_resume_scan();
                    fc_stop_turbo();
                }
                /* 尝试单播回退: 对失败节点 (done=2) 逐个重试 */
                if (mcast_check_and_start_fallback()) {
                    return 0;  /* fallback 激活，tick loop 接管 */
                }
                /* 网关自身墨水屏刷新: FC 已完成，不再竞争射频和 CPU 资源 */
                if (g_img_cache.gw_epaper_pending && g_img_cache.total_bytes > 0) {
                    g_img_cache.gw_epaper_pending = 0;
                    osal_printk("%s MCAST ALL DONE: triggering gateway self ePaper (%ux%u mode=%d)\r\n",
                                BLE_GW_LOG, g_img_cache.img_width, g_img_cache.img_height,
                                g_img_cache.img_mode);
                    epaper_trigger_mesh_image(g_img_cache.buf,
                                              IMG_GW_CACHE_SIZE,
                                              g_img_cache.img_width, g_img_cache.img_height,
                                              g_img_cache.img_mode, g_img_cache.total_bytes);
                }
                g_img_cache.active = 0;
            }
            return 0;  /* 不转发原始 RESULT，使用 0x8A 进度帧替代 */
        }

        return 0;  /* 组播模式下其他命令静默忽略 */
    }

    /* ═══════════════════════════════════════════════════ */
    if (!g_img_cache.active && (cmd == 0x88 || cmd == 0x87 || cmd == 0x86 || cmd == 0x85)) {
        return 0;
    }

    /* ═══════════════════════════════════════════════════ */

    /* ── 0x88 CHECKPOINT_ACK: 流控处理 ── */
    if (cmd == 0x88 && g_img_cache.active &&
        src_addr == g_img_cache.dst_addr) {
        fc_on_checkpoint_ack(src_addr, data, len);
        /* 不转发 0x88 给 APP, 用 0x89 progress 代替 */
        return 0;
    }

    /* ── 0x87 MISSING 位图: 流控补包 ── */
    if (cmd == 0x87 && g_img_cache.active &&
        src_addr == g_img_cache.dst_addr) {
        fc_on_missing_bitmap(data, len);
        /* 转发给 APP (简化版: 只告诉缺包数) */
    }

    /* ── 0x85 ACK: v2.2 代理模式下忽略目标的逐包ACK ── */
    if (cmd == 0x85 && g_img_cache.active &&
        g_img_cache.xfer_mode == 1 &&
        src_addr == g_img_cache.dst_addr) {
        /* ACK代理模式: 目标以FAST模式运行, 不应产生0x85 */
        osal_printk("%s IMG ACK from target ignored (proxy mode)\r\n", BLE_GW_LOG);
        return 0;
    }

    /* ── 0x86 RESULT: 传输完成，停止流控引擎，清理缓存 ── */
    if (cmd == 0x86) {
        uint8_t status = (len >= 2) ? data[1] : 0xFF;
        /* F30: 校验 RESULT 来源: 必须来自当前目标，防止前一目标的迟到 RESULT 误杀当前 FC */
        if (g_img_cache.active && src_addr != g_img_cache.dst_addr) {
            osal_printk("%s IMG RESULT from 0x%04X ignored (dst=0x%04X)\r\n",
                        BLE_GW_LOG, src_addr, g_img_cache.dst_addr);
            return 0;
        }
        /* v4: RESULT 只在 FC_WAIT_RESULT 状态下有效。 */
        if (g_fc.state != FC_IDLE && g_fc.state != FC_WAIT_RESULT) {
            osal_printk("%s IMG RESULT from 0x%04X ignored (fc_state=%d, not WAIT_RESULT)\r\n",
                        BLE_GW_LOG, src_addr, g_fc.state);
            return 0;
        }
        if (g_fc.state != FC_IDLE) {
            /* 首次收到 RESULT: 停止流控引擎，恢复所有临时状态 */
            osal_printk("%s IMG DONE: src=0x%04X status=%d fc_rounds=%d injected=%d\r\n",
                        BLE_GW_LOG, src_addr, status,
                        g_fc.retry_round, g_fc.total_injected);

            g_fc.state = FC_IDLE;
            g_mesh_log_suppress = false;
            sle_uart_resume_scan();  /* P5: 传输完成，恢复 SLE 扫描 */
            fc_stop_turbo();         /* O2: 恢复正常连接间隔 */
            if (g_img_cache.unicast_fallback) {
                /* 单播回退模式: 更新当前目标状态，tick loop 接管下一个 */
                mcast_fallback_on_fc_done(status);
                return 0;  /* 不转发原始 RESULT，由 0x8A 进度帧替代 */
            }
            g_img_cache.active = 0;
        } else {
            /* F27: 重复 RESULT → 不转发给手机, 防止 APP 收到多次 "传输成功" */
            osal_printk("%s IMG DONE dup ignored (already IDLE)\r\n", BLE_GW_LOG);
            return 0;
        }
    }

    /* ── 将响应帧转发给手机 APP (BLE Notify) ── */
    uint8_t frame[250];
    uint16_t pos = 0;
    frame[pos++] = 0xAA;
    frame[pos++] = cmd;
    frame[pos++] = (src_addr >> 8) & 0xFF;
    frame[pos++] = src_addr & 0xFF;

    uint16_t rest = len - 1;
    if (rest > 0 && pos + rest <= sizeof(frame)) {
        (void)memcpy_s(&frame[pos], sizeof(frame) - pos, &data[1], rest);
        pos += rest;
    }

    gatts_ntf_ind_t param = { 0 };
    param.attr_handle = g_gw_notify_handle;
    param.value_len = pos;
    param.value = frame;

    errcode_t ret = gatts_notify_indicate(g_gw_server_id, g_gw_conn_id, &param);
    if (ret != 0) {
        osal_printk("%s IMG resp notify FAILED ret=%d\r\n", BLE_GW_LOG, ret);
        return -3;
    }
    osal_printk("%s IMG resp: cmd=0x%02X src=0x%04X len=%d\r\n",
                BLE_GW_LOG, cmd, src_addr, pos);
    return 0;
}

/* ════════════════════════════════════════════════════════════ */

/** 发送本地代理 ACK 给手机 APP (v2.2 ACK 代理模式) */
static void gw_send_local_ack(uint16_t seq)
{
    if (!g_gw_connected || g_gw_notify_handle == 0) return;

    uint8_t frame[7];
    frame[0] = 0xAA;
    frame[1] = 0x85;  /* CMD_IMG_ACK: 图片传输 ACK 命令码 */
    frame[2] = (g_img_cache.dst_addr >> 8) & 0xFF;
    frame[3] = g_img_cache.dst_addr & 0xFF;
    frame[4] = 0x00;  /* IMG_ACK_OK: 始终返回成功，APP 自然循环发下一包 */
    frame[5] = (seq >> 8) & 0xFF;
    frame[6] = seq & 0xFF;

    gatts_ntf_ind_t param = { 0 };
    param.attr_handle = g_gw_notify_handle;
    param.value_len = sizeof(frame);
    param.value = frame;
    gatts_notify_indicate(g_gw_server_id, g_gw_conn_id, &param);
}

/* ═══════════════════════════════════════════════════ */

/** BLE GATT 写入请求回调 —— 处理手机 APP 发送的所有命令 */
static void gw_write_req_cbk(uint8_t server_id, uint16_t conn_id,
                               gatts_req_write_cb_t *write_cb, errcode_t status)
{
    if (write_cb->length < 2 || write_cb->value == NULL) return;
    if (write_cb->value[0] != 0xAA) return;

    uint8_t cmd = write_cb->value[1];

    /* 拓扑查询命令 (0x03) */
    if (cmd == 0x03) {
        gw_handle_topology_query();

    } else if (cmd == 0x31) {
        if (ble_gateway_fc_is_active() || image_receiver_is_active()) {
            osal_printk("%s global rebuild reject: fc=%d img=%d\r\n",
                        BLE_GW_LOG,
                        ble_gateway_fc_is_active() ? 1 : 0,
                        image_receiver_is_active() ? 1 : 0);
            return;
        }

        uint8_t phase_sec = MESH_GLOBAL_REBUILD_PHASE_SEC;
        if (write_cb->length >= 3 && write_cb->value[2] >= 1 &&
            write_cb->value[2] <= MESH_GLOBAL_REBUILD_MAX_PHASE_SEC) {
            phase_sec = write_cb->value[2];
        }

        g_global_rebuild.requested = 1;
        g_global_rebuild.active = 0;
        g_global_rebuild.state = GW_REBUILD_IDLE;
        g_global_rebuild.current_target = MESH_ADDR_UNASSIGNED;
        g_global_rebuild.current_candidate_parent = MESH_ADDR_UNASSIGNED;
        g_global_rebuild.current_target_hop = 0xFF;
        g_global_rebuild.current_candidate_hop = 0xFF;
        g_global_rebuild.wait_deadline_ms = 0;
        g_global_rebuild.processed_count = 0;
        g_global_rebuild.phase_window_sec = phase_sec;
        osal_printk("%s global rebuild requested: phase_window=%us\r\n",
                    BLE_GW_LOG, g_global_rebuild.phase_window_sec);
        gw_handle_topology_query();

    } else if (cmd == 0x0A) {
        /* ═══════════════════════════════════════════════════ */
        if (write_cb->length < 5) return;  /* 至少: AA(1)+CMD(1)+N(1)+ADDR(2) */

        uint8_t n_targets = write_cb->value[2];
        if (n_targets == 0 || n_targets > MESH_MCAST_MAX_TARGETS) {
            osal_printk("%s MCAST: invalid target count %d\r\n", BLE_GW_LOG, n_targets);
            return;
        }

        /* 解析目标地址列表 */
        uint16_t addr_end = 3 + 2 * (uint16_t)n_targets;
        if (write_cb->length < addr_end + 9) {
            osal_printk("%s MCAST: frame too short %d (need %d)\r\n",
                        BLE_GW_LOG, write_cb->length, addr_end + 9);
            return;
        }

        /* 初始化缓存 */
        (void)memset_s(&g_img_cache, sizeof(g_img_cache), 0, sizeof(g_img_cache));
        g_img_cache.is_multicast = 1;
        g_img_cache.target_count = n_targets;
        g_img_cache.dst_addr = MESH_ADDR_BROADCAST; /* 组播使用广播地址 */
        g_img_cache.completed_count = 0;

        for (uint8_t i = 0; i < n_targets; i++) {
            g_img_cache.target_addrs[i] = ((uint16_t)write_cb->value[3 + 2 * i] << 8)
                                         | write_cb->value[4 + 2 * i];
            g_img_cache.target_done[i] = 0;
            osal_printk("%s MCAST target[%d] = 0x%04X\r\n",
                        BLE_GW_LOG, i, g_img_cache.target_addrs[i]);
        }

        /* 解析图片元信息 (偏移 = 3 + 2*N) */
        uint16_t off = addr_end;
        g_img_cache.total_bytes = ((uint16_t)write_cb->value[off] << 8) | write_cb->value[off + 1];
        g_img_cache.pkt_count   = ((uint16_t)write_cb->value[off + 2] << 8) | write_cb->value[off + 3];
        g_img_cache.fc_pkt_count = (g_img_cache.total_bytes + IMG_FC_PKT_PAYLOAD - 1) / IMG_FC_PKT_PAYLOAD;

        /* 保存图片尺寸和模式（用于网关自身墨水屏刷新） */
        if (write_cb->length >= addr_end + 9) {
            g_img_cache.img_width  = ((uint16_t)write_cb->value[off + 4] << 8) | write_cb->value[off + 5];
            g_img_cache.img_height = ((uint16_t)write_cb->value[off + 6] << 8) | write_cb->value[off + 7];
            g_img_cache.img_mode   = write_cb->value[off + 8];
        }
        g_img_cache.xfer_mode = 0;  /* 组播固定使用 FAST 模式 */
        g_img_cache.active = 1;
        g_fc.state = FC_IDLE;
        g_mesh_log_suppress = false;
        sle_uart_resume_scan();

        osal_printk("%s MCAST START: %d targets, total=%dB pkts=%d→%d\r\n",
                    BLE_GW_LOG, n_targets, g_img_cache.total_bytes,
                    g_img_cache.pkt_count, g_img_cache.fc_pkt_count);

        /* 构造 Mesh MCAST_START 帧并广播: */
        static uint8_t s_mcast_session_id = 0;
        s_mcast_session_id++;  /* 每次新 MCAST 传输递增 */
        uint8_t mesh_buf[80];
        uint16_t mpos = 0;
        mesh_buf[mpos++] = 0x0A;  /* IMG_CMD_MCAST_START */
        mesh_buf[mpos++] = n_targets;
        for (uint8_t i = 0; i < n_targets; i++) {
            mesh_buf[mpos++] = (g_img_cache.target_addrs[i] >> 8) & 0xFF;
            mesh_buf[mpos++] = g_img_cache.target_addrs[i] & 0xFF;
        }
        /* 复制图片元信息 (TOTAL, PKT, W, H, MODE, [XFER]) */
        uint16_t meta_len = write_cb->length - addr_end;
        if (meta_len > sizeof(mesh_buf) - mpos) meta_len = sizeof(mesh_buf) - mpos;
        (void)memcpy_s(&mesh_buf[mpos], sizeof(mesh_buf) - mpos,
                       &write_cb->value[addr_end], meta_len);
        /* 覆盖 PKT 为 FC 大包数 */
        mesh_buf[mpos + 2] = (g_img_cache.fc_pkt_count >> 8) & 0xFF;
        mesh_buf[mpos + 3] = g_img_cache.fc_pkt_count & 0xFF;
        /* 强制 FAST 模式 (组播不支持 ACK 模式) */
        if (meta_len >= 10) {
            mesh_buf[mpos + 9] = 0x00;  /* IMG_XFER_FAST */
        }
        mpos += meta_len;

        /* 追加 session_id 到帧尾 (1 字节, 新传输递增, F23 重发不变) */
        if (mpos < sizeof(mesh_buf)) {
            mesh_buf[mpos++] = s_mcast_session_id;
        }

        /* F23: 保存 MCAST_START 帧，用于后续重播给迟到节点 */
        (void)memcpy_s(g_img_cache.mcast_start_frame, sizeof(g_img_cache.mcast_start_frame),
                       mesh_buf, mpos);
        g_img_cache.mcast_start_len = mpos;

        /* 广播到全网，所有目标节点将检查自己是否在列表中 */
        mesh_broadcast(mesh_buf, mpos);
        osal_msleep(50);
        mesh_broadcast(mesh_buf, mpos);

        /* 网关自身若在目标列表中，直接标记完成 (网关既是发送方也是接收方， */
        for (uint8_t i = 0; i < n_targets; i++) {
            if (g_img_cache.target_addrs[i] == g_mesh_node_addr) {
                g_img_cache.target_done[i] = 1;  /* 成功 */
                g_img_cache.completed_count++;
                osal_printk("%s MCAST: gateway self 0x%04X auto-done (%d/%d)\r\n",
                            BLE_GW_LOG, g_mesh_node_addr,
                            g_img_cache.completed_count, g_img_cache.target_count);
                mcast_notify_progress(g_mesh_node_addr, 0x00);
                break;
            }
        }

    } else if (cmd >= 0x04 && cmd <= 0x07) {
        /* ── 图片传输命令 (0x04-0x07) ── */
        if (write_cb->length < 4) return;
        uint16_t dst = ((uint16_t)write_cb->value[2] << 8) | write_cb->value[3];
        uint16_t rest_len = write_cb->length - 4;

        /* 构造 Mesh 负载: [CMD(1)] + [REST_DATA(N)] */
        uint8_t mesh_buf[20];
        mesh_buf[0] = cmd;
        uint16_t copy_len = (rest_len > sizeof(mesh_buf) - 1) ?
                            (sizeof(mesh_buf) - 1) : rest_len;
        if (copy_len > 0) {
            (void)memcpy_s(&mesh_buf[1], sizeof(mesh_buf) - 1,
                           &write_cb->value[4], copy_len);
        }
        uint16_t mesh_len = 1 + copy_len;

        /* ── 缓存与流控逻辑 ── */
        if (cmd == 0x04) {
            /* IMG_START (0x04): 初始化缓存 + 立即注入 Mesh (让目标节点先做准备) */
            (void)memset_s(&g_img_cache, sizeof(g_img_cache), 0, sizeof(g_img_cache));
            g_img_cache.dst_addr = dst;
            if (rest_len >= 4) {
                g_img_cache.total_bytes = ((uint16_t)write_cb->value[4] << 8) | write_cb->value[5];
                g_img_cache.pkt_count   = ((uint16_t)write_cb->value[6] << 8) | write_cb->value[7];
            }
            /* O4: 计算 FC 大包分包数 (大包负载 vs APP 原始 200B 小包) */
            g_img_cache.fc_pkt_count = (g_img_cache.total_bytes + IMG_FC_PKT_PAYLOAD - 1) / IMG_FC_PKT_PAYLOAD;
            /* v2.1: 解析传输模式 (xfer_mode) */
            if (rest_len >= 10) {
                g_img_cache.xfer_mode = write_cb->value[13];
            } else {
                g_img_cache.xfer_mode = 0;  /* 默认 FAST 模式 (无逽包ACK, 网关流控注入) */
            }
            if (rest_len <= sizeof(g_img_cache.start_payload)) {
                (void)memcpy_s(g_img_cache.start_payload, sizeof(g_img_cache.start_payload),
                               &write_cb->value[4], rest_len);
                g_img_cache.start_len = (uint8_t)rest_len;
            }
            g_img_cache.active = 1;
            g_fc.state = FC_IDLE;  /* 重置流控状态，确保上次传输的残留状态不干扰 */
            g_mesh_log_suppress = false;
            sle_uart_resume_scan();  /* P5: START 重置时确保扫描已恢复 (上次传输可能未正常结束) */

            osal_printk("%s IMG START cached: dst=0x%04X total=%dB pkts=%d→%d xfer=%s\r\n",
                        BLE_GW_LOG, dst, g_img_cache.total_bytes,
                        g_img_cache.pkt_count, g_img_cache.fc_pkt_count,
                        g_img_cache.xfer_mode ? "ACK" : "FAST");

            /* v2.2: ACK代理模式 —— 告诉目标节点使用 FAST 模式接收 */
            if (g_img_cache.xfer_mode == 1 && mesh_len >= 11) {
                mesh_buf[10] = 0x00;  /* IMG_XFER_FAST: 目标节点以 FAST 模式接收 (无逐包ACK) */
                osal_printk("%s IMG START: ACK-proxy mode, target will use FAST\r\n", BLE_GW_LOG);
            }

            /* O4: 覆盖 START 帧中的 pkt_count 为 FC 大包数，目标节点按大包分配接收缓冲 */
            if (mesh_len >= 5) {
                mesh_buf[3] = (g_img_cache.fc_pkt_count >> 8) & 0xFF;
                mesh_buf[4] = g_img_cache.fc_pkt_count & 0xFF;
            }
            /* START 立即注入 Mesh，让目标节点提前初始化接收缓冲区 */
            mesh_gateway_inject(dst, mesh_buf, mesh_len);

        } else if (cmd == 0x05 && g_img_cache.active) {
            /* IMG_DATA (0x05): 将图片数据包缓存到本地 buf，不立即注入 Mesh */
            if (rest_len >= 3) {
                uint16_t seq = ((uint16_t)write_cb->value[4] << 8) | write_cb->value[5];
                uint8_t  dlen = write_cb->value[6];
                uint32_t offset = (uint32_t)seq * IMG_GW_PKT_PAYLOAD;
                if (offset + dlen <= IMG_GW_CACHE_SIZE && dlen + 3 <= rest_len) {
                    (void)memcpy_s(&g_img_cache.buf[offset], IMG_GW_CACHE_SIZE - offset,
                                   &write_cb->value[7], dlen);
                }
                if (seq % 20 == 0 || seq == g_img_cache.pkt_count - 1) {
                    osal_printk("%s IMG_DATA cached seq=%d/%d\r\n",
                                BLE_GW_LOG, seq, g_img_cache.pkt_count);
                }
            }

            if (g_img_cache.xfer_mode == 1) {
                /* v2.2: ACK代理模式 —— 不注入 Mesh，发本地 ACK 给 APP 让其继续发下一包 */
                uint16_t seq = (rest_len >= 2) ?
                    ((uint16_t)write_cb->value[4] << 8 | write_cb->value[5]) : 0;
                gw_send_local_ack(seq);
                /* 数据缓存在网关 buf 中，END 后由流控引擎统一发送到目标 */
            }
            /* FAST 模式: 同样不注入 —— 所有数据都缓存，等 END 后流控发送 */

        } else if (cmd == 0x06 && g_img_cache.active) {
            /* IMG_END (0x06): 提取 CRC16，启动流控引擎 */
            if (rest_len >= 2) {
                g_img_cache.crc16 = ((uint16_t)write_cb->value[4] << 8) | write_cb->value[5];
            }

            if (g_img_cache.xfer_mode == 1) {
                /* v2.2: ACK代理模式 —— 数据已全部缓存，启动流控引擎 */
                osal_printk("%s IMG END: ACK-proxy mode, cached %d pkts → starting flow control\r\n",
                            BLE_GW_LOG, g_img_cache.pkt_count);
                fc_start();
                /* 不直接注入 END —— 等流控完成后再发 END 帧到目标 */
            } else {
                /* FAST 模式: 缓存 CRC 并启动流控注入引擎 */
                osal_printk("%s IMG END cached: crc=0x%04X → starting flow control\r\n",
                            BLE_GW_LOG, g_img_cache.crc16);
                fc_start();
                /* 不注入 END —— 流控完成后再发 END 帧到目标 */
            }

            /* 网关自身在 MCAST 目标列表中时，标记墨水屏刷新挂起。 */
            if (g_img_cache.is_multicast && is_mcast_target(g_mesh_node_addr)) {
                g_img_cache.gw_epaper_pending = 1;
                osal_printk("%s MCAST: gateway self ePaper DEFERRED until ALL DONE\r\n",
                            BLE_GW_LOG);
            }

        } else if (cmd == 0x07) {
            /* IMG_CANCEL (0x07): 中止传输，停止流控 + 清理状态 + 将取消命令注入 Mesh */
            g_fc.state = FC_IDLE;                /* 重置流控状态机 */
            g_mesh_log_suppress = false;           /* 恢复 Mesh 日志输出 */
            sle_uart_resume_scan();                /* P5: 恢复 SLE 扫描 */
            fc_stop_turbo_now();                   /* O2: 恢复默认连接间隔 (立即) */
            g_img_cache.active = 0;                /* 清除缓存标记 */
            osal_printk("%s IMG CANCEL: FC stopped, cache cleared\r\n", BLE_GW_LOG);
            mesh_gateway_inject(dst, mesh_buf, mesh_len);
        }

        /* 日志输出: APP 上传阶段每 20 包打印一次摘要，减少串口占用 */
        if (cmd == 0x05) {
            uint16_t seq = (rest_len >= 2) ?
                ((uint16_t)write_cb->value[4] << 8 | write_cb->value[5]) : 0;
            if (!g_mesh_log_suppress && (seq % 20 == 0 || seq == g_img_cache.pkt_count - 1)) {
                osal_printk("%s IMG_DATA %s seq=%d/%d\r\n", BLE_GW_LOG,
                            (g_img_cache.xfer_mode == 1) ? "cached+localACK" : "cached",
                            seq, g_img_cache.pkt_count);
            }
        }

    } else if (write_cb->length >= 5) {
        /* 常规命令: 非图片传输的普通 Mesh 注入 (如 0x01 显示文本、 0x02 LED 控制等) */
        uint16_t dst = ((uint16_t)write_cb->value[2] << 8) | write_cb->value[3];
        uint8_t  payload_len = write_cb->value[4];
        const uint8_t *payload = &write_cb->value[5];
        if (payload_len + 5 > write_cb->length) return;

        osal_printk("%s cmd=0x%02X dst=0x%04X len=%d\r\n", BLE_GW_LOG, cmd, dst, payload_len);
        switch (cmd) {
            case 0x01:
            case 0x02:
                mesh_gateway_inject(dst, payload, payload_len);
                break;
            default:
                break;
        }
    }

    (void)server_id; (void)conn_id; (void)status;
}

/* 其他 GATT / GAP 回调 */

/** 读请求回调 (空实现) */
static void gw_read_req_cbk(uint8_t server_id, uint16_t conn_id,
                              gatts_req_read_cb_t *read_cb, errcode_t status)
{
    (void)server_id; (void)conn_id; (void)read_cb; (void)status;
}

/** MTU 协商完成回调 */
static void gw_mtu_changed_cbk(uint8_t server_id, uint16_t conn_id,
                                 uint16_t mtu_size, errcode_t status)
{
    osal_printk("%s MTU changed: %d\r\n", BLE_GW_LOG, mtu_size);
    if (status == 0 && mtu_size > 0) g_gw_mtu = mtu_size;
    (void)server_id;
}

/** @brief 广播启用回调 — 日志记录广播 ID 和状态 */
static void gw_adv_enable_cbk(uint8_t adv_id, adv_status_t status)
{
    osal_printk("%s adv enable adv_id=%d status=%d\r\n", BLE_GW_LOG, adv_id, status);
}

/** @brief 广播停止回调 — 日志记录广播 ID 和状态 */
static void gw_adv_disable_cbk(uint8_t adv_id, adv_status_t status)
{
    osal_printk("%s adv disable adv_id=%d status=%d\r\n", BLE_GW_LOG, adv_id, status);
}

/** BLE 连接状态变化回调 */
static void gw_conn_state_change_cbk(uint16_t conn_id, bd_addr_t *addr,
                                      gap_ble_conn_state_t conn_state,
                                      gap_ble_pair_state_t pair_state,
                                      gap_ble_disc_reason_t disc_reason)
{
    osal_printk("%s BLE conn change: conn_id=%d state=%d\r\n", BLE_GW_LOG, conn_id, conn_state);
    if (conn_state == GAP_BLE_STATE_CONNECTED) {
        g_gw_conn_id = conn_id;
        g_gw_connected = 1;
        osal_printk("%s ====== PHONE CONNECTED ======\r\n", BLE_GW_LOG);
        gatts_set_mtu_size(conn_id, 512);  /* 主动请求最大 MTU (BLE 5.0 上限) */
    } else if (conn_state == GAP_BLE_STATE_DISCONNECTED) {
        g_gw_connected = 0;
        g_gw_needs_reconnect = 1;
        osal_printk("%s ====== PHONE DISCONNECTED (reason=0x%02X, fc=%d, mcast=%d) ======\r\n",
                    BLE_GW_LOG, disc_reason, g_fc.state, g_img_cache.is_multicast);

        /* 若 MCAST 传输被中断，广播 CANCEL 通知所有接收节点立即终止 */
        if (g_img_cache.active && g_img_cache.is_multicast) {
            uint8_t cancel_buf[1] = { 0x07 };  /* IMG_CMD_CANCEL */
            mesh_broadcast(cancel_buf, 1);
            osal_printk("%s MCAST interrupted: broadcast CANCEL to mesh\r\n", BLE_GW_LOG);
        }

        /* 断连时: 全面清理传输状态 */
        uint8_t was_fc_active = (g_fc.state != FC_IDLE);
        g_fc.state = FC_IDLE;              /* 重置流控状态机 */
        g_mesh_log_suppress = false;       /* 恢复 Mesh 日志 */
        sle_uart_resume_scan();            /* P5: 恢复 SLE 扫描 */
        if (was_fc_active) {
            fc_stop_turbo_now();            /* O2: 恢复默认连接间隔 (仅 FC 活跃时才发) */
        }

        /* 网关自身 ePaper 挂起: BLE 断连但数据完整，仍然触发本机刷新 */
        if (g_img_cache.gw_epaper_pending && g_img_cache.total_bytes > 0) {
            g_img_cache.gw_epaper_pending = 0;
            osal_printk("%s BLE disconnected: triggering gateway self ePaper (%ux%u)\r\n",
                        BLE_GW_LOG, g_img_cache.img_width, g_img_cache.img_height);
            epaper_trigger_mesh_image(g_img_cache.buf,
                                      IMG_GW_CACHE_SIZE,
                                      g_img_cache.img_width, g_img_cache.img_height,
                                      g_img_cache.img_mode, g_img_cache.total_bytes);
        }

        g_img_cache.active = 0;            /* 清除图片缓存标记 */
        gw_set_adv_data();                 /* 重新设置广播数据 */
        gw_start_adv();                    /* 重启广播等待新连接 */
    }
    (void)addr; (void)pair_state;
}

/** @brief 配对结果回调 — 当前无安全要求, 空实现 */
static void gw_pair_result_cbk(uint16_t conn_id, const bd_addr_t *addr, errcode_t status)
{
    (void)conn_id; (void)addr; (void)status;
}

/* BLE 网关初始化 */
void ble_gateway_init(void)
{
    errcode_t ret;
    osal_printk("%s === BLE Gateway init start ===\r\n", BLE_GW_LOG);

    /* Step 1: 生成 BLE 设备名称 sle_gw_XXXX (基于 Mesh 地址确保唯一) */
    uint16_t my_addr = mesh_get_my_addr();
    int name_len = snprintf_s((char *)g_gw_adv_name, MAX_NAME_LENGTH, MAX_NAME_LENGTH - 1,
                               "sle_gw_%04X", my_addr);
    if (name_len > 0) g_gw_adv_name_len = (uint8_t)name_len;
    osal_printk("%s BLE name: %s\r\n", BLE_GW_LOG, g_gw_adv_name);

    /* Step 2: 注册 GAP 回调 (广播启停、连接状态、配对结果) */
    gap_ble_callbacks_t gap_cb = { 0 };
    gap_cb.start_adv_cb = gw_adv_enable_cbk;
    gap_cb.stop_adv_cb = gw_adv_disable_cbk;
    gap_cb.conn_state_change_cb = gw_conn_state_change_cbk;
    gap_cb.pair_result_cb = gw_pair_result_cbk;
    ret = gap_ble_register_callbacks(&gap_cb);

    /* Step 3: 注册 GATTS 回调 (Service/Char/Desc 添加、读写请求、MTU 协商) */
    gatts_callbacks_t svc_cb = { 0 };
    svc_cb.add_service_cb = gw_service_add_cbk;
    svc_cb.add_characteristic_cb = gw_char_add_cbk;
    svc_cb.add_descriptor_cb = gw_desc_add_cbk;
    svc_cb.start_service_cb = gw_service_start_cbk;
    svc_cb.read_request_cb = gw_read_req_cbk;
    svc_cb.write_request_cb = gw_write_req_cbk;
    svc_cb.mtu_changed_cb = gw_mtu_changed_cbk;
    ret = gatts_register_callbacks(&svc_cb);

    /* Step 4: 使能 BLE 协议栈 (需等待 500ms 等硬件就绪) */
    ret = enable_ble();
    osal_msleep(500);

    /* Step 5: 设置 BLE MAC 地址 CC:BB:AA:00:低:高 (基于 Mesh 地址生成) */
    g_gw_ble_addr[0] = 0xCC;
    g_gw_ble_addr[1] = 0xBB;
    g_gw_ble_addr[2] = 0xAA;
    g_gw_ble_addr[3] = 0x00;
    g_gw_ble_addr[4] = (uint8_t)(my_addr & 0xFF);
    g_gw_ble_addr[5] = (uint8_t)(my_addr >> 8);
    osal_printk("%s BLE addr: %02X:%02X:%02X:%02X:%02X:%02X\r\n", BLE_GW_LOG,
        g_gw_ble_addr[5], g_gw_ble_addr[4], g_gw_ble_addr[3],
        g_gw_ble_addr[2], g_gw_ble_addr[1], g_gw_ble_addr[0]);

    /* Step 5b: 应用地址和名称到 BLE 协议栈 */
    bd_addr_t ble_addr = { 0 };
    ble_addr.type = 0;  /* 公共地址类型 */
    (void)memcpy_s(ble_addr.addr, BD_ADDR_LEN_LOCAL, g_gw_ble_addr, sizeof(g_gw_ble_addr));
    gap_ble_set_local_name(g_gw_adv_name, g_gw_adv_name_len);
    gap_ble_set_local_addr(&ble_addr);

    /* Step 6: 注册 GATT Server 并添加服务 (UUID 0xFFE0) */
    bt_uuid_t app_uuid = { 0 };
    app_uuid.uuid_len = sizeof(g_gw_app_uuid);
    (void)memcpy_s(app_uuid.uuid, app_uuid.uuid_len, g_gw_app_uuid, sizeof(g_gw_app_uuid));
    ret = gatts_register_server(&app_uuid, &g_gw_server_id);

    bt_uuid_t svc_uuid = { 0 };
    uuid16_to_bt_uuid(BLE_GW_UUID_SERVICE, &svc_uuid);
    gatts_add_service(g_gw_server_id, &svc_uuid, true);

    osal_printk("%s === BLE Gateway init done ===\r\n", BLE_GW_LOG);
    (void)ret;
}

/* 数据接口 (供外部模块调用) */

/** @brief 查询 BLE 连接状态 */
bool ble_gateway_is_connected(void) { return g_gw_connected != 0; }
/** @brief 查询是否需要重连通知 (断连后置位, 由上层清除) */
bool ble_gateway_needs_reconnect(void) { return g_gw_needs_reconnect != 0; }
/** @brief 清除重连标记 */
void ble_gateway_clear_reconnect(void) { g_gw_needs_reconnect = 0; }

/** 向手机发送 Mesh 上报数据 */
int ble_gateway_send_to_phone(uint16_t src_addr, const uint8_t *data, uint16_t len)
{
    if (!g_gw_connected || g_gw_notify_handle == 0) return -1;

    uint16_t max_payload = (g_gw_mtu > 3) ? (g_gw_mtu - 3) : 20;  /* ATT 协议预留 3B */
    uint16_t header_size = 5;                                       /* 帧头固定 5 字节 */
    uint16_t max_data = max_payload - header_size;                  /* 可用载荷空间 */
    if (len > max_data) len = max_data;                             /* 超长自动裁剪 */

    /* 组装上行帧: [0xAA][0x81][SRC_HI][SRC_LO][LEN][DATA...] */
    uint8_t frame[250];
    frame[0] = 0xAA;                              /* 帧头标识 */
    frame[1] = 0x81;                              /* 命令码: MESH_TO_PHONE */
    frame[2] = (src_addr >> 8) & 0xFF;            /* 源地址高字节 */
    frame[3] = src_addr & 0xFF;                   /* 源地址低字节 */
    frame[4] = (uint8_t)len;                      /* 有效载荷长度 */
    (void)memcpy_s(&frame[5], sizeof(frame) - 5, data, len);

    /* 通过 GATT Notify 发送到手机 APP */
    gatts_ntf_ind_t param = { 0 };
    param.attr_handle = g_gw_notify_handle;
    param.value_len = header_size + len;
    param.value = frame;

    errcode_t ret = gatts_notify_indicate(g_gw_server_id, g_gw_conn_id, &param);
    if (ret != 0) return -3;
    return 0;
}