/** SLE Mesh 图传接收端 —— 图片接收状态机公共头文件 */
#ifndef IMAGE_RECEIVER_H
#define IMAGE_RECEIVER_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* === 缓冲区与分包参数 =================================================== */

/** 图片接收缓冲区大小（字节）。 */
#define IMG_RX_BUF_SIZE         96000

/** 单个分包最大载荷（字节）。 */
#define IMG_PKT_PAYLOAD         480

/** 分包总数上限，向上取整：96000 / 480 = 200 包 */
#define IMG_MAX_PKTS            ((IMG_RX_BUF_SIZE + IMG_PKT_PAYLOAD - 1) / IMG_PKT_PAYLOAD)  /* 200 */
/** 位图字节数，每 bit 对应一个 seq：ceil(200/8) = 25 字节 */
#define IMG_BITMAP_BYTES        ((IMG_MAX_PKTS + 7) / 8)   /* 25 bytes */

/** 补包最大重试轮次。超过此轮次后放弃接收并上报 CRC_ERR。 */
#define IMG_MAX_RETRY_ROUNDS    5

/** 无活动超时（毫秒）。收到 DATA / CHECKPOINT 都会重置计时器。 */
#define IMG_RX_TIMEOUT_MS       30000   /* 30 秒 */

/* === 协议命令字 =========================================================== */

/* —— 下行命令（网关 → 接收节点） —— */
#define IMG_CMD_START           0x04    /**< 开始传输：携带图片元信息（尺寸/包数/模式） */
#define IMG_CMD_DATA            0x05    /**< 数据分包：[cmd, seq_hi, seq_lo, len_hi, len_lo, payload...] */
#define IMG_CMD_END             0x06    /**< 传输结束：携带 CRC16 校验值，触发缺包检查 */
#define IMG_CMD_CANCEL          0x07    /**< 取消传输：源端主动终止本次图传 */
#define IMG_CMD_CHECKPOINT      0x08    /**< 分段检查点（v2）：网关分段发完后查询接收进度 */
#define IMG_CMD_MCAST_START     0x0A    /**< 组播开始（v3）：携带目标节点列表 + 图片元信息 */
#define IMG_CMD_PULL_REQ        0x0B    /**< 邻居补包请求（v4）：[cmd, gw_hi, gw_lo, miss_bitmap[25]] */
#define IMG_CMD_PULL_RESP       0x0C    /**< 邻居补包响应（v4）：[cmd, seq_hi, seq_lo, len_hi, len_lo, payload...] */

/* —— 上行命令（接收节点 → 网关） —— */
#define IMG_CMD_ACK             0x85    /**< 单包确认（ACK 模式下使用） */
#define IMG_CMD_RESULT          0x86    /**< 最终结果：OK / OOM / TIMEOUT / CRC_ERR 等 */
#define IMG_CMD_MISSING         0x87    /**< 缺包位图（v2）：[cmd, cnt_hi, cnt_lo, bitmap[30]] */
#define IMG_CMD_CHKPT_ACK       0x88    /**< 检查点应答（v2）：回报当前已收包数 */

/* === ACK 状态码 =========================================================== */
#define IMG_ACK_OK              0x00    /**< 该包接收成功 */
#define IMG_ACK_RESEND          0x01    /**< 请求重发该包 */
#define IMG_ACK_DONE            0xFF    /**< 所有包已收齐，传输完成 */

/* === 最终结果状态码 ======================================================= */
#define IMG_RESULT_OK           0x00    /**< 传输成功，CRC 校验通过 */
#define IMG_RESULT_OOM          0x01    /**< 内存不足：图片 total_bytes > IMG_RX_BUF_SIZE */
#define IMG_RESULT_TIMEOUT      0x02    /**< 无活动超时：超过 IMG_RX_TIMEOUT_MS 未收到数据 */
#define IMG_RESULT_CANCEL       0x03    /**< 源端主动取消 */
#define IMG_RESULT_CRC_ERR      0x04    /**< CRC 校验失败或补包轮次超限 */

/* === 图片模式 ============================================================= */
#define IMG_MODE_RAW            0x00    /**< 原始 1bpp 像素，无压缩 */
#define IMG_MODE_RLE            0x01    /**< RLE 游程编码压缩的 1bpp 像素 */
#define IMG_MODE_JPEG           0x02    /**< JPEG 压缩，接收端解码+抖动+4bpp输出 */

/* === 传输模式 ============================================================= */
#define IMG_XFER_FAST           0x00    /**< 快速模式：不逐包确认，仅在 END 阶段上报缺包 */
#define IMG_XFER_ACK            0x01    /**< 确认模式：每包回复 ACK，丢包立即重传 */

/* === 接收状态机枚举 ======================================================= */
typedef enum {
    IMG_STATE_IDLE = 0,     /**< 空闲，等待 START 命令 */
    IMG_STATE_RECEIVING,    /**< 接收中，持续写入缓冲区并更新位图 */
    IMG_STATE_DONE,         /**< 接收完成，CRC 校验通过，缓冲区数据可用 */
    IMG_STATE_ERROR,        /**< 出错（CRC 不匹配 / 超时 / 超过重试上限） */
} img_rx_state_t;

/* === 接收上下文结构体 ===================================================== */
typedef struct {
    img_rx_state_t state;       /**< 当前状态机状态 */
    uint16_t width;             /**< 图片宽度（像素），由 START 携带 */
    uint16_t height;            /**< 图片高度（像素），由 START 携带 */
    uint8_t  mode;              /**< 图片模式：0=1bpp 黑白，其他保留 */
    uint8_t  xfer_mode;         /**< 传输模式：IMG_XFER_FAST / IMG_XFER_ACK */
    uint16_t total_bytes;       /**< 图片总字节数，不超过 IMG_RX_BUF_SIZE */
    uint16_t pkt_count;         /**< 分包总数，由 START 携带 */
    uint16_t rx_count;          /**< 已成功接收的分包数量（去重后） */
    uint16_t expect_seq;        /**< 下一个期望的 seq，用于顺序检测 */
    uint16_t gw_addr;           /**< 源端（网关）mesh 地址，用于回复 */
    uint32_t start_tick;        /**< 上次活动时间戳（ms），用于超时检测 */
    uint8_t  result_status;     /**< 最终结果状态码，用于 RESULT 重发 */
    uint8_t  result_retries;    /**< RESULT 报文剩余重发次数 */
    uint32_t result_next_tick;  /**< 下一次 RESULT 重发的时间戳（ms） */
    uint8_t  rx_bitmap[IMG_BITMAP_BYTES]; /**< 分包到达位图，bit=1 表示该 seq 已收到 */
    uint8_t  retry_round;       /**< 当前补包轮次，0=首轮，上限 IMG_MAX_RETRY_ROUNDS */
    uint16_t last_missing_cnt;  /**< 上一轮缺包数量，用于检测补包是否有进展 */
} img_rx_info_t;

/* === 公共 API ============================================================= */

/** 初始化图片接收模块 */
void image_receiver_init(void);

/** 处理从 mesh 网络收到的图片协议报文 */
bool image_receiver_on_data(uint16_t src_addr, const uint8_t *data, uint16_t len);

/** 周期性 tick 处理（建议 100~500ms 调用一次） */
void image_receiver_tick(void);

/** 获取当前接收上下文（只读） */
const img_rx_info_t *image_receiver_get_info(void);

/** 获取图片接收缓冲区（只读） */
const uint8_t *image_receiver_get_buffer(void);

/** 获取图片接收缓冲区（可写） */
uint8_t *image_receiver_get_buffer_writable(void);

/** 检查图传是否进行中（包括 RECEIVING 和 DONE 状态） */
bool image_receiver_is_active(void);

/** 强制重置接收模块至 IDLE 状态 */
void image_receiver_reset(void);

/** 自发自收直接加载: 跳过逐包注入回环，直接从源缓冲区拷贝到接收缓冲区 */
uint8_t image_receiver_load_direct(const uint8_t *src_buf, uint16_t total_bytes,
                                   uint16_t pkt_count, uint16_t width, uint16_t height,
                                   uint8_t mode, uint16_t expected_crc);

#ifdef __cplusplus
}
#endif

#endif /* IMAGE_RECEIVER_H */