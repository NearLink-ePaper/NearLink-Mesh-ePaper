/** SLE Mesh 图传接收端 —— 图片接收状态机实现 */

/* RLE 解码开关：0=禁用，1=启用 */
#define IMG_RLE_ENABLE 0

#include "osal_addr.h"
#include "osal_debug.h"
#include "securec.h"
#include "errcode.h"
#include "image_receiver.h"
#if IMG_RLE_ENABLE
#include "image_rle.h"
#endif
#include "jpeg_decoder.h"
#include "mesh_config.h"
#include "soc_osal.h"

/** 日志标签前缀，所有 osal_printk 输出均以此开头便于过滤 */
#define IMG_LOG  "[img rx]"

/* 节点间 ACK 模式开关：0=禁用(仅 FAST), 1=启用 */
#define IMG_MESH_NODE_ACK_ENABLE 0

/* === RESULT 重发参数 ===================================================== */
/** F28: RESULT 最大重发次数。3次已足够 (F27 保证网关只转发首条给手机) */
#define IMG_RESULT_RETRY_COUNT  3
/** F28: RESULT 重发间隔（毫秒）。1s 间隔 × 3次 = 3s 覆盖窗口 */
#define IMG_RESULT_RETRY_MS     1000

/* === 位图辅助宏 ========================================================== */
/** 将位图 bm 中第 seq 位置 1（标记已收到） */
#define BITMAP_SET(bm, seq)   ((bm)[(seq) >> 3] |= (1 << ((seq) & 7)))
/** 读取位图 bm 中第 seq 位，返回 0 或 1 */
#define BITMAP_GET(bm, seq)   (((bm)[(seq) >> 3] >> ((seq) & 7)) & 1)
/** 清零位图 bm 的前 n 个字节 */
#define BITMAP_CLR_ALL(bm, n) (void)memset_s((bm), (n), 0, (n))

/* === 静态缓冲区 ========================================================== */
static uint8_t s_img_buf[IMG_RX_BUF_SIZE];  /**< 图片数据缓冲区 */
static img_rx_info_t s_info;                /**< 接收会话上下文 */

/* === 组播目标列表 ========================================================= */
static uint16_t s_mcast_targets[MESH_MCAST_MAX_TARGETS]; /**< 组播目标地址列表 */
static uint8_t  s_mcast_count = 0;           /**< 当前组播目标数量，0=非组播/单播 */

/* === F26-v2: 组播完成记忆 ================================================ */
static uint16_t s_mcast_done_gw   = 0;       /**< 最近完成的 MCAST 网关地址 */
static uint16_t s_mcast_done_size = 0;       /**< 最近完成的 MCAST total_bytes */
static uint32_t s_mcast_done_tick = 0;       /**< 完成时刻 (ms tick) */
static uint8_t  s_mcast_done_session = 0;    /**< 最近完成的 MCAST session_id */
static uint8_t  s_mcast_cur_session  = 0;    /**< 当前 MCAST 的 session_id */
#define MCAST_DONE_COOLDOWN_MS  120000       /**< MCAST 完成后的冷却期 (120s) */

/* === v4: PULL 邻居补包 =================================================== */
#define IMG_NEIGHBOR_PULL_ENABLE 0

#if IMG_NEIGHBOR_PULL_ENABLE
#define PULL_MAX_MISSING        10    /**< 触发 PULL 的最大缺包数 */
#define PULL_TIMEOUT_MS         3000  /**< 单次 PULL 等待超时 (ms) */
#define PULL_MAX_RETRY          2     /**< PULL 最大重试次数 */
#define PULL_RESP_MAX_PER_REQ   5     /**< 单次 PULL_REQ 最多响应包数 (防洪) */

static bool     s_pull_active     = false; /**< PULL 阶段是否激活 */
static uint32_t s_pull_start_tick = 0;     /**< 当前 PULL 轮次开始时刻 */
static uint8_t  s_pull_retry      = 0;     /**< 已经尝试的 PULL 轮次 */
static uint16_t s_pull_expected_crc = 0;   /**< 缓存 END 报文中的 expected_crc */
#endif

/* CHKPT_ACK 0xFFFE 限流：冷却期内最多回复一次 */
static uint32_t s_chkpt_done_reply_tick = 0;
#define CHKPT_DONE_REPLY_INTERVAL_MS  5000  /**< 已完成节点 CHKPT_ACK 最小间隔 */

/* 前向声明 */
#if IMG_NEIGHBOR_PULL_ENABLE
static bool pull_check_complete(void);
#endif

/* === 外部依赖 ============================================================ */
extern errcode_t mesh_send(uint16_t dst_addr, const uint8_t *data, uint16_t len);
extern errcode_t mesh_broadcast(const uint8_t *data, uint16_t len);

/* === CRC16-CCITT 校验 ==================================================== */

/** 计算 CRC16-CCITT 校验值 */
static uint16_t crc16_ccitt(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0x0000;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= ((uint16_t)data[i] << 8);
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x8000) {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

/* === RLE 解压辅助 ======================================================== */

#if IMG_RLE_ENABLE

/** RLE 解码回调写入上下文 */
typedef struct {
    uint32_t write_pos;   /**< 当前写入偏移 */
} rle_write_ctx_t;

/** RLE 解码输出回调 —— 将解码字节写入 s_img_buf */
static void rle_write_to_buf(const uint8_t *data, uint32_t len, void *user_data)
{
    rle_write_ctx_t *wctx = (rle_write_ctx_t *)user_data;
    if (wctx->write_pos + len <= IMG_RX_BUF_SIZE) {
        (void)memcpy_s(&s_img_buf[wctx->write_pos],
                       IMG_RX_BUF_SIZE - wctx->write_pos, data, len);
        wctx->write_pos += len;
    }
}

/** 对 s_img_buf 中的 RLE 压缩数据进行解压 */
static bool rle_decompress_image(void)
{
    uint16_t compressed_size = s_info.total_bytes;
    uint32_t total_pixels = (uint32_t)s_info.width * s_info.height;
    uint32_t decompressed_size = (total_pixels + 7) / 8;

    if (decompressed_size > IMG_RX_BUF_SIZE) {
        osal_printk("%s RLE: decompressed %lu > buf %d, OOM\r\n",
                    IMG_LOG, decompressed_size, IMG_RX_BUF_SIZE);
        return false;
    }

    /* 申请临时缓冲区保存压缩数据 */
    uint8_t *tmp = (uint8_t *)osal_vmalloc(compressed_size);
    if (tmp == NULL) {
        osal_printk("%s RLE: vmalloc %d failed\r\n", IMG_LOG, compressed_size);
        return false;
    }

    (void)memcpy_s(tmp, compressed_size, s_img_buf, compressed_size);
    (void)memset_s(s_img_buf, IMG_RX_BUF_SIZE, 0, decompressed_size);

    /* 流式解码 */
    rle_ctx_t rle;
    rle_write_ctx_t wctx = { .write_pos = 0 };
    rle_init(&rle, total_pixels, rle_write_to_buf, &wctx);
    rle_decode(&rle, tmp, compressed_size);

    osal_vfree(tmp);

    /* 日志：压缩率 (用整数除法避免浮点) */
    uint32_t ratio_pct = (decompressed_size > 0)
        ? ((uint32_t)compressed_size * 100) / decompressed_size : 0;
    osal_printk("%s RLE decode: %dB → %luB (%d%%)\r\n",
                IMG_LOG, compressed_size, wctx.write_pos, ratio_pct);

    /* 更新 total_bytes 为解压后大小，供上层显示代码使用 */
    s_info.total_bytes = (uint16_t)decompressed_size;
    return true;
}

#else

static bool rle_decompress_image(void)
{
    return false;
}

#endif

/* === 发送回复 ============================================================ */

/** 发送单包 ACK 响应 */
#if IMG_MESH_NODE_ACK_ENABLE
static void send_ack(uint16_t gw_addr, uint8_t status, uint16_t seq)
{
    uint8_t resp[4];
    resp[0] = IMG_CMD_ACK;
    resp[1] = status;
    resp[2] = (seq >> 8) & 0xFF;
    resp[3] = seq & 0xFF;
    mesh_send(gw_addr, resp, 4);
}
#endif

/** 发送最终结果 RESULT 报文 */
static void send_result(uint16_t gw_addr, uint8_t status)
{
    uint8_t resp[2];
    resp[0] = IMG_CMD_RESULT;
    resp[1] = status;
    mesh_send(gw_addr, resp, 2);
    osal_printk("%s RESULT status=%d → gw=0x%04X\r\n", IMG_LOG, status, gw_addr);

    s_info.result_status    = status;
    s_info.result_retries   = IMG_RESULT_RETRY_COUNT;
    s_info.result_next_tick = osal_get_tick_ms() + IMG_RESULT_RETRY_MS;
}

/** 发送 CHECKPOINT 应答报文（v2 新增） */
static void send_checkpoint_ack(uint16_t gw_addr, uint8_t seg_id)
{
    uint8_t resp[4];
    resp[0] = IMG_CMD_CHKPT_ACK;
    resp[1] = seg_id;
    resp[2] = (s_info.rx_count >> 8) & 0xFF;
    resp[3] = s_info.rx_count & 0xFF;
    mesh_send(gw_addr, resp, 4);
    osal_printk("%s CHKPT_ACK: seg=%d rx=%d/%d → gw=0x%04X\r\n",
                IMG_LOG, seg_id, s_info.rx_count, s_info.pkt_count, gw_addr);
}

/** 发送缺包位图 MISSING 报文（v2 新增） */
static uint16_t send_missing_bitmap(uint16_t gw_addr)
{
    uint8_t miss_bitmap[IMG_BITMAP_BYTES];
    BITMAP_CLR_ALL(miss_bitmap, IMG_BITMAP_BYTES);
    uint16_t total_missing = 0;

    for (uint16_t seq = 0; seq < s_info.pkt_count; seq++) {
        if (!BITMAP_GET(s_info.rx_bitmap, seq)) {
            /* 在 miss_bitmap 中标记为缺失 (bit=1) */
            miss_bitmap[seq >> 3] |= (1 << (seq & 7));
            total_missing++;
        }
    }

    if (total_missing == 0) return 0;

    /* 组帧: [0x87, TOTAL_HI, TOTAL_LO, BITMAP[30]] = 33 字节 */
    uint8_t msg[3 + IMG_BITMAP_BYTES];
    msg[0] = IMG_CMD_MISSING;
    msg[1] = (total_missing >> 8) & 0xFF;
    msg[2] = total_missing & 0xFF;
    (void)memcpy_s(&msg[3], IMG_BITMAP_BYTES, miss_bitmap, IMG_BITMAP_BYTES);

    mesh_send(gw_addr, msg, 3 + IMG_BITMAP_BYTES);
    osal_printk("%s MISSING bitmap: %d missing → gw=0x%04X (round %d)\r\n",
                IMG_LOG, total_missing, gw_addr, s_info.retry_round);
    return total_missing;
}

/* === 命令处理函数 ======================================================== */

/** 处理 IMG_CMD_START (0x04) —— 开始传输命令 */
static void handle_start(uint16_t src_addr, const uint8_t *data, uint16_t len)
{
    if (len < 10) {
        osal_printk("%s START: too short %d\r\n", IMG_LOG, len);
        return;
    }

    if (s_info.state == IMG_STATE_RECEIVING) {
        osal_printk("%s START: cancel prev transfer\r\n", IMG_LOG);
    }

    uint16_t total  = ((uint16_t)data[1] << 8) | data[2];
    uint16_t pkt    = ((uint16_t)data[3] << 8) | data[4];
    uint16_t width  = ((uint16_t)data[5] << 8) | data[6];
    uint16_t height = ((uint16_t)data[7] << 8) | data[8];
    uint8_t  mode   = data[9];
    uint8_t  xfer   = (len >= 11) ? data[10] : IMG_XFER_FAST;
#if !IMG_MESH_NODE_ACK_ENABLE
    xfer = IMG_XFER_FAST;
#endif
#if !IMG_RLE_ENABLE
    if (mode == IMG_MODE_RLE) {
        osal_printk("%s START: RLE mode disabled, reject\r\n", IMG_LOG);
        send_result(src_addr, IMG_RESULT_CRC_ERR);
        return;
    }
#endif

    osal_printk("%s START: %dx%d total=%dB pkt=%d mode=%d xfer=%s from gw=0x%04X\r\n",
                IMG_LOG, width, height, total, pkt, mode,
                (xfer == IMG_XFER_ACK) ? "ACK" : "FAST", src_addr);

    if (total > IMG_RX_BUF_SIZE) {
        osal_printk("%s START: total %d > buf %d, OOM\r\n", IMG_LOG, total, IMG_RX_BUF_SIZE);
        send_result(src_addr, IMG_RESULT_OOM);
        return;
    }

    (void)memset_s(&s_info, sizeof(s_info), 0, sizeof(s_info));
    (void)memset_s(s_img_buf, sizeof(s_img_buf), 0, total);
    BITMAP_CLR_ALL(s_info.rx_bitmap, IMG_BITMAP_BYTES);

    s_info.state       = IMG_STATE_RECEIVING;
    s_info.width       = width;
    s_info.height      = height;
    s_info.mode        = mode;
    s_info.xfer_mode   = xfer;
    s_info.total_bytes = total;
    s_info.pkt_count   = pkt;
    s_info.rx_count    = 0;
    s_info.expect_seq  = 0;
    s_info.gw_addr     = src_addr;
    s_info.start_tick  = osal_get_tick_ms();
    s_info.retry_round = 0;
    s_info.last_missing_cnt = pkt;
#if IMG_NEIGHBOR_PULL_ENABLE
    s_pull_active = false;
#endif
}

/** 处理 IMG_CMD_DATA (0x05) —— 数据分包 */
static void handle_data(uint16_t src_addr, const uint8_t *data, uint16_t len)
{
    if (s_info.state != IMG_STATE_RECEIVING) return;
    if (len < 5) return;  /* O4 优化：5 字节头 (cmd + seq×2 + len×2)，比 v1 的 3 字节头多了 16-bit 长度字段 */

    uint16_t seq      = ((uint16_t)data[1] << 8) | data[2];
    uint16_t data_len = ((uint16_t)data[3] << 8) | data[4];  /* O4 优化：16-bit 长度，支持最大 65535 字节载荷 */
    const uint8_t *payload = &data[5];

    if ((uint16_t)(5 + data_len) > len) return;

    uint32_t offset = (uint32_t)seq * IMG_PKT_PAYLOAD;
    if (offset + data_len > s_info.total_bytes) return;

    (void)memcpy_s(&s_img_buf[offset], IMG_RX_BUF_SIZE - offset, payload, data_len);

    if (!BITMAP_GET(s_info.rx_bitmap, seq)) {
        /* 首次收到该 seq：标记位图并递增计数。 */
        BITMAP_SET(s_info.rx_bitmap, seq);
        s_info.rx_count++;
    }
    s_info.expect_seq = seq + 1;

    /* 重置无活动超时——每收到一个 DATA 包都延长计时， */
    s_info.start_tick = osal_get_tick_ms();

    /* 每 10 包打一次进度 */
    if (s_info.rx_count % 10 == 0 || s_info.rx_count == s_info.pkt_count) {
        osal_printk("%s DATA: seq=%d rx=%d/%d\r\n",
                    IMG_LOG, seq, s_info.rx_count, s_info.pkt_count);
    }

    /* ACK 模式（节点间已默认关闭） */
#if IMG_MESH_NODE_ACK_ENABLE
    if (s_info.xfer_mode == IMG_XFER_ACK) {
        if (s_info.rx_count >= s_info.pkt_count) {
            send_ack(s_info.gw_addr, IMG_ACK_DONE, seq);
        } else {
            send_ack(s_info.gw_addr, IMG_ACK_OK, seq);
        }
    }
#endif

    (void)src_addr;
}

/** 处理 IMG_CMD_CHECKPOINT (0x08) —— 网关分段检查点（v2 新增） */
static void handle_checkpoint(uint16_t src_addr, const uint8_t *data, uint16_t len)
{
    if (s_info.state != IMG_STATE_RECEIVING) {
        /* P21: 回复特殊 CHKPT_ACK 通知网关本节点未在接收状态。 */
        if (len >= 2) {
            uint32_t now = osal_get_tick_ms();
            if (s_chkpt_done_reply_tick != 0 &&
                (now - s_chkpt_done_reply_tick) < CHKPT_DONE_REPLY_INTERVAL_MS) {
                return;  /* 限流: 距上次回复不足 5s, 静默丢弃 */
            }
            s_chkpt_done_reply_tick = now;
            uint8_t resp[4];
            resp[0] = IMG_CMD_CHKPT_ACK;
            resp[1] = data[1];  /* seg_id echo */
            if (s_mcast_done_gw == src_addr &&
                s_mcast_done_session != 0 &&
                s_mcast_done_session == s_mcast_cur_session) {
                /* O16: 同 session 内已完成 → 始终回复 0xFFFE, 不受冷却期时间限制 */
                resp[2] = 0xFF;
                resp[3] = 0xFE;
                osal_printk("%s CHKPT: done+cooldown, reply DONE_RX to 0x%04X\r\n",
                            IMG_LOG, src_addr);
            } else {
                /* 未在接收状态 (可能从未收到 START) → 0xFFFF */
                resp[2] = 0xFF;
                resp[3] = 0xFF;
                osal_printk("%s CHKPT: not receiving, reply NOT_RX to 0x%04X\r\n",
                            IMG_LOG, src_addr);
            }
            mesh_send(src_addr, resp, 4);
        }
        return;
    }
    if (len < 2) return;

    uint8_t seg_id = data[1];

    /* 回复 CHECKPOINT_ACK，让网关知道当前进度 */
    send_checkpoint_ack(s_info.gw_addr, seg_id);

    /* 重置无活动超时——CHECKPOINT 本身充当心跳信号 */
    s_info.start_tick = osal_get_tick_ms();

    (void)src_addr;
}

/* === v4: PULL 邻居补包处理函数 ============================================ */

#if IMG_NEIGHBOR_PULL_ENABLE

/** 广播 PULL_REQ 请求邻居补包 */
static void send_pull_req(void)
{
    uint8_t msg[3 + IMG_BITMAP_BYTES];
    msg[0] = IMG_CMD_PULL_REQ;
    msg[1] = (s_info.gw_addr >> 8) & 0xFF;
    msg[2] = s_info.gw_addr & 0xFF;

    /* 构造缺包位图 (bit=1 表示缺失) */
    uint8_t miss_bitmap[IMG_BITMAP_BYTES];
    BITMAP_CLR_ALL(miss_bitmap, IMG_BITMAP_BYTES);
    uint16_t miss_cnt = 0;
    for (uint16_t seq = 0; seq < s_info.pkt_count; seq++) {
        if (!BITMAP_GET(s_info.rx_bitmap, seq)) {
            miss_bitmap[seq >> 3] |= (1 << (seq & 7));
            miss_cnt++;
        }
    }
    (void)memcpy_s(&msg[3], IMG_BITMAP_BYTES, miss_bitmap, IMG_BITMAP_BYTES);
    mesh_broadcast(msg, 3 + IMG_BITMAP_BYTES);
    osal_printk("%s PULL_REQ broadcast: %d missing, retry=%d\r\n",
                IMG_LOG, miss_cnt, s_pull_retry);
}

/** 处理 IMG_CMD_PULL_REQ (0x0B) —— 邻居发来的补包请求 */
static void handle_pull_req(uint16_t src_addr, const uint8_t *data, uint16_t len)
{
    if (len < 3 + IMG_BITMAP_BYTES) return;
    if (s_info.state != IMG_STATE_DONE) return;

    uint16_t req_gw = ((uint16_t)data[1] << 8) | data[2];
    if (req_gw != s_info.gw_addr) return;  /* 不同传输会话, 忽略 */

    const uint8_t *miss_bm = &data[3];
    uint8_t sent = 0;

    for (uint16_t seq = 0; seq < s_info.pkt_count && sent < PULL_RESP_MAX_PER_REQ; seq++) {
        if (!((miss_bm[seq >> 3] >> (seq & 7)) & 1)) continue;  /* 对方已有 */
        if (!BITMAP_GET(s_info.rx_bitmap, seq)) continue;       /* 我也没有 */

        /* 从 s_img_buf 读取该 seq 的数据 */
        uint32_t offset = (uint32_t)seq * IMG_PKT_PAYLOAD;
        uint16_t data_len = IMG_PKT_PAYLOAD;
        if (offset + data_len > s_info.total_bytes) {
            data_len = s_info.total_bytes - (uint16_t)offset;
        }

        /* 组帧: [0x0C, seq_hi, seq_lo, len_hi, len_lo, payload...] */
        uint8_t hdr[5];
        hdr[0] = IMG_CMD_PULL_RESP;
        hdr[1] = (seq >> 8) & 0xFF;
        hdr[2] = seq & 0xFF;
        hdr[3] = (data_len >> 8) & 0xFF;
        hdr[4] = data_len & 0xFF;

        /* 需要拼接 header + payload, 用栈上缓冲区 */
        uint8_t pkt[5 + IMG_PKT_PAYLOAD];
        (void)memcpy_s(pkt, sizeof(pkt), hdr, 5);
        (void)memcpy_s(&pkt[5], sizeof(pkt) - 5, &s_img_buf[offset], data_len);
        mesh_send(src_addr, pkt, 5 + data_len);
        sent++;
    }

    if (sent > 0) {
        osal_printk("%s PULL_RESP: sent %d pkts to 0x%04X\r\n",
                    IMG_LOG, sent, src_addr);
    }
}

/** 处理 IMG_CMD_PULL_RESP (0x0C) —— 邻居发来的补包数据 */
static void handle_pull_resp(uint16_t src_addr, const uint8_t *data, uint16_t len)
{
    if (s_info.state != IMG_STATE_RECEIVING) return;
    if (!s_pull_active) return;
    if (len < 5) return;

    uint16_t seq      = ((uint16_t)data[1] << 8) | data[2];
    uint16_t data_len = ((uint16_t)data[3] << 8) | data[4];
    const uint8_t *payload = &data[5];

    if ((uint16_t)(5 + data_len) > len) return;
    if (seq >= s_info.pkt_count) return;

    uint32_t offset = (uint32_t)seq * IMG_PKT_PAYLOAD;
    if (offset + data_len > s_info.total_bytes) return;

    (void)memcpy_s(&s_img_buf[offset], IMG_RX_BUF_SIZE - offset, payload, data_len);

    if (!BITMAP_GET(s_info.rx_bitmap, seq)) {
        BITMAP_SET(s_info.rx_bitmap, seq);
        s_info.rx_count++;
        osal_printk("%s PULL_RESP: seq=%d from 0x%04X, rx=%d/%d\r\n",
                    IMG_LOG, seq, src_addr, s_info.rx_count, s_info.pkt_count);
    }

    /* PULL 阶段收到数据, 刷新超时 */
    s_pull_start_tick = osal_get_tick_ms();

    /* 即时检查: 如果最后一个缺包刚补齐, 立即完成 */
    (void)pull_check_complete();
}

/** PULL 完成检查: 如果所有缺包已补齐, 执行 CRC 校验并完成 */
static bool pull_check_complete(void)
{
    if (s_info.rx_count < s_info.pkt_count) return false;

    s_pull_active = false;
    uint16_t actual_crc = crc16_ccitt(s_img_buf, s_info.total_bytes);
    osal_printk("%s PULL complete! crc expect=0x%04X actual=0x%04X\r\n",
                IMG_LOG, s_pull_expected_crc, actual_crc);

    if (actual_crc != s_pull_expected_crc) {
        osal_printk("%s PULL: CRC MISMATCH!\r\n", IMG_LOG);
        s_info.state = IMG_STATE_ERROR;
        send_result(s_info.gw_addr, IMG_RESULT_CRC_ERR);
        return true;
    }

    send_result(s_info.gw_addr, IMG_RESULT_OK);
    if (s_mcast_count > 0) {
        s_mcast_done_gw      = s_info.gw_addr;
        s_mcast_done_size    = s_info.total_bytes;
        s_mcast_done_tick    = osal_get_tick_ms();
        s_mcast_done_session = s_mcast_cur_session;
    }
    if (s_info.mode == IMG_MODE_RLE) {
        if (!rle_decompress_image()) {
            s_info.state = IMG_STATE_ERROR;
            return true;
        }
    }
    s_info.state = IMG_STATE_DONE;
    osal_printk("%s DONE (via PULL): %dx%d %dB\r\n",
                IMG_LOG, s_info.width, s_info.height, s_info.total_bytes);
    return true;
}

#endif

/** 处理 IMG_CMD_END (0x06) —— 传输结束命令 */
static void handle_end(uint16_t src_addr, const uint8_t *data, uint16_t len)
{
    if (s_info.state != IMG_STATE_RECEIVING) {
        osal_printk("%s END: not receiving, ignore\r\n", IMG_LOG);
        return;
    }
    if (len < 3) return;

    uint16_t expected_crc = ((uint16_t)data[1] << 8) | data[2];

    osal_printk("%s END: rx=%d/%d round=%d\r\n",
                IMG_LOG, s_info.rx_count, s_info.pkt_count, s_info.retry_round);

    /* ── 位图检查缺包 ── */
    uint16_t missing = 0;
    for (uint16_t seq = 0; seq < s_info.pkt_count; seq++) {
        if (!BITMAP_GET(s_info.rx_bitmap, seq)) missing++;
    }

    if (missing > 0) {
#if IMG_NEIGHBOR_PULL_ENABLE
        /* v4: 缺包较少时先尝试 PULL 邻居补包 (仅首轮 END) */
        if (missing <= PULL_MAX_MISSING && s_info.retry_round == 0 &&
            s_mcast_count > 0 && !s_pull_active) {
            s_pull_active       = true;
            s_pull_retry        = 0;
            s_pull_expected_crc = expected_crc;
            s_pull_start_tick   = osal_get_tick_ms();
            send_pull_req();
            s_info.start_tick = osal_get_tick_ms();  /* 防超时 */
            osal_printk("%s END: %d missing <= %d, enter PULL phase\r\n",
                        IMG_LOG, missing, PULL_MAX_MISSING);
            return;  /* 等待 PULL_RESP 或超时 */
        }
#endif

        /* 常规路径: 向网关发送 MISSING 位图 */
        (void)send_missing_bitmap(s_info.gw_addr);
        s_info.retry_round++;
        s_info.last_missing_cnt = missing;
        s_info.start_tick = osal_get_tick_ms();

        osal_printk("%s END: %d missing, wait retry (round %d/%d)\r\n",
                    IMG_LOG, missing, s_info.retry_round, IMG_MAX_RETRY_ROUNDS);

        if (s_info.retry_round > IMG_MAX_RETRY_ROUNDS) {
            osal_printk("%s END: max retries exceeded, giving up\r\n", IMG_LOG);
            s_info.state = IMG_STATE_ERROR;
            send_result(s_info.gw_addr, IMG_RESULT_CRC_ERR);
        }
        return;
    }

    /* ── 全部收齐，做 CRC 校验 ── */
    uint16_t actual_crc = crc16_ccitt(s_img_buf, s_info.total_bytes);

    osal_printk("%s END: all received! crc expect=0x%04X actual=0x%04X\r\n",
                IMG_LOG, expected_crc, actual_crc);

    if (actual_crc != expected_crc) {
        osal_printk("%s END: CRC MISMATCH!\r\n", IMG_LOG);
        s_info.state = IMG_STATE_ERROR;
        send_result(s_info.gw_addr, IMG_RESULT_CRC_ERR);
        return;
    }

    /* 先发送 RESULT 告知网关 CRC 通过 (不设 DONE, 等后处理完成) */
    send_result(s_info.gw_addr, IMG_RESULT_OK);

    /* F26-v2: 记录完成的 MCAST 身份，防止 F23 全量重发导致重复刷屏 */
    if (s_mcast_count > 0) {
        s_mcast_done_gw      = s_info.gw_addr;
        s_mcast_done_size    = s_info.total_bytes;
        s_mcast_done_tick    = osal_get_tick_ms();
        s_mcast_done_session = s_mcast_cur_session;
    }

    /* ── 后处理: 根据 mode 做解压/解码 ── */
    if (s_info.mode == IMG_MODE_RLE) {
        /* RLE 解压 */
        if (!rle_decompress_image()) {
            osal_printk("%s END: RLE decompress failed!\r\n", IMG_LOG);
            s_info.state = IMG_STATE_ERROR;
            return;
        }
    } else if (s_info.mode == IMG_MODE_JPEG) {
        /* JPEG 数据留在 s_img_buf, ePaper 任务流式解码+显示 */
        osal_printk("%s JPEG: %d bytes, defer to ePaper task\r\n",
                    IMG_LOG, s_info.total_bytes);
    }

    /* 后处理完成，缓冲区数据就绪，现在才标记 DONE */
    s_info.state = IMG_STATE_DONE;

    osal_printk("%s DONE: %dx%d %dB rounds=%d → buffer ready\r\n",
                IMG_LOG, s_info.width, s_info.height, s_info.total_bytes,
                s_info.retry_round);

    (void)src_addr;
}

/** 处理 IMG_CMD_CANCEL (0x07) —— 取消传输命令 */
static void handle_cancel(uint16_t src_addr, const uint8_t *data, uint16_t len)
{
    osal_printk("%s CANCEL from 0x%04X (state=%d)\r\n", IMG_LOG, src_addr, s_info.state);

    if (s_info.state == IMG_STATE_RECEIVING) {
        send_result(s_info.gw_addr, IMG_RESULT_CANCEL);
    }

    s_info.state = IMG_STATE_IDLE;
    s_mcast_count = 0;  /* 取消时清除组播状态 */
    (void)data;
    (void)len;
}

/** 处理 IMG_CMD_MCAST_START (0x0A) —— 组播开始传输命令（v3 新增） */
static void handle_mcast_start(uint16_t src_addr, const uint8_t *data, uint16_t len)
{
    if (len < 3) {
        osal_printk("%s MCAST_START: too short %d\r\n", IMG_LOG, len);
        return;
    }

    uint8_t n_targets = data[1];
    if (n_targets == 0 || n_targets > MESH_MCAST_MAX_TARGETS) {
        osal_printk("%s MCAST_START: invalid target count %d\r\n", IMG_LOG, n_targets);
        return;
    }

    /* 最小长度: 1(cmd) + 1(N) + 2*N(addrs) + 9(TOTAL+PKT+W+H+MODE) = 11 + 2*N */
    uint16_t min_len = 2 + 2 * (uint16_t)n_targets + 9;
    if (len < min_len) {
        osal_printk("%s MCAST_START: too short %d (need %d for %d targets)\r\n",
                    IMG_LOG, len, min_len, n_targets);
        return;
    }

    /* 解析目标地址列表，检查本节点是否在列表中 */
    uint16_t my_addr = g_mesh_node_addr;
    bool is_target = false;
    s_mcast_count = n_targets;

    for (uint8_t i = 0; i < n_targets; i++) {
        uint16_t addr = ((uint16_t)data[2 + 2 * i] << 8) | data[3 + 2 * i];
        s_mcast_targets[i] = addr;
        if (addr == my_addr) {
            is_target = true;
        }
    }

    osal_printk("%s MCAST_START: %d targets, my_addr=0x%04X, is_target=%d\r\n",
                IMG_LOG, n_targets, my_addr, is_target);

    if (!is_target) {
        osal_printk("%s MCAST_START: not a target, ignoring\r\n", IMG_LOG);
        s_mcast_count = 0;
        return;
    }

    /* 本节点是组播目标 → 解析图片元信息（偏移 = 2 + 2*N） */
    uint16_t off = 2 + 2 * (uint16_t)n_targets;
    uint16_t total  = ((uint16_t)data[off]     << 8) | data[off + 1];
    uint16_t pkt    = ((uint16_t)data[off + 2] << 8) | data[off + 3];
    uint16_t width  = ((uint16_t)data[off + 4] << 8) | data[off + 5];
    uint16_t height = ((uint16_t)data[off + 6] << 8) | data[off + 7];
    uint8_t  mode   = data[off + 8];
    uint8_t  xfer   = (len > off + 9) ? data[off + 9] : IMG_XFER_FAST;
#if !IMG_MESH_NODE_ACK_ENABLE
    xfer = IMG_XFER_FAST;
#endif
#if !IMG_RLE_ENABLE
    if (mode == IMG_MODE_RLE) {
        osal_printk("%s MCAST_START: RLE mode disabled, reject\r\n", IMG_LOG);
        send_result(src_addr, IMG_RESULT_CRC_ERR);
        return;
    }
#endif
    /* v4: session_id 附在帧尾 (off+10), 用于区分新传输 vs F23 同会话重发 */
    uint8_t  session_id = (len > off + 10) ? data[off + 10] : 0;

    osal_printk("%s MCAST accepted: %dx%d total=%dB pkt=%d mode=%d xfer=%s sid=%d from gw=0x%04X\r\n",
                IMG_LOG, width, height, total, pkt, mode,
                (xfer == IMG_XFER_ACK) ? "ACK" : "FAST", session_id, src_addr);

    if (total > IMG_RX_BUF_SIZE) {
        osal_printk("%s MCAST_START: total %d > buf %d, OOM\r\n", IMG_LOG, total, IMG_RX_BUF_SIZE);
        send_result(src_addr, IMG_RESULT_OOM);
        return;
    }

    /* F26: 防止重复 MCAST_START 广播清空已接收数据 */
    if (s_info.state == IMG_STATE_RECEIVING &&
        s_info.gw_addr == src_addr &&
        s_info.total_bytes == total) {
        osal_printk("%s MCAST_START: dup (already receiving from 0x%04X), ignored\r\n",
                    IMG_LOG, src_addr);
        return;
    }

    /* F26-v2: 已完成的 MCAST 不应被 F23 全量重发再次触发 */
    if (s_mcast_done_gw == src_addr &&
        s_mcast_done_tick != 0 &&
        (osal_get_tick_ms() - s_mcast_done_tick) < MCAST_DONE_COOLDOWN_MS) {
        /* 有 session_id 时: 仅同 session 才拒绝 (F23 重发); 不同 session = 新传输 */
        bool should_block;
        if (session_id != 0 && s_mcast_done_session != 0) {
            should_block = (session_id == s_mcast_done_session);
        } else {
            /* 旧版兼容: fallback 到 gw+size 匹配 */
            should_block = (s_mcast_done_size == total);
        }
        if (should_block) {
            osal_printk("%s MCAST_START: same session(sid=%d) from 0x%04X, cooldown active, ignored\r\n",
                        IMG_LOG, session_id, src_addr);
            send_result(src_addr, IMG_RESULT_OK);
            return;
        }
    }

    /* 初始化接收上下文（与普通 START 完全相同） */
    (void)memset_s(&s_info, sizeof(s_info), 0, sizeof(s_info));
    (void)memset_s(s_img_buf, sizeof(s_img_buf), 0, total);
    BITMAP_CLR_ALL(s_info.rx_bitmap, IMG_BITMAP_BYTES);

    s_info.state       = IMG_STATE_RECEIVING;
    s_info.width       = width;
    s_info.height      = height;
    s_info.mode        = mode;
    s_info.xfer_mode   = xfer;
    s_info.total_bytes = total;
    s_info.pkt_count   = pkt;
    s_info.rx_count    = 0;
    s_info.expect_seq  = 0;
    s_info.gw_addr     = src_addr;
    s_info.start_tick  = osal_get_tick_ms();
    s_info.retry_round = 0;
    s_info.last_missing_cnt = pkt;
#if IMG_NEIGHBOR_PULL_ENABLE
    s_pull_active = false;
#endif
    s_mcast_cur_session = session_id;
}

/* === 公共接口 ============================================================ */

/** 初始化图片接收模块 */
void image_receiver_init(void)
{
    (void)memset_s(&s_info, sizeof(s_info), 0, sizeof(s_info));
    s_info.state = IMG_STATE_IDLE;
    osal_printk("%s init OK, buf=%d bytes\r\n", IMG_LOG, IMG_RX_BUF_SIZE);
}

/** 处理来自 mesh 网络的图片协议报文（统一入口） */
bool image_receiver_on_data(uint16_t src_addr, const uint8_t *data, uint16_t len)
{
    if (data == NULL || len < 1) return false;

    uint8_t cmd = data[0];
    switch (cmd) {
        case IMG_CMD_START:
            handle_start(src_addr, data, len);
            return true;
        case IMG_CMD_DATA:
            handle_data(src_addr, data, len);
            return true;
        case IMG_CMD_END:
            handle_end(src_addr, data, len);
            return true;
        case IMG_CMD_CANCEL:
            handle_cancel(src_addr, data, len);
            return true;
        case IMG_CMD_CHECKPOINT:
            handle_checkpoint(src_addr, data, len);
            return true;
        case IMG_CMD_MCAST_START:
            handle_mcast_start(src_addr, data, len);
            return true;
#if IMG_NEIGHBOR_PULL_ENABLE
        case IMG_CMD_PULL_REQ:
            handle_pull_req(src_addr, data, len);
            return true;
        case IMG_CMD_PULL_RESP:
            handle_pull_resp(src_addr, data, len);
            return true;
#endif
        default:
            return false;
    }
}

/** 周期性 tick 处理（建议 100~500ms 调用一次） */
void image_receiver_tick(void)
{
    /* ── RESULT 重发 ── */
    if ((s_info.state == IMG_STATE_DONE || s_info.state == IMG_STATE_ERROR)
        && s_info.result_retries > 0) {
        uint32_t now = osal_get_tick_ms();
        if (now >= s_info.result_next_tick) {
            uint8_t resp[2];
            resp[0] = IMG_CMD_RESULT;
            resp[1] = s_info.result_status;
            mesh_send(s_info.gw_addr, resp, 2);
            s_info.result_retries--;
            s_info.result_next_tick = now + IMG_RESULT_RETRY_MS;
            osal_printk("%s RESULT retry status=%d remain=%d\r\n",
                        IMG_LOG, s_info.result_status, s_info.result_retries);
        }
    }

    /* ── 无活动超时检测 ── */
    if (s_info.state != IMG_STATE_RECEIVING) return;

    uint32_t now = osal_get_tick_ms();

#if IMG_NEIGHBOR_PULL_ENABLE
    /* ── v4: PULL 阶段超时处理 ── */
    if (s_pull_active) {
        /* 先检查是否已补齐 */
        if (pull_check_complete()) return;

        uint32_t pull_elapsed = now - s_pull_start_tick;
        if (pull_elapsed >= PULL_TIMEOUT_MS) {
            s_pull_retry++;
            if (s_pull_retry < PULL_MAX_RETRY) {
                /* 重试: 再广播一次 PULL_REQ */
                s_pull_start_tick = now;
                send_pull_req();
                osal_printk("%s PULL timeout, retry %d/%d\r\n",
                            IMG_LOG, s_pull_retry, PULL_MAX_RETRY);
            } else {
                /* PULL 耗尽, fallback 到网关 MISSING */
                s_pull_active = false;
                osal_printk("%s PULL exhausted, fallback to gateway MISSING\r\n", IMG_LOG);
                (void)send_missing_bitmap(s_info.gw_addr);
                s_info.retry_round++;
                s_info.start_tick = now;
            }
        }
        return;  /* PULL 激活期间不检查常规超时 */
    }
#endif

    uint32_t elapsed = now - s_info.start_tick;

    if (elapsed > IMG_RX_TIMEOUT_MS) {
        osal_printk("%s TIMEOUT: rx=%d/%d elapsed=%lums\r\n",
                    IMG_LOG, s_info.rx_count, s_info.pkt_count, elapsed);
        send_result(s_info.gw_addr, IMG_RESULT_TIMEOUT);
        s_info.state = IMG_STATE_ERROR;
    }
}

/** 获取当前接收上下文（只读） */
const img_rx_info_t *image_receiver_get_info(void)
{
    return &s_info;
}

/** 获取图片数据缓冲区（只读） */
const uint8_t *image_receiver_get_buffer(void)
{
    return s_img_buf;
}

uint8_t *image_receiver_get_buffer_writable(void)
{
    return s_img_buf;
}

/** 强制重置接收模块至 IDLE 状态 */
void image_receiver_reset(void)
{
    s_info.state = IMG_STATE_IDLE;
    s_info.rx_count = 0;
    s_info.result_retries = 0;
    s_mcast_count = 0;
#if IMG_NEIGHBOR_PULL_ENABLE
    s_pull_active = false;
#endif
    osal_printk("%s reset → IDLE\r\n", IMG_LOG);
}

/** 检查图传是否进行中（RECEIVING 或 DONE 状态均视为活跃） */
bool image_receiver_is_active(void)
{
    return (s_info.state == IMG_STATE_RECEIVING || s_info.state == IMG_STATE_DONE);
}

/** 自发自收直接加载: 跳过逐包注入回环，直接 memcpy + CRC 校验 */
uint8_t image_receiver_load_direct(const uint8_t *src_buf, uint16_t total_bytes,
                                   uint16_t pkt_count, uint16_t width, uint16_t height,
                                   uint8_t mode, uint16_t expected_crc)
{
    if (src_buf == NULL || total_bytes == 0 || total_bytes > IMG_RX_BUF_SIZE) {
        osal_printk("%s DIRECT: invalid params total=%d\r\n", IMG_LOG, total_bytes);
        return IMG_RESULT_OOM;
    }

#if !IMG_RLE_ENABLE
    if (mode == IMG_MODE_RLE) {
        osal_printk("%s DIRECT: RLE mode disabled\r\n", IMG_LOG);
        return IMG_RESULT_CRC_ERR;
    }
#endif

    /* CRC 预校验: 在源缓冲区上直接计算，避免无意义的 memcpy */
    uint16_t actual_crc = crc16_ccitt(src_buf, total_bytes);
    if (actual_crc != expected_crc) {
        osal_printk("%s DIRECT: cache CRC MISMATCH expect=0x%04X actual=0x%04X\r\n",
                    IMG_LOG, expected_crc, actual_crc);
        return IMG_RESULT_CRC_ERR;
    }

    /* 取消可能正在进行的接收 */
    if (s_info.state == IMG_STATE_RECEIVING) {
        osal_printk("%s DIRECT: cancel prev transfer\r\n", IMG_LOG);
    }

    /* 直接拷贝: 单次 memcpy 替代 90 次逐包回环注入 */
    (void)memcpy_s(s_img_buf, IMG_RX_BUF_SIZE, src_buf, total_bytes);

    /* 设置接收完成状态 */
    (void)memset_s(&s_info, sizeof(s_info), 0, sizeof(s_info));
    s_info.state       = IMG_STATE_DONE;
    s_info.width       = width;
    s_info.height      = height;
    s_info.mode        = mode;
    s_info.xfer_mode   = IMG_XFER_FAST;
    s_info.total_bytes = total_bytes;
    s_info.pkt_count   = pkt_count;
    s_info.rx_count    = pkt_count;
    s_info.gw_addr     = 0;  /* 自发自收无需回复 */

    /* JPEG: 留待 ePaper 任务流式解码 */
    if (mode == IMG_MODE_JPEG) {
        osal_printk("%s DIRECT: JPEG %d bytes, defer to ePaper task\r\n",
                    IMG_LOG, total_bytes);
    }

    osal_printk("%s DIRECT: %dx%d %dB CRC OK → buffer ready\r\n",
                IMG_LOG, width, height, total_bytes);
    return IMG_RESULT_OK;
}