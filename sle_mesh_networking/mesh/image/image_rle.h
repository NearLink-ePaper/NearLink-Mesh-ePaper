/** 二值图像 RLE 压缩/解压算法 */
#ifndef IMAGE_RLE_H
#define IMAGE_RLE_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 流式解码内部缓冲区大小 (字节), 攒满一批再回调 */
#define RLE_DECODE_BUF_SIZE  256

/** 解码输出回调: 每攒满 RLE_DECODE_BUF_SIZE 字节或全部解码完成时触发 */
typedef void (*rle_on_data_cb)(const uint8_t *data, uint32_t len, void *user_data);

/** 解码器状态机枚举 */
typedef enum {
    RLE_STATE_OPCODE,       /**< 等待下一个操作码字节 */
    RLE_STATE_READ_COUNT,   /**< 正在读取多字节 RLE 长度 */
    RLE_STATE_EMIT,         /**< 正在输出 RLE 重复像素 */
} rle_state_t;

/** 流式 RLE 解码器上下文 */
typedef struct {
    uint32_t     expected_len;   /**< 期望的总像素数 (width × height) */
    uint32_t     decoded_len;    /**< 已输出的像素数 */
    rle_on_data_cb callback;     /**< 输出回调 */
    void        *user_data;      /**< 回调用户数据 */

    rle_state_t  state;          /**< 当前状态 */
    uint8_t      rle_pixel_val;  /**< 当前 RLE 段的像素值 (0 或 1) */
    uint32_t     rle_count;      /**< 当前 RLE 段剩余像素数 */
    uint8_t      rle_shift;      /**< Varint 解码的位偏移 */

    uint8_t      current_byte;   /**< 正在组装的输出字节 (逐 bit 拼装) */
    uint8_t      bit_count;      /**< current_byte 中已填的 bit 数 */
    uint8_t      buffer[RLE_DECODE_BUF_SIZE]; /**< 输出缓冲区 */
    uint32_t     buf_pos;        /**< 缓冲区当前写位置 */
} rle_ctx_t;

/** 初始化 RLE 流式解码器 */
void rle_init(rle_ctx_t *ctx, uint32_t expected_len,
              rle_on_data_cb callback, void *user_data);

/** 向解码器喂入一段压缩数据 */
void rle_decode(rle_ctx_t *ctx, const uint8_t *data, uint32_t len);

/** 查询解码是否已完成 */
static inline int rle_is_done(const rle_ctx_t *ctx)
{
    return ctx->decoded_len >= ctx->expected_len;
}

/** RLE 编码 (一次性, 非流式) */
uint32_t rle_encode(const uint8_t *raw, uint32_t raw_len,
                    uint32_t total_pixels,
                    uint8_t *out, uint32_t out_cap);

#ifdef __cplusplus
}
#endif

#endif /* IMAGE_RLE_H */
