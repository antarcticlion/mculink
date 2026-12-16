#ifndef MCULINK_ML_PORT_H
#define MCULINK_ML_PORT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "mculink/ml_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 送信ドライバ（SPI マスター送信専用、または DVP 送信側）。
 *
 * write() は data から受け取れる分だけ取り込んで、受け取ったバイト数を返す。
 * 非ブロッキングでもブロッキングでもよいが、0 を返したら次回また呼ばれる。
 * flush() はコアの送信リングが空になったとき（＝フレームの切れ目）に呼ぶ。
 * X16 のように 1 クロックが 8bit を超えるポートは、端数ビットの後始末を
 * ここで行う（0 を詰めてよい。受信側はフレーム間の余分な 0 を読み飛ばす）。 */
typedef struct ml_tx_driver_ops {
    size_t (*write)(void *ctx, const uint8_t *data, size_t len);
    void (*flush)(void *ctx);
    void (*poll)(void *ctx);
    bool (*busy)(void *ctx);
    uint32_t (*capabilities)(void *ctx);
} ml_tx_driver_ops_t;

typedef struct {
    const ml_tx_driver_ops_t *ops;
    void *ctx;
} ml_tx_driver_t;

/* 受信ドライバ（SPI スレーブ受信専用、または DVP 受信側）。
 *
 * read() は受信済みのバイトを最大 max 個取り出す。
 * free_space() / capacity() はフロー制御の判断に使う。
 * ポートが割り込みや DMA でリングへ溜め、コアは poll() の中で read() する。 */
typedef struct ml_rx_driver_ops {
    size_t (*read)(void *ctx, uint8_t *dst, size_t max);
    size_t (*free_space)(void *ctx);
    size_t (*capacity)(void *ctx);
    void (*poll)(void *ctx);
    uint32_t (*capabilities)(void *ctx);
} ml_rx_driver_ops_t;

typedef struct {
    const ml_rx_driver_ops_t *ops;
    void *ctx;
} ml_rx_driver_t;

/* フロー制御用の 2 本。
 * set_rx_ready() は自分の受信準備ができたかを相手の送信側へ出す線。
 * get_tx_ready() は相手の受信準備（自分の送信を始めてよいか）を読む線。
 * どちらも省略可。線をつながない場合は ml_link_config の flow_ops を NULL にする。 */
typedef struct {
    void (*set_rx_ready)(void *ctx, bool ready);
    bool (*get_tx_ready)(void *ctx);
} ml_flow_ops_t;

#ifdef __cplusplus
}
#endif

#endif /* MCULINK_ML_PORT_H */
