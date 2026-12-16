#ifndef MCULINK_ML_LINK_H
#define MCULINK_ML_LINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "mculink/ml_frame.h"
#include "mculink/ml_port.h"
#include "mculink/ml_ring.h"
#include "mculink/ml_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    const ml_tx_driver_t *tx; /* SPI TX マスター / DVP TX */
    const ml_rx_driver_t *rx; /* SPI RX スレーブ / DVP RX */

    const ml_flow_ops_t *flow_ops; /* NULL ならフロー制御なし */
    void *flow_ctx;

    uint8_t *tx_buf; /* 送信リング。中身はフレームのワイヤ列 */
    size_t tx_buf_size;
    uint8_t *rx_frame_buf; /* 受信フレームの組み立て用（エスケープ前の本体） */
    size_t rx_frame_buf_size;

    /* 0 ならバッファから入る最大値。それでも ML_MAX_PAYLOAD が上限。 */
    uint16_t max_payload;

    uint32_t hello_interval_ms; /* 0 なら 20ms */
    uint32_t keepalive_ms;      /* 0 なら PING を出さない */
    uint32_t peer_timeout_ms;   /* 0 ならタイムアウトなし */

    /* フロー制御のしきい値（受信ドライバの空きバイト数）。
     * 両方 0 なら容量の 1/8 で止め、1/4 で再開する。 */
    size_t flow_pause_below;
    size_t flow_resume_above;

    ml_data_cb_t on_data;
    ml_state_cb_t on_state;
    void *user;
} ml_link_config_t;

struct ml_link {
    ml_link_config_t cfg;

    ml_ring_t tx_ring;
    ml_parser_t parser;

    ml_link_state_t state;
    uint16_t local_mtu;
    uint16_t peer_mtu;
    uint16_t active_mtu;
    uint16_t peer_features;

    uint32_t now_ms;
    uint32_t hello_next_ms;
    uint32_t keepalive_next_ms;
    uint32_t last_rx_ms;
    uint32_t ctrl_pending;

    uint8_t tx_seq;
    uint8_t rx_last_seq;
    uint8_t rx_last_ack;
    bool rx_seq_seen;

    bool started;
    bool peer_seen;
    bool local_rx_ready;
    bool flow_thresholds_valid;
    bool flow_output_valid;
    bool flow_output_ready;
    size_t flow_low;
    size_t flow_high;

    bool tx_flush_pending;
    ml_link_stats_t stats;
};

typedef struct ml_link ml_link_t;

/* tx_buf と rx_frame_buf は呼び出し側が用意する。
 * tx_buf_size は制御用の予約 + 1 フレームが入る大きさが必要。
 * rx_frame_buf_size はヘッダ + ペイロード + CRC が入る大きさが必要。 */
ml_status_t ml_link_init(ml_link_t *link, const ml_link_config_t *cfg);

void ml_link_start(ml_link_t *link, uint32_t now_ms);
void ml_link_stop(ml_link_t *link);

/* メインループやタイマーから定期的に呼ぶ。now_ms は単調増加（巻き戻りなし）。 */
void ml_link_poll(ml_link_t *link, uint32_t now_ms);

/* アプリのペイロードを DATA フレームとして送信リングへ積む。
 * 非ブロッキング。相手とネゴシエートした MTU とリングの空きに収まらなければ失敗。 */
ml_status_t ml_link_send(ml_link_t *link, const void *payload, size_t len);

/* いま積める最大ペイロード長（MTU と空きの小さいほう）。 */
size_t ml_link_tx_space(const ml_link_t *link);

ml_link_state_t ml_link_state(const ml_link_t *link);
const ml_link_stats_t *ml_link_stats(const ml_link_t *link);
uint16_t ml_link_local_mtu(const ml_link_t *link);
uint16_t ml_link_active_mtu(const ml_link_t *link);

#ifdef __cplusplus
}
#endif

#endif /* MCULINK_ML_LINK_H */
