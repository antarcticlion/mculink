#ifndef MCULINK_ML_PORT_SOFT_H
#define MCULINK_ML_PORT_SOFT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "mculink/ml_port.h"
#include "mculink/ml_ring.h"
#include "mculink/ml_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ソフトウェア（GPIO フック）ポート。
 *
 * どの MCU でも、GPIO を読み書きする小さな関数を用意すれば
 * Single / Dual / Quad / Octal / X16 SPI と DVP8 を同じ API で使える。
 * クロックは呼び出し側がビット単位でトグルするので低速だが、
 * ポート実装の見本と、ハードウェア周辺がない MCU での共通手段になる。
 * 各 MCU の高速ポートは同じ ml_tx_driver_t / ml_rx_driver_t を実装して差し替える。 */

typedef struct {
    void *hw;
    /* lanes 本のデータ線へ値を出す。lane k が bit k（MSB 側が lane の上）。 */
    void (*write_lanes)(void *hw, uint32_t value, uint8_t lanes);
    /* クロック（SCK / PCLK）の実レベルを書く。 */
    void (*write_clock)(void *hw, bool level);
    /* DVP のときの任意フック。 */
    void (*write_href)(void *hw, bool active);
    void (*pulse_vsync)(void *hw);
} ml_soft_tx_hooks_t;

typedef struct {
    ml_phy_config_t phy;
    ml_soft_tx_hooks_t hooks;
    bool has_pending_byte;
    uint8_t pending_byte;
    bool burst_active;
} ml_soft_tx_t;

ml_status_t ml_soft_tx_init(ml_soft_tx_t *tx, const ml_phy_config_t *phy,
                            const ml_soft_tx_hooks_t *hooks);
ml_tx_driver_t ml_soft_tx_driver(ml_soft_tx_t *tx);

typedef struct {
    void *hw;
    /* lanes 本のデータ線を読む。lane k が bit k。 */
    uint32_t (*read_lanes)(void *hw, uint8_t lanes);
    /* 任意。false を返したクロックは取り込まない（DVP の HREF など）。 */
    bool (*is_valid)(void *hw);
} ml_soft_rx_hooks_t;

typedef struct {
    ml_phy_config_t phy;
    ml_soft_rx_hooks_t hooks;
    ml_ring_t ring;
    uint32_t acc;
    uint8_t nbits;
    uint8_t lanes;
    uint32_t dropped_bytes;
    bool enabled;
} ml_soft_rx_t;

/* buf は呼び出し側が用意する受信リング（有効容量は buf_size - 1）。 */
ml_status_t ml_soft_rx_init(ml_soft_rx_t *rx, const ml_phy_config_t *phy,
                            const ml_soft_rx_hooks_t *hooks, uint8_t *buf,
                            size_t buf_size);
ml_rx_driver_t ml_soft_rx_driver(ml_soft_rx_t *rx);

/* 受信側のクロック（SCK のサンプルエッジ / DVP の PCLK）。GPIO 割り込みなどから呼ぶ。
 * 割り込みハンドラ内でリングへ 1 バイトずつ入れる。 */
void ml_soft_rx_clock_isr(ml_soft_rx_t *rx);

/* ビットの積み残しを捨てる。DVP の VSYNC や、通信のやり直しで呼ぶ。 */
void ml_soft_rx_reset(ml_soft_rx_t *rx);

/* フロー制御の 2 本を GPIO フックで用意するための小さな束。 */
typedef struct {
    void *hw;
    void (*set_ready)(void *hw, bool ready);
    bool (*get_ready)(void *hw);
} ml_soft_flow_hooks_t;

/* 返した ops を使うときは、ml_link_config_t.flow_ctx に
 * ml_soft_flow_hooks_t へのポインタを渡す。hooks はリンクより長生きさせる。 */
ml_flow_ops_t ml_soft_flow_ops(void);

#ifdef __cplusplus
}
#endif

#endif /* MCULINK_ML_PORT_SOFT_H */
