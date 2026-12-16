#ifndef MCULINK_ML_PORT_LUCKFOX_H
#define MCULINK_ML_PORT_LUCKFOX_H

/* Luckfox Pico（RV1106 / RV1103）と Luckfox Lyra（RK3506）向けの Linux ポート。
 *
 * Linux の spidev を使う。Luckfox の Rockchip SPI はマスター／スレーブ両対応で、
 * ベンダ SDK ではスレーブ側も spidev として見える（spi-slave の device tree 設定が
 * 必要）。X1・8bit のみ。
 *
 * - TX: マスター用 spidev へ SPI_IOC_MESSAGE で送る。write() は転送完了まで待つ。
 * - RX: スレーブ用 spidev をバックグラウンドの pthread が回し、受信バイトを
 *   ユーザーのリングへ入れる。ユーザーリングの空きは slave スレッドと
 *   メインスレッドで共有する（ml_ring_t は SPSC なので安全）。
 * - スレーブは CS の切れ目でトランザクションが区切られる。デバイスツリーで
 *   spi-slave / spidev を有効にし、マスター側は送信ごとに CS を切り替えること。
 *
 * コンテキストと spidev のバッファはヒープに確保する（Linux 前提）。
 * フロー制御線は含まない（必要なら ml_flow_ops_t を別途用意する）。 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "mculink/ml_port.h"
#include "mculink/ml_ring.h"
#include "mculink/ml_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef ML_LUCKFOX_RX_CHUNK_BYTES
#define ML_LUCKFOX_RX_CHUNK_BYTES 2048u
#endif

typedef struct {
    const char *spidev_path; /* 例: "/dev/spidev0.0"（マスター） */
    ml_phy_config_t phy; /* ML_IF_SPI_X1、word_bits=8、spi_mode 0..3、clock_hz */
} ml_luckfox_tx_cfg_t;

typedef struct {
    bool initialized;
    int fd;
    ml_phy_config_t phy;
} ml_luckfox_tx_t;

ml_status_t ml_luckfox_tx_init(ml_luckfox_tx_t *ctx,
                               const ml_luckfox_tx_cfg_t *cfg);
void ml_luckfox_tx_deinit(ml_luckfox_tx_t *ctx);
ml_tx_driver_t ml_luckfox_tx_driver(ml_luckfox_tx_t *ctx);

typedef struct {
    const char *spidev_path; /* 例: "/dev/spidev1.0"（スレーブ） */
    ml_phy_config_t phy;
    uint8_t *buf; /* 受信バイトのリング */
    size_t buf_size;
    size_t chunk_bytes; /* 0 なら ML_LUCKFOX_RX_CHUNK_BYTES */
} ml_luckfox_rx_cfg_t;

typedef struct {
    bool initialized;
    int fd;
    ml_phy_config_t phy;
    ml_ring_t bytes;
    void *impl;
} ml_luckfox_rx_t;

ml_status_t ml_luckfox_rx_init(ml_luckfox_rx_t *ctx,
                               const ml_luckfox_rx_cfg_t *cfg);
void ml_luckfox_rx_deinit(ml_luckfox_rx_t *ctx);
ml_rx_driver_t ml_luckfox_rx_driver(ml_luckfox_rx_t *ctx);

#ifdef __cplusplus
}
#endif

#endif /* MCULINK_ML_PORT_LUCKFOX_H */
