#ifndef MCULINK_ML_PORT_AT32_H
#define MCULINK_ML_PORT_AT32_H

/* AT32（AT32F4 系など、SPI レジスタが STM32 v1/v2 と同じ並びのもの）用の
 * レジスタレベル SPI(X1) ポート。
 *
 * 実体は ml_port_spi_reg.h の共通実装。Artery のヘッダに依存しない。
 * ボード側で先にやること:
 *   - CRM で SPI と GPIO のクロックを有効にする
 *   - SCK / MOSI（RX スレーブなら SCK / MISO 側の RX ピン）を AF に設定する
 *   - spi_base に (void *)(uintptr_t)SPI1_BASE などを渡す
 *   - pclk_hz に APB のクロックを渡す
 * TX はソフトウェア CS を High、RX スレーブは Low 固定で設定する。
 * AT32 の QSPI ペリフェラルはこの共通 SPI ポートの対象外（X1 のみ）。 */

#include "mculink/ml_port_spi_reg.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef ml_spi_reg_cfg_t ml_at32_tx_cfg_t;
typedef ml_spi_reg_tx_t ml_at32_tx_t;
typedef ml_spi_reg_cfg_t ml_at32_rx_cfg_t;
typedef ml_spi_reg_rx_t ml_at32_rx_t;

static inline ml_status_t ml_at32_tx_init(ml_at32_tx_t *ctx,
                                          const ml_at32_tx_cfg_t *cfg) {
    return ml_spi_reg_tx_init(ctx, cfg);
}

static inline void ml_at32_tx_deinit(ml_at32_tx_t *ctx) {
    ml_spi_reg_tx_deinit(ctx);
}

static inline ml_tx_driver_t ml_at32_tx_driver(ml_at32_tx_t *ctx) {
    return ml_spi_reg_tx_driver(ctx);
}

static inline ml_status_t ml_at32_rx_init(ml_at32_rx_t *ctx,
                                          const ml_at32_rx_cfg_t *cfg) {
    return ml_spi_reg_rx_init(ctx, cfg);
}

static inline void ml_at32_rx_deinit(ml_at32_rx_t *ctx) {
    ml_spi_reg_rx_deinit(ctx);
}

static inline ml_rx_driver_t ml_at32_rx_driver(ml_at32_rx_t *ctx) {
    return ml_spi_reg_rx_driver(ctx);
}

#ifdef __cplusplus
}
#endif

#endif /* MCULINK_ML_PORT_AT32_H */
