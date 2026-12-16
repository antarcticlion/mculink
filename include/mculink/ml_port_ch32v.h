#ifndef MCULINK_ML_PORT_CH32V_H
#define MCULINK_ML_PORT_CH32V_H

/* CH32V20x / CH32V30x 用のレジスタレベル SPI(X1) ポート。
 *
 * 実体は ml_port_spi_reg.h の共通実装。WCH のヘッダには依存しないので、
 * ch32fun でも WCH 公式 SDK でも使える。
 * ボード側で先にやること:
 *   - RCC->APB2PCENR などで SPI と GPIO のクロックを有効にする
 *   - SCK / MOSI（RX スレーブなら SCK / MISO 側の RX ピン）を AF に設定する
 *   - spi_base に (void *)(uintptr_t)SPI1_BASE などを渡す
 *   - pclk_hz に APB2（SPI1）または APB1（SPI2）のクロックを渡す
 * TX はソフトウェア NSS を High、RX スレーブは Low 固定で設定する。 */

#include "mculink/ml_port_spi_reg.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef ml_spi_reg_cfg_t ml_ch32v_tx_cfg_t;
typedef ml_spi_reg_tx_t ml_ch32v_tx_t;
typedef ml_spi_reg_cfg_t ml_ch32v_rx_cfg_t;
typedef ml_spi_reg_rx_t ml_ch32v_rx_t;

static inline ml_status_t ml_ch32v_tx_init(ml_ch32v_tx_t *ctx,
                                           const ml_ch32v_tx_cfg_t *cfg) {
    return ml_spi_reg_tx_init(ctx, cfg);
}

static inline void ml_ch32v_tx_deinit(ml_ch32v_tx_t *ctx) {
    ml_spi_reg_tx_deinit(ctx);
}

static inline ml_tx_driver_t ml_ch32v_tx_driver(ml_ch32v_tx_t *ctx) {
    return ml_spi_reg_tx_driver(ctx);
}

static inline ml_status_t ml_ch32v_rx_init(ml_ch32v_rx_t *ctx,
                                           const ml_ch32v_rx_cfg_t *cfg) {
    return ml_spi_reg_rx_init(ctx, cfg);
}

static inline void ml_ch32v_rx_deinit(ml_ch32v_rx_t *ctx) {
    ml_spi_reg_rx_deinit(ctx);
}

static inline ml_rx_driver_t ml_ch32v_rx_driver(ml_ch32v_rx_t *ctx) {
    return ml_spi_reg_rx_driver(ctx);
}

#ifdef __cplusplus
}
#endif

#endif /* MCULINK_ML_PORT_CH32V_H */
