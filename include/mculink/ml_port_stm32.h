#ifndef MCULINK_ML_PORT_STM32_H
#define MCULINK_ML_PORT_STM32_H

/* STM32（SPI v1/v2、F0/F1/F3/F4/L4/G4 など）用のレジスタレベル SPI(X1) ポート。
 *
 * 実体は ml_port_spi_reg.h の共通実装。ベンダヘッダに依存しない。
 * ボード側で先にやること:
 *   - RCC で SPI と GPIO のクロックを有効にする
 *   - SCK / MOSI（RX スレーブなら SCK / MISO 側の RX ピン）を AF に設定する
 *   - spi_base に (void *)(uintptr_t)SPI1_BASE などを渡す
 *   - pclk_hz に APB のクロックを渡す
 * TX はソフトウェア NSS を High、RX スレーブは Low 固定で設定する。 */

#include "mculink/ml_port_spi_reg.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef ml_spi_reg_cfg_t ml_stm32_tx_cfg_t;
typedef ml_spi_reg_tx_t ml_stm32_tx_t;
typedef ml_spi_reg_cfg_t ml_stm32_rx_cfg_t;
typedef ml_spi_reg_rx_t ml_stm32_rx_t;

static inline ml_status_t ml_stm32_tx_init(ml_stm32_tx_t *ctx,
                                           const ml_stm32_tx_cfg_t *cfg) {
    return ml_spi_reg_tx_init(ctx, cfg);
}

static inline void ml_stm32_tx_deinit(ml_stm32_tx_t *ctx) {
    ml_spi_reg_tx_deinit(ctx);
}

static inline ml_tx_driver_t ml_stm32_tx_driver(ml_stm32_tx_t *ctx) {
    return ml_spi_reg_tx_driver(ctx);
}

static inline ml_status_t ml_stm32_rx_init(ml_stm32_rx_t *ctx,
                                           const ml_stm32_rx_cfg_t *cfg) {
    return ml_spi_reg_rx_init(ctx, cfg);
}

static inline void ml_stm32_rx_deinit(ml_stm32_rx_t *ctx) {
    ml_spi_reg_rx_deinit(ctx);
}

static inline ml_rx_driver_t ml_stm32_rx_driver(ml_stm32_rx_t *ctx) {
    return ml_spi_reg_rx_driver(ctx);
}

#ifdef __cplusplus
}
#endif

#endif /* MCULINK_ML_PORT_STM32_H */
