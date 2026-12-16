#ifndef MCULINK_ML_PORT_SPI_REG_H
#define MCULINK_ML_PORT_SPI_REG_H

/* レジスタレベル SPI（X1）ポート。
 *
 * CH32V20x/30x、STM32F0/F1/F3/F4/L4/G4 など、STM32 系の SPI v1/v2 レジスタ配置
 * （0x00 CR1、0x04 CR2、0x08 SR、0x0C DR、CPHA/CPOL/MSTR/BR/SPE/DFF/SSM/SSI、
 * SR の RXNE/TXE/BSY が同じ並び）を持つ MCU で共通に使える実装。
 * ベンダ SDK のヘッダに依存せず、SPI ペリフェラルのベースアドレスを void* で受け取る。
 *
 * - TX ドライバはマスター送信専用。`buf` は送信ステージ用のリング。
 * - RX ドライバはスレーブ受信専用。`buf` は受信バイトのリング。
 * - ピンの AF 設定とペリフェラルのクロック有効化はボード側で先に行うこと。
 *   例: CH32V なら RCC->APB2PCENR、GPIO の CFGLR/CFGHR、
 *       STM32/AT32 なら RCC/CRM と GPIO の AF 設定。
 * - RX スレーブは SSM=1, SSI=0（ソフトウェア NSS を Low 固定）で設定するので、
 *   外部 CS が無くても連続クロックで受信できる（ハードウェアによっては
 *   マスターエラーを避けるため NSS ピンの設定に注意）。
 * - frame_bit_num は 8bit または 16bit。16bit は MSB 先の 16bit フレームとして
 *   バイト列を 2 バイトずつまとめる。TX の端数 1 バイトは flush() で下位 0 詰め。 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "mculink/ml_port.h"
#include "mculink/ml_ring.h"
#include "mculink/ml_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    void *spi_base;      /* 例: (void *)(uintptr_t)SPI1_BASE */
    uint32_t pclk_hz;    /* SPI ペリフェラルの入力クロック */
    ml_phy_config_t phy; /* ML_IF_SPI_X1、word_bits = 8/16、spi_mode 0..3 */
    uint8_t *buf;        /* TX は送信ステージ、RX は受信リング */
    size_t buf_size;     /* リングの有効容量は buf_size - 1 */
} ml_spi_reg_cfg_t;

typedef struct {
    bool initialized;
    volatile uint32_t *regs;
    ml_phy_config_t phy;
    ml_ring_t ring;
    bool flush_pending;
    bool has_pending_byte;
    uint8_t pending_byte;
    uint8_t prescaler;
} ml_spi_reg_tx_t;

typedef struct {
    bool initialized;
    volatile uint32_t *regs;
    ml_phy_config_t phy;
    ml_ring_t bytes;
} ml_spi_reg_rx_t;

ml_status_t ml_spi_reg_tx_init(ml_spi_reg_tx_t *ctx,
                               const ml_spi_reg_cfg_t *cfg);
void ml_spi_reg_tx_deinit(ml_spi_reg_tx_t *ctx);
ml_tx_driver_t ml_spi_reg_tx_driver(ml_spi_reg_tx_t *ctx);

ml_status_t ml_spi_reg_rx_init(ml_spi_reg_rx_t *ctx,
                               const ml_spi_reg_cfg_t *cfg);
void ml_spi_reg_rx_deinit(ml_spi_reg_rx_t *ctx);
ml_rx_driver_t ml_spi_reg_rx_driver(ml_spi_reg_rx_t *ctx);

#ifdef __cplusplus
}
#endif

#endif /* MCULINK_ML_PORT_SPI_REG_H */
