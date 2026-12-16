#ifndef MCULINK_ML_PORT_CVITEK_H
#define MCULINK_ML_PORT_CVITEK_H

/* CVITEK CV1800B / SG2002 / SG2000（Milk-V Duo / Duo 256M / Duo S）の
 * スモールコア C906 @700MHz 向けポート。
 *
 * - TX: 内蔵 SPI マスター（DesignWare APB SSI 互換、SPI0〜SPI3）。送信専用。
 *   CVITEK の SPI はマスター専用なので、RX には使えない。
 * - RX: RX 用の専用ハードは無いので、GPIO ポート 1 本を 8bit パラレル
 *   （Octal 風）でポーリングするソフトスレーブ。SCK と 8 データ線を同じ
 *   GPIO ポートに置くと、1 回の EXT_PORTA 読みで 1 シンボルを取れる。
 *
 * ピンの pinmux と GPIO 機能への切替はボード初期化で先に行うこと。
 * RX の Octal は 3.3V の J3 ヘッダ側だけで組める（Duo S では J3 の GPIOB に
 * 9 本以上出ている）。GPIO 入力方向は init で DDR をクリアする。
 *
 * レジスタは SVD/ベンダヘッダに依存せず、ベースアドレス（例:
 * SPI2 = 0x041A0000, SPI3 = 0x041B0000, GPIOB = 0x03021000）を渡す。
 * SPI 基準クロックは 187.5MHz または 100MHz（ref_clk_hz で渡す）。 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "mculink/ml_port.h"
#include "mculink/ml_ring.h"
#include "mculink/ml_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ML_CVITEK_SPI0_BASE 0x04180000u
#define ML_CVITEK_SPI1_BASE 0x04190000u
#define ML_CVITEK_SPI2_BASE 0x041A0000u
#define ML_CVITEK_SPI3_BASE 0x041B0000u

#define ML_CVITEK_GPIOA_BASE 0x03020000u
#define ML_CVITEK_GPIOB_BASE 0x03021000u
#define ML_CVITEK_GPIOC_BASE 0x03022000u
#define ML_CVITEK_GPIOD_BASE 0x03023000u

#define ML_CVITEK_GPIO_EXT_PORTA_OFF 0x50u
#define ML_CVITEK_GPIO_SWPORTA_DDR_OFF 0x04u

/* ---- ハードウェア SPI マスター TX（X1、8/16bit フレーム） ---- */

typedef struct {
    void *spi_base; /* ML_CVITEK_SPI0_BASE など */
    uint32_t ref_clk_hz; /* 187500000 または 100000000 */
    ml_phy_config_t phy; /* ML_IF_SPI_X1、word_bits 8/16、spi_mode 0..3 */
    uint8_t *buf; /* 送信ステージ用リング */
    size_t buf_size;
} ml_cvitek_spi_tx_cfg_t;

typedef struct {
    bool initialized;
    volatile uint32_t *regs;
    ml_phy_config_t phy;
    ml_ring_t ring;
    bool flush_pending;
    bool has_pending_byte;
    uint8_t pending_byte;
    uint32_t divider;
} ml_cvitek_spi_tx_t;

ml_status_t ml_cvitek_spi_tx_init(ml_cvitek_spi_tx_t *ctx,
                                 const ml_cvitek_spi_tx_cfg_t *cfg);
void ml_cvitek_spi_tx_deinit(ml_cvitek_spi_tx_t *ctx);
ml_tx_driver_t ml_cvitek_spi_tx_driver(ml_cvitek_spi_tx_t *ctx);

/* ---- 8bit パラレル（Octal 風）ソフト RX ---- */

typedef struct {
    void *gpio_port_base; /* ML_CVITEK_GPIOA_BASE など */
    /* lane k (bit k of byte) が GPIO ポートのどのビットに当たるか。 */
    uint32_t data_masks[8];
    uint32_t sck_mask;
    bool sample_rising; /* true なら SCK の立上りでサンプル */
    uint8_t *buf; /* 受信バイトのリング */
    size_t buf_size;
} ml_cvitek_octal_rx_cfg_t;

typedef struct {
    bool initialized;
    volatile uint8_t *port;
    uint32_t data_masks[8];
    uint32_t sck_mask;
    bool sample_rising;
    bool prev_sck;
    ml_ring_t bytes;
    uint32_t dropped_bytes;
    uint32_t samples;
} ml_cvitek_octal_rx_t;

ml_status_t ml_cvitek_octal_rx_init(ml_cvitek_octal_rx_t *ctx,
                                    const ml_cvitek_octal_rx_cfg_t *cfg);
void ml_cvitek_octal_rx_deinit(ml_cvitek_octal_rx_t *ctx);
ml_rx_driver_t ml_cvitek_octal_rx_driver(ml_cvitek_octal_rx_t *ctx);

#ifdef __cplusplus
}
#endif

#endif /* MCULINK_ML_PORT_CVITEK_H */
