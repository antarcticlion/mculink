#ifndef MCULINK_ML_PORT_RP2_H
#define MCULINK_ML_PORT_RP2_H

/* RP2040 / RP2350 用ポート。
 *
 * 送信は「送信専用マスター」、受信は「受信専用スレーブ」で、それぞれに
 * ネイティブ（ハードウェア SPI）と PIO の実装がある。
 * ネイティブは X1（word_bits = 8 または 16）＋任意の CS。
 * PIO は X1/X2/X4/X8/X16 と DVP8（8bit パラレル + PCLK）。
 *
 * どちらも DMA で内部バッファと FIFO を往復する。送信の write() は
 * 受け取ったバイトをドライバのステージ領域へ写してから戻るので、
 * 呼び出し側のバッファを長く保持しなくてよい。受信は内部リングに
 * 溜めて read() で取り出す。
 *
 * PIO ポートを使うときは、ピンを 0..NUM_BANK0_GPIOS-1（RP2040/RP2350A は 0..29、
 * RP2350B は 0..47）から選ぶ。RP2350B の PIO は 1 インスタンスにつき 0..31 か
 * 16..47 のどちらかの窓だけを使えるので、初期化時に必要な GPIO base を設定する
 * （同じ PIO で両方の窓のピンを使うことはできない。別の PIO を使うこと）。
 * `reverse_lanes = true` にすると、データ線の並びを逆にする（lane 0 が最も高いピン。
 * GP14..の並びが GP33..の並びへ反対向きに配線されているときなど）。
 * コンテキストは static / グローバルに置くこと
 * （DMA のリング用に境界へ合わせた配列を持っている）。 */

#include "hardware/pio.h"
#include "hardware/spi.h"

#include "mculink/ml_port.h"
#include "mculink/ml_ring.h"
#include "mculink/ml_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ML_RP2_PIN_NONE ((int8_t)-1)
#define ML_RP2_SM_AUTO (-1)

#ifndef ML_RP2_PIO_TX_STAGE_WORDS
#define ML_RP2_PIO_TX_STAGE_WORDS 64u /* 256 バイト分 */
#endif
#ifndef ML_RP2_NATIVE_TX_STAGE_BYTES
#define ML_RP2_NATIVE_TX_STAGE_BYTES 256u
#endif
#ifndef ML_RP2_PIO_RX_RING_WORDS
#define ML_RP2_PIO_RX_RING_WORDS 128u /* 2 のべき乗、512 バイト境界 */
#endif
#ifndef ML_RP2_NATIVE_RX_BUF_BYTES
#define ML_RP2_NATIVE_RX_BUF_BYTES 256u /* 2 のべき乗、境界合わせ */
#endif

/* ---- PIO 送信（SPI マスター送信専用 / DVP8 送信） ---- */

typedef struct {
    PIO pio;
    int sm;             /* ML_RP2_SM_AUTO なら空きを取る */
    uint8_t data_base;  /* 連続したデータ線の先頭ピン */
    uint8_t sck_pin;    /* SCK / PCLK */
    int8_t cs_pin;      /* 任意。指定すると初期化時に Low に固定する */
    int8_t href_pin;    /* DVP のとき任意。指定すると High に固定する */
    int8_t vsync_pin;   /* DVP のとき任意。初期化時に Low */
    bool reverse_lanes; /* true ならデータ線の並びを逆にする */
    ml_phy_config_t phy;
} ml_rp2_pio_tx_cfg_t;

typedef struct {
    bool initialized;
    ml_phy_config_t phy;
    PIO pio;
    uint sm;
    int offset;
    uint8_t data_base;
    uint8_t sck_pin;
    uint8_t pio_base;
    bool reverse_lanes;
    uint8_t lanes;
    int8_t cs_pin;
    int8_t href_pin;
    int8_t vsync_pin;

    uint16_t prog[3];
    pio_program_t program;

    int dma_ch;
    uint32_t stage[ML_RP2_PIO_TX_STAGE_WORDS];
    size_t stage_words;
    bool dma_busy;
    bool flush_pending;

    bool has_pending_byte;
    uint8_t pending_byte;
    uint32_t pack_word;
    uint8_t pack_bits;
} ml_rp2_pio_tx_t;

ml_status_t ml_rp2_pio_tx_init(ml_rp2_pio_tx_t *ctx,
                               const ml_rp2_pio_tx_cfg_t *cfg);
void ml_rp2_pio_tx_deinit(ml_rp2_pio_tx_t *ctx);
ml_tx_driver_t ml_rp2_pio_tx_driver(ml_rp2_pio_tx_t *ctx);

/* ---- PIO 受信（SPI スレーブ受信専用 / DVP8 受信） ---- */

typedef struct {
    PIO pio;
    int sm; /* ML_RP2_SM_AUTO なら空きを取る */
    uint8_t data_base;
    uint8_t sck_pin;
    ml_phy_config_t phy;
    uint8_t *buf; /* 受信バイトのリング。有効容量は buf_size - 1 */
    size_t buf_size;
    float clkdiv; /* サンプリング用 PIO クロック分周。0 なら 1.0 */
    bool reverse_lanes; /* true ならデータ線の並びを逆にする */
} ml_rp2_pio_rx_cfg_t;

typedef struct {
    bool initialized;
    ml_phy_config_t phy;
    PIO pio;
    uint sm;
    int offset;
    uint8_t data_base;
    uint8_t sck_pin;
    uint8_t pio_base;
    bool reverse_lanes;
    uint8_t lanes;

    uint16_t prog[4];
    pio_program_t program;

    int dma_ch;
    ml_ring_t bytes;
    uint32_t rx_words[ML_RP2_PIO_RX_RING_WORDS]
        __attribute__((aligned(ML_RP2_PIO_RX_RING_WORDS * 4u)));
    uint32_t rd_word;
    uint32_t dropped_bytes;
} ml_rp2_pio_rx_t;

ml_status_t ml_rp2_pio_rx_init(ml_rp2_pio_rx_t *ctx,
                               const ml_rp2_pio_rx_cfg_t *cfg);
void ml_rp2_pio_rx_deinit(ml_rp2_pio_rx_t *ctx);
ml_rx_driver_t ml_rp2_pio_rx_driver(ml_rp2_pio_rx_t *ctx);

/* ---- ネイティブ SPI 送信（ハードウェア SPI マスター送信専用） ---- */

typedef struct {
    spi_inst_t *spi;
    uint8_t sck_pin;
    uint8_t mosi_pin;
    int8_t cs_pin; /* 任意。指定すると Low に固定する */
    ml_phy_config_t phy; /* ML_IF_SPI_X1、word_bits = 8 または 16 */
} ml_rp2_native_tx_cfg_t;

typedef struct {
    bool initialized;
    ml_phy_config_t phy;
    spi_inst_t *spi;
    uint8_t sck_pin;
    uint8_t mosi_pin;
    int8_t cs_pin;

    int dma_ch;
    uint8_t stage[ML_RP2_NATIVE_TX_STAGE_BYTES] __attribute__((aligned(2u)));
    size_t stage_count; /* 8bit ならバイト数、16bit なら半語数 */
    bool dma_busy;
    bool flush_pending;
    bool has_pending_byte;
    uint8_t pending_byte;
} ml_rp2_native_tx_t;

ml_status_t ml_rp2_native_tx_init(ml_rp2_native_tx_t *ctx,
                                  const ml_rp2_native_tx_cfg_t *cfg);
void ml_rp2_native_tx_deinit(ml_rp2_native_tx_t *ctx);
ml_tx_driver_t ml_rp2_native_tx_driver(ml_rp2_native_tx_t *ctx);

/* ---- ネイティブ SPI 受信（ハードウェア SPI スレーブ受信専用） ---- */

typedef struct {
    spi_inst_t *spi;
    uint8_t sck_pin;
    uint8_t rx_pin; /* その SPI インスタンスの RX に入るピン */
    int8_t cs_pin;  /* 必須。SPI の CSn に入るピン（外で Low 固定でも可） */
    ml_phy_config_t phy; /* ML_IF_SPI_X1、word_bits = 8 または 16 */
    uint8_t *buf;
    size_t buf_size;
} ml_rp2_native_rx_cfg_t;

typedef struct {
    bool initialized;
    ml_phy_config_t phy;
    spi_inst_t *spi;
    uint8_t sck_pin;
    uint8_t rx_pin;
    uint8_t cs_pin;

    int dma_ch;
    ml_ring_t bytes;
    uint8_t dma_buf[ML_RP2_NATIVE_RX_BUF_BYTES]
        __attribute__((aligned(ML_RP2_NATIVE_RX_BUF_BYTES)));
    uint32_t rd_item;
    uint32_t dropped_bytes;
} ml_rp2_native_rx_t;

ml_status_t ml_rp2_native_rx_init(ml_rp2_native_rx_t *ctx,
                                  const ml_rp2_native_rx_cfg_t *cfg);
void ml_rp2_native_rx_deinit(ml_rp2_native_rx_t *ctx);
ml_rx_driver_t ml_rp2_native_rx_driver(ml_rp2_native_rx_t *ctx);

#ifdef __cplusplus
}
#endif

#endif /* MCULINK_ML_PORT_RP2_H */
