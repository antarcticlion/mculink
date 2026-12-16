#ifndef MCULINK_ML_PORT_ESP32_H
#define MCULINK_ML_PORT_ESP32_H

/* ESP32 / ESP32-S3 などの ESP-IDF 向け SPI(X1) ポート。
 *
 * ESP-IDF の spi_master（TX 専用マスター）と spi_slave（RX 専用スレーブ）を使う。
 * ESP-IDF コンポーネントからこのファイルと ml_port_esp32.c をビルドし、
 * REQUIRES に esp_driver_spi / esp_driver_gpio（古い IDF は driver）を入れる。
 * 実機・コンパイルは未確認。
 *
 * 注意:
 * - X1（1 レーン、8bit バイトストリーム）のみ。Dual/Quad/Octal や DVP は扱わない。
 * - spi_slave は CS の立ち下がり/立ち上がりでトランザクションを区切るため、
 *   cs_io_num が必須。CS を付けない連続ストリームはソフトウェアポートを使うこと。
 *   受信バッファは ML_ESP32_RX_BUF_BYTES（既定 256 バイト）で区切る。
 * - トランザクションは非同期にキューし、poll() で完了を回収する。
 * - コンテキストは内部 RAM に置くこと（DMA 用のバッファを内蔵）。 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "driver/spi_common.h"
#include "driver/spi_master.h"
#include "driver/spi_slave.h"

#include "mculink/ml_port.h"
#include "mculink/ml_ring.h"
#include "mculink/ml_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef ML_ESP32_TX_BUF_BYTES
#define ML_ESP32_TX_BUF_BYTES 256u
#endif
#ifndef ML_ESP32_RX_BUF_BYTES
#define ML_ESP32_RX_BUF_BYTES 256u
#endif

typedef struct {
    spi_host_device_t host;
    int sck_io_num;
    int mosi_io_num;
    int miso_io_num; /* TX 専用なら -1 でよい */
    int cs_io_num;   /* 任意。指定しないなら -1 */
    int dma_chan;    /* SPI_DMA_CH_AUTO など（ESP-IDF 4.x は int、5.x は enum） */
    ml_phy_config_t phy; /* ML_IF_SPI_X1、spi_mode 0..3、clock_hz */
    uint8_t *buf;        /* 送信ステージのリング */
    size_t buf_size;
} ml_esp32_tx_cfg_t;

typedef struct {
    bool initialized;
    spi_host_device_t host;
    ml_phy_config_t phy;
    ml_ring_t ring;
    spi_device_handle_t dev;
    uint8_t tx_buf[ML_ESP32_TX_BUF_BYTES] __attribute__((aligned(4)));
    spi_transaction_t trans;
    bool in_flight;
    uint32_t dropped_bytes;
} ml_esp32_tx_t;

ml_status_t ml_esp32_tx_init(ml_esp32_tx_t *ctx, const ml_esp32_tx_cfg_t *cfg);
void ml_esp32_tx_deinit(ml_esp32_tx_t *ctx);
ml_tx_driver_t ml_esp32_tx_driver(ml_esp32_tx_t *ctx);

typedef struct {
    spi_host_device_t host;
    int sck_io_num;
    int mosi_io_num;
    int miso_io_num;
    int cs_io_num; /* 必須 */
    int dma_chan;
    ml_phy_config_t phy;
    uint8_t *buf; /* 受信バイトのリング */
    size_t buf_size;
} ml_esp32_rx_cfg_t;

typedef struct {
    bool initialized;
    spi_host_device_t host;
    ml_phy_config_t phy;
    ml_ring_t bytes;
    uint8_t rx_buf[ML_ESP32_RX_BUF_BYTES] __attribute__((aligned(4)));
    spi_slave_transaction_t trans;
    bool in_flight;
    uint32_t dropped_bytes;
} ml_esp32_rx_t;

ml_status_t ml_esp32_rx_init(ml_esp32_rx_t *ctx, const ml_esp32_rx_cfg_t *cfg);
void ml_esp32_rx_deinit(ml_esp32_rx_t *ctx);
ml_rx_driver_t ml_esp32_rx_driver(ml_esp32_rx_t *ctx);

#ifdef __cplusplus
}
#endif

#endif /* MCULINK_ML_PORT_ESP32_H */
