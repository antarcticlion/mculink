#ifndef MCULINK_ML_PORT_AG32_H
#define MCULINK_ML_PORT_AG32_H

/* AG32（AG32VF303CCT など）のファブリックに実装した PHY を叩く C ポート。
 *
 * RTL は rtl/ag32/ にある ml_ag32_tx_phy / ml_ag32_rx_phy。
 * MCU からファブリックのレジスタを読む/書く手段はボードや AGM の AHB/APB
 * ブリッジによって違うので、32bit の read32/write32 コールバックを渡す。
 * base_addr はその PHY のレジスタブロックの先頭（32bit ワード番号）。
 *
 * フロー制御線（rx_ready_o / tx_ready_i）はファブリック側で処理するので、
 * ml_link_config_t の flow_ops は使わなくてよい（ピン同士を直結する）。
 * TX PHY の flow_enable を true にすると tx_ready_i が Low の間、次の
 * シンボルを始めない。RX PHY は FIFO レベルが RXTHRESH 以下のとき
 * rx_ready_o を High にする。 */

#include <stdbool.h>
#include <stdint.h>

#include "mculink/ml_port.h"
#include "mculink/ml_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ML_AG32_REG_CTRL 0u
#define ML_AG32_REG_CLKDIV 1u
#define ML_AG32_REG_RXTHRESH 1u
#define ML_AG32_REG_TXDATA 2u
#define ML_AG32_REG_RXDATA 2u
#define ML_AG32_REG_STATUS 3u
#define ML_AG32_REG_LEVEL 4u
#define ML_AG32_REG_TXLEVEL 4u
#define ML_AG32_REG_RXLEVEL 4u
#define ML_AG32_REG_CMD 5u

#define ML_AG32_STATUS_FIFO_EMPTY (1u << 0)
#define ML_AG32_STATUS_FIFO_FULL (1u << 1)
#define ML_AG32_STATUS_TX_BUSY (1u << 2)
#define ML_AG32_STATUS_TX_FLUSH_PENDING (1u << 3)
#define ML_AG32_STATUS_RX_OVERFLOW (1u << 2)
#define ML_AG32_STATUS_RX_OUT_VALID (1u << 3)

#define ML_AG32_CMD_CLEAR (1u << 0)
#define ML_AG32_CMD_FLUSH (1u << 1)

typedef struct {
    void *ctx;
    uint32_t (*read32)(void *ctx, uint32_t word_addr);
    void (*write32)(void *ctx, uint32_t word_addr, uint32_t value);
    uint32_t base_addr; /* 32bit ワードアドレスの先頭 */
} ml_ag32_bus_t;

/* ---- TX PHY ---- */

typedef struct {
    ml_ag32_bus_t bus;
    ml_phy_config_t phy; /* ML_IF_SPI_X1/X2/X4/X8/X16 のどれか */
    uint32_t fabric_clk_hz; /* RTL の clk 周波数。half_div 計算に使う */
    uint16_t half_div_override; /* 0 以外ならこの値を使う */
    bool flow_enable; /* tx_ready_i で止めるか */
} ml_ag32_tx_cfg_t;

typedef struct {
    bool initialized;
    ml_ag32_bus_t bus;
    ml_phy_config_t phy;
    uint16_t half_div;
} ml_ag32_tx_t;

ml_status_t ml_ag32_tx_init(ml_ag32_tx_t *ctx, const ml_ag32_tx_cfg_t *cfg);
void ml_ag32_tx_deinit(ml_ag32_tx_t *ctx);
ml_tx_driver_t ml_ag32_tx_driver(ml_ag32_tx_t *ctx);

/* ---- RX PHY ---- */

typedef struct {
    ml_ag32_bus_t bus;
    ml_phy_config_t phy;
    uint16_t fifo_depth; /* RTL の FIFO_AW に合わせる（1<<FIFO_AW） */
    uint16_t rx_threshold; /* 0 なら fifo_depth / 2 */
} ml_ag32_rx_cfg_t;

typedef struct {
    bool initialized;
    ml_ag32_bus_t bus;
    ml_phy_config_t phy;
    uint32_t fifo_depth;
} ml_ag32_rx_t;

ml_status_t ml_ag32_rx_init(ml_ag32_rx_t *ctx, const ml_ag32_rx_cfg_t *cfg);
void ml_ag32_rx_deinit(ml_ag32_rx_t *ctx);
ml_rx_driver_t ml_ag32_rx_driver(ml_ag32_rx_t *ctx);

#ifdef __cplusplus
}
#endif

#endif /* MCULINK_ML_PORT_AG32_H */
