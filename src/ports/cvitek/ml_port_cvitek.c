#include "mculink/ml_port_cvitek.h"

#include <string.h>

/* CVITEK SPI（DesignWare APB SSI 互換）レジスタ（32bit ワード番号） */
#define CV_SPI_CTRLR0 0u
#define CV_SPI_CTRLR1 1u
#define CV_SPI_SSIENR 2u
#define CV_SPI_MWCR 3u
#define CV_SPI_SER 4u
#define CV_SPI_BAUDR 5u
#define CV_SPI_TXFTLR 6u
#define CV_SPI_RXFTLR 7u
#define CV_SPI_TXFLR 8u
#define CV_SPI_RXFLR 9u
#define CV_SPI_SR 10u
#define CV_SPI_IMR 11u
#define CV_SPI_ISR 12u
#define CV_SPI_RISR 13u
#define CV_SPI_TXOICR 14u
#define CV_SPI_RXOICR 15u
#define CV_SPI_RXUICR 16u
#define CV_SPI_MSTICR 17u
#define CV_SPI_ICR 18u
#define CV_SPI_DMACR 19u
#define CV_SPI_DMATDLR 20u
#define CV_SPI_DMARDLR 21u
#define CV_SPI_IDR 22u
#define CV_SPI_VERSION 23u
#define CV_SPI_DR 24u

#define CV_SPI_SR_BUSY (1u << 0)
#define CV_SPI_SR_TFNF (1u << 1)
#define CV_SPI_SR_TFE (1u << 2)
#define CV_SPI_SR_RFNE (1u << 3)

static bool cv_spi_phy_valid(const ml_phy_config_t *phy) {
    if (!phy) {
        return false;
    }
    if (phy->iface != ML_IF_SPI_X1) {
        return false;
    }
    if (phy->word_bits != 0u && phy->word_bits != 8u &&
        phy->word_bits != 16u) {
        return false;
    }
    if (phy->spi_mode > 3u || phy->clock_hz == 0u) {
        return false;
    }
    return true;
}

static uint8_t cv_spi_word_bits(const ml_phy_config_t *phy) {
    return (phy->word_bits == 16u) ? 16u : 8u;
}

/* SCK = ref_clk / BAUDR。BAUDR は 2..65534 の偶数。 */
static uint32_t cv_spi_divider(uint32_t ref_hz, uint32_t target_hz) {
    uint64_t div = ((uint64_t)ref_hz + (uint64_t)target_hz - 1u) /
                   (uint64_t)target_hz;

    if (div < 2u) {
        div = 2u;
    }
    if (div > 65534u) {
        div = 65534u;
    }
    if (div & 1u) {
        div++;
    }
    if (div > 65534u) {
        div = 65534u;
    }
    return (uint32_t)div;
}

/* ---- TX ---- */

static size_t cv_spi_tx_write(void *vctx, const uint8_t *data, size_t len) {
    ml_cvitek_spi_tx_t *ctx = (ml_cvitek_spi_tx_t *)vctx;
    size_t accepted;

    if (!ctx || !ctx->initialized || !data || len == 0u) {
        return 0;
    }
    accepted = ml_ring_write(&ctx->ring, data, len);
    if (accepted > 0u) {
        ctx->flush_pending = false;
    }
    return accepted;
}

static void cv_spi_tx_flush(void *vctx) {
    ml_cvitek_spi_tx_t *ctx = (ml_cvitek_spi_tx_t *)vctx;
    if (!ctx || !ctx->initialized) {
        return;
    }
    ctx->flush_pending = true;
}

static void cv_spi_tx_poll(void *vctx) {
    ml_cvitek_spi_tx_t *ctx = (ml_cvitek_spi_tx_t *)vctx;
    volatile uint32_t *r;
    uint32_t sr;

    if (!ctx || !ctx->initialized) {
        return;
    }
    r = ctx->regs;

    /* 送信専用でも受信 FIFO にデータが入るので読み捨てる。 */
    for (int i = 0; i < 256; i++) {
        sr = r[CV_SPI_SR];
        if ((sr & CV_SPI_SR_RFNE) == 0u) {
            break;
        }
        (void)r[CV_SPI_DR];
    }

    if (cv_spi_word_bits(&ctx->phy) == 16u) {
        for (;;) {
            uint8_t next;

            if (!ctx->has_pending_byte) {
                if (!ml_ring_get(&ctx->ring, &ctx->pending_byte)) {
                    break;
                }
                ctx->has_pending_byte = true;
            }
            if ((r[CV_SPI_SR] & CV_SPI_SR_TFNF) == 0u) {
                break;
            }
            if (ml_ring_get(&ctx->ring, &next)) {
                r[CV_SPI_DR] = ((uint32_t)ctx->pending_byte << 8) |
                               (uint32_t)next;
                ctx->has_pending_byte = false;
            } else if (ctx->flush_pending) {
                r[CV_SPI_DR] = (uint32_t)ctx->pending_byte << 8;
                ctx->has_pending_byte = false;
                ctx->flush_pending = false;
            } else {
                break;
            }
        }
        if (ctx->flush_pending && !ctx->has_pending_byte &&
            ml_ring_used(&ctx->ring) == 0u) {
            ctx->flush_pending = false;
        }
    } else {
        uint8_t b;
        while ((ml_ring_used(&ctx->ring) > 0u) &&
               (r[CV_SPI_SR] & CV_SPI_SR_TFNF)) {
            if (!ml_ring_get(&ctx->ring, &b)) {
                break;
            }
            r[CV_SPI_DR] = (uint32_t)b;
        }
        if (ctx->flush_pending && ml_ring_used(&ctx->ring) == 0u) {
            ctx->flush_pending = false;
        }
    }
}

static bool cv_spi_tx_busy(void *vctx) {
    ml_cvitek_spi_tx_t *ctx = (ml_cvitek_spi_tx_t *)vctx;
    if (!ctx || !ctx->initialized) {
        return false;
    }
    return ml_ring_used(&ctx->ring) > 0u || ctx->has_pending_byte ||
           ctx->flush_pending ||
           ((ctx->regs[CV_SPI_SR] & CV_SPI_SR_BUSY) != 0u);
}

static uint32_t cv_spi_tx_capabilities(void *vctx) {
    ml_cvitek_spi_tx_t *ctx = (ml_cvitek_spi_tx_t *)vctx;
    if (!ctx) {
        return 0;
    }
    return ML_CAP_SPI_X1 |
           ((cv_spi_word_bits(&ctx->phy) == 16u) ? ML_CAP_SPI_WORD16 : 0u);
}

static const ml_tx_driver_ops_t cv_spi_tx_ops = {
    .write = cv_spi_tx_write,
    .flush = cv_spi_tx_flush,
    .poll = cv_spi_tx_poll,
    .busy = cv_spi_tx_busy,
    .capabilities = cv_spi_tx_capabilities,
};

ml_status_t ml_cvitek_spi_tx_init(ml_cvitek_spi_tx_t *ctx,
                                 const ml_cvitek_spi_tx_cfg_t *cfg) {
    uint32_t cr0;
    uint32_t div;

    if (!ctx || !cfg || !cfg->spi_base || !cfg->buf ||
        cfg->buf_size < 2u || cfg->ref_clk_hz == 0u ||
        !cv_spi_phy_valid(&cfg->phy)) {
        return ML_ERR_INVALID;
    }
    div = cv_spi_divider(cfg->ref_clk_hz, cfg->phy.clock_hz);

    memset(ctx, 0, sizeof(*ctx));
    ctx->regs = (volatile uint32_t *)cfg->spi_base;
    ctx->phy = cfg->phy;
    ctx->divider = div;
    if (!ml_ring_init(&ctx->ring, cfg->buf, cfg->buf_size)) {
        return ML_ERR_INVALID;
    }

    /* CTRLR0: DFS = frame_bits-1, FRF=Motorola SPI(0), SCPH/SCPOL は
     * bit6/bit7（spi_mode の bit0=CPHA, bit1=CPOL を <<6）。
     * TMOD=00（送受信。RX は読み捨て）でマスター専用。 */
    cr0 = (cv_spi_word_bits(&cfg->phy) - 1u) |
          (((uint32_t)cfg->phy.spi_mode & 0x3u) << 6u);

    ctx->regs[CV_SPI_SSIENR] = 0u;
    ctx->regs[CV_SPI_CTRLR0] = 0u;
    ctx->regs[CV_SPI_CTRLR1] = 0u;
    ctx->regs[CV_SPI_IMR] = 0u;
    ctx->regs[CV_SPI_DMACR] = 0u;
    ctx->regs[CV_SPI_TXFTLR] = 0u;
    ctx->regs[CV_SPI_RXFTLR] = 0u;
    ctx->regs[CV_SPI_BAUDR] = div;
    ctx->regs[CV_SPI_CTRLR0] = cr0;
    ctx->regs[CV_SPI_SER] = 1u; /* CS0 を有効 */
    ctx->regs[CV_SPI_SSIENR] = 1u;
    ctx->initialized = true;
    return ML_OK;
}

void ml_cvitek_spi_tx_deinit(ml_cvitek_spi_tx_t *ctx) {
    if (!ctx || !ctx->initialized) {
        return;
    }
    ctx->regs[CV_SPI_SSIENR] = 0u;
    ctx->initialized = false;
}

ml_tx_driver_t ml_cvitek_spi_tx_driver(ml_cvitek_spi_tx_t *ctx) {
    ml_tx_driver_t drv;
    drv.ops = &cv_spi_tx_ops;
    drv.ctx = ctx;
    return drv;
}

/* ---- Octal 風ソフト RX ---- */

static uint32_t cv_gpio_read_ext(const ml_cvitek_octal_rx_t *ctx) {
    return *(volatile uint32_t *)(ctx->port +
                                  ML_CVITEK_GPIO_EXT_PORTA_OFF);
}

static void cv_octal_rx_poll(void *vctx) {
    ml_cvitek_octal_rx_t *ctx = (ml_cvitek_octal_rx_t *)vctx;
    uint32_t v;
    bool sck;
    bool edge;
    uint8_t b;

    if (!ctx || !ctx->initialized) {
        return;
    }
    v = cv_gpio_read_ext(ctx);
    sck = (v & ctx->sck_mask) != 0u;
    edge = ctx->sample_rising ? (sck && !ctx->prev_sck)
                              : (!sck && ctx->prev_sck);
    ctx->prev_sck = sck;
    if (!edge) {
        return;
    }

    b = 0;
    for (unsigned k = 0; k < 8u; k++) {
        if ((v & ctx->data_masks[k]) != 0u) {
            b |= (uint8_t)(1u << k);
        }
    }
    ctx->samples++;
    if (!ml_ring_put(&ctx->bytes, b)) {
        ctx->dropped_bytes++;
    }
}

static size_t cv_octal_rx_read(void *vctx, uint8_t *dst, size_t max) {
    ml_cvitek_octal_rx_t *ctx = (ml_cvitek_octal_rx_t *)vctx;
    if (!ctx || !ctx->initialized) {
        return 0;
    }
    return ml_ring_read(&ctx->bytes, dst, max);
}

static size_t cv_octal_rx_free_space(void *vctx) {
    ml_cvitek_octal_rx_t *ctx = (ml_cvitek_octal_rx_t *)vctx;
    return (ctx && ctx->initialized) ? ml_ring_free(&ctx->bytes) : 0u;
}

static size_t cv_octal_rx_capacity(void *vctx) {
    ml_cvitek_octal_rx_t *ctx = (ml_cvitek_octal_rx_t *)vctx;
    return (ctx && ctx->initialized) ? ml_ring_capacity(&ctx->bytes) : 0u;
}

static uint32_t cv_octal_rx_capabilities(void *vctx) {
    (void)vctx;
    return ML_CAP_SPI_X8;
}

static const ml_rx_driver_ops_t cv_octal_rx_ops = {
    .read = cv_octal_rx_read,
    .free_space = cv_octal_rx_free_space,
    .capacity = cv_octal_rx_capacity,
    .poll = cv_octal_rx_poll,
    .capabilities = cv_octal_rx_capabilities,
};

ml_status_t ml_cvitek_octal_rx_init(ml_cvitek_octal_rx_t *ctx,
                                    const ml_cvitek_octal_rx_cfg_t *cfg) {
    volatile uint32_t *ddr;
    uint32_t input_mask = 0u;

    if (!ctx || !cfg || !cfg->gpio_port_base || !cfg->buf ||
        cfg->buf_size < 2u || cfg->sck_mask == 0u) {
        return ML_ERR_INVALID;
    }
    for (unsigned k = 0; k < 8u; k++) {
        if (cfg->data_masks[k] == 0u) {
            return ML_ERR_INVALID;
        }
        input_mask |= cfg->data_masks[k];
    }
    input_mask |= cfg->sck_mask;

    memset(ctx, 0, sizeof(*ctx));
    ctx->port = (volatile uint8_t *)cfg->gpio_port_base;
    for (unsigned k = 0; k < 8u; k++) {
        ctx->data_masks[k] = cfg->data_masks[k];
    }
    ctx->sck_mask = cfg->sck_mask;
    ctx->sample_rising = cfg->sample_rising;
    if (!ml_ring_init(&ctx->bytes, cfg->buf, cfg->buf_size)) {
        return ML_ERR_INVALID;
    }

    /* 入力方向にする（DDR=0）。 */
    ddr = (volatile uint32_t *)(ctx->port +
                                ML_CVITEK_GPIO_SWPORTA_DDR_OFF);
    *ddr &= ~input_mask;
    ctx->prev_sck =
        (cv_gpio_read_ext(ctx) & ctx->sck_mask) != 0u;
    ctx->initialized = true;
    return ML_OK;
}

void ml_cvitek_octal_rx_deinit(ml_cvitek_octal_rx_t *ctx) {
    if (!ctx || !ctx->initialized) {
        return;
    }
    ctx->initialized = false;
}

ml_rx_driver_t ml_cvitek_octal_rx_driver(ml_cvitek_octal_rx_t *ctx) {
    ml_rx_driver_t drv;
    drv.ops = &cv_octal_rx_ops;
    drv.ctx = ctx;
    return drv;
}
