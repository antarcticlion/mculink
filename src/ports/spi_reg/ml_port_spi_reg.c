#include "mculink/ml_port_spi_reg.h"

#include <string.h>

/* SPI v1/v2 共通のレジスタ配置 */
#define SPI_REG_CR1 0u
#define SPI_REG_CR2 1u
#define SPI_REG_SR 2u
#define SPI_REG_DR 3u

#define SPI_CR1_CPHA (1u << 0)
#define SPI_CR1_CPOL (1u << 1)
#define SPI_CR1_MSTR (1u << 2)
#define SPI_CR1_BR_SHIFT 3u
#define SPI_CR1_BR_MASK (7u << 3)
#define SPI_CR1_SPE (1u << 6)
#define SPI_CR1_DFF (1u << 11)
#define SPI_CR1_SSI (1u << 8)
#define SPI_CR1_SSM (1u << 9)

#define SPI_SR_RXNE (1u << 0)
#define SPI_SR_TXE (1u << 1)
#define SPI_SR_BSY (1u << 7)

static bool spi_reg_phy_valid(const ml_phy_config_t *phy) {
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

static uint8_t spi_reg_word_bits(const ml_phy_config_t *phy) {
    return (phy->word_bits == 16u) ? 16u : 8u;
}

/* pclk / 2^(br+1) <= clock_hz となる最小の br を選ぶ。 */
static uint8_t spi_reg_prescaler(uint32_t pclk_hz, uint32_t clock_hz) {
    uint8_t br = 0;
    uint32_t div = 2u;

    while (br < 7u && ((uint64_t)pclk_hz / (uint64_t)div) > (uint64_t)clock_hz) {
        div <<= 1u;
        br++;
    }
    return br;
}

static uint32_t spi_reg_mode_bits(const ml_phy_config_t *phy) {
    uint32_t bits = 0;
    if (phy->spi_mode & 1u) {
        bits |= SPI_CR1_CPHA;
    }
    if (phy->spi_mode & 2u) {
        bits |= SPI_CR1_CPOL;
    }
    return bits;
}

/* ---- TX ---- */

static size_t spi_reg_tx_write(void *vctx, const uint8_t *data, size_t len) {
    ml_spi_reg_tx_t *ctx = (ml_spi_reg_tx_t *)vctx;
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

static void spi_reg_tx_flush(void *vctx) {
    ml_spi_reg_tx_t *ctx = (ml_spi_reg_tx_t *)vctx;
    if (!ctx || !ctx->initialized) {
        return;
    }
    ctx->flush_pending = true;
}

static void spi_reg_tx_poll(void *vctx) {
    ml_spi_reg_tx_t *ctx = (ml_spi_reg_tx_t *)vctx;
    volatile uint32_t *r;

    if (!ctx || !ctx->initialized) {
        return;
    }
    r = ctx->regs;

    /* TX 専用でも受信側のシフトレジスタは動くので、RXNE を読み捨てる。 */
    for (int i = 0; i < 16 && (r[SPI_REG_SR] & SPI_SR_RXNE); i++) {
        (void)r[SPI_REG_DR];
    }

    if (spi_reg_word_bits(&ctx->phy) == 16u) {
        for (;;) {
            uint8_t next;

            if (!ctx->has_pending_byte) {
                if (!ml_ring_get(&ctx->ring, &ctx->pending_byte)) {
                    break;
                }
                ctx->has_pending_byte = true;
            }
            if ((r[SPI_REG_SR] & SPI_SR_TXE) == 0u) {
                break;
            }
            if (ml_ring_get(&ctx->ring, &next)) {
                r[SPI_REG_DR] = ((uint32_t)ctx->pending_byte << 8) |
                                (uint32_t)next;
                ctx->has_pending_byte = false;
            } else if (ctx->flush_pending) {
                r[SPI_REG_DR] = (uint32_t)ctx->pending_byte << 8;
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
               (r[SPI_REG_SR] & SPI_SR_TXE)) {
            if (!ml_ring_get(&ctx->ring, &b)) {
                break;
            }
            r[SPI_REG_DR] = (uint32_t)b;
        }
        if (ctx->flush_pending && ml_ring_used(&ctx->ring) == 0u) {
            ctx->flush_pending = false;
        }
    }

    for (int i = 0; i < 16 && (r[SPI_REG_SR] & SPI_SR_RXNE); i++) {
        (void)r[SPI_REG_DR];
    }
}

static bool spi_reg_tx_busy(void *vctx) {
    ml_spi_reg_tx_t *ctx = (ml_spi_reg_tx_t *)vctx;
    if (!ctx || !ctx->initialized) {
        return false;
    }
    return ml_ring_used(&ctx->ring) > 0u || ctx->has_pending_byte ||
           ctx->flush_pending || ((ctx->regs[SPI_REG_SR] & SPI_SR_BSY) != 0u);
}

static uint32_t spi_reg_tx_capabilities(void *vctx) {
    ml_spi_reg_tx_t *ctx = (ml_spi_reg_tx_t *)vctx;
    if (!ctx) {
        return 0;
    }
    return ML_CAP_SPI_X1 |
           ((spi_reg_word_bits(&ctx->phy) == 16u) ? ML_CAP_SPI_WORD16 : 0u);
}

static const ml_tx_driver_ops_t spi_reg_tx_ops = {
    .write = spi_reg_tx_write,
    .flush = spi_reg_tx_flush,
    .poll = spi_reg_tx_poll,
    .busy = spi_reg_tx_busy,
    .capabilities = spi_reg_tx_capabilities,
};

ml_status_t ml_spi_reg_tx_init(ml_spi_reg_tx_t *ctx,
                               const ml_spi_reg_cfg_t *cfg) {
    uint32_t cr1;
    uint8_t br;

    if (!ctx || !cfg || !cfg->spi_base || !cfg->buf ||
        cfg->buf_size < 2u || cfg->pclk_hz == 0u ||
        !spi_reg_phy_valid(&cfg->phy)) {
        return ML_ERR_INVALID;
    }
    br = spi_reg_prescaler(cfg->pclk_hz, cfg->phy.clock_hz);

    memset(ctx, 0, sizeof(*ctx));
    ctx->regs = (volatile uint32_t *)cfg->spi_base;
    ctx->phy = cfg->phy;
    ctx->prescaler = br;
    if (!ml_ring_init(&ctx->ring, cfg->buf, cfg->buf_size)) {
        return ML_ERR_INVALID;
    }

    cr1 = spi_reg_mode_bits(&cfg->phy);
    cr1 |= SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI |
           ((uint32_t)br << SPI_CR1_BR_SHIFT);
    if (spi_reg_word_bits(&cfg->phy) == 16u) {
        cr1 |= SPI_CR1_DFF;
    }
    ctx->regs[SPI_REG_CR1] = 0u;
    ctx->regs[SPI_REG_CR2] = 0u;
    ctx->regs[SPI_REG_CR1] = cr1 | SPI_CR1_SPE;
    ctx->initialized = true;
    return ML_OK;
}

void ml_spi_reg_tx_deinit(ml_spi_reg_tx_t *ctx) {
    if (!ctx || !ctx->initialized) {
        return;
    }
    ctx->regs[SPI_REG_CR1] &= ~SPI_CR1_SPE;
    ctx->initialized = false;
}

ml_tx_driver_t ml_spi_reg_tx_driver(ml_spi_reg_tx_t *ctx) {
    ml_tx_driver_t drv;
    drv.ops = &spi_reg_tx_ops;
    drv.ctx = ctx;
    return drv;
}

/* ---- RX ---- */

static void spi_reg_rx_poll(void *vctx) {
    ml_spi_reg_rx_t *ctx = (ml_spi_reg_rx_t *)vctx;
    volatile uint32_t *r;

    if (!ctx || !ctx->initialized) {
        return;
    }
    r = ctx->regs;

    while (r[SPI_REG_SR] & SPI_SR_RXNE) {
        if (spi_reg_word_bits(&ctx->phy) == 16u) {
            uint16_t v;
            if (ml_ring_free(&ctx->bytes) < 2u) {
                break;
            }
            v = (uint16_t)(r[SPI_REG_DR] & 0xFFFFu);
            (void)ml_ring_put(&ctx->bytes, (uint8_t)(v >> 8));
            (void)ml_ring_put(&ctx->bytes, (uint8_t)(v & 0xFFu));
        } else {
            uint8_t b;
            if (ml_ring_free(&ctx->bytes) < 1u) {
                break;
            }
            b = (uint8_t)(r[SPI_REG_DR] & 0xFFu);
            (void)ml_ring_put(&ctx->bytes, b);
        }
    }
}

static size_t spi_reg_rx_read(void *vctx, uint8_t *dst, size_t max) {
    ml_spi_reg_rx_t *ctx = (ml_spi_reg_rx_t *)vctx;
    if (!ctx || !ctx->initialized) {
        return 0;
    }
    return ml_ring_read(&ctx->bytes, dst, max);
}

static size_t spi_reg_rx_free_space(void *vctx) {
    ml_spi_reg_rx_t *ctx = (ml_spi_reg_rx_t *)vctx;
    return (ctx && ctx->initialized) ? ml_ring_free(&ctx->bytes) : 0u;
}

static size_t spi_reg_rx_capacity(void *vctx) {
    ml_spi_reg_rx_t *ctx = (ml_spi_reg_rx_t *)vctx;
    return (ctx && ctx->initialized) ? ml_ring_capacity(&ctx->bytes) : 0u;
}

static uint32_t spi_reg_rx_capabilities(void *vctx) {
    ml_spi_reg_rx_t *ctx = (ml_spi_reg_rx_t *)vctx;
    if (!ctx) {
        return 0;
    }
    return ML_CAP_SPI_X1 |
           ((spi_reg_word_bits(&ctx->phy) == 16u) ? ML_CAP_SPI_WORD16 : 0u);
}

static const ml_rx_driver_ops_t spi_reg_rx_ops = {
    .read = spi_reg_rx_read,
    .free_space = spi_reg_rx_free_space,
    .capacity = spi_reg_rx_capacity,
    .poll = spi_reg_rx_poll,
    .capabilities = spi_reg_rx_capabilities,
};

ml_status_t ml_spi_reg_rx_init(ml_spi_reg_rx_t *ctx,
                               const ml_spi_reg_cfg_t *cfg) {
    uint32_t cr1;

    if (!ctx || !cfg || !cfg->spi_base || !cfg->buf ||
        cfg->buf_size < 2u || !spi_reg_phy_valid(&cfg->phy)) {
        return ML_ERR_INVALID;
    }

    memset(ctx, 0, sizeof(*ctx));
    ctx->regs = (volatile uint32_t *)cfg->spi_base;
    ctx->phy = cfg->phy;
    if (!ml_ring_init(&ctx->bytes, cfg->buf, cfg->buf_size)) {
        return ML_ERR_INVALID;
    }

    /* ソフトウェア NSS を Low 固定にして、クロックだけの連続スレーブにする。 */
    cr1 = spi_reg_mode_bits(&cfg->phy) | SPI_CR1_SSM;
    if (spi_reg_word_bits(&cfg->phy) == 16u) {
        cr1 |= SPI_CR1_DFF;
    }
    ctx->regs[SPI_REG_CR1] = 0u;
    ctx->regs[SPI_REG_CR2] = 0u;
    ctx->regs[SPI_REG_CR1] = cr1 | SPI_CR1_SPE;
    /* 古いデータがあれば読み捨てる。 */
    for (int i = 0; i < 16 && (ctx->regs[SPI_REG_SR] & SPI_SR_RXNE); i++) {
        (void)ctx->regs[SPI_REG_DR];
    }
    ctx->initialized = true;
    return ML_OK;
}

void ml_spi_reg_rx_deinit(ml_spi_reg_rx_t *ctx) {
    if (!ctx || !ctx->initialized) {
        return;
    }
    ctx->regs[SPI_REG_CR1] &= ~SPI_CR1_SPE;
    ctx->initialized = false;
}

ml_rx_driver_t ml_spi_reg_rx_driver(ml_spi_reg_rx_t *ctx) {
    ml_rx_driver_t drv;
    drv.ops = &spi_reg_rx_ops;
    drv.ctx = ctx;
    return drv;
}
