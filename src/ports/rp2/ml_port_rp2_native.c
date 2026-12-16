#include "mculink/ml_port_rp2.h"

#include <string.h>

#include "hardware/dma.h"
#include "hardware/gpio.h"

#if ((ML_RP2_NATIVE_RX_BUF_BYTES & (ML_RP2_NATIVE_RX_BUF_BYTES - 1u)) != 0u) || \
    (ML_RP2_NATIVE_RX_BUF_BYTES < 4u)
#error "ML_RP2_NATIVE_RX_BUF_BYTES must be a power of two and >= 4"
#endif

static uint32_t native_log2_u32(uint32_t value) {
    uint32_t n = 0;
    while (value > 1u) {
        value >>= 1u;
        n++;
    }
    return n;
}

static bool native_phy_valid(const ml_phy_config_t *phy) {
    if (!phy) {
        return false;
    }
    if (phy->iface != ML_IF_SPI_X1) {
        return false;
    }
    if (phy->word_bits != 8u && phy->word_bits != 16u) {
        return false;
    }
    if (phy->spi_mode > 3u) {
        return false;
    }
    return true;
}

static bool native_opt_pin_valid(int8_t pin) {
    return pin == ML_RP2_PIN_NONE || pin >= 0;
}

/* ======================================================================
 * ネイティブ SPI 送信
 * ====================================================================== */

static size_t native_tx_bytes_per_item(const ml_rp2_native_tx_t *ctx) {
    return (ctx->phy.word_bits == 16u) ? 2u : 1u;
}

static size_t native_tx_stage_capacity(const ml_rp2_native_tx_t *ctx) {
    return ML_RP2_NATIVE_TX_STAGE_BYTES / native_tx_bytes_per_item(ctx);
}

static void native_tx_start_dma(ml_rp2_native_tx_t *ctx) {
    dma_channel_config dc;

    if (!ctx || ctx->dma_ch < 0 || ctx->stage_count == 0u ||
        ctx->dma_busy) {
        return;
    }
    dc = dma_channel_get_default_config((uint)ctx->dma_ch);
    channel_config_set_transfer_data_size(
        &dc, (ctx->phy.word_bits == 16u) ? DMA_SIZE_16 : DMA_SIZE_8);
    channel_config_set_read_increment(&dc, true);
    channel_config_set_write_increment(&dc, false);
    channel_config_set_dreq(&dc, spi_get_dreq(ctx->spi, true));
    channel_config_set_high_priority(&dc, true);
    dma_channel_configure((uint)ctx->dma_ch, &dc,
                          &spi_get_hw(ctx->spi)->dr, ctx->stage,
                          dma_encode_transfer_count(
                              (uint32_t)ctx->stage_count),
                          true);
    ctx->dma_busy = true;
}

static void native_tx_finish_pack(ml_rp2_native_tx_t *ctx) {
    if (ctx->phy.word_bits == 16u && ctx->has_pending_byte) {
        uint16_t *stage16 = (uint16_t *)(void *)ctx->stage;
        size_t cap = native_tx_stage_capacity(ctx);
        if (ctx->stage_count < cap) {
            stage16[ctx->stage_count++] =
                (uint16_t)((uint16_t)ctx->pending_byte << 8);
        }
        ctx->has_pending_byte = false;
        ctx->pending_byte = 0;
    }
}

static size_t native_tx_write(void *vctx, const uint8_t *data, size_t len) {
    ml_rp2_native_tx_t *ctx = (ml_rp2_native_tx_t *)vctx;
    size_t cap;
    size_t accepted = 0;

    if (!ctx || !ctx->initialized || !data || len == 0u) {
        return 0;
    }
    if (ctx->dma_busy || ctx->flush_pending) {
        return 0;
    }
    cap = native_tx_stage_capacity(ctx);
    if (cap == 0u) {
        return 0;
    }

    if (ctx->phy.word_bits == 8u) {
        while (accepted < len && ctx->stage_count < cap) {
            ctx->stage[ctx->stage_count++] = data[accepted++];
        }
    } else {
        uint16_t *stage16 = (uint16_t *)(void *)ctx->stage;
        while (accepted < len && ctx->stage_count < cap) {
            uint8_t b = data[accepted];
            if (!ctx->has_pending_byte) {
                ctx->pending_byte = b;
                ctx->has_pending_byte = true;
            } else {
                stage16[ctx->stage_count++] =
                    (uint16_t)(((uint16_t)ctx->pending_byte << 8) | b);
                ctx->has_pending_byte = false;
            }
            accepted++;
        }
    }

    if (ctx->stage_count >= cap) {
        native_tx_start_dma(ctx);
    }
    return accepted;
}

static void native_tx_flush(void *vctx) {
    ml_rp2_native_tx_t *ctx = (ml_rp2_native_tx_t *)vctx;

    if (!ctx || !ctx->initialized) {
        return;
    }
    if (ctx->dma_busy) {
        ctx->flush_pending = true;
        return;
    }
    native_tx_finish_pack(ctx);
    if (ctx->stage_count > 0u) {
        native_tx_start_dma(ctx);
    }
}

static void native_tx_poll(void *vctx) {
    ml_rp2_native_tx_t *ctx = (ml_rp2_native_tx_t *)vctx;

    if (!ctx || !ctx->initialized) {
        return;
    }
    /* TX 専用でもハードウェア SPI は MISO をシフトして RX FIFO に入れる。
     * 溢れを残さないよう読み捨てる。 */
    while (spi_is_readable(ctx->spi)) {
        (void)spi_get_hw(ctx->spi)->dr;
    }
    spi_get_hw(ctx->spi)->icr = SPI_SSPICR_RORIC_BITS;

    if (ctx->dma_busy && !dma_channel_is_busy((uint)ctx->dma_ch)) {
        ctx->dma_busy = false;
        ctx->stage_count = 0;
        if (ctx->flush_pending) {
            ctx->flush_pending = false;
            native_tx_finish_pack(ctx);
            if (ctx->stage_count > 0u) {
                native_tx_start_dma(ctx);
            }
        }
    }
}

static bool native_tx_busy(void *vctx) {
    ml_rp2_native_tx_t *ctx = (ml_rp2_native_tx_t *)vctx;
    if (!ctx) {
        return false;
    }
    return ctx->dma_busy || ctx->flush_pending || ctx->stage_count > 0u ||
           ctx->has_pending_byte;
}

static uint32_t native_tx_capabilities(void *vctx) {
    ml_rp2_native_tx_t *ctx = (ml_rp2_native_tx_t *)vctx;
    if (!ctx) {
        return 0;
    }
    return ML_CAP_SPI_X1 |
           ((ctx->phy.word_bits == 16u) ? ML_CAP_SPI_WORD16 : 0u);
}

static const ml_tx_driver_ops_t rp2_native_tx_ops = {
    .write = native_tx_write,
    .flush = native_tx_flush,
    .poll = native_tx_poll,
    .busy = native_tx_busy,
    .capabilities = native_tx_capabilities,
};

ml_status_t ml_rp2_native_tx_init(ml_rp2_native_tx_t *ctx,
                                  const ml_rp2_native_tx_cfg_t *cfg) {
    int dma;
    uint8_t cpol;
    uint8_t cpha;
    spi_cpol_t spi_cpol;
    spi_cpha_t spi_cpha;

    if (!ctx || !cfg || !cfg->spi || !native_phy_valid(&cfg->phy)) {
        return ML_ERR_INVALID;
    }
    if (cfg->phy.clock_hz == 0u || !native_opt_pin_valid(cfg->cs_pin)) {
        return ML_ERR_INVALID;
    }

    memset(ctx, 0, sizeof(*ctx));
    ctx->phy = cfg->phy;
    ctx->spi = cfg->spi;
    ctx->sck_pin = cfg->sck_pin;
    ctx->mosi_pin = cfg->mosi_pin;
    ctx->cs_pin = cfg->cs_pin;
    ctx->dma_ch = -1;

    gpio_set_function(cfg->sck_pin, GPIO_FUNC_SPI);
    gpio_set_function(cfg->mosi_pin, GPIO_FUNC_SPI);
    if (cfg->cs_pin != ML_RP2_PIN_NONE) {
        gpio_init((uint)cfg->cs_pin);
        gpio_set_dir((uint)cfg->cs_pin, GPIO_OUT);
        gpio_put((uint)cfg->cs_pin, 0);
    }

    cpol = (uint8_t)((cfg->phy.spi_mode >> 1) & 1u);
    cpha = (uint8_t)(cfg->phy.spi_mode & 1u);
    spi_cpol = cpol ? SPI_CPOL_1 : SPI_CPOL_0;
    spi_cpha = cpha ? SPI_CPHA_1 : SPI_CPHA_0;

    (void)spi_init(cfg->spi, (uint)cfg->phy.clock_hz);
    spi_set_slave(cfg->spi, false);
    spi_set_format(cfg->spi, (uint)cfg->phy.word_bits, spi_cpol, spi_cpha,
                   SPI_MSB_FIRST);
    (void)spi_set_baudrate(cfg->spi, (uint)cfg->phy.clock_hz);

    dma = dma_claim_unused_channel(false);
    if (dma < 0) {
        spi_deinit(cfg->spi);
        return ML_ERR_NOMEM;
    }
    ctx->dma_ch = dma;
    ctx->initialized = true;
    return ML_OK;
}

void ml_rp2_native_tx_deinit(ml_rp2_native_tx_t *ctx) {
    if (!ctx || !ctx->initialized) {
        return;
    }
    if (ctx->dma_ch >= 0) {
        dma_channel_abort((uint)ctx->dma_ch);
        dma_channel_unclaim((uint)ctx->dma_ch);
        ctx->dma_ch = -1;
    }
    spi_deinit(ctx->spi);
    ctx->initialized = false;
}

ml_tx_driver_t ml_rp2_native_tx_driver(ml_rp2_native_tx_t *ctx) {
    ml_tx_driver_t drv;
    drv.ops = &rp2_native_tx_ops;
    drv.ctx = ctx;
    return drv;
}

/* ======================================================================
 * ネイティブ SPI 受信
 * ====================================================================== */

static size_t native_rx_bytes_per_item(const ml_rp2_native_rx_t *ctx) {
    return (ctx->phy.word_bits == 16u) ? 2u : 1u;
}

static size_t native_rx_items(const ml_rp2_native_rx_t *ctx) {
    return ML_RP2_NATIVE_RX_BUF_BYTES / native_rx_bytes_per_item(ctx);
}

static size_t native_rx_dma_write_item(const ml_rp2_native_rx_t *ctx) {
    uintptr_t base;
    uintptr_t addr;
    size_t items;
    size_t bpi;

    if (!ctx || ctx->dma_ch < 0) {
        return (size_t)ctx->rd_item;
    }
    bpi = native_rx_bytes_per_item(ctx);
    items = native_rx_items(ctx);
    base = (uintptr_t)ctx->dma_buf;
    addr = (uintptr_t)dma_channel_hw_addr((uint)ctx->dma_ch)->write_addr;
    return ((size_t)(addr - base) / bpi) & (items - 1u);
}

static size_t native_rx_pending_items(const ml_rp2_native_rx_t *ctx) {
    size_t wr = native_rx_dma_write_item(ctx);
    size_t rd = (size_t)ctx->rd_item;
    size_t items = native_rx_items(ctx);
    return (wr - rd) & (items - 1u);
}

static void native_rx_poll(void *vctx) {
    ml_rp2_native_rx_t *ctx = (ml_rp2_native_rx_t *)vctx;
    size_t items;
    size_t bpi;
    size_t wr;

    if (!ctx || !ctx->initialized) {
        return;
    }
    spi_get_hw(ctx->spi)->icr = SPI_SSPICR_RORIC_BITS;
    bpi = native_rx_bytes_per_item(ctx);
    items = native_rx_items(ctx);
    wr = native_rx_dma_write_item(ctx);

    while ((size_t)ctx->rd_item != wr) {
        size_t idx = (size_t)ctx->rd_item;

        if (bpi == 1u) {
            if (ml_ring_free(&ctx->bytes) < 1u) {
                return;
            }
            (void)ml_ring_put(&ctx->bytes, ctx->dma_buf[idx]);
        } else {
            uint16_t v;
            if (ml_ring_free(&ctx->bytes) < 2u) {
                return;
            }
            memcpy(&v, ctx->dma_buf + (idx * 2u), sizeof(v));
            (void)ml_ring_put(&ctx->bytes, (uint8_t)((v >> 8) & 0xFFu));
            (void)ml_ring_put(&ctx->bytes, (uint8_t)(v & 0xFFu));
        }
        ctx->rd_item = (uint32_t)((idx + 1u) & (items - 1u));
    }
}

static size_t native_rx_read(void *vctx, uint8_t *dst, size_t max) {
    ml_rp2_native_rx_t *ctx = (ml_rp2_native_rx_t *)vctx;
    if (!ctx || !ctx->initialized) {
        return 0;
    }
    return ml_ring_read(&ctx->bytes, dst, max);
}

static size_t native_rx_free_space(void *vctx) {
    ml_rp2_native_rx_t *ctx = (ml_rp2_native_rx_t *)vctx;
    size_t bpi;
    size_t items;
    size_t pending_items;
    size_t pending_bytes;
    size_t used;
    size_t cap;
    size_t committed;
    size_t user_free;
    size_t dma_free_items;
    size_t dma_free;

    if (!ctx || !ctx->initialized) {
        return 0;
    }
    bpi = native_rx_bytes_per_item(ctx);
    items = native_rx_items(ctx);
    pending_items = native_rx_pending_items(ctx);
    pending_bytes = pending_items * bpi;

    used = ml_ring_used(&ctx->bytes);
    cap = ml_ring_capacity(&ctx->bytes);
    committed = used + pending_bytes;
    user_free = (committed >= cap) ? 0u : (cap - committed);

    dma_free_items =
        (pending_items >= items - 1u) ? 0u : ((items - 1u) - pending_items);
    dma_free = dma_free_items * bpi;
    return (user_free < dma_free) ? user_free : dma_free;
}

static size_t native_rx_capacity(void *vctx) {
    ml_rp2_native_rx_t *ctx = (ml_rp2_native_rx_t *)vctx;
    return (ctx && ctx->initialized) ? ml_ring_capacity(&ctx->bytes) : 0u;
}

static uint32_t native_rx_capabilities(void *vctx) {
    ml_rp2_native_rx_t *ctx = (ml_rp2_native_rx_t *)vctx;
    if (!ctx) {
        return 0;
    }
    return ML_CAP_SPI_X1 |
           ((ctx->phy.word_bits == 16u) ? ML_CAP_SPI_WORD16 : 0u);
}

static const ml_rx_driver_ops_t rp2_native_rx_ops = {
    .read = native_rx_read,
    .free_space = native_rx_free_space,
    .capacity = native_rx_capacity,
    .poll = native_rx_poll,
    .capabilities = native_rx_capabilities,
};

ml_status_t ml_rp2_native_rx_init(ml_rp2_native_rx_t *ctx,
                                  const ml_rp2_native_rx_cfg_t *cfg) {
    int dma;
    uint8_t cpol;
    uint8_t cpha;
    spi_cpol_t spi_cpol;
    spi_cpha_t spi_cpha;
    dma_channel_config dc;
    uint32_t ring_bits;

    if (!ctx || !cfg || !cfg->spi || !native_phy_valid(&cfg->phy) ||
        !cfg->buf || cfg->buf_size < 2u) {
        return ML_ERR_INVALID;
    }
    if (cfg->cs_pin < 0) {
        return ML_ERR_INVALID;
    }

    memset(ctx, 0, sizeof(*ctx));
    ctx->phy = cfg->phy;
    ctx->spi = cfg->spi;
    ctx->sck_pin = cfg->sck_pin;
    ctx->rx_pin = cfg->rx_pin;
    ctx->cs_pin = (uint8_t)cfg->cs_pin;
    ctx->dma_ch = -1;
    if (!ml_ring_init(&ctx->bytes, cfg->buf, cfg->buf_size)) {
        return ML_ERR_INVALID;
    }

    gpio_set_function(cfg->sck_pin, GPIO_FUNC_SPI);
    gpio_set_function(cfg->rx_pin, GPIO_FUNC_SPI);
    gpio_set_function((uint)cfg->cs_pin, GPIO_FUNC_SPI);

    cpol = (uint8_t)((cfg->phy.spi_mode >> 1) & 1u);
    cpha = (uint8_t)(cfg->phy.spi_mode & 1u);
    spi_cpol = cpol ? SPI_CPOL_1 : SPI_CPOL_0;
    spi_cpha = cpha ? SPI_CPHA_1 : SPI_CPHA_0;

    (void)spi_init(cfg->spi, 1000000u);
    spi_set_slave(cfg->spi, true);
    spi_set_format(cfg->spi, (uint)cfg->phy.word_bits, spi_cpol, spi_cpha,
                   SPI_MSB_FIRST);
    while (spi_is_readable(cfg->spi)) {
        (void)spi_get_hw(cfg->spi)->dr;
    }
    spi_get_hw(cfg->spi)->icr = SPI_SSPICR_RORIC_BITS;

    dma = dma_claim_unused_channel(false);
    if (dma < 0) {
        spi_deinit(cfg->spi);
        return ML_ERR_NOMEM;
    }
    ctx->dma_ch = dma;

    ring_bits = native_log2_u32((uint32_t)ML_RP2_NATIVE_RX_BUF_BYTES);
    dc = dma_channel_get_default_config((uint)dma);
    channel_config_set_transfer_data_size(
        &dc, (cfg->phy.word_bits == 16u) ? DMA_SIZE_16 : DMA_SIZE_8);
    channel_config_set_read_increment(&dc, false);
    channel_config_set_write_increment(&dc, true);
    channel_config_set_ring(&dc, true, ring_bits);
    channel_config_set_dreq(&dc, spi_get_dreq(cfg->spi, false));
    channel_config_set_high_priority(&dc, true);
    dma_channel_configure((uint)dma, &dc, ctx->dma_buf,
                          &spi_get_hw(cfg->spi)->dr,
                          dma_encode_transfer_count(0x0FFFFFFFu), true);

    ctx->initialized = true;
    return ML_OK;
}

void ml_rp2_native_rx_deinit(ml_rp2_native_rx_t *ctx) {
    if (!ctx || !ctx->initialized) {
        return;
    }
    if (ctx->dma_ch >= 0) {
        dma_channel_abort((uint)ctx->dma_ch);
        dma_channel_unclaim((uint)ctx->dma_ch);
        ctx->dma_ch = -1;
    }
    spi_deinit(ctx->spi);
    ctx->initialized = false;
}

ml_rx_driver_t ml_rp2_native_rx_driver(ml_rp2_native_rx_t *ctx) {
    ml_rx_driver_t drv;
    drv.ops = &rp2_native_rx_ops;
    drv.ctx = ctx;
    return drv;
}
