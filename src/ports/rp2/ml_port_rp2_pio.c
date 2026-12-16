#include "mculink/ml_port_rp2.h"

#include <string.h>

#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/pio_instructions.h"

#if ((ML_RP2_PIO_RX_RING_WORDS & (ML_RP2_PIO_RX_RING_WORDS - 1u)) != 0u) ||      \
    (ML_RP2_PIO_RX_RING_WORDS < 4u)
#error "ML_RP2_PIO_RX_RING_WORDS must be a power of two and >= 4"
#endif

static uint8_t rp2_iface_lanes(ml_iface_t iface) {
    switch (iface) {
    case ML_IF_SPI_X1:
        return 1;
    case ML_IF_SPI_X2:
        return 2;
    case ML_IF_SPI_X4:
        return 4;
    case ML_IF_SPI_X8:
        return 8;
    case ML_IF_SPI_X16:
        return 16;
    case ML_IF_DVP8:
        return 8;
    default:
        return 0;
    }
}

static uint32_t rp2_iface_caps(ml_iface_t iface) {
    switch (iface) {
    case ML_IF_SPI_X1:
        return ML_CAP_SPI_X1;
    case ML_IF_SPI_X2:
        return ML_CAP_SPI_X2;
    case ML_IF_SPI_X4:
        return ML_CAP_SPI_X4;
    case ML_IF_SPI_X8:
        return ML_CAP_SPI_X8;
    case ML_IF_SPI_X16:
        return ML_CAP_SPI_X16;
    case ML_IF_DVP8:
        return ML_CAP_DVP8;
    default:
        return 0;
    }
}

static bool rp2_phy_basic_valid(const ml_phy_config_t *phy) {
    if (!phy) {
        return false;
    }
    if (rp2_iface_lanes(phy->iface) == 0u) {
        return false;
    }
    if (phy->iface == ML_IF_DVP8) {
        if (phy->word_bits != 0u && phy->word_bits != 8u) {
            return false;
        }
        return true;
    }
    if (phy->word_bits != 0u && phy->word_bits != 8u &&
        phy->word_bits != 16u) {
        return false;
    }
    if (phy->spi_mode > 3u) {
        return false;
    }
    return true;
}

static uint32_t rp2_log2_u32(uint32_t value) {
    uint32_t n = 0;
    while (value > 1u) {
        value >>= 1u;
        n++;
    }
    return n;
}

static bool rp2_tx_pins_valid(uint8_t data_base, uint8_t lanes,
                              uint8_t sck_pin) {
    if (lanes == 0u || sck_pin >= 32u) {
        return false;
    }
    if ((uint32_t)data_base + (uint32_t)lanes > 32u) {
        return false;
    }
    if (sck_pin >= data_base &&
        sck_pin < (uint8_t)(data_base + lanes)) {
        return false;
    }
    return true;
}

static bool rp2_rx_pins_valid(uint8_t data_base, uint8_t lanes,
                              uint8_t sck_pin) {
    if (lanes == 0u || sck_pin >= 32u) {
        return false;
    }
    if ((uint32_t)data_base + (uint32_t)lanes > 32u) {
        return false;
    }
    if (sck_pin >= data_base &&
        sck_pin < (uint8_t)(data_base + lanes)) {
        return false;
    }
    return true;
}

static bool rp2_opt_pin_valid(int8_t pin) {
    return pin == ML_RP2_PIN_NONE || (pin >= 0 && pin < 32);
}

/* ======================================================================
 * PIO 送信
 * ====================================================================== */

static uint32_t pio_tx_lane_mask(uint8_t lanes) {
    return (1u << lanes) - 1u;
}

static void pio_tx_emit_symbol(ml_rp2_pio_tx_t *ctx, uint32_t value,
                               uint8_t lanes) {
    uint32_t mask = pio_tx_lane_mask(lanes);

    ctx->pack_word |= (value & mask) << ctx->pack_bits;
    ctx->pack_bits = (uint8_t)(ctx->pack_bits + lanes);
    if (ctx->pack_bits == 32u) {
        if (ctx->stage_words < ML_RP2_PIO_TX_STAGE_WORDS) {
            ctx->stage[ctx->stage_words++] = ctx->pack_word;
        }
        ctx->pack_word = 0;
        ctx->pack_bits = 0;
    }
}

static void pio_tx_start_dma(ml_rp2_pio_tx_t *ctx) {
    dma_channel_config dc;
    uint32_t count;

    if (!ctx || ctx->dma_ch < 0 || ctx->stage_words == 0u ||
        ctx->dma_busy) {
        return;
    }
    dc = dma_channel_get_default_config((uint)ctx->dma_ch);
    channel_config_set_transfer_data_size(&dc, DMA_SIZE_32);
    channel_config_set_read_increment(&dc, true);
    channel_config_set_write_increment(&dc, false);
    channel_config_set_dreq(&dc, pio_get_dreq(ctx->pio, ctx->sm, true));
    channel_config_set_high_priority(&dc, true);
    count = (uint32_t)ctx->stage_words;
    dma_channel_configure((uint)ctx->dma_ch, &dc, &ctx->pio->txf[ctx->sm],
                          ctx->stage, dma_encode_transfer_count(count),
                          true);
    ctx->dma_busy = true;
}

static void pio_tx_finish_pack(ml_rp2_pio_tx_t *ctx) {
    if (ctx->lanes == 16u && ctx->has_pending_byte) {
        pio_tx_emit_symbol(ctx, (uint32_t)ctx->pending_byte << 8, 16u);
        ctx->has_pending_byte = false;
    }
    if (ctx->pack_bits > 0u) {
        if (ctx->stage_words < ML_RP2_PIO_TX_STAGE_WORDS) {
            ctx->stage[ctx->stage_words++] = ctx->pack_word;
        }
        ctx->pack_word = 0;
        ctx->pack_bits = 0;
    }
}

static size_t pio_tx_write(void *vctx, const uint8_t *data, size_t len) {
    ml_rp2_pio_tx_t *ctx = (ml_rp2_pio_tx_t *)vctx;
    size_t accepted = 0;

    if (!ctx || !ctx->initialized || !data || len == 0u) {
        return 0;
    }
    if (ctx->dma_busy || ctx->flush_pending) {
        return 0;
    }

    while (accepted < len &&
           ctx->stage_words < ML_RP2_PIO_TX_STAGE_WORDS) {
        uint8_t b = data[accepted];

        switch (ctx->lanes) {
        case 16:
            if (!ctx->has_pending_byte) {
                ctx->pending_byte = b;
                ctx->has_pending_byte = true;
            } else {
                uint32_t sym =
                    ((uint32_t)ctx->pending_byte << 8) | (uint32_t)b;
                ctx->has_pending_byte = false;
                pio_tx_emit_symbol(ctx, sym, 16u);
            }
            break;
        case 8:
            pio_tx_emit_symbol(ctx, b, 8u);
            break;
        case 4:
            pio_tx_emit_symbol(ctx, (uint32_t)(b >> 4), 4u);
            pio_tx_emit_symbol(ctx, (uint32_t)(b & 0x0Fu), 4u);
            break;
        case 2:
            pio_tx_emit_symbol(ctx, (uint32_t)(b >> 6), 2u);
            pio_tx_emit_symbol(ctx, (uint32_t)((b >> 4) & 0x03u), 2u);
            pio_tx_emit_symbol(ctx, (uint32_t)((b >> 2) & 0x03u), 2u);
            pio_tx_emit_symbol(ctx, (uint32_t)(b & 0x03u), 2u);
            break;
        case 1:
            for (int bit = 7; bit >= 0; bit--) {
                pio_tx_emit_symbol(ctx, (uint32_t)((b >> bit) & 1u), 1u);
            }
            break;
        default:
            return accepted;
        }
        accepted++;
    }

    if (ctx->stage_words >= ML_RP2_PIO_TX_STAGE_WORDS) {
        pio_tx_start_dma(ctx);
    }
    return accepted;
}

static void pio_tx_flush(void *vctx) {
    ml_rp2_pio_tx_t *ctx = (ml_rp2_pio_tx_t *)vctx;

    if (!ctx || !ctx->initialized) {
        return;
    }
    if (ctx->dma_busy) {
        ctx->flush_pending = true;
        return;
    }
    pio_tx_finish_pack(ctx);
    if (ctx->stage_words > 0u) {
        pio_tx_start_dma(ctx);
    }
}

static void pio_tx_poll(void *vctx) {
    ml_rp2_pio_tx_t *ctx = (ml_rp2_pio_tx_t *)vctx;

    if (!ctx || !ctx->initialized || ctx->dma_ch < 0) {
        return;
    }
    if (ctx->dma_busy && !dma_channel_is_busy((uint)ctx->dma_ch)) {
        ctx->dma_busy = false;
        ctx->stage_words = 0;
        if (ctx->flush_pending) {
            ctx->flush_pending = false;
            pio_tx_finish_pack(ctx);
            if (ctx->stage_words > 0u) {
                pio_tx_start_dma(ctx);
            }
        }
    }
}

static bool pio_tx_busy(void *vctx) {
    ml_rp2_pio_tx_t *ctx = (ml_rp2_pio_tx_t *)vctx;

    if (!ctx) {
        return false;
    }
    return ctx->dma_busy || ctx->flush_pending || ctx->stage_words > 0u ||
           ctx->pack_bits > 0u || ctx->has_pending_byte;
}

static uint32_t pio_tx_capabilities(void *vctx) {
    ml_rp2_pio_tx_t *ctx = (ml_rp2_pio_tx_t *)vctx;
    return ctx ? rp2_iface_caps(ctx->phy.iface) : 0u;
}

static const ml_tx_driver_ops_t rp2_pio_tx_ops = {
    .write = pio_tx_write,
    .flush = pio_tx_flush,
    .poll = pio_tx_poll,
    .busy = pio_tx_busy,
    .capabilities = pio_tx_capabilities,
};

static void pio_tx_cleanup(ml_rp2_pio_tx_t *ctx, bool sm_claimed,
                           bool prog_added, bool dma_claimed) {
    if (dma_claimed && ctx->dma_ch >= 0) {
        dma_channel_abort((uint)ctx->dma_ch);
        dma_channel_unclaim((uint)ctx->dma_ch);
        ctx->dma_ch = -1;
    }
    if (prog_added && ctx->offset >= 0) {
        pio_remove_program(ctx->pio, &ctx->program, (uint)ctx->offset);
        ctx->offset = -1;
    }
    if (sm_claimed) {
        pio_sm_unclaim(ctx->pio, ctx->sm);
    }
}

ml_status_t ml_rp2_pio_tx_init(ml_rp2_pio_tx_t *ctx,
                               const ml_rp2_pio_tx_cfg_t *cfg) {
    uint8_t lanes;
    bool idle_low;
    bool sm_claimed = false;
    bool prog_added = false;
    bool dma_claimed = false;
    int sm;
    int off;
    int dma;
    pio_sm_config c;
    float sys_hz;
    float div;
    uint32_t data_mask;
    uint32_t pin_mask;
    uint32_t pin_value;

    if (!ctx || !cfg || !cfg->pio || !rp2_phy_basic_valid(&cfg->phy)) {
        return ML_ERR_INVALID;
    }
    if (cfg->phy.clock_hz == 0u) {
        return ML_ERR_INVALID;
    }
    lanes = rp2_iface_lanes(cfg->phy.iface);
    if (!rp2_tx_pins_valid(cfg->data_base, lanes, cfg->sck_pin)) {
        return ML_ERR_INVALID;
    }
    if (!rp2_opt_pin_valid(cfg->cs_pin) ||
        !rp2_opt_pin_valid(cfg->href_pin) ||
        !rp2_opt_pin_valid(cfg->vsync_pin)) {
        return ML_ERR_INVALID;
    }

    memset(ctx, 0, sizeof(*ctx));
    ctx->phy = cfg->phy;
    ctx->pio = cfg->pio;
    ctx->data_base = cfg->data_base;
    ctx->sck_pin = cfg->sck_pin;
    ctx->lanes = lanes;
    ctx->cs_pin = cfg->cs_pin;
    ctx->href_pin = cfg->href_pin;
    ctx->vsync_pin = cfg->vsync_pin;
    ctx->dma_ch = -1;
    ctx->offset = -1;

    if (cfg->sm == ML_RP2_SM_AUTO) {
        sm = pio_claim_unused_sm(cfg->pio, false);
        if (sm < 0) {
            return ML_ERR_NOMEM;
        }
    } else {
        if (cfg->sm < 0 || cfg->sm >= 4) {
            return ML_ERR_INVALID;
        }
        sm = cfg->sm;
        pio_sm_claim(cfg->pio, (uint)sm);
    }
    ctx->sm = (uint)sm;
    sm_claimed = true;

    idle_low = (cfg->phy.iface == ML_IF_DVP8) ? true
                                             : ((cfg->phy.spi_mode & 2u) == 0u);
    ctx->prog[0] = (uint16_t)(pio_encode_out(pio_pins, lanes) |
                              pio_encode_sideset(1u, idle_low ? 0u : 1u));
    ctx->prog[1] = (uint16_t)(pio_encode_nop() |
                              pio_encode_sideset(1u, idle_low ? 1u : 0u));
    ctx->prog[2] = (uint16_t)(pio_encode_nop() |
                              pio_encode_sideset(1u, idle_low ? 0u : 1u));
    ctx->program.instructions = ctx->prog;
    ctx->program.length = 3;
    ctx->program.origin = -1;
    ctx->program.pio_version = 0;

    off = pio_add_program(cfg->pio, &ctx->program);
    if (off < 0) {
        pio_tx_cleanup(ctx, sm_claimed, prog_added, dma_claimed);
        return ML_ERR_NOMEM;
    }
    ctx->offset = off;
    prog_added = true;

    dma = dma_claim_unused_channel(false);
    if (dma < 0) {
        pio_tx_cleanup(ctx, sm_claimed, prog_added, dma_claimed);
        return ML_ERR_NOMEM;
    }
    ctx->dma_ch = dma;
    dma_claimed = true;

    for (uint8_t i = 0; i < lanes; i++) {
        pio_gpio_init(cfg->pio, (uint)(cfg->data_base + i));
    }
    pio_gpio_init(cfg->pio, cfg->sck_pin);
    (void)pio_sm_set_consecutive_pindirs(cfg->pio, ctx->sm, cfg->data_base,
                                         lanes, true);
    (void)pio_sm_set_consecutive_pindirs(cfg->pio, ctx->sm, cfg->sck_pin, 1u,
                                         true);

    if (cfg->cs_pin != ML_RP2_PIN_NONE) {
        gpio_init((uint)cfg->cs_pin);
        gpio_set_dir((uint)cfg->cs_pin, GPIO_OUT);
        gpio_put((uint)cfg->cs_pin, 0);
    }
    if (cfg->phy.iface == ML_IF_DVP8) {
        if (cfg->href_pin != ML_RP2_PIN_NONE) {
            gpio_init((uint)cfg->href_pin);
            gpio_set_dir((uint)cfg->href_pin, GPIO_OUT);
            gpio_put((uint)cfg->href_pin, 1);
        }
        if (cfg->vsync_pin != ML_RP2_PIN_NONE) {
            gpio_init((uint)cfg->vsync_pin);
            gpio_set_dir((uint)cfg->vsync_pin, GPIO_OUT);
            gpio_put((uint)cfg->vsync_pin, 0);
        }
    }

    c = pio_get_default_sm_config();
    sm_config_set_out_pins(&c, cfg->data_base, lanes);
    sm_config_set_sideset(&c, 1, false, false);
    sm_config_set_sideset_pins(&c, cfg->sck_pin);
    sm_config_set_out_shift(&c, true, true, 32);
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
    sys_hz = (float)clock_get_hz(clk_sys);
    div = sys_hz / (3.0f * (float)cfg->phy.clock_hz);
    if (div < 1.0f) {
        div = 1.0f;
    }
    sm_config_set_clkdiv(&c, div);
    sm_config_set_wrap(&c, (uint)off, (uint)(off + 2));
    (void)pio_sm_init(cfg->pio, ctx->sm, (uint)off, &c);

    data_mask = (((uint32_t)1u << lanes) - 1u) << cfg->data_base;
    pin_mask = data_mask | (1u << cfg->sck_pin);
    pin_value = idle_low ? 0u : (1u << cfg->sck_pin);
    pio_sm_set_pins_with_mask(cfg->pio, ctx->sm, pin_value, pin_mask);
    pio_sm_set_enabled(cfg->pio, ctx->sm, true);

    ctx->initialized = true;
    return ML_OK;
}

void ml_rp2_pio_tx_deinit(ml_rp2_pio_tx_t *ctx) {
    if (!ctx || !ctx->initialized) {
        return;
    }
    pio_sm_set_enabled(ctx->pio, ctx->sm, false);
    if (ctx->dma_ch >= 0) {
        dma_channel_abort((uint)ctx->dma_ch);
        dma_channel_unclaim((uint)ctx->dma_ch);
        ctx->dma_ch = -1;
    }
    if (ctx->offset >= 0) {
        pio_remove_program(ctx->pio, &ctx->program, (uint)ctx->offset);
        ctx->offset = -1;
    }
    pio_sm_unclaim(ctx->pio, ctx->sm);
    ctx->initialized = false;
}

ml_tx_driver_t ml_rp2_pio_tx_driver(ml_rp2_pio_tx_t *ctx) {
    ml_tx_driver_t drv;
    drv.ops = &rp2_pio_tx_ops;
    drv.ctx = ctx;
    return drv;
}

/* ======================================================================
 * PIO 受信
 * ====================================================================== */

static uint32_t pio_rx_word_index(uint32_t wr_word) {
    return wr_word & (ML_RP2_PIO_RX_RING_WORDS - 1u);
}

static uint32_t pio_rx_dma_write_word(const ml_rp2_pio_rx_t *ctx) {
    uintptr_t base;
    uintptr_t addr;
    uint32_t byte_off;

    if (!ctx || ctx->dma_ch < 0) {
        return ctx ? ctx->rd_word : 0u;
    }
    base = (uintptr_t)ctx->rx_words;
    addr = (uintptr_t)dma_channel_hw_addr((uint)ctx->dma_ch)->write_addr;
    byte_off = (uint32_t)(addr - base);
    return pio_rx_word_index(byte_off >> 2u);
}

static uint32_t pio_rx_pending_words(const ml_rp2_pio_rx_t *ctx) {
    uint32_t wr = pio_rx_dma_write_word(ctx);
    uint32_t rd = ctx->rd_word;
    return (wr - rd) & (ML_RP2_PIO_RX_RING_WORDS - 1u);
}

static size_t pio_rx_bytes_per_word(const ml_rp2_pio_rx_t *ctx) {
    return (ctx->lanes == 16u) ? 2u : 1u;
}

static void pio_rx_poll(void *vctx) {
    ml_rp2_pio_rx_t *ctx = (ml_rp2_pio_rx_t *)vctx;
    uint32_t wr;

    if (!ctx || !ctx->initialized) {
        return;
    }
    wr = pio_rx_dma_write_word(ctx);
    while (ctx->rd_word != wr) {
        uint32_t word = ctx->rx_words[ctx->rd_word];

        if (ctx->lanes == 16u) {
            uint8_t hi = (uint8_t)((word >> 8) & 0xFFu);
            uint8_t lo = (uint8_t)(word & 0xFFu);
            if (ml_ring_free(&ctx->bytes) < 2u) {
                return;
            }
            (void)ml_ring_put(&ctx->bytes, hi);
            (void)ml_ring_put(&ctx->bytes, lo);
        } else {
            if (ml_ring_free(&ctx->bytes) < 1u) {
                return;
            }
            (void)ml_ring_put(&ctx->bytes, (uint8_t)(word & 0xFFu));
        }
        ctx->rd_word = pio_rx_word_index(ctx->rd_word + 1u);
    }
}

static size_t pio_rx_read(void *vctx, uint8_t *dst, size_t max) {
    ml_rp2_pio_rx_t *ctx = (ml_rp2_pio_rx_t *)vctx;
    if (!ctx || !ctx->initialized) {
        return 0;
    }
    return ml_ring_read(&ctx->bytes, dst, max);
}

static size_t pio_rx_free_space(void *vctx) {
    ml_rp2_pio_rx_t *ctx = (ml_rp2_pio_rx_t *)vctx;
    size_t pending_bytes;
    size_t used;
    size_t cap;
    size_t committed;
    size_t user_free;
    size_t word_free_words;
    size_t dma_free;

    if (!ctx || !ctx->initialized) {
        return 0;
    }
    pending_bytes = (size_t)pio_rx_pending_words(ctx) *
                    pio_rx_bytes_per_word(ctx);
    used = ml_ring_used(&ctx->bytes);
    cap = ml_ring_capacity(&ctx->bytes);
    committed = used + pending_bytes;
    user_free = (committed >= cap) ? 0u : (cap - committed);
    word_free_words =
        (ML_RP2_PIO_RX_RING_WORDS - 1u) - (size_t)pio_rx_pending_words(ctx);
    if (pio_rx_pending_words(ctx) >= ML_RP2_PIO_RX_RING_WORDS) {
        word_free_words = 0;
    }
    dma_free = word_free_words * pio_rx_bytes_per_word(ctx);
    return (user_free < dma_free) ? user_free : dma_free;
}

static size_t pio_rx_capacity(void *vctx) {
    ml_rp2_pio_rx_t *ctx = (ml_rp2_pio_rx_t *)vctx;
    return (ctx && ctx->initialized) ? ml_ring_capacity(&ctx->bytes) : 0u;
}

static uint32_t pio_rx_capabilities(void *vctx) {
    ml_rp2_pio_rx_t *ctx = (ml_rp2_pio_rx_t *)vctx;
    return ctx ? rp2_iface_caps(ctx->phy.iface) : 0u;
}

static const ml_rx_driver_ops_t rp2_pio_rx_ops = {
    .read = pio_rx_read,
    .free_space = pio_rx_free_space,
    .capacity = pio_rx_capacity,
    .poll = pio_rx_poll,
    .capabilities = pio_rx_capabilities,
};

static void pio_rx_cleanup(ml_rp2_pio_rx_t *ctx, bool sm_claimed,
                           bool prog_added, bool dma_claimed) {
    if (dma_claimed && ctx->dma_ch >= 0) {
        dma_channel_abort((uint)ctx->dma_ch);
        dma_channel_unclaim((uint)ctx->dma_ch);
        ctx->dma_ch = -1;
    }
    if (prog_added && ctx->offset >= 0) {
        pio_remove_program(ctx->pio, &ctx->program, (uint)ctx->offset);
        ctx->offset = -1;
    }
    if (sm_claimed) {
        pio_sm_unclaim(ctx->pio, ctx->sm);
    }
}

ml_status_t ml_rp2_pio_rx_init(ml_rp2_pio_rx_t *ctx,
                               const ml_rp2_pio_rx_cfg_t *cfg) {
    uint8_t lanes;
    bool idle_level;
    bool cpha;
    bool sm_claimed = false;
    bool prog_added = false;
    bool dma_claimed = false;
    int sm;
    int off;
    int dma;
    pio_sm_config c;
    dma_channel_config dc;
    uint32_t push_threshold;
    uint32_t ring_bytes;
    uint32_t ring_bits;
    float div;

    if (!ctx || !cfg || !cfg->pio || !rp2_phy_basic_valid(&cfg->phy) ||
        !cfg->buf || cfg->buf_size < 2u) {
        return ML_ERR_INVALID;
    }
    lanes = rp2_iface_lanes(cfg->phy.iface);
    if (!rp2_rx_pins_valid(cfg->data_base, lanes, cfg->sck_pin)) {
        return ML_ERR_INVALID;
    }

    memset(ctx, 0, sizeof(*ctx));
    ctx->phy = cfg->phy;
    ctx->pio = cfg->pio;
    ctx->data_base = cfg->data_base;
    ctx->sck_pin = cfg->sck_pin;
    ctx->lanes = lanes;
    ctx->dma_ch = -1;
    ctx->offset = -1;
    if (!ml_ring_init(&ctx->bytes, cfg->buf, cfg->buf_size)) {
        return ML_ERR_INVALID;
    }

    if (cfg->sm == ML_RP2_SM_AUTO) {
        sm = pio_claim_unused_sm(cfg->pio, false);
        if (sm < 0) {
            return ML_ERR_NOMEM;
        }
    } else {
        if (cfg->sm < 0 || cfg->sm >= 4) {
            return ML_ERR_INVALID;
        }
        sm = cfg->sm;
        pio_sm_claim(cfg->pio, (uint)sm);
    }
    ctx->sm = (uint)sm;
    sm_claimed = true;

    idle_level = (cfg->phy.iface == ML_IF_DVP8)
                     ? false
                     : ((cfg->phy.spi_mode & 2u) != 0u);
    cpha = (cfg->phy.iface == ML_IF_DVP8)
               ? false
               : ((cfg->phy.spi_mode & 1u) != 0u);

    if (!cpha) {
        ctx->prog[0] =
            (uint16_t)pio_encode_wait_gpio(idle_level, cfg->sck_pin);
        ctx->prog[1] =
            (uint16_t)pio_encode_wait_gpio(!idle_level, cfg->sck_pin);
    } else {
        ctx->prog[0] =
            (uint16_t)pio_encode_wait_gpio(!idle_level, cfg->sck_pin);
        ctx->prog[1] =
            (uint16_t)pio_encode_wait_gpio(idle_level, cfg->sck_pin);
    }
    ctx->prog[2] = (uint16_t)pio_encode_in(pio_pins, lanes);
    ctx->program.instructions = ctx->prog;
    ctx->program.length = 3;
    ctx->program.origin = -1;
    ctx->program.pio_version = 0;

    off = pio_add_program(cfg->pio, &ctx->program);
    if (off < 0) {
        pio_rx_cleanup(ctx, sm_claimed, prog_added, dma_claimed);
        return ML_ERR_NOMEM;
    }
    ctx->offset = off;
    prog_added = true;

    dma = dma_claim_unused_channel(false);
    if (dma < 0) {
        pio_rx_cleanup(ctx, sm_claimed, prog_added, dma_claimed);
        return ML_ERR_NOMEM;
    }
    ctx->dma_ch = dma;
    dma_claimed = true;

    for (uint8_t i = 0; i < lanes; i++) {
        pio_gpio_init(cfg->pio, (uint)(cfg->data_base + i));
        gpio_set_dir((uint)(cfg->data_base + i), GPIO_IN);
    }
    pio_gpio_init(cfg->pio, cfg->sck_pin);
    gpio_set_dir(cfg->sck_pin, GPIO_IN);

    c = pio_get_default_sm_config();
    sm_config_set_in_pins(&c, cfg->data_base);
    push_threshold = (lanes >= 8u) ? (uint32_t)lanes : 8u;
    sm_config_set_in_shift(&c, false, true, push_threshold);
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_RX);
    div = (cfg->clkdiv <= 0.0f) ? 1.0f : cfg->clkdiv;
    sm_config_set_clkdiv(&c, div);
    sm_config_set_wrap(&c, (uint)off, (uint)(off + 2));
    (void)pio_sm_init(cfg->pio, ctx->sm, (uint)off, &c);

    ring_bytes = ML_RP2_PIO_RX_RING_WORDS * 4u;
    ring_bits = rp2_log2_u32(ring_bytes);
    dc = dma_channel_get_default_config((uint)ctx->dma_ch);
    channel_config_set_transfer_data_size(&dc, DMA_SIZE_32);
    channel_config_set_read_increment(&dc, false);
    channel_config_set_write_increment(&dc, true);
    channel_config_set_ring(&dc, true, ring_bits);
    channel_config_set_dreq(&dc, pio_get_dreq(cfg->pio, ctx->sm, false));
    channel_config_set_high_priority(&dc, true);
    dma_channel_configure((uint)ctx->dma_ch, &dc, ctx->rx_words,
                          &cfg->pio->rxf[ctx->sm],
                          dma_encode_transfer_count(0x0FFFFFFFu), true);

    pio_sm_set_enabled(cfg->pio, ctx->sm, true);
    ctx->initialized = true;
    return ML_OK;
}

void ml_rp2_pio_rx_deinit(ml_rp2_pio_rx_t *ctx) {
    if (!ctx || !ctx->initialized) {
        return;
    }
    pio_sm_set_enabled(ctx->pio, ctx->sm, false);
    if (ctx->dma_ch >= 0) {
        dma_channel_abort((uint)ctx->dma_ch);
        dma_channel_unclaim((uint)ctx->dma_ch);
        ctx->dma_ch = -1;
    }
    if (ctx->offset >= 0) {
        pio_remove_program(ctx->pio, &ctx->program, (uint)ctx->offset);
        ctx->offset = -1;
    }
    pio_sm_unclaim(ctx->pio, ctx->sm);
    ctx->initialized = false;
}

ml_rx_driver_t ml_rp2_pio_rx_driver(ml_rp2_pio_rx_t *ctx) {
    ml_rx_driver_t drv;
    drv.ops = &rp2_pio_rx_ops;
    drv.ctx = ctx;
    return drv;
}
