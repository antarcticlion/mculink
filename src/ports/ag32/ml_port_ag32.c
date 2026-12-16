#include "mculink/ml_port_ag32.h"

#include <string.h>

static bool ag32_bus_valid(const ml_ag32_bus_t *bus) {
    return bus && bus->read32 && bus->write32;
}

static uint8_t ag32_iface_lanes(ml_iface_t iface) {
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
    default:
        return 0;
    }
}

static uint32_t ag32_iface_caps(ml_iface_t iface) {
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
    default:
        return 0;
    }
}

static uint32_t ag32_reg_read(const ml_ag32_bus_t *bus, uint32_t reg) {
    return bus->read32(bus->ctx, bus->base_addr + reg);
}

static void ag32_reg_write(const ml_ag32_bus_t *bus, uint32_t reg,
                           uint32_t value) {
    bus->write32(bus->ctx, bus->base_addr + reg, value);
}

/* ---- TX ---- */

static size_t ag32_tx_write(void *vctx, const uint8_t *data, size_t len) {
    ml_ag32_tx_t *ctx = (ml_ag32_tx_t *)vctx;
    size_t accepted = 0;

    if (!ctx || !ctx->initialized || !data || len == 0u) {
        return 0;
    }
    while (accepted < len) {
        uint32_t status = ag32_reg_read(&ctx->bus, ML_AG32_REG_STATUS);
        if (status & ML_AG32_STATUS_FIFO_FULL) {
            break;
        }
        ag32_reg_write(&ctx->bus, ML_AG32_REG_TXDATA, data[accepted]);
        accepted++;
    }
    return accepted;
}

static void ag32_tx_flush(void *vctx) {
    ml_ag32_tx_t *ctx = (ml_ag32_tx_t *)vctx;
    if (!ctx || !ctx->initialized) {
        return;
    }
    ag32_reg_write(&ctx->bus, ML_AG32_REG_CMD, ML_AG32_CMD_FLUSH);
}

static bool ag32_tx_busy(void *vctx) {
    ml_ag32_tx_t *ctx = (ml_ag32_tx_t *)vctx;
    if (!ctx || !ctx->initialized) {
        return false;
    }
    return (ag32_reg_read(&ctx->bus, ML_AG32_REG_STATUS) &
            ML_AG32_STATUS_TX_BUSY) != 0u;
}

static uint32_t ag32_tx_capabilities(void *vctx) {
    ml_ag32_tx_t *ctx = (ml_ag32_tx_t *)vctx;
    return ctx ? ag32_iface_caps(ctx->phy.iface) : 0u;
}

static const ml_tx_driver_ops_t ag32_tx_ops = {
    .write = ag32_tx_write,
    .flush = ag32_tx_flush,
    .poll = NULL,
    .busy = ag32_tx_busy,
    .capabilities = ag32_tx_capabilities,
};

ml_status_t ml_ag32_tx_init(ml_ag32_tx_t *ctx, const ml_ag32_tx_cfg_t *cfg) {
    uint8_t cpol;
    uint16_t half_div;
    uint32_t ctrl;

    if (!ctx || !cfg || !ag32_bus_valid(&cfg->bus)) {
        return ML_ERR_INVALID;
    }
    if (ag32_iface_lanes(cfg->phy.iface) == 0u) {
        return ML_ERR_INVALID;
    }
    if (cfg->phy.iface != ML_IF_DVP8 && cfg->phy.spi_mode > 3u) {
        return ML_ERR_INVALID;
    }
    if (cfg->half_div_override == 0u) {
        uint64_t period;
        if (cfg->phy.clock_hz == 0u || cfg->fabric_clk_hz == 0u) {
            return ML_ERR_INVALID;
        }
        period = (uint64_t)cfg->fabric_clk_hz / (uint64_t)cfg->phy.clock_hz;
        if (period < 4u) {
            period = 4u;
        }
        period = (period - 4u) / 2u;
        if (period > 65535u) {
            period = 65535u;
        }
        half_div = (uint16_t)period;
    } else {
        half_div = cfg->half_div_override;
    }

    memset(ctx, 0, sizeof(*ctx));
    ctx->bus = cfg->bus;
    ctx->phy = cfg->phy;
    ctx->half_div = half_div;

    ag32_reg_write(&ctx->bus, ML_AG32_REG_CTRL, 0u);
    ag32_reg_write(&ctx->bus, ML_AG32_REG_CMD, ML_AG32_CMD_CLEAR);
    ag32_reg_write(&ctx->bus, ML_AG32_REG_CLKDIV, half_div);

    cpol = (uint8_t)((cfg->phy.spi_mode >> 1) & 1u);
    ctrl = 1u; /* enable */
    if (cfg->flow_enable) {
        ctrl |= (1u << 1);
    }
    if (cpol) {
        ctrl |= (1u << 2);
    }
    ag32_reg_write(&ctx->bus, ML_AG32_REG_CTRL, ctrl);
    ctx->initialized = true;
    return ML_OK;
}

void ml_ag32_tx_deinit(ml_ag32_tx_t *ctx) {
    if (!ctx || !ctx->initialized) {
        return;
    }
    ag32_reg_write(&ctx->bus, ML_AG32_REG_CTRL, 0u);
    ag32_reg_write(&ctx->bus, ML_AG32_REG_CMD, ML_AG32_CMD_CLEAR);
    ctx->initialized = false;
}

ml_tx_driver_t ml_ag32_tx_driver(ml_ag32_tx_t *ctx) {
    ml_tx_driver_t drv;
    drv.ops = &ag32_tx_ops;
    drv.ctx = ctx;
    return drv;
}

/* ---- RX ---- */

static size_t ag32_rx_read(void *vctx, uint8_t *dst, size_t max) {
    ml_ag32_rx_t *ctx = (ml_ag32_rx_t *)vctx;
    size_t count = 0;

    if (!ctx || !ctx->initialized || !dst) {
        return 0;
    }
    while (count < max) {
        uint32_t status = ag32_reg_read(&ctx->bus, ML_AG32_REG_STATUS);
        if (status & ML_AG32_STATUS_FIFO_EMPTY) {
            break;
        }
        dst[count] = (uint8_t)(ag32_reg_read(&ctx->bus, ML_AG32_REG_RXDATA) &
                               0xFFu);
        count++;
    }
    return count;
}

static size_t ag32_rx_free_space(void *vctx) {
    ml_ag32_rx_t *ctx = (ml_ag32_rx_t *)vctx;
    uint32_t level;

    if (!ctx || !ctx->initialized) {
        return 0;
    }
    level = ag32_reg_read(&ctx->bus, ML_AG32_REG_RXLEVEL);
    if (level >= ctx->fifo_depth) {
        return 0;
    }
    return (size_t)(ctx->fifo_depth - level);
}

static size_t ag32_rx_capacity(void *vctx) {
    ml_ag32_rx_t *ctx = (ml_ag32_rx_t *)vctx;
    return (ctx && ctx->initialized) ? ctx->fifo_depth : 0u;
}

static uint32_t ag32_rx_capabilities(void *vctx) {
    ml_ag32_rx_t *ctx = (ml_ag32_rx_t *)vctx;
    return ctx ? ag32_iface_caps(ctx->phy.iface) : 0u;
}

static const ml_rx_driver_ops_t ag32_rx_ops = {
    .read = ag32_rx_read,
    .free_space = ag32_rx_free_space,
    .capacity = ag32_rx_capacity,
    .poll = NULL,
    .capabilities = ag32_rx_capabilities,
};

ml_status_t ml_ag32_rx_init(ml_ag32_rx_t *ctx, const ml_ag32_rx_cfg_t *cfg) {
    uint8_t cpol;
    uint8_t cpha;
    uint32_t ctrl;
    uint32_t thresh;

    if (!ctx || !cfg || !ag32_bus_valid(&cfg->bus)) {
        return ML_ERR_INVALID;
    }
    if (ag32_iface_lanes(cfg->phy.iface) == 0u) {
        return ML_ERR_INVALID;
    }
    if (cfg->fifo_depth == 0u || cfg->fifo_depth > 1024u ||
        cfg->phy.spi_mode > 3u) {
        return ML_ERR_INVALID;
    }
    cpol = (uint8_t)((cfg->phy.spi_mode >> 1) & 1u);
    cpha = (uint8_t)(cfg->phy.spi_mode & 1u);
    thresh = cfg->rx_threshold ? cfg->rx_threshold : (cfg->fifo_depth / 2u);

    memset(ctx, 0, sizeof(*ctx));
    ctx->bus = cfg->bus;
    ctx->phy = cfg->phy;
    ctx->fifo_depth = cfg->fifo_depth;

    ag32_reg_write(&ctx->bus, ML_AG32_REG_CTRL, 0u);
    ag32_reg_write(&ctx->bus, ML_AG32_REG_CMD, ML_AG32_CMD_CLEAR);
    ag32_reg_write(&ctx->bus, ML_AG32_REG_RXTHRESH, thresh);

    ctrl = 1u; /* enable */
    if (cpol) {
        ctrl |= (1u << 1);
    }
    if (cpha) {
        ctrl |= (1u << 2);
    }
    ag32_reg_write(&ctx->bus, ML_AG32_REG_CTRL, ctrl);
    ctx->initialized = true;
    return ML_OK;
}

void ml_ag32_rx_deinit(ml_ag32_rx_t *ctx) {
    if (!ctx || !ctx->initialized) {
        return;
    }
    ag32_reg_write(&ctx->bus, ML_AG32_REG_CTRL, 0u);
    ag32_reg_write(&ctx->bus, ML_AG32_REG_CMD, ML_AG32_CMD_CLEAR);
    ctx->initialized = false;
}

ml_rx_driver_t ml_ag32_rx_driver(ml_ag32_rx_t *ctx) {
    ml_rx_driver_t drv;
    drv.ops = &ag32_rx_ops;
    drv.ctx = ctx;
    return drv;
}
