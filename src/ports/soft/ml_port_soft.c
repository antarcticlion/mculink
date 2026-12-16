#include "mculink/ml_port_soft.h"

#include <string.h>

static uint8_t iface_lanes(ml_iface_t iface) {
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

static uint32_t iface_caps(ml_iface_t iface) {
    switch (iface) {
    case ML_IF_SPI_X1:
        return ML_CAP_SPI_X1 | ML_CAP_SPI_WORD16;
    case ML_IF_SPI_X2:
        return ML_CAP_SPI_X2 | ML_CAP_SPI_WORD16;
    case ML_IF_SPI_X4:
        return ML_CAP_SPI_X4 | ML_CAP_SPI_WORD16;
    case ML_IF_SPI_X8:
        return ML_CAP_SPI_X8 | ML_CAP_SPI_WORD16;
    case ML_IF_SPI_X16:
        return ML_CAP_SPI_X16 | ML_CAP_SPI_WORD16;
    case ML_IF_DVP8:
        return ML_CAP_DVP8;
    default:
        return 0;
    }
}

static ml_status_t phy_validate(const ml_phy_config_t *phy) {
    if (!phy) {
        return ML_ERR_INVALID;
    }
    if (iface_lanes(phy->iface) == 0u) {
        return ML_ERR_INVALID;
    }
    if (phy->iface == ML_IF_DVP8) {
        if (phy->word_bits != 0u && phy->word_bits != 8u) {
            return ML_ERR_INVALID;
        }
        return ML_OK;
    }
    if (phy->word_bits != 0u && phy->word_bits != 8u &&
        phy->word_bits != 16u) {
        return ML_ERR_INVALID;
    }
    if (phy->spi_mode > 3u) {
        return ML_ERR_INVALID;
    }
    return ML_OK;
}

static uint32_t lane_mask(uint8_t lanes) {
    if (lanes >= 32u) {
        return 0xFFFFFFFFu;
    }
    return (1u << lanes) - 1u;
}

/* ---- ソフトウェア送信ポート ---- */

static bool soft_tx_clock_idle(const ml_soft_tx_t *tx) {
    if (tx->phy.iface == ML_IF_DVP8) {
        return false;
    }
    return (tx->phy.spi_mode & 2u) != 0u;
}

static void soft_tx_emit(ml_soft_tx_t *tx, uint32_t value, uint8_t lanes) {
    bool idle = soft_tx_clock_idle(tx);
    bool active = !idle;

    tx->hooks.write_lanes(tx->hooks.hw, value & lane_mask(lanes), lanes);
    tx->hooks.write_clock(tx->hooks.hw, active);
    tx->hooks.write_clock(tx->hooks.hw, idle);
}

static size_t soft_tx_write(void *ctx, const uint8_t *data, size_t len) {
    ml_soft_tx_t *tx = (ml_soft_tx_t *)ctx;
    uint8_t lanes;

    if (!tx || !data || len == 0u) {
        return 0;
    }
    lanes = iface_lanes(tx->phy.iface);
    if (lanes == 0u || !tx->hooks.write_lanes || !tx->hooks.write_clock) {
        return 0;
    }

    if (tx->phy.iface == ML_IF_DVP8) {
        if (!tx->burst_active) {
            if (tx->hooks.pulse_vsync) {
                tx->hooks.pulse_vsync(tx->hooks.hw);
            }
            if (tx->hooks.write_href) {
                tx->hooks.write_href(tx->hooks.hw, true);
            }
            tx->burst_active = true;
        }
        for (size_t i = 0; i < len; i++) {
            tx->hooks.write_lanes(tx->hooks.hw, data[i], 8u);
            tx->hooks.write_clock(tx->hooks.hw, true);
            tx->hooks.write_clock(tx->hooks.hw, false);
        }
        return len;
    }

    for (size_t i = 0; i < len; i++) {
        uint8_t b = data[i];

        switch (lanes) {
        case 16:
            if (!tx->has_pending_byte) {
                tx->pending_byte = b;
                tx->has_pending_byte = true;
            } else {
                uint32_t sym =
                    ((uint32_t)tx->pending_byte << 8) | (uint32_t)b;
                soft_tx_emit(tx, sym, 16u);
                tx->has_pending_byte = false;
            }
            break;
        case 8:
            soft_tx_emit(tx, b, 8u);
            break;
        case 4:
            soft_tx_emit(tx, (uint32_t)(b >> 4), 4u);
            soft_tx_emit(tx, (uint32_t)(b & 0x0Fu), 4u);
            break;
        case 2:
            soft_tx_emit(tx, (uint32_t)(b >> 6), 2u);
            soft_tx_emit(tx, (uint32_t)((b >> 4) & 0x03u), 2u);
            soft_tx_emit(tx, (uint32_t)((b >> 2) & 0x03u), 2u);
            soft_tx_emit(tx, (uint32_t)(b & 0x03u), 2u);
            break;
        case 1:
            for (int bit = 7; bit >= 0; bit--) {
                soft_tx_emit(tx, (uint32_t)((b >> bit) & 1u), 1u);
            }
            break;
        default:
            return i;
        }
    }
    return len;
}

static void soft_tx_flush(void *ctx) {
    ml_soft_tx_t *tx = (ml_soft_tx_t *)ctx;

    if (!tx) {
        return;
    }
    if (iface_lanes(tx->phy.iface) == 16u && tx->has_pending_byte) {
        soft_tx_emit(tx, (uint32_t)tx->pending_byte << 8, 16u);
        tx->has_pending_byte = false;
    }
    if (tx->phy.iface == ML_IF_DVP8 && tx->burst_active) {
        if (tx->hooks.write_href) {
            tx->hooks.write_href(tx->hooks.hw, false);
        }
        tx->burst_active = false;
    }
}

static uint32_t soft_tx_capabilities(void *ctx) {
    ml_soft_tx_t *tx = (ml_soft_tx_t *)ctx;
    return tx ? iface_caps(tx->phy.iface) : 0u;
}

static const ml_tx_driver_ops_t soft_tx_ops = {
    .write = soft_tx_write,
    .flush = soft_tx_flush,
    .poll = NULL,
    .busy = NULL,
    .capabilities = soft_tx_capabilities,
};

ml_status_t ml_soft_tx_init(ml_soft_tx_t *tx, const ml_phy_config_t *phy,
                            const ml_soft_tx_hooks_t *hooks) {
    ml_status_t st;

    if (!tx || !hooks || !hooks->write_lanes || !hooks->write_clock) {
        return ML_ERR_INVALID;
    }
    st = phy_validate(phy);
    if (st != ML_OK) {
        return st;
    }
    memset(tx, 0, sizeof(*tx));
    tx->phy = *phy;
    tx->hooks = *hooks;
    if (phy->iface == ML_IF_DVP8 && hooks->write_href) {
        hooks->write_href(hooks->hw, false);
    }
    hooks->write_clock(hooks->hw, soft_tx_clock_idle(tx));
    return ML_OK;
}

ml_tx_driver_t ml_soft_tx_driver(ml_soft_tx_t *tx) {
    ml_tx_driver_t drv;
    drv.ops = &soft_tx_ops;
    drv.ctx = tx;
    return drv;
}

/* ---- ソフトウェア受信ポート ---- */

static void soft_rx_push_symbol(ml_soft_rx_t *rx, uint32_t value) {
    rx->acc = (rx->acc << rx->lanes) | (value & lane_mask(rx->lanes));
    rx->nbits = (uint8_t)(rx->nbits + rx->lanes);
    while (rx->nbits >= 8u) {
        uint8_t b = (uint8_t)((rx->acc >> (rx->nbits - 8u)) & 0xFFu);
        rx->nbits = (uint8_t)(rx->nbits - 8u);
        if (!ml_ring_put(&rx->ring, b)) {
            rx->dropped_bytes++;
        }
    }
}

void ml_soft_rx_clock_isr(ml_soft_rx_t *rx) {
    uint32_t value;

    if (!rx || !rx->enabled || rx->lanes == 0u) {
        return;
    }
    if (rx->hooks.is_valid && !rx->hooks.is_valid(rx->hooks.hw)) {
        return;
    }
    if (!rx->hooks.read_lanes) {
        return;
    }
    value = rx->hooks.read_lanes(rx->hooks.hw, rx->lanes);
    soft_rx_push_symbol(rx, value);
}

void ml_soft_rx_reset(ml_soft_rx_t *rx) {
    if (!rx) {
        return;
    }
    rx->acc = 0;
    rx->nbits = 0;
}

static size_t soft_rx_read(void *ctx, uint8_t *dst, size_t max) {
    ml_soft_rx_t *rx = (ml_soft_rx_t *)ctx;
    if (!rx) {
        return 0;
    }
    return ml_ring_read(&rx->ring, dst, max);
}

static size_t soft_rx_free_space(void *ctx) {
    ml_soft_rx_t *rx = (ml_soft_rx_t *)ctx;
    return rx ? ml_ring_free(&rx->ring) : 0;
}

static size_t soft_rx_capacity(void *ctx) {
    ml_soft_rx_t *rx = (ml_soft_rx_t *)ctx;
    return rx ? ml_ring_capacity(&rx->ring) : 0;
}

static uint32_t soft_rx_capabilities(void *ctx) {
    ml_soft_rx_t *rx = (ml_soft_rx_t *)ctx;
    return rx ? iface_caps(rx->phy.iface) : 0u;
}

static const ml_rx_driver_ops_t soft_rx_ops = {
    .read = soft_rx_read,
    .free_space = soft_rx_free_space,
    .capacity = soft_rx_capacity,
    .poll = NULL,
    .capabilities = soft_rx_capabilities,
};

ml_status_t ml_soft_rx_init(ml_soft_rx_t *rx, const ml_phy_config_t *phy,
                            const ml_soft_rx_hooks_t *hooks, uint8_t *buf,
                            size_t buf_size) {
    ml_status_t st;
    uint8_t lanes;

    if (!rx || !hooks || !hooks->read_lanes || !buf) {
        return ML_ERR_INVALID;
    }
    st = phy_validate(phy);
    if (st != ML_OK) {
        return st;
    }
    lanes = iface_lanes(phy->iface);
    if (lanes == 0u) {
        return ML_ERR_INVALID;
    }
    memset(rx, 0, sizeof(*rx));
    if (!ml_ring_init(&rx->ring, buf, buf_size)) {
        return ML_ERR_INVALID;
    }
    rx->phy = *phy;
    rx->hooks = *hooks;
    rx->lanes = lanes;
    rx->enabled = true;
    return ML_OK;
}

ml_rx_driver_t ml_soft_rx_driver(ml_soft_rx_t *rx) {
    ml_rx_driver_t drv;
    drv.ops = &soft_rx_ops;
    drv.ctx = rx;
    return drv;
}

/* ---- ソフトウェアのフロー制御フック ---- */

static void soft_flow_set_ready(void *ctx, bool ready) {
    ml_soft_flow_hooks_t *hooks = (ml_soft_flow_hooks_t *)ctx;
    if (hooks && hooks->set_ready) {
        hooks->set_ready(hooks->hw, ready);
    }
}

static bool soft_flow_get_ready(void *ctx) {
    ml_soft_flow_hooks_t *hooks = (ml_soft_flow_hooks_t *)ctx;
    if (hooks && hooks->get_ready) {
        return hooks->get_ready(hooks->hw);
    }
    return true;
}

ml_flow_ops_t ml_soft_flow_ops(void) {
    ml_flow_ops_t ops;
    ops.set_rx_ready = soft_flow_set_ready;
    ops.get_tx_ready = soft_flow_get_ready;
    return ops;
}
