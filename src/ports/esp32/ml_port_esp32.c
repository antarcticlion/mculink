#include "mculink/ml_port_esp32.h"

#include <string.h>

#include "esp_err.h"

static bool esp32_phy_valid(const ml_phy_config_t *phy) {
    if (!phy) {
        return false;
    }
    if (phy->iface != ML_IF_SPI_X1) {
        return false;
    }
    if (phy->spi_mode > 3u || phy->clock_hz == 0u) {
        return false;
    }
    return true;
}

/* ---- TX master ---- */

static size_t esp32_tx_write(void *vctx, const uint8_t *data, size_t len) {
    ml_esp32_tx_t *ctx = (ml_esp32_tx_t *)vctx;
    if (!ctx || !ctx->initialized || !data) {
        return 0;
    }
    return ml_ring_write(&ctx->ring, data, len);
}

static void esp32_tx_flush(void *vctx) {
    (void)vctx;
}

static void esp32_tx_poll(void *vctx) {
    ml_esp32_tx_t *ctx = (ml_esp32_tx_t *)vctx;
    spi_transaction_t *done = NULL;
    size_t n = 0;
    uint8_t b;

    if (!ctx || !ctx->initialized) {
        return;
    }
    if (ctx->in_flight) {
        esp_err_t err = spi_device_get_trans_result(ctx->dev, &done, 0);
        if (err == ESP_OK) {
            ctx->in_flight = false;
        } else if (err == ESP_ERR_TIMEOUT) {
            return;
        } else {
            ctx->in_flight = false;
        }
    }
    if (ctx->in_flight) {
        return;
    }
    while (n < ML_ESP32_TX_BUF_BYTES && ml_ring_get(&ctx->ring, &b)) {
        ctx->tx_buf[n++] = b;
    }
    if (n > 0u) {
        memset(&ctx->trans, 0, sizeof(ctx->trans));
        ctx->trans.length = n * 8u;
        ctx->trans.tx_buffer = ctx->tx_buf;
        if (spi_device_queue_trans(ctx->dev, &ctx->trans, 0) == ESP_OK) {
            ctx->in_flight = true;
        } else {
            ctx->dropped_bytes += (uint32_t)n;
        }
    }
}

static bool esp32_tx_busy(void *vctx) {
    ml_esp32_tx_t *ctx = (ml_esp32_tx_t *)vctx;
    if (!ctx || !ctx->initialized) {
        return false;
    }
    return ctx->in_flight || ml_ring_used(&ctx->ring) > 0u;
}

static uint32_t esp32_tx_capabilities(void *vctx) {
    ml_esp32_tx_t *ctx = (ml_esp32_tx_t *)vctx;
    return ctx ? ML_CAP_SPI_X1 : 0u;
}

static const ml_tx_driver_ops_t esp32_tx_ops = {
    .write = esp32_tx_write,
    .flush = esp32_tx_flush,
    .poll = esp32_tx_poll,
    .busy = esp32_tx_busy,
    .capabilities = esp32_tx_capabilities,
};

ml_status_t ml_esp32_tx_init(ml_esp32_tx_t *ctx,
                             const ml_esp32_tx_cfg_t *cfg) {
    spi_bus_config_t buscfg;
    spi_device_interface_config_t devcfg;

    if (!ctx || !cfg || !cfg->buf || cfg->buf_size < 2u ||
        !esp32_phy_valid(&cfg->phy)) {
        return ML_ERR_INVALID;
    }
    memset(ctx, 0, sizeof(*ctx));
    ctx->host = cfg->host;
    ctx->phy = cfg->phy;
    if (!ml_ring_init(&ctx->ring, cfg->buf, cfg->buf_size)) {
        return ML_ERR_INVALID;
    }

    memset(&buscfg, 0, sizeof(buscfg));
    buscfg.mosi_io_num = cfg->mosi_io_num;
    buscfg.miso_io_num = cfg->miso_io_num;
    buscfg.sclk_io_num = cfg->sck_io_num;
    buscfg.quadwp_io_num = -1;
    buscfg.quadhd_io_num = -1;
    buscfg.max_transfer_sz = ML_ESP32_TX_BUF_BYTES;

    if (spi_bus_initialize(cfg->host, &buscfg, cfg->dma_chan) != ESP_OK) {
        return ML_ERR_IO;
    }

    memset(&devcfg, 0, sizeof(devcfg));
    devcfg.clock_speed_hz = (int)cfg->phy.clock_hz;
    devcfg.mode = (uint8_t)cfg->phy.spi_mode;
    devcfg.spics_io_num = cfg->cs_io_num;
    devcfg.queue_size = 1;

    if (spi_bus_add_device(cfg->host, &devcfg, &ctx->dev) != ESP_OK) {
        spi_bus_free(cfg->host);
        return ML_ERR_IO;
    }
    ctx->initialized = true;
    return ML_OK;
}

void ml_esp32_tx_deinit(ml_esp32_tx_t *ctx) {
    if (!ctx || !ctx->initialized) {
        return;
    }
    if (ctx->in_flight) {
        spi_transaction_t *done = NULL;
        for (int i = 0; i < 1000 && ctx->in_flight; i++) {
            if (spi_device_get_trans_result(ctx->dev, &done, 0) == ESP_OK) {
                ctx->in_flight = false;
            }
        }
    }
    spi_bus_remove_device(ctx->dev);
    spi_bus_free(ctx->host);
    ctx->initialized = false;
}

ml_tx_driver_t ml_esp32_tx_driver(ml_esp32_tx_t *ctx) {
    ml_tx_driver_t drv;
    drv.ops = &esp32_tx_ops;
    drv.ctx = ctx;
    return drv;
}

/* ---- RX slave ---- */

static bool esp32_rx_queue(ml_esp32_rx_t *ctx) {
    memset(&ctx->trans, 0, sizeof(ctx->trans));
    ctx->trans.length = (size_t)ML_ESP32_RX_BUF_BYTES * 8u;
    ctx->trans.rx_buffer = ctx->rx_buf;
    if (spi_slave_queue_trans(ctx->host, &ctx->trans, 0) == ESP_OK) {
        ctx->in_flight = true;
        return true;
    }
    return false;
}

static void esp32_rx_poll(void *vctx) {
    ml_esp32_rx_t *ctx = (ml_esp32_rx_t *)vctx;
    spi_slave_transaction_t *done = NULL;

    if (!ctx || !ctx->initialized) {
        return;
    }
    if (!ctx->in_flight) {
        (void)esp32_rx_queue(ctx);
        return;
    }
    {
        esp_err_t err = spi_slave_get_trans_result(ctx->host, &done, 0);
        if (err == ESP_ERR_TIMEOUT) {
            return;
        }
        ctx->in_flight = false;
        if (err == ESP_OK && done) {
            size_t bits = done->trans_len;
            size_t nbytes = (bits + 7u) / 8u;
            if (nbytes > ML_ESP32_RX_BUF_BYTES) {
                nbytes = ML_ESP32_RX_BUF_BYTES;
            }
            for (size_t i = 0; i < nbytes; i++) {
                if (!ml_ring_put(&ctx->bytes, ctx->rx_buf[i])) {
                    ctx->dropped_bytes++;
                }
            }
        }
        (void)esp32_rx_queue(ctx);
    }
}

static size_t esp32_rx_read(void *vctx, uint8_t *dst, size_t max) {
    ml_esp32_rx_t *ctx = (ml_esp32_rx_t *)vctx;
    if (!ctx || !ctx->initialized) {
        return 0;
    }
    return ml_ring_read(&ctx->bytes, dst, max);
}

static size_t esp32_rx_free_space(void *vctx) {
    ml_esp32_rx_t *ctx = (ml_esp32_rx_t *)vctx;
    return (ctx && ctx->initialized) ? ml_ring_free(&ctx->bytes) : 0u;
}

static size_t esp32_rx_capacity(void *vctx) {
    ml_esp32_rx_t *ctx = (ml_esp32_rx_t *)vctx;
    return (ctx && ctx->initialized) ? ml_ring_capacity(&ctx->bytes) : 0u;
}

static uint32_t esp32_rx_capabilities(void *vctx) {
    ml_esp32_rx_t *ctx = (ml_esp32_rx_t *)vctx;
    return ctx ? ML_CAP_SPI_X1 : 0u;
}

static const ml_rx_driver_ops_t esp32_rx_ops = {
    .read = esp32_rx_read,
    .free_space = esp32_rx_free_space,
    .capacity = esp32_rx_capacity,
    .poll = esp32_rx_poll,
    .capabilities = esp32_rx_capabilities,
};

ml_status_t ml_esp32_rx_init(ml_esp32_rx_t *ctx,
                             const ml_esp32_rx_cfg_t *cfg) {
    spi_bus_config_t buscfg;
    spi_slave_interface_config_t slvcfg;

    if (!ctx || !cfg || !cfg->buf || cfg->buf_size < 2u ||
        !esp32_phy_valid(&cfg->phy) || cfg->cs_io_num < 0) {
        return ML_ERR_INVALID;
    }
    memset(ctx, 0, sizeof(*ctx));
    ctx->host = cfg->host;
    ctx->phy = cfg->phy;
    if (!ml_ring_init(&ctx->bytes, cfg->buf, cfg->buf_size)) {
        return ML_ERR_INVALID;
    }

    memset(&buscfg, 0, sizeof(buscfg));
    buscfg.mosi_io_num = cfg->mosi_io_num;
    buscfg.miso_io_num = cfg->miso_io_num;
    buscfg.sclk_io_num = cfg->sck_io_num;
    buscfg.quadwp_io_num = -1;
    buscfg.quadhd_io_num = -1;
    buscfg.max_transfer_sz = ML_ESP32_RX_BUF_BYTES;

    memset(&slvcfg, 0, sizeof(slvcfg));
    slvcfg.mode = (uint8_t)cfg->phy.spi_mode;
    slvcfg.spics_io_num = cfg->cs_io_num;
    slvcfg.queue_size = 1;

    if (spi_slave_initialize(cfg->host, &buscfg, &slvcfg, cfg->dma_chan) !=
        ESP_OK) {
        return ML_ERR_IO;
    }
    ctx->initialized = true;
    if (!esp32_rx_queue(ctx)) {
        spi_slave_free(cfg->host);
        ctx->initialized = false;
        return ML_ERR_IO;
    }
    return ML_OK;
}

void ml_esp32_rx_deinit(ml_esp32_rx_t *ctx) {
    if (!ctx || !ctx->initialized) {
        return;
    }
    if (ctx->in_flight) {
        spi_slave_transaction_t *done = NULL;
        for (int i = 0; i < 1000 && ctx->in_flight; i++) {
            if (spi_slave_get_trans_result(ctx->host, &done, 0) == ESP_OK) {
                ctx->in_flight = false;
            }
        }
    }
    spi_slave_free(ctx->host);
    ctx->initialized = false;
}

ml_rx_driver_t ml_esp32_rx_driver(ml_esp32_rx_t *ctx) {
    ml_rx_driver_t drv;
    drv.ops = &esp32_rx_ops;
    drv.ctx = ctx;
    return drv;
}
