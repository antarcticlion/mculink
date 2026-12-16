#include "mculink/ml_port_luckfox.h"

#include <errno.h>
#include <fcntl.h>
#include <linux/spi/spidev.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

static bool luckfox_phy_valid(const ml_phy_config_t *phy) {
    if (!phy) {
        return false;
    }
    if (phy->iface != ML_IF_SPI_X1) {
        return false;
    }
    if (phy->word_bits != 0u && phy->word_bits != 8u) {
        return false;
    }
    if (phy->spi_mode > 3u || phy->clock_hz == 0u) {
        return false;
    }
    return true;
}

static ml_status_t luckfox_open_spi(const char *path,
                                    const ml_phy_config_t *phy, int *out_fd) {
    int fd;
    uint8_t mode = (uint8_t)phy->spi_mode;
    uint8_t bits = 8u;
    uint32_t speed = phy->clock_hz;

    if (!path) {
        return ML_ERR_INVALID;
    }
    fd = open(path, O_RDWR);
    if (fd < 0) {
        return ML_ERR_IO;
    }
    if (ioctl(fd, SPI_IOC_WR_MODE, &mode) < 0 ||
        ioctl(fd, SPI_IOC_WR_BITS_PER_WORD, &bits) < 0 ||
        ioctl(fd, SPI_IOC_WR_MAX_SPEED_HZ, &speed) < 0) {
        close(fd);
        return ML_ERR_IO;
    }
    *out_fd = fd;
    return ML_OK;
}

/* ---- TX master ---- */

static size_t luckfox_tx_write(void *vctx, const uint8_t *data, size_t len) {
    ml_luckfox_tx_t *ctx = (ml_luckfox_tx_t *)vctx;
    struct spi_ioc_transfer tr;
    uint32_t send_len;
    int ret;

    if (!ctx || !ctx->initialized || !data || len == 0u) {
        return 0;
    }
    /* 1 回の ioctl を 4KB 以下に抑える。残りはコアが次の poll で再呼び出しする。 */
    send_len = (len > 4096u) ? 4096u : (uint32_t)len;
    memset(&tr, 0, sizeof(tr));
    tr.tx_buf = (uintptr_t)data;
    tr.rx_buf = 0;
    tr.len = send_len;
    tr.speed_hz = ctx->phy.clock_hz;
    tr.bits_per_word = 8u;

    ret = ioctl(ctx->fd, SPI_IOC_MESSAGE(1), &tr);
    if (ret < 0) {
        return 0;
    }
    if (ret == 0) {
        return send_len;
    }
    return ((size_t)ret > len) ? len : (size_t)ret;
}

static void luckfox_tx_flush(void *vctx) {
    (void)vctx;
}

static bool luckfox_tx_busy(void *vctx) {
    (void)vctx;
    return false;
}

static uint32_t luckfox_tx_capabilities(void *vctx) {
    ml_luckfox_tx_t *ctx = (ml_luckfox_tx_t *)vctx;
    return (ctx && ctx->initialized) ? ML_CAP_SPI_X1 : 0u;
}

static const ml_tx_driver_ops_t luckfox_tx_ops = {
    .write = luckfox_tx_write,
    .flush = luckfox_tx_flush,
    .poll = NULL,
    .busy = luckfox_tx_busy,
    .capabilities = luckfox_tx_capabilities,
};

ml_status_t ml_luckfox_tx_init(ml_luckfox_tx_t *ctx,
                               const ml_luckfox_tx_cfg_t *cfg) {
    ml_status_t st;
    int fd = -1;

    if (!ctx || !cfg || !luckfox_phy_valid(&cfg->phy)) {
        return ML_ERR_INVALID;
    }
    st = luckfox_open_spi(cfg->spidev_path, &cfg->phy, &fd);
    if (st != ML_OK) {
        return st;
    }
    memset(ctx, 0, sizeof(*ctx));
    ctx->fd = fd;
    ctx->phy = cfg->phy;
    ctx->initialized = true;
    return ML_OK;
}

void ml_luckfox_tx_deinit(ml_luckfox_tx_t *ctx) {
    if (!ctx || !ctx->initialized) {
        return;
    }
    close(ctx->fd);
    ctx->fd = -1;
    ctx->initialized = false;
}

ml_tx_driver_t ml_luckfox_tx_driver(ml_luckfox_tx_t *ctx) {
    ml_tx_driver_t drv;
    drv.ops = &luckfox_tx_ops;
    drv.ctx = ctx;
    return drv;
}

/* ---- RX slave（バックグラウンドスレッド） ---- */

typedef struct {
    int fd;
    ml_ring_t *ring;
    uint32_t speed_hz;
    size_t chunk_bytes;
    volatile int run;
    pthread_t thread;
    unsigned long dropped_bytes;
} luckfox_rx_priv_t;

static void luckfox_rx_sleep_brief(void) {
    struct timespec ts;
    ts.tv_sec = 0;
    ts.tv_nsec = 1000000L; /* 1ms */
    (void)nanosleep(&ts, NULL);
}

static void *luckfox_rx_thread(void *arg) {
    luckfox_rx_priv_t *priv = (luckfox_rx_priv_t *)arg;
    uint8_t *buf;
    uint8_t *zero;

    buf = (uint8_t *)malloc(priv->chunk_bytes);
    zero = (uint8_t *)calloc(1, priv->chunk_bytes);
    if (!buf || !zero) {
        free(buf);
        free(zero);
        return NULL;
    }
    while (priv->run) {
        struct spi_ioc_transfer tr;
        int ret;

        memset(&tr, 0, sizeof(tr));
        tr.tx_buf = (uintptr_t)zero;
        tr.rx_buf = (uintptr_t)buf;
        tr.len = (uint32_t)priv->chunk_bytes;
        tr.speed_hz = priv->speed_hz;
        tr.bits_per_word = 8u;

        ret = ioctl(priv->fd, SPI_IOC_MESSAGE(1), &tr);
        if (ret > 0) {
            size_t n = (size_t)ret;
            if (n > priv->chunk_bytes) {
                n = priv->chunk_bytes;
            }
            for (size_t i = 0; i < n; i++) {
                if (!ml_ring_put(priv->ring, buf[i])) {
                    priv->dropped_bytes++;
                }
            }
        } else if (ret < 0 && errno == EINTR) {
            continue;
        } else {
            luckfox_rx_sleep_brief();
        }
    }
    free(buf);
    free(zero);
    return NULL;
}

static void luckfox_rx_poll(void *vctx) {
    (void)vctx; /* スレッドが受信してリングへ入れる */
}

static size_t luckfox_rx_read(void *vctx, uint8_t *dst, size_t max) {
    ml_luckfox_rx_t *ctx = (ml_luckfox_rx_t *)vctx;
    if (!ctx || !ctx->initialized) {
        return 0;
    }
    return ml_ring_read(&ctx->bytes, dst, max);
}

static size_t luckfox_rx_free_space(void *vctx) {
    ml_luckfox_rx_t *ctx = (ml_luckfox_rx_t *)vctx;
    return (ctx && ctx->initialized) ? ml_ring_free(&ctx->bytes) : 0u;
}

static size_t luckfox_rx_capacity(void *vctx) {
    ml_luckfox_rx_t *ctx = (ml_luckfox_rx_t *)vctx;
    return (ctx && ctx->initialized) ? ml_ring_capacity(&ctx->bytes) : 0u;
}

static uint32_t luckfox_rx_capabilities(void *vctx) {
    ml_luckfox_rx_t *ctx = (ml_luckfox_rx_t *)vctx;
    return (ctx && ctx->initialized) ? ML_CAP_SPI_X1 : 0u;
}

static const ml_rx_driver_ops_t luckfox_rx_ops = {
    .read = luckfox_rx_read,
    .free_space = luckfox_rx_free_space,
    .capacity = luckfox_rx_capacity,
    .poll = luckfox_rx_poll,
    .capabilities = luckfox_rx_capabilities,
};

ml_status_t ml_luckfox_rx_init(ml_luckfox_rx_t *ctx,
                               const ml_luckfox_rx_cfg_t *cfg) {
    luckfox_rx_priv_t *priv;
    ml_status_t st;
    int fd = -1;
    size_t chunk;

    if (!ctx || !cfg || !cfg->buf || cfg->buf_size < 2u ||
        !luckfox_phy_valid(&cfg->phy)) {
        return ML_ERR_INVALID;
    }
    st = luckfox_open_spi(cfg->spidev_path, &cfg->phy, &fd);
    if (st != ML_OK) {
        return st;
    }
    chunk = cfg->chunk_bytes ? cfg->chunk_bytes : ML_LUCKFOX_RX_CHUNK_BYTES;
    priv = (luckfox_rx_priv_t *)calloc(1, sizeof(*priv));
    if (!priv) {
        close(fd);
        return ML_ERR_NOMEM;
    }

    memset(ctx, 0, sizeof(*ctx));
    ctx->fd = fd;
    ctx->phy = cfg->phy;
    if (!ml_ring_init(&ctx->bytes, cfg->buf, cfg->buf_size)) {
        free(priv);
        close(fd);
        return ML_ERR_INVALID;
    }
    priv->fd = fd;
    priv->ring = &ctx->bytes;
    priv->speed_hz = cfg->phy.clock_hz;
    priv->chunk_bytes = chunk;
    priv->run = 1;
    if (pthread_create(&priv->thread, NULL, luckfox_rx_thread, priv) != 0) {
        free(priv);
        close(fd);
        return ML_ERR_IO;
    }
    ctx->impl = priv;
    ctx->initialized = true;
    return ML_OK;
}

void ml_luckfox_rx_deinit(ml_luckfox_rx_t *ctx) {
    luckfox_rx_priv_t *priv;

    if (!ctx || !ctx->initialized) {
        return;
    }
    priv = (luckfox_rx_priv_t *)ctx->impl;
    if (priv) {
        priv->run = 0;
        (void)pthread_cancel(priv->thread);
        if (ctx->fd >= 0) {
            close(ctx->fd);
            ctx->fd = -1;
        }
        (void)pthread_join(priv->thread, NULL);
        free(priv);
        ctx->impl = NULL;
    }
    if (ctx->fd >= 0) {
        close(ctx->fd);
        ctx->fd = -1;
    }
    ctx->initialized = false;
}

ml_rx_driver_t ml_luckfox_rx_driver(ml_luckfox_rx_t *ctx) {
    ml_rx_driver_t drv;
    drv.ops = &luckfox_rx_ops;
    drv.ctx = ctx;
    return drv;
}
