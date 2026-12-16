#include "mculink/ml_link.h"

#include <string.h>

#include "mculink/ml_config.h"
#include "mculink/ml_crc32.h"

enum {
    ML_CTRL_HELLO = 1u << 0,
    ML_CTRL_HELLO_ACK = 1u << 1,
    ML_CTRL_PING = 1u << 2,
    ML_CTRL_PONG = 1u << 3
};

static bool time_reached(uint32_t now, uint32_t deadline) {
    return (int32_t)(now - deadline) >= 0;
}

/* 送信リングの空きから、アプリが積める最大ペイロード長を逆算する。
 * フレームは最悪で全バイトが 2 倍に膨らむので、その上限で見る。 */
static size_t max_payload_for_free(size_t free_bytes) {
    size_t app_free;
    size_t min_wire;

    if (free_bytes <= ML_TX_CTRL_RESERVE) {
        return 0;
    }
    app_free = free_bytes - ML_TX_CTRL_RESERVE;
    min_wire = 2u + 2u * ML_FRAME_OVERHEAD;
    if (app_free < min_wire) {
        return 0;
    }
    return ((app_free - 2u) / 2u) - ML_FRAME_OVERHEAD;
}

static void link_set_state(ml_link_t *link, ml_link_state_t state) {
    if (link->state == state) {
        return;
    }
    link->state = state;
    if (link->cfg.on_state) {
        link->cfg.on_state(link->cfg.user, state);
    }
}

static uint16_t link_flow_features(const ml_link_t *link) {
    return (link->cfg.flow_ops != NULL) ? (uint16_t)ML_FEAT_HW_FLOW : 0u;
}

static void link_make_hello_payload(const ml_link_t *link,
                                    uint8_t payload[ML_HELLO_PAYLOAD_SIZE]) {
    uint16_t features = link_flow_features(link);

    payload[0] = ML_HELLO_MAGIC0;
    payload[1] = ML_HELLO_MAGIC1;
    payload[2] = (uint8_t)ML_PROTOCOL_VERSION;
    payload[3] = 0;
    payload[4] = (uint8_t)(link->local_mtu & 0xFFu);
    payload[5] = (uint8_t)((link->local_mtu >> 8) & 0xFFu);
    payload[6] = (uint8_t)(features & 0xFFu);
    payload[7] = (uint8_t)((features >> 8) & 0xFFu);
}

static void link_handle_frame(ml_link_t *link) {
    const uint8_t *body = link->parser.buf;
    size_t body_len = link->parser.len;
    ml_frame_hdr_t hdr;
    uint32_t stored_crc;
    uint32_t calc_crc;
    const uint8_t *payload;
    size_t payload_len;

    if (!body || body_len < ML_FRAME_OVERHEAD) {
        link->stats.rx_format_errors++;
        return;
    }
    if (!ml_frame_header_decode(body, body_len, &hdr)) {
        link->stats.rx_format_errors++;
        return;
    }
    if (hdr.version != ML_PROTOCOL_VERSION) {
        link->stats.rx_protocol_errors++;
        return;
    }
    if ((size_t)hdr.len + ML_FRAME_OVERHEAD != body_len) {
        link->stats.rx_format_errors++;
        return;
    }
    if ((size_t)hdr.len > ML_MAX_PAYLOAD ||
        (size_t)hdr.len > link->local_mtu) {
        link->stats.rx_overflow_errors++;
        return;
    }

    stored_crc = (uint32_t)body[body_len - 4u] |
                 ((uint32_t)body[body_len - 3u] << 8) |
                 ((uint32_t)body[body_len - 2u] << 16) |
                 ((uint32_t)body[body_len - 1u] << 24);
    calc_crc = ml_crc32(body, body_len - ML_CRC_SIZE);
    if (stored_crc != calc_crc) {
        link->stats.rx_crc_errors++;
        return;
    }

    payload = body + ML_HEADER_SIZE;
    payload_len = hdr.len;
    link->stats.rx_frames++;
    link->last_rx_ms = link->now_ms;

    switch (hdr.type) {
    case ML_FRAME_HELLO:
    case ML_FRAME_HELLO_ACK: {
        uint16_t peer_mtu;
        uint16_t peer_features;

        link->stats.rx_ctrl_frames++;
        if (payload_len < ML_HELLO_PAYLOAD_SIZE ||
            payload[0] != ML_HELLO_MAGIC0 ||
            payload[1] != ML_HELLO_MAGIC1 ||
            payload[2] != (uint8_t)ML_PROTOCOL_VERSION) {
            link->stats.rx_protocol_errors++;
            return;
        }
        peer_mtu = (uint16_t)((uint16_t)payload[4] |
                              ((uint16_t)payload[5] << 8));
        peer_features = (uint16_t)((uint16_t)payload[6] |
                                   ((uint16_t)payload[7] << 8));
        if (peer_mtu == 0u) {
            link->stats.rx_protocol_errors++;
            return;
        }
        if (peer_mtu > (uint16_t)ML_MAX_PAYLOAD) {
            peer_mtu = (uint16_t)ML_MAX_PAYLOAD;
        }
        link->peer_mtu = peer_mtu;
        link->peer_features = peer_features;
        link->peer_seen = true;
        link->active_mtu =
            (link->local_mtu < peer_mtu) ? link->local_mtu : peer_mtu;
        if (hdr.type == ML_FRAME_HELLO) {
            link->ctrl_pending |= ML_CTRL_HELLO_ACK;
        }
        if (link->state != ML_LINK_UP) {
            if (link->cfg.keepalive_ms > 0u) {
                link->keepalive_next_ms =
                    link->now_ms + link->cfg.keepalive_ms;
            }
            link_set_state(link, ML_LINK_UP);
        }
        return;
    }
    case ML_FRAME_PING:
        link->stats.rx_ctrl_frames++;
        link->ctrl_pending |= ML_CTRL_PONG;
        return;
    case ML_FRAME_PONG:
        link->stats.rx_ctrl_frames++;
        return;
    case ML_FRAME_DATA: {
        ml_rx_meta_t meta;

        if (link->state != ML_LINK_UP) {
            link->stats.rx_protocol_errors++;
            return;
        }
        if (payload_len > link->active_mtu) {
            link->stats.rx_protocol_errors++;
            link->stats.rx_data_dropped++;
            return;
        }
        if (link->rx_seq_seen) {
            if (hdr.seq != (uint8_t)(link->rx_last_seq + 1u)) {
                link->stats.rx_seq_gaps++;
            }
        }
        link->rx_seq_seen = true;
        link->rx_last_seq = hdr.seq;
        link->rx_last_ack = hdr.seq;
        link->stats.rx_data_frames++;
        if (link->cfg.on_data) {
            meta.flags = hdr.flags;
            meta.seq = hdr.seq;
            meta.ack = hdr.ack;
            meta.rx_time_ms = link->now_ms;
            link->cfg.on_data(link->cfg.user, payload, payload_len, &meta);
        } else {
            link->stats.rx_data_dropped++;
        }
        return;
    }
    default:
        link->stats.rx_protocol_errors++;
        return;
    }
}

static void link_drain_rx(ml_link_t *link) {
    uint8_t chunk[ML_RX_POLL_CHUNK];
    size_t budget = ML_RX_POLL_BUDGET;

    if (!link->cfg.rx || !link->cfg.rx->ops->read) {
        return;
    }
    while (budget > 0u) {
        size_t want = (budget < sizeof(chunk)) ? budget : sizeof(chunk);
        size_t got = link->cfg.rx->ops->read(link->cfg.rx->ctx, chunk, want);

        if (got == 0u) {
            break;
        }
        if (got > want) {
            got = want;
        }
        link->stats.rx_bytes += (uint32_t)got;
        for (size_t i = 0; i < got; i++) {
            ml_parse_result_t res =
                ml_parser_feed(&link->parser, chunk[i]);
            if (res == ML_PARSE_FRAME) {
                link_handle_frame(link);
            } else if (res == ML_PARSE_ERROR) {
                link->stats.rx_format_errors++;
            }
        }
        budget -= got;
    }
}

static void link_update_flow(ml_link_t *link) {
    const ml_flow_ops_t *ops = link->cfg.flow_ops;

    if (!ops) {
        return;
    }
    if (link->flow_thresholds_valid && link->cfg.rx &&
        link->cfg.rx->ops->free_space) {
        size_t free_bytes = link->cfg.rx->ops->free_space(link->cfg.rx->ctx);
        if (link->local_rx_ready) {
            if (free_bytes <= link->flow_low) {
                link->local_rx_ready = false;
            }
        } else {
            if (free_bytes >= link->flow_high) {
                link->local_rx_ready = true;
            }
        }
    } else {
        link->local_rx_ready = true;
    }
    if (ops->set_rx_ready &&
        (!link->flow_output_valid ||
         link->flow_output_ready != link->local_rx_ready)) {
        ops->set_rx_ready(link->cfg.flow_ctx, link->local_rx_ready);
        link->flow_output_ready = link->local_rx_ready;
        link->flow_output_valid = true;
    }
}

static bool link_tx_flow_allows(const ml_link_t *link) {
    if (!link->cfg.flow_ops || !link->cfg.flow_ops->get_tx_ready) {
        return true;
    }
    return link->cfg.flow_ops->get_tx_ready(link->cfg.flow_ctx);
}

static void link_encode_controls(ml_link_t *link, uint32_t now_ms) {
    static const struct {
        uint32_t bit;
        uint8_t type;
    } order[] = {
        {ML_CTRL_HELLO_ACK, ML_FRAME_HELLO_ACK},
        {ML_CTRL_PONG, ML_FRAME_PONG},
        {ML_CTRL_HELLO, ML_FRAME_HELLO},
        {ML_CTRL_PING, ML_FRAME_PING},
    };
    uint8_t hello_payload[ML_HELLO_PAYLOAD_SIZE];

    for (size_t i = 0; i < (sizeof(order) / sizeof(order[0])); i++) {
        const uint8_t *send_payload = NULL;
        size_t send_len = 0;
        size_t need;
        ml_status_t st;

        if ((link->ctrl_pending & order[i].bit) == 0u) {
            continue;
        }
        if (order[i].type == ML_FRAME_HELLO ||
            order[i].type == ML_FRAME_HELLO_ACK) {
            link_make_hello_payload(link, hello_payload);
            send_payload = hello_payload;
            send_len = ML_HELLO_PAYLOAD_SIZE;
        }
        need = ml_frame_wire_max_size(send_len);
        if (ml_ring_free(&link->tx_ring) < need) {
            continue;
        }
        st = ml_frame_encode_ring(&link->tx_ring, order[i].type, 0,
                                  link->tx_seq, link->rx_last_ack,
                                  send_payload, send_len);
        if (st != ML_OK) {
            continue;
        }
        link->ctrl_pending &= ~order[i].bit;
        link->stats.tx_frames++;
        link->stats.tx_ctrl_frames++;
        if (order[i].type == ML_FRAME_HELLO) {
            link->hello_next_ms = now_ms + link->cfg.hello_interval_ms;
        } else if (order[i].type == ML_FRAME_PING) {
            link->keepalive_next_ms = now_ms + link->cfg.keepalive_ms;
        }
    }
}

static void link_drain_tx(ml_link_t *link) {
    bool flow_ok;
    size_t moved = 0;

    if (!link->cfg.tx || !link->cfg.tx->ops->write) {
        return;
    }
    if (ml_ring_used(&link->tx_ring) == 0u && link->tx_flush_pending) {
        if (link->cfg.tx->ops->flush) {
            link->cfg.tx->ops->flush(link->cfg.tx->ctx);
        }
        link->tx_flush_pending = false;
    }

    flow_ok = link_tx_flow_allows(link);
    if (!flow_ok) {
        link->stats.flow_stalls++;
        return;
    }

    while (moved < ML_TX_POLL_BUDGET) {
        const uint8_t *ptr = NULL;
        size_t contig;
        size_t accepted;

        if (ml_ring_used(&link->tx_ring) == 0u) {
            break;
        }
        contig = ml_ring_peek(&link->tx_ring, &ptr);
        if (contig == 0u || !ptr) {
            break;
        }
        accepted =
            link->cfg.tx->ops->write(link->cfg.tx->ctx, ptr, contig);
        if (accepted == 0u) {
            break;
        }
        if (accepted > contig) {
            accepted = contig;
        }
        ml_ring_consume(&link->tx_ring, accepted);
        link->stats.tx_bytes += (uint32_t)accepted;
        link->tx_flush_pending = true;
        moved += accepted;
    }

    if (ml_ring_used(&link->tx_ring) == 0u && link->tx_flush_pending) {
        if (link->cfg.tx->ops->flush) {
            link->cfg.tx->ops->flush(link->cfg.tx->ctx);
        }
        link->tx_flush_pending = false;
    }
}

ml_status_t ml_link_init(ml_link_t *link, const ml_link_config_t *cfg) {
    size_t mtu;
    size_t rx_payload_cap;
    size_t tx_payload_cap;
    size_t ring_free;

    if (!link || !cfg) {
        return ML_ERR_INVALID;
    }
    if (!cfg->tx || !cfg->tx->ops || !cfg->tx->ops->write) {
        return ML_ERR_INVALID;
    }
    if (!cfg->rx || !cfg->rx->ops || !cfg->rx->ops->read) {
        return ML_ERR_INVALID;
    }
    if (!cfg->tx_buf || !cfg->rx_frame_buf) {
        return ML_ERR_INVALID;
    }

    memset(link, 0, sizeof(*link));
    link->cfg = *cfg;
    if (link->cfg.hello_interval_ms == 0u) {
        link->cfg.hello_interval_ms = 20u;
    }

    if (!ml_ring_init(&link->tx_ring, cfg->tx_buf, cfg->tx_buf_size)) {
        return ML_ERR_INVALID;
    }
    if (cfg->rx_frame_buf_size <
        ML_FRAME_OVERHEAD + ML_HELLO_PAYLOAD_SIZE) {
        return ML_ERR_NOMEM;
    }
    ml_parser_init(&link->parser, cfg->rx_frame_buf, cfg->rx_frame_buf_size);

    rx_payload_cap = cfg->rx_frame_buf_size - ML_FRAME_OVERHEAD;
    ring_free = ml_ring_free(&link->tx_ring);
    tx_payload_cap = max_payload_for_free(ring_free);

    mtu = ML_MAX_PAYLOAD;
    if (mtu > 0xFFFFu) {
        mtu = 0xFFFFu;
    }
    if (cfg->max_payload != 0u && (size_t)cfg->max_payload < mtu) {
        mtu = (size_t)cfg->max_payload;
    }
    if (rx_payload_cap < mtu) {
        mtu = rx_payload_cap;
    }
    if (tx_payload_cap < mtu) {
        mtu = tx_payload_cap;
    }
    if (mtu == 0u) {
        return ML_ERR_NOMEM;
    }
    link->local_mtu = (uint16_t)mtu;

    if (cfg->flow_ops && cfg->rx->ops->capacity &&
        cfg->rx->ops->free_space) {
        size_t capacity = cfg->rx->ops->capacity(cfg->rx->ctx);
        if (capacity >= 2u) {
            size_t low = cfg->flow_pause_below;
            size_t high = cfg->flow_resume_above;

            if (low == 0u && high == 0u) {
                low = capacity / 8u;
                high = capacity / 4u;
            } else if (low == 0u) {
                low = high / 2u;
            } else if (high == 0u) {
                high = low + ((capacity > low) ? ((capacity - low) / 2u) : 0u);
            }
            if (low < 1u) {
                low = 1u;
            }
            if (low > capacity - 1u) {
                low = capacity - 1u;
            }
            if (high <= low) {
                high = low + 1u;
            }
            if (high > capacity) {
                high = capacity;
            }
            link->flow_low = low;
            link->flow_high = high;
            link->flow_thresholds_valid = true;
        }
    }
    link->local_rx_ready = true;
    link->state = ML_LINK_STOPPED;
    return ML_OK;
}

void ml_link_start(ml_link_t *link, uint32_t now_ms) {
    if (!link) {
        return;
    }
    link->started = true;
    link->now_ms = now_ms;
    link->hello_next_ms = now_ms;
    link->keepalive_next_ms = now_ms;
    link->last_rx_ms = now_ms;
    link->ctrl_pending = ML_CTRL_HELLO;
    link->tx_seq = 0;
    link->rx_last_seq = 0;
    link->rx_last_ack = 0;
    link->rx_seq_seen = false;
    link->peer_seen = false;
    link->peer_mtu = 0;
    link->active_mtu = 0;
    link->peer_features = 0;
    link->tx_flush_pending = false;
    link->local_rx_ready = true;
    link->flow_output_valid = false;
    link->flow_output_ready = false;
    ml_ring_clear(&link->tx_ring);
    ml_parser_init(&link->parser, link->cfg.rx_frame_buf,
                   link->cfg.rx_frame_buf_size);
    link->state = ML_LINK_STOPPED;
    link_set_state(link, ML_LINK_HANDSHAKE);
}

void ml_link_stop(ml_link_t *link) {
    if (!link) {
        return;
    }
    link->started = false;
    link->ctrl_pending = 0u;
    link->state = ML_LINK_STOPPED;
    if (link->cfg.on_state) {
        link->cfg.on_state(link->cfg.user, ML_LINK_STOPPED);
    }
    if (link->cfg.flow_ops && link->cfg.flow_ops->set_rx_ready) {
        link->cfg.flow_ops->set_rx_ready(link->cfg.flow_ctx, false);
        link->flow_output_ready = false;
        link->flow_output_valid = true;
    }
}

void ml_link_poll(ml_link_t *link, uint32_t now_ms) {
    if (!link || !link->started) {
        return;
    }
    link->now_ms = now_ms;

    if (link->cfg.tx->ops->poll) {
        link->cfg.tx->ops->poll(link->cfg.tx->ctx);
    }
    if (link->cfg.rx->ops->poll) {
        link->cfg.rx->ops->poll(link->cfg.rx->ctx);
    }

    link_drain_rx(link);
    link_update_flow(link);

    if (link->state == ML_LINK_UP && link->cfg.peer_timeout_ms > 0u &&
        time_reached(now_ms, link->last_rx_ms + link->cfg.peer_timeout_ms)) {
        link->stats.peer_timeouts++;
        link->peer_seen = false;
        link->peer_mtu = 0;
        link->active_mtu = 0;
        link->peer_features = 0;
        link->hello_next_ms = now_ms;
        link->ctrl_pending |= ML_CTRL_HELLO;
        link_set_state(link, ML_LINK_HANDSHAKE);
    }

    if (link->state == ML_LINK_HANDSHAKE &&
        time_reached(now_ms, link->hello_next_ms)) {
        link->ctrl_pending |= ML_CTRL_HELLO;
    }
    if (link->state == ML_LINK_UP && link->cfg.keepalive_ms > 0u &&
        time_reached(now_ms, link->keepalive_next_ms)) {
        link->ctrl_pending |= ML_CTRL_PING;
    }

    link_encode_controls(link, now_ms);
    link_drain_tx(link);
}

ml_status_t ml_link_send(ml_link_t *link, const void *payload, size_t len) {
    ml_status_t st;

    if (!link) {
        return ML_ERR_INVALID;
    }
    if (!payload && len > 0u) {
        return ML_ERR_INVALID;
    }
    if (link->state != ML_LINK_UP) {
        return ML_ERR_STATE;
    }
    if (len > link->active_mtu) {
        return ML_ERR_TOO_LONG;
    }
    if (len > ml_link_tx_space(link)) {
        return ML_ERR_NO_SPACE;
    }
    st = ml_frame_encode_ring(&link->tx_ring, ML_FRAME_DATA, 0, link->tx_seq,
                              link->rx_last_ack, (const uint8_t *)payload,
                              len);
    if (st == ML_OK) {
        link->tx_seq++;
        link->stats.tx_frames++;
        link->stats.tx_data_frames++;
    }
    return st;
}

size_t ml_link_tx_space(const ml_link_t *link) {
    size_t space;
    size_t limit;

    if (!link || link->state != ML_LINK_UP) {
        return 0;
    }
    space = max_payload_for_free(ml_ring_free(&link->tx_ring));
    limit = link->active_mtu;
    return (space < limit) ? space : limit;
}

ml_link_state_t ml_link_state(const ml_link_t *link) {
    if (!link) {
        return ML_LINK_STOPPED;
    }
    return link->state;
}

const ml_link_stats_t *ml_link_stats(const ml_link_t *link) {
    if (!link) {
        return NULL;
    }
    return &link->stats;
}

uint16_t ml_link_local_mtu(const ml_link_t *link) {
    if (!link) {
        return 0;
    }
    return link->local_mtu;
}

uint16_t ml_link_active_mtu(const ml_link_t *link) {
    if (!link) {
        return 0;
    }
    return link->active_mtu;
}
