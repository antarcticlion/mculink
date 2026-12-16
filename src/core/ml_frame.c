#include "mculink/ml_frame.h"

#include "mculink/ml_config.h"
#include "mculink/ml_crc32.h"

void ml_parser_init(ml_parser_t *parser, uint8_t *buf, size_t cap) {
    if (!parser) {
        return;
    }
    parser->buf = buf;
    parser->cap = (buf != NULL) ? cap : 0;
    parser->len = 0;
    parser->in_frame = false;
    parser->escaped = false;
    parser->overflow = false;
}

ml_parse_result_t ml_parser_feed(ml_parser_t *parser, uint8_t byte) {
    if (!parser) {
        return ML_PARSE_ERROR;
    }

    if (byte == ML_WIRE_FLAG) {
        if (parser->in_frame) {
            parser->in_frame = false;
            parser->escaped = false;
            if (parser->overflow) {
                parser->overflow = false;
                parser->len = 0;
                return ML_PARSE_NONE;
            }
            if (parser->len == 0) {
                return ML_PARSE_NONE;
            }
            return ML_PARSE_FRAME;
        }
        parser->in_frame = true;
        parser->len = 0;
        parser->escaped = false;
        parser->overflow = false;
        return ML_PARSE_NONE;
    }

    if (!parser->in_frame) {
        // フレームの外にいる間（旗と旗の間の詰め物）は読み捨てる。
        return ML_PARSE_NONE;
    }
    if (parser->overflow) {
        return ML_PARSE_NONE;
    }

    if (parser->escaped) {
        parser->escaped = false;
        if (byte == ML_WIRE_ESC_FLAG) {
            byte = ML_WIRE_FLAG;
        } else if (byte == ML_WIRE_ESC_ESC) {
            byte = ML_WIRE_ESC;
        } else {
            parser->overflow = true;
            return ML_PARSE_ERROR;
        }
    } else if (byte == ML_WIRE_ESC) {
        parser->escaped = true;
        return ML_PARSE_NONE;
    }

    if (!parser->buf || parser->len >= parser->cap) {
        parser->overflow = true;
        return ML_PARSE_ERROR;
    }
    parser->buf[parser->len++] = byte;
    return ML_PARSE_NONE;
}

bool ml_frame_header_decode(const uint8_t *body, size_t body_len,
                            ml_frame_hdr_t *hdr) {
    if (!body || !hdr || body_len < ML_HEADER_SIZE) {
        return false;
    }
    hdr->version = (uint8_t)(body[0] >> 4);
    hdr->type = (uint8_t)(body[0] & 0x0Fu);
    hdr->flags = body[1];
    hdr->seq = body[2];
    hdr->ack = body[3];
    hdr->len = (uint16_t)((uint16_t)body[4] | ((uint16_t)body[5] << 8));
    return true;
}

size_t ml_frame_wire_max_size(size_t payload_len) {
    // ヘッダ + ペイロード + CRC の全バイトが最悪 2 バイトへ膨らみ、
    // 前後に旗が 2 バイト付く。
    return 2u + 2u * (ML_FRAME_OVERHEAD + payload_len);
}

static bool ring_put_checked(ml_ring_t *ring, uint8_t byte) {
    return ml_ring_put(ring, byte);
}

static bool ring_put_escaped(ml_ring_t *ring, uint8_t byte) {
    if (byte == ML_WIRE_FLAG) {
        return ml_ring_put(ring, ML_WIRE_ESC) &&
               ml_ring_put(ring, ML_WIRE_ESC_FLAG);
    }
    if (byte == ML_WIRE_ESC) {
        return ml_ring_put(ring, ML_WIRE_ESC) &&
               ml_ring_put(ring, ML_WIRE_ESC_ESC);
    }
    return ml_ring_put(ring, byte);
}

ml_status_t ml_frame_encode_ring(ml_ring_t *ring, uint8_t type, uint8_t flags,
                                 uint8_t seq, uint8_t ack, const uint8_t *payload,
                                 size_t payload_len) {
    uint8_t header[ML_HEADER_SIZE];
    uint32_t crc;
    size_t worst;

    if (!ring) {
        return ML_ERR_INVALID;
    }
    if (payload_len > 0xFFFFu) {
        return ML_ERR_TOO_LONG;
    }
    if (payload_len > 0u && !payload) {
        return ML_ERR_INVALID;
    }

    worst = ml_frame_wire_max_size(payload_len);
    if (ml_ring_free(ring) < worst) {
        return ML_ERR_NO_SPACE;
    }

    header[0] = (uint8_t)((ML_PROTOCOL_VERSION << 4) | (type & 0x0Fu));
    header[1] = flags;
    header[2] = seq;
    header[3] = ack;
    header[4] = (uint8_t)(payload_len & 0xFFu);
    header[5] = (uint8_t)((payload_len >> 8) & 0xFFu);

    crc = 0xFFFFFFFFu;
    crc = ml_crc32_update(crc, header, sizeof(header));
    if (payload_len > 0u) {
        crc = ml_crc32_update(crc, payload, payload_len);
    }
    crc ^= 0xFFFFFFFFu;

    if (!ring_put_checked(ring, ML_WIRE_FLAG)) {
        return ML_ERR_OVERFLOW;
    }
    for (size_t i = 0; i < sizeof(header); i++) {
        if (!ring_put_escaped(ring, header[i])) {
            return ML_ERR_OVERFLOW;
        }
    }
    for (size_t i = 0; i < payload_len; i++) {
        if (!ring_put_escaped(ring, payload[i])) {
            return ML_ERR_OVERFLOW;
        }
    }
    for (unsigned shift = 0; shift < 32u; shift += 8u) {
        if (!ring_put_escaped(ring, (uint8_t)((crc >> shift) & 0xFFu))) {
            return ML_ERR_OVERFLOW;
        }
    }
    if (!ring_put_checked(ring, ML_WIRE_FLAG)) {
        return ML_ERR_OVERFLOW;
    }
    return ML_OK;
}
