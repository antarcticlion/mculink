#ifndef MCULINK_ML_FRAME_H
#define MCULINK_ML_FRAME_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "mculink/ml_ring.h"
#include "mculink/ml_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ML_PARSE_NONE = 0,
    ML_PARSE_FRAME,
    ML_PARSE_ERROR
} ml_parse_result_t;

typedef struct {
    uint8_t *buf;      /* エスケープを解いたフレーム本体（ヘッダ + ペイロード + CRC） */
    size_t cap;
    size_t len;
    bool in_frame;
    bool escaped;
    bool overflow;
} ml_parser_t;

void ml_parser_init(ml_parser_t *parser, uint8_t *buf, size_t cap);
ml_parse_result_t ml_parser_feed(ml_parser_t *parser, uint8_t byte);

/* 本体先頭 6 バイトをヘッダに解く。 */
bool ml_frame_header_decode(const uint8_t *body, size_t body_len,
                            ml_frame_hdr_t *hdr);

/* ワイヤ上でこのペイロードが取り得る最大バイト数（エスケープ 2 倍 + 旗 2 個）。 */
size_t ml_frame_wire_max_size(size_t payload_len);

/* フレームを完成形でリングへ積む。空きが最大サイズに足りなければ
 * ML_ERR_NO_SPACE を返し、リングには一切書かない。 */
ml_status_t ml_frame_encode_ring(ml_ring_t *ring, uint8_t type, uint8_t flags,
                                 uint8_t seq, uint8_t ack, const uint8_t *payload,
                                 size_t payload_len);

#ifdef __cplusplus
}
#endif

#endif /* MCULINK_ML_FRAME_H */
