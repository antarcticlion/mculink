#ifndef MCULINK_ML_RING_H
#define MCULINK_ML_RING_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 単一生産者・単一消費者のリングバッファ。
 *
 * head は読み側だけ、tail は書き側だけが更新する。割り込みから
 * ml_ring_put() を呼び、メインから ml_ring_read() を呼ぶ形で使える。
 * 1 スロットは空き判定のために使わないので、実際に使える容量は cap - 1。
 * バッファとサイズは呼び出し側が用意する。 */
typedef struct {
    uint8_t *buf;
    size_t cap;
    volatile size_t head;
    volatile size_t tail;
} ml_ring_t;

bool ml_ring_init(ml_ring_t *ring, uint8_t *buf, size_t cap);
size_t ml_ring_used(const ml_ring_t *ring);
size_t ml_ring_free(const ml_ring_t *ring);
size_t ml_ring_capacity(const ml_ring_t *ring);
bool ml_ring_put(ml_ring_t *ring, uint8_t byte);
bool ml_ring_get(ml_ring_t *ring, uint8_t *byte);
size_t ml_ring_write(ml_ring_t *ring, const uint8_t *data, size_t len);
size_t ml_ring_read(ml_ring_t *ring, uint8_t *dst, size_t max);
/* 読み出し側の連続した区間へのポインタを返す。消費は ml_ring_consume()。 */
size_t ml_ring_peek(const ml_ring_t *ring, const uint8_t **data);
void ml_ring_consume(ml_ring_t *ring, size_t len);
void ml_ring_clear(ml_ring_t *ring);

#ifdef __cplusplus
}
#endif

#endif /* MCULINK_ML_RING_H */
