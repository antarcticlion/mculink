#include "mculink/ml_ring.h"

#if defined(__GNUC__) || defined(__clang__)
#define ML_BARRIER() __asm__ volatile("" ::: "memory")
#else
#define ML_BARRIER()                                                           \
    do {                                                                       \
    } while (0)
#endif

bool ml_ring_init(ml_ring_t *ring, uint8_t *buf, size_t cap) {
    if (!ring || !buf || cap < 2u) {
        return false;
    }
    ring->buf = buf;
    ring->cap = cap;
    ring->head = 0;
    ring->tail = 0;
    return true;
}

size_t ml_ring_used(const ml_ring_t *ring) {
    size_t head;
    size_t tail;

    if (!ring) {
        return 0;
    }
    head = ring->head;
    tail = ring->tail;
    if (tail >= head) {
        return tail - head;
    }
    return (ring->cap - head) + tail;
}

size_t ml_ring_capacity(const ml_ring_t *ring) {
    if (!ring || ring->cap == 0) {
        return 0;
    }
    return ring->cap - 1u;
}

size_t ml_ring_free(const ml_ring_t *ring) {
    size_t cap;
    size_t used;

    if (!ring || ring->cap == 0) {
        return 0;
    }
    cap = ring->cap - 1u;
    used = ml_ring_used(ring);
    return (used >= cap) ? 0 : (cap - used);
}

bool ml_ring_put(ml_ring_t *ring, uint8_t byte) {
    size_t tail;
    size_t next;

    if (!ring || ring->cap < 2u) {
        return false;
    }
    tail = ring->tail;
    next = tail + 1u;
    if (next >= ring->cap) {
        next = 0;
    }
    if (next == ring->head) {
        return false;
    }
    ring->buf[tail] = byte;
    ML_BARRIER();
    ring->tail = next;
    return true;
}

bool ml_ring_get(ml_ring_t *ring, uint8_t *byte) {
    size_t head;

    if (!ring || !byte || ring->cap < 2u) {
        return false;
    }
    head = ring->head;
    if (head == ring->tail) {
        return false;
    }
    *byte = ring->buf[head];
    head++;
    if (head >= ring->cap) {
        head = 0;
    }
    ML_BARRIER();
    ring->head = head;
    return true;
}

size_t ml_ring_write(ml_ring_t *ring, const uint8_t *data, size_t len) {
    size_t written = 0;

    if (!ring || !data) {
        return 0;
    }
    while (written < len) {
        if (!ml_ring_put(ring, data[written])) {
            break;
        }
        written++;
    }
    return written;
}

size_t ml_ring_read(ml_ring_t *ring, uint8_t *dst, size_t max) {
    size_t count = 0;

    if (!ring || !dst) {
        return 0;
    }
    while (count < max) {
        if (!ml_ring_get(ring, &dst[count])) {
            break;
        }
        count++;
    }
    return count;
}

size_t ml_ring_peek(const ml_ring_t *ring, const uint8_t **data) {
    size_t head;
    size_t tail;
    size_t used;
    size_t contig;

    if (!ring || !data) {
        return 0;
    }
    head = ring->head;
    tail = ring->tail;
    if (tail >= head) {
        used = tail - head;
    } else {
        used = (ring->cap - head) + tail;
    }
    contig = ring->cap - head;
    if (contig > used) {
        contig = used;
    }
    *data = ring->buf + head;
    return contig;
}

void ml_ring_consume(ml_ring_t *ring, size_t len) {
    size_t head;
    size_t used;

    if (!ring || ring->cap < 2u || len == 0) {
        return;
    }
    head = ring->head;
    used = ml_ring_used(ring);
    if (len > used) {
        len = used;
    }
    head += len;
    while (head >= ring->cap) {
        head -= ring->cap;
    }
    ML_BARRIER();
    ring->head = head;
}

void ml_ring_clear(ml_ring_t *ring) {
    if (!ring) {
        return;
    }
    ML_BARRIER();
    ring->head = 0;
    ring->tail = 0;
    ML_BARRIER();
}
