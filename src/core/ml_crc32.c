#include "mculink/ml_crc32.h"

#define ML_CRC32_POLY_REVERSED 0xEDB88320u

uint32_t ml_crc32_update(uint32_t state, const void *data, size_t len) {
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = state;

    if (!p) {
        return crc;
    }

    for (size_t i = 0; i < len; i++) {
        crc ^= (uint32_t)p[i];
        for (int bit = 0; bit < 8; bit++) {
            if (crc & 1u) {
                crc = (crc >> 1) ^ ML_CRC32_POLY_REVERSED;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

uint32_t ml_crc32(const void *data, size_t len) {
    return ml_crc32_update(0xFFFFFFFFu, data, len) ^ 0xFFFFFFFFu;
}
