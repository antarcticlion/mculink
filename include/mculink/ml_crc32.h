#ifndef MCULINK_ML_CRC32_H
#define MCULINK_ML_CRC32_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* IEEE 802.3 CRC-32（多項式 0xEDB88320、初期値 0xFFFFFFFF、最後に反転）。 */
uint32_t ml_crc32_update(uint32_t state, const void *data, size_t len);
uint32_t ml_crc32(const void *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* MCULINK_ML_CRC32_H */
