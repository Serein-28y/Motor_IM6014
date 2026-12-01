#ifndef IM6014_CRC32_H
#define IM6014_CRC32_H

#include <stddef.h>
#include <stdint.h>

/**
 * @brief Compute CRC32-MPEG2 over 32-bit little-endian words.
 *
 * @param data      Pointer to input byte buffer.
 * @param len_bytes Byte length to checksum (must be a multiple of 4).
 * @return uint32_t Computed CRC32-MPEG2 value.
 */
uint32_t IM6014_CRC32_Calc(const uint8_t *data, size_t len_bytes);

#endif /* IM6014_CRC32_H */
