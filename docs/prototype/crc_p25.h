/**
 * P25 Phase 2 CRC — Header
 *
 * CRC-12 (FACCH/SACCH) and CRC-16 (LCCH) validation.
 *
 * Polynomials:
 *   CRC-12:  x^12 + x^11 + x^7 + x^4 + x^2 + x + 1  (0x1897)
 *   CRC-16:  x^16 + x^12 + x^5 + 1                     (0x11021 / CCITT)
 */
#ifndef P25P2_CRC_H
#define P25P2_CRC_H

#include "p25p2_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    CRC_PASS  = 0,
    CRC_FAIL  = 1,
    CRC_NONE  = 2
} crc_result_t;

/**
 * Check CRC-12 over a binary_message_t.
 * The CRC covers bits [start..start+length) where the last 12 bits are CRC.
 */
crc_result_t crc12_check(const binary_message_t *msg, int start, int length);

/**
 * Check CRC-16 (CCITT) over a binary_message_t.
 * The CRC covers bits [start..start+length) where the last 16 bits are CRC.
 */
crc_result_t crc16_check(const binary_message_t *msg, int start, int length);

/**
 * Compute CRC-12 and return the remainder (0 = pass).
 */
uint16_t crc12_compute(const binary_message_t *msg, int start, int data_bits);

/**
 * Compute CRC-16 (CCITT) and return the remainder (0 = pass).
 */
uint16_t crc16_compute(const binary_message_t *msg, int start, int data_bits);

#ifdef __cplusplus
}
#endif

#endif /* P25P2_CRC_H */
