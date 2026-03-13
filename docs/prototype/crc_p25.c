/**
 * P25 Phase 2 CRC — Implementation
 *
 * Bit-at-a-time CRC computation using the LFSR method.
 *
 * CRC-12 polynomial: 0x897  (omitting the x^12 MSB)
 *   Used for FACCH and SACCH messages.
 *
 * CRC-16 polynomial: 0x1021 (CCITT, omitting the x^16 MSB)
 *   Used for LCCH messages.
 *
 * Convention: the CRC is appended to the data as the last N bits of
 * the block. After processing the entire block (data + CRC) through
 * the LFSR, the remainder should be 0 if no errors.
 */
#include "crc_p25.h"

/* ------------------------------------------------------------------ */
/*  CRC-12                                                              */
/* ------------------------------------------------------------------ */
#define CRC12_POLY  0x897U    /* x^11 + x^7 + x^4 + x^2 + x + 1 */
#define CRC12_INIT  0x000U
#define CRC12_BITS  12

uint16_t crc12_compute(const binary_message_t *msg, int start, int data_bits)
{
    uint16_t crc = CRC12_INIT;
    int total = data_bits + CRC12_BITS;

    for (int i = 0; i < total; i++) {
        int bit = bm_get(msg, start + i);
        int feedback = ((crc >> (CRC12_BITS - 1)) & 1) ^ bit;
        crc = (crc << 1) & ((1U << CRC12_BITS) - 1);
        if (feedback) {
            crc ^= CRC12_POLY;
        }
    }
    return crc;
}

crc_result_t crc12_check(const binary_message_t *msg, int start, int length)
{
    if (length <= CRC12_BITS) return CRC_NONE;
    int data_bits = length - CRC12_BITS;

    /* Compute CRC over data bits, then check against stored CRC */
    uint16_t remainder = crc12_compute(msg, start, data_bits);
    return (remainder == 0) ? CRC_PASS : CRC_FAIL;
}

/* ------------------------------------------------------------------ */
/*  CRC-16 (CCITT)                                                      */
/* ------------------------------------------------------------------ */
#define CRC16_POLY  0x1021U   /* x^12 + x^5 + 1 */
#define CRC16_INIT  0x0000U
#define CRC16_BITS  16

uint16_t crc16_compute(const binary_message_t *msg, int start, int data_bits)
{
    uint16_t crc = CRC16_INIT;
    int total = data_bits + CRC16_BITS;

    for (int i = 0; i < total; i++) {
        int bit = bm_get(msg, start + i);
        int feedback = ((crc >> (CRC16_BITS - 1)) & 1) ^ bit;
        crc = (crc << 1) & 0xFFFFU;
        if (feedback) {
            crc ^= CRC16_POLY;
        }
    }
    return crc;
}

crc_result_t crc16_check(const binary_message_t *msg, int start, int length)
{
    if (length <= CRC16_BITS) return CRC_NONE;
    int data_bits = length - CRC16_BITS;

    uint16_t remainder = crc16_compute(msg, start, data_bits);
    return (remainder == 0) ? CRC_PASS : CRC_FAIL;
}
