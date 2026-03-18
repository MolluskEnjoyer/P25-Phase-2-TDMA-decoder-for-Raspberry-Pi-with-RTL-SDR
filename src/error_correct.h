/*
 * error_correct.h - Error correction for P25 Phase 2
 *
 * Implements Golay, CRC, and basic Reed-Solomon support.
 */

#ifndef ERROR_CORRECT_H
#define ERROR_CORRECT_H

#include <stdint.h>
#include <stdbool.h>

/* ---- Golay (23,12) and (24,12) ---- */

/* Encode 12-bit data to 23-bit Golay codeword */
uint32_t golay_23_12_encode(uint16_t data);

/* Decode 23-bit Golay codeword, returns 12-bit data or -1 on uncorrectable error */
int golay_23_12_decode(uint32_t codeword);

/* Extended Golay (24,12) with overall parity */
uint32_t golay_24_12_encode(uint16_t data);
int golay_24_12_decode(uint32_t codeword);

/* ---- CRC ---- */

/* CRC-16 CCITT (polynomial 0x1021, init 0xFFFF) */
uint16_t crc16_ccitt(const uint8_t *bits, int num_bits);

/* CRC-12 (polynomial 0x80F, used in P25) */
uint16_t crc12(const uint8_t *bits, int num_bits);

/* CRC-9 for ISCH */
uint16_t crc9(const uint8_t *bits, int num_bits);

/* Verify CRC-16 (returns true if valid) */
bool crc16_check(const uint8_t *bits, int num_data_bits, uint16_t expected);

/* ---- Reed-Solomon RS(63,35,29) ---- */

/* GF(2^6) based RS decoder for P25 Phase 2 signaling channels
 * Corrects up to 14 symbol errors */
int rs_63_35_decode(uint8_t *data, int *num_corrections);

/* ---- Hamming ---- */

/* Hamming (15,11) decode */
int hamming_15_11_decode(uint16_t codeword);

/* ---- Trellis (1/2 rate) ---- */

/* Half-rate trellis decoder for P25 (used in some data types) */
int trellis_half_decode(const uint8_t *input, int input_bits,
                        uint8_t *output, int *output_bits);

/* ---- BCH(63,16,23) for P25 NID ---- */

/* Decode 63-bit BCH codeword in-place (bit vector, LSB-first convention from OP25).
 * Returns number of corrected errors, or negative on failure. */
int bch_64_16_decode(uint8_t cw[64]);

#endif /* ERROR_CORRECT_H */
