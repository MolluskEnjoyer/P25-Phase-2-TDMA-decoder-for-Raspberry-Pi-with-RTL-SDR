/**
 * P25 Phase 2 Reed-Solomon (63,35,29) — Header
 *
 * GF(2^6) with primitive polynomial p(x) = x^6 + x + 1.
 * Code: RS(63, 35) t=14 symbol-error-correcting over GF(64).
 *
 * Used for FACCH, SACCH, and LCCH error correction.
 *
 * Input: 63 six-bit symbols = 378 bits
 * Data:  35 six-bit symbols = 210 bits (after correction)
 * Parity: 28 six-bit symbols = 168 bits
 */
#ifndef P25P2_REED_SOLOMON_H
#define P25P2_REED_SOLOMON_H

#include "p25p2_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* GF(2^6) parameters */
#define RS_GF_BITS    6
#define RS_GF_SIZE    63   /* 2^6 - 1 */
#define RS_N          63   /* code length */
#define RS_K          35   /* data symbols */
#define RS_T          14   /* error-correcting capability */
#define RS_2T         28   /* parity symbols */

/* GF(2^6) tables (initialized by rs_init) */
typedef struct {
    int alpha_to[RS_GF_SIZE + 1];   /* power-to-index */
    int index_of[RS_GF_SIZE + 1];   /* index-to-power (log) */
    int initialized;
} rs_gf_tables_t;

/**
 * Initialize GF(2^6) lookup tables.
 * Must be called once before any RS operations.
 */
void rs_init(rs_gf_tables_t *gf);

/**
 * Decode a received RS(63,35,29) codeword.
 *
 * @param gf       Initialized GF tables
 * @param symbols  Array of 63 six-bit symbols (will be corrected in-place)
 * @return Number of errors corrected, or -1 if uncorrectable
 */
int rs_decode(const rs_gf_tables_t *gf, int symbols[RS_N]);

/**
 * Extract RS symbols from a binary_message_t.
 * Reads 63 six-bit symbols starting at bit offset 'start'.
 */
void rs_extract_symbols(const binary_message_t *msg, int start,
                         int symbols[RS_N]);

/**
 * Write corrected RS symbols back to a binary_message_t.
 */
void rs_write_symbols(binary_message_t *msg, int start,
                       const int symbols[RS_N]);

#ifdef __cplusplus
}
#endif

#endif /* P25P2_REED_SOLOMON_H */
