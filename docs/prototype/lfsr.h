/**
 * P25 Phase 2 LFSR (Linear Feedback Shift Register) — Header
 *
 * Implements the APCO-25 Phase II scrambling sequence generator.
 * Polynomial: G(x) = x^44 + x^40 + x^35 + x^29 + x^24 + x^10 + x^0
 * Reference: TIA-102.BBAC §7.2.5
 *
 * Ported from DSheirer/sdrtrunk LinearFeedbackShiftRegister.java
 */
#ifndef P25P2_LFSR_H
#define P25P2_LFSR_H

#include "p25p2_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint64_t registers;     /* 44-bit shift register state */
    bool     current_output;
    int      wacn;          /* 20-bit WACN */
    int      system;        /* 12-bit System ID */
    int      nac;           /* 12-bit NAC (color code) */
} lfsr_t;

/**
 * Initialize the LFSR (empty state).
 */
void lfsr_init(lfsr_t *lfsr);

/**
 * Load seed from WACN, System, NAC.
 * Seed = (WACN & 0xFFFFF) << 24 | (System & 0xFFF) << 12 | (NAC & 0xFFF)
 */
void lfsr_update_seed(lfsr_t *lfsr, int wacn, int system, int nac);

/**
 * Load a raw seed directly into the registers.
 */
void lfsr_update_seed_raw(lfsr_t *lfsr, uint64_t seed);

/**
 * Check if the LFSR is already configured for these parameters.
 */
bool lfsr_is_current(const lfsr_t *lfsr, int wacn, int system, int nac);

/**
 * Produce the next output bit and advance the LFSR.
 */
bool lfsr_next(lfsr_t *lfsr);

/**
 * Generate a 4320-bit scrambling sequence for one P25P2 superframe.
 */
void lfsr_generate_superframe(lfsr_t *lfsr, int wacn, int system, int nac,
                               binary_message_t *out);

/**
 * Generate a scrambling sequence of arbitrary length from a raw seed.
 */
void lfsr_generate_sequence(lfsr_t *lfsr, uint64_t seed, uint16_t length,
                             binary_message_t *out);

#ifdef __cplusplus
}
#endif

#endif /* P25P2_LFSR_H */
