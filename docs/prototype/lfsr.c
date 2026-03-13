/**
 * P25 Phase 2 LFSR — Implementation
 *
 * Polynomial: G(x) = x^44 + x^40 + x^35 + x^29 + x^24 + x^10 + x^0
 * Reference: TIA-102.BBAC §7.2.5
 *
 * Ported from DSheirer/sdrtrunk LinearFeedbackShiftRegister.java
 */
#include "lfsr.h"

/* 44-bit mask for the shift register */
#define LFSR_MASK       0xFFFFFFFFFFFULL

/* Tap positions: polynomial taps at x^43, x^33, x^19, x^14, x^8, x^3
 * (bit 43 is the output tap, feedback is XOR of taps) */
#define TAP_43          (1ULL << 43)
#define TAP_33          (1ULL << 33)
#define TAP_19          (1ULL << 19)
#define TAP_14          (1ULL << 14)
#define TAP_8           (1ULL << 8)
#define TAP_3           (1ULL << 3)

static inline bool get_tap(uint64_t registers, uint64_t tap) {
    return (registers & tap) == tap;
}

void lfsr_init(lfsr_t *lfsr) {
    memset(lfsr, 0, sizeof(*lfsr));
}

void lfsr_update_seed(lfsr_t *lfsr, int wacn, int system, int nac) {
    lfsr->wacn = wacn;
    lfsr->system = system;
    lfsr->nac = nac;

    lfsr->registers  = (uint64_t)(wacn & 0xFFFFF) << 24;
    lfsr->registers += (uint64_t)(system & 0xFFF) << 12;
    lfsr->registers += (uint64_t)(nac & 0xFFF);

    /* If seed is zero, use all-ones (per spec) */
    if (lfsr->registers == 0) {
        lfsr->registers = LFSR_MASK;
    }

    lfsr->current_output = get_tap(lfsr->registers, TAP_43);
}

void lfsr_update_seed_raw(lfsr_t *lfsr, uint64_t seed) {
    lfsr->registers = seed & LFSR_MASK;
    lfsr->current_output = get_tap(lfsr->registers, TAP_43);
}

bool lfsr_is_current(const lfsr_t *lfsr, int wacn, int system, int nac) {
    return lfsr->wacn == wacn && lfsr->system == system && lfsr->nac == nac;
}

bool lfsr_next(lfsr_t *lfsr) {
    /* Output is the current tap-43 value */
    bool output = get_tap(lfsr->registers, TAP_43);

    /* Feedback = XOR of taps at positions 43, 33, 19, 14, 8, 3 */
    bool feedback = output;
    feedback ^= get_tap(lfsr->registers, TAP_33);
    feedback ^= get_tap(lfsr->registers, TAP_19);
    feedback ^= get_tap(lfsr->registers, TAP_14);
    feedback ^= get_tap(lfsr->registers, TAP_8);
    feedback ^= get_tap(lfsr->registers, TAP_3);

    /* Shift left by 1, mask to 44 bits, insert feedback at LSB */
    lfsr->registers = (lfsr->registers << 1) & LFSR_MASK;
    if (feedback) {
        lfsr->registers |= 1;
    }

    return output;
}

void lfsr_generate_superframe(lfsr_t *lfsr, int wacn, int system, int nac,
                               binary_message_t *out) {
    lfsr_update_seed(lfsr, wacn, system, nac);

    bitmsg_init(out, P25P2_SCRAMBLE_SEQ_TOTAL);

    for (int i = 0; i < P25P2_SCRAMBLE_SEQ_TOTAL; i++) {
        bitmsg_add(out, lfsr_next(lfsr));
    }
}

void lfsr_generate_sequence(lfsr_t *lfsr, uint64_t seed, uint16_t length,
                             binary_message_t *out) {
    lfsr_update_seed_raw(lfsr, seed);

    bitmsg_init(out, length);

    for (int i = 0; i < length; i++) {
        bitmsg_add(out, lfsr_next(lfsr));
    }
}
