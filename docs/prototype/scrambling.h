/**
 * P25 Phase 2 Scrambling Sequence — Header
 *
 * Manages the 12 × 320-bit scrambling segments derived from the LFSR.
 * Ported from DSheirer/sdrtrunk ScramblingSequence.java
 */
#ifndef P25P2_SCRAMBLING_H
#define P25P2_SCRAMBLING_H

#include "lfsr.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    lfsr_t           lfsr;
    binary_message_t segments[P25P2_SCRAMBLE_SEGMENTS]; /* 12 × 320-bit */
} scrambling_sequence_t;

/**
 * Initialize scrambling sequence (all-zero segments).
 */
void scrambling_init(scrambling_sequence_t *ss);

/**
 * Update with new WACN/System/NAC parameters.
 * Returns true if parameters changed and the sequence was regenerated.
 */
bool scrambling_update(scrambling_sequence_t *ss, int wacn, int system, int nac);

/**
 * Get the scrambling segment for a specific timeslot index [0..11].
 */
const binary_message_t* scrambling_get_segment(const scrambling_sequence_t *ss, int timeslot);

#ifdef __cplusplus
}
#endif

#endif /* P25P2_SCRAMBLING_H */
