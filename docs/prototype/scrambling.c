/**
 * P25 Phase 2 Scrambling Sequence — Implementation
 *
 * Ported from DSheirer/sdrtrunk ScramblingSequence.java
 *
 * The 4320-bit LFSR output is divided into 12 segments of 320 bits each.
 * Each segment starts at bit 20 of each 360-bit interval:
 *   segment[i] = lfsr_sequence[20 + i*360 .. 20 + i*360 + 320)
 *
 * This accounts for the ISCH fields within the superframe.
 */
#include "scrambling.h"

void scrambling_init(scrambling_sequence_t *ss) {
    lfsr_init(&ss->lfsr);
    for (int i = 0; i < P25P2_SCRAMBLE_SEGMENTS; i++) {
        bitmsg_init(&ss->segments[i], P25P2_SCRAMBLE_SEG_BITS);
    }
}

bool scrambling_update(scrambling_sequence_t *ss, int wacn, int system, int nac) {
    if (lfsr_is_current(&ss->lfsr, wacn, system, nac)) {
        return false; /* No change needed */
    }

    /* Generate the full 4320-bit LFSR sequence */
    binary_message_t full_seq;
    lfsr_generate_superframe(&ss->lfsr, wacn, system, nac, &full_seq);

    /* Extract 12 segments of 320 bits, starting at bit 20 of each 360-bit block.
     * The scrambling sequence starts halfway through the first ISCH of the superframe. */
    int seg_idx = 0;
    for (int x = 20; x < P25P2_SCRAMBLE_SEQ_TOTAL && seg_idx < P25P2_SCRAMBLE_SEGMENTS; x += 360) {
        bitmsg_get_sub(&full_seq, x, x + P25P2_SCRAMBLE_SEG_BITS, &ss->segments[seg_idx]);
        seg_idx++;
    }

    return true;
}

const binary_message_t* scrambling_get_segment(const scrambling_sequence_t *ss, int timeslot) {
    if (timeslot >= 0 && timeslot < P25P2_SCRAMBLE_SEGMENTS) {
        return &ss->segments[timeslot];
    }
    return NULL;
}
