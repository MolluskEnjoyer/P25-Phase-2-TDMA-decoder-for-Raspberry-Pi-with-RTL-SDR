/**
 * P25 Phase 2 Timeslot Processing — Implementation
 *
 * Ported from DSheirer/sdrtrunk Timeslot.java and
 * SuperFrameFragment.java getTimeslot() method.
 */
#include "timeslot.h"
#include <string.h>

/* DUID bit positions within a 320-bit timeslot (fragmented field) */
const int DUID_BIT_POSITIONS[DUID_FIELD_COUNT] = {
    0, 1, 74, 75, 244, 245, 318, 319
};

/* ------------------------------------------------------------------ */
/*  Extract DUID from 320-bit timeslot                                  */
/* ------------------------------------------------------------------ */
data_unit_id_t timeslot_get_duid(const binary_message_t *ts_data)
{
    /* Build the 8-bit encoded DUID from fragmented positions */
    uint8_t encoded = 0;
    for (int i = 0; i < DUID_FIELD_COUNT; i++) {
        encoded = (encoded << 1) | (bm_get(ts_data, DUID_BIT_POSITIONS[i]) & 1);
    }

    /* Use the lookup function from p25p2_types.h */
    binary_message_t tmp;
    bm_init(&tmp, 8);
    for (int i = 0; i < 8; i++) {
        bm_set(&tmp, i, (encoded >> (7 - i)) & 1);
    }
    return duid_from_message(&tmp, 0);
}

/* ------------------------------------------------------------------ */
/*  Descramble by XOR                                                   */
/* ------------------------------------------------------------------ */
void timeslot_descramble(binary_message_t *ts_data,
                          const binary_message_t *scramble_seg)
{
    bm_xor(ts_data, scramble_seg, P25P2_TIMESLOT_BITS);
}

/* ------------------------------------------------------------------ */
/*  Extract timeslot from fragment                                      */
/* ------------------------------------------------------------------ */
void timeslot_extract(const binary_message_t *fragment,
                       int dibit_offset,
                       const binary_message_t *scramble_seg,
                       timeslot_num_t ts_num,
                       int seg_idx,
                       timeslot_result_t *result)
{
    memset(result, 0, sizeof(*result));
    result->timeslot     = ts_num;
    result->segment_index = seg_idx;

    /* Copy 320 bits from the fragment at bit offset = dibit_offset * 2 */
    int bit_offset = dibit_offset * 2;
    bm_init(&result->data, P25P2_TIMESLOT_BITS);

    for (int i = 0; i < P25P2_TIMESLOT_BITS; i++) {
        bm_set(&result->data, i, bm_get(fragment, bit_offset + i));
    }

    /* Descramble: copy data, then XOR with scrambling segment */
    memcpy(&result->descrambled, &result->data, sizeof(binary_message_t));

    /* Only XOR if the DUID indicates a scrambled type.
     * We need to peek at the DUID first from the raw data, but the DUID
     * bits at positions {0,1,74,75,244,245,318,319} should not be scrambled.
     * Actually in sdrtrunk, the XOR is applied to ALL bits first, then DUID
     * is extracted. The scrambling covers the entire timeslot. */
    if (scramble_seg != NULL) {
        timeslot_descramble(&result->descrambled, scramble_seg);
    }

    /* Extract DUID from descrambled data */
    result->duid = timeslot_get_duid(&result->descrambled);

    /* For unscrambled types, re-extract from the raw (non-XORed) data */
    if (!duid_is_scrambled(result->duid)) {
        result->duid = timeslot_get_duid(&result->data);
        /* Use raw data for unscrambled types */
        memcpy(&result->descrambled, &result->data, sizeof(binary_message_t));
    }

    result->crc = CRC_NONE;
}
