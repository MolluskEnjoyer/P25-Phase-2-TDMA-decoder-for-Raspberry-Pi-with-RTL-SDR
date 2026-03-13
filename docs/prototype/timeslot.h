/**
 * P25 Phase 2 Timeslot Processing — Header
 *
 * Handles:
 *   - DUID extraction from fragmented field positions
 *   - Timeslot descrambling (XOR with scrambling sequence)
 *   - Timeslot type classification and routing
 *
 * Each timeslot is 320 bits (160 dibits) within a superframe fragment.
 *
 * Timeslot data offsets within a 720-dibit (1440-bit) fragment:
 *   TS1:  20..179  (dibit offsets → bit 40..359)
 *   TS2: 200..359  (dibit offsets → bit 400..719)
 *   TS3: 380..539  (dibit offsets → bit 760..1079)
 *   TS4: 560..719  (dibit offsets → bit 1120..1439)
 *
 * DUID field is 8 bits (4-bit value + 4-bit parity) at fragmented
 * positions {0, 1, 74, 75, 244, 245, 318, 319} within each 320-bit
 * timeslot.
 *
 * Ported from DSheirer/sdrtrunk Timeslot.java.
 */
#ifndef P25P2_TIMESLOT_H
#define P25P2_TIMESLOT_H

#include "p25p2_types.h"
#include "scrambling.h"
#include "crc_p25.h"
#include "reed_solomon.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Timeslot number enum */
typedef enum {
    TIMESLOT_0 = 0,
    TIMESLOT_1 = 1
} timeslot_num_t;

/* Timeslot data offsets within a fragment (in DIBIT units) */
#define TS1_DIBIT_START   20
#define TS2_DIBIT_START  200
#define TS3_DIBIT_START  380
#define TS4_DIBIT_START  560
#define TS_DIBIT_LENGTH  160    /* 160 dibits = 320 bits */

/* DUID bit positions within a 320-bit timeslot */
#define DUID_FIELD_COUNT  8
extern const int DUID_BIT_POSITIONS[DUID_FIELD_COUNT];

/* Parsed timeslot result */
typedef struct {
    binary_message_t data;          /* 320-bit raw timeslot data */
    binary_message_t descrambled;   /* 320-bit data after XOR descrambling */
    data_unit_id_t   duid;          /* decoded DUID */
    timeslot_num_t   timeslot;      /* which timeslot (0 or 1) */
    int              segment_index; /* scrambling segment index (0..11) */
    crc_result_t     crc;           /* CRC result (for signaling types) */
} timeslot_result_t;

/**
 * Extract a timeslot from a fragment and descramble.
 *
 * @param fragment       The 1440-bit (720 dibit) superframe fragment
 * @param dibit_offset   Start offset in dibits (TS1_DIBIT_START, etc.)
 * @param scramble_seg   The 320-bit scrambling segment to XOR
 * @param ts_num         Timeslot number (0 or 1)
 * @param seg_idx        Scrambling segment index
 * @param result         Output timeslot result
 */
void timeslot_extract(const binary_message_t *fragment,
                       int dibit_offset,
                       const binary_message_t *scramble_seg,
                       timeslot_num_t ts_num,
                       int seg_idx,
                       timeslot_result_t *result);

/**
 * Extract the DUID from a 320-bit (descrambled) timeslot message.
 */
data_unit_id_t timeslot_get_duid(const binary_message_t *ts_data);

/**
 * Descramble timeslot data by XOR-ing with scrambling segment.
 */
void timeslot_descramble(binary_message_t *ts_data,
                          const binary_message_t *scramble_seg);

#ifdef __cplusplus
}
#endif

#endif /* P25P2_TIMESLOT_H */
