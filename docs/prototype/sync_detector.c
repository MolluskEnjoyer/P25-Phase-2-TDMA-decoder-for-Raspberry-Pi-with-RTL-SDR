/**
 * P25 Phase 2 Sync Detector — Implementation
 *
 * Maintains a 40-bit shift register. Each incoming dibit is shifted in.
 * On each push, the register is compared (Hamming distance) against four
 * rotational variants of the P25P2 sync word.
 *
 * The four variants are:
 *   NORMAL       = 0x575D57F7FF  (rotation 0°)
 *   ERROR_90_CW  = 0xABEC6B75FF  (rotation +90°, apply −90° correction)
 *   ERROR_90_CCW = 0x4413944AFF  (rotation −90°, apply +90° correction)
 *   ERROR_180    = 0xA8A2A80800  (rotation 180°, apply 180° correction)
 *
 * Thresholds:
 *   Synced:   ≤ 7 bit errors
 *   Unsynced: ≤ 4 bit errors
 *
 * Ported from DSheirer/sdrtrunk P25P2SyncDetector.java.
 */
#include "sync_detector.h"

/* Sync pattern variants (40-bit each) */
#define SYNC_NORMAL       0x575D57F7FFULL
#define SYNC_ERROR_90_CW  0xABEC6B75FFULL
#define SYNC_ERROR_90_CCW 0x4413944AFFULL
#define SYNC_ERROR_180    0xA8A2A80800ULL

/* Sync match thresholds */
#define THRESHOLD_SYNCED    7
#define THRESHOLD_UNSYNCED  4

/* Mask for 40 bits */
#define SYNC_MASK           0xFFFFFFFFFFULL

/* Number of sync patterns to check */
#define NUM_PATTERNS 4

static const uint64_t sync_patterns[NUM_PATTERNS] = {
    SYNC_NORMAL,
    SYNC_ERROR_90_CW,
    SYNC_ERROR_90_CCW,
    SYNC_ERROR_180
};

static const double corrections[NUM_PATTERNS] = {
    ROTATION_NONE,
    ROTATION_MINUS_90,   /* detected CW error → correct CCW */
    ROTATION_PLUS_90,    /* detected CCW error → correct CW */
    ROTATION_180
};

/* ------------------------------------------------------------------ */
/*  Public API                                                          */
/* ------------------------------------------------------------------ */
void sync_detector_init(sync_detector_t *sd)
{
    sd->shift_register = 0;
    sd->synced         = 0;
    sd->threshold      = THRESHOLD_UNSYNCED;
}

void sync_detector_push(sync_detector_t *sd, dibit_t dibit,
                         sync_result_t *result)
{
    /* shift in 2 bits */
    sd->shift_register = ((sd->shift_register << 2) | (uint64_t)dibit) & SYNC_MASK;

    result->matched    = 0;
    result->bit_errors = 40;
    result->rotation   = 0;
    result->correction = 0.0;

    /* check all four rotations */
    for (int i = 0; i < NUM_PATTERNS; i++) {
        int errors = hamming_distance_64(sd->shift_register, sync_patterns[i]);
        if (errors <= sd->threshold && errors < result->bit_errors) {
            result->matched    = 1;
            result->bit_errors = errors;
            result->rotation   = i;
            result->correction = corrections[i];
        }
    }
}

void sync_detector_push_only(sync_detector_t *sd, dibit_t dibit)
{
    sd->shift_register = ((sd->shift_register << 2) | (uint64_t)dibit) & SYNC_MASK;
}

void sync_detector_set_synced(sync_detector_t *sd, int synced)
{
    sd->synced    = synced;
    sd->threshold = synced ? THRESHOLD_SYNCED : THRESHOLD_UNSYNCED;
}

void sync_detector_reset(sync_detector_t *sd)
{
    sd->shift_register = 0;
    sd->synced         = 0;
    sd->threshold      = THRESHOLD_UNSYNCED;
}
