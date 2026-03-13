/**
 * P25 Phase 2 Sync Detector — Header
 *
 * Detects the 20-dibit (40-bit) sync pattern in a stream of dibits.
 * Uses a circular shift register and bit-error-count comparison against
 * all four rotation variants of the P25P2 sync pattern.
 *
 * Ported from DSheirer/sdrtrunk P25P2SyncDetector.java &
 * P25P2SyncPattern.java.
 */
#ifndef P25P2_SYNC_DETECTOR_H
#define P25P2_SYNC_DETECTOR_H

#include "p25p2_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Rotation correction constants (radians) */
#define ROTATION_NONE       0.0
#define ROTATION_PLUS_90    (M_PI / 2.0)
#define ROTATION_MINUS_90   (-M_PI / 2.0)
#define ROTATION_180        M_PI

/* Sync match result */
typedef struct {
    int  matched;               /* boolean: did we find sync? */
    int  bit_errors;            /* number of bit errors in best match */
    int  rotation;              /* 0 = normal, 1 = +90, 2 = −90, 3 = 180 */
    double correction;          /* PLL frequency correction (radians) */
} sync_result_t;

typedef struct {
    uint64_t shift_register;    /* 40-bit sliding window (LSB-packed) */
    int      threshold;         /* max allowed bit errors for match */
    int      synced;            /* are we currently in-sync? */
} sync_detector_t;

/**
 * Initialize the sync detector.
 */
void sync_detector_init(sync_detector_t *sd);

/**
 * Feed one dibit into the detector and check for sync.
 * Returns 1 in result.matched if sync was found.
 */
void sync_detector_push(sync_detector_t *sd, dibit_t dibit,
                         sync_result_t *result);

/**
 * Feed one dibit into the shift register without checking sync.
 */
void sync_detector_push_only(sync_detector_t *sd, dibit_t dibit);

/**
 * Set the synced state (affects threshold: synced → 7, unsynced → 4).
 */
void sync_detector_set_synced(sync_detector_t *sd, int synced);

/**
 * Reset the detector.
 */
void sync_detector_reset(sync_detector_t *sd);

#ifdef __cplusplus
}
#endif

#endif /* P25P2_SYNC_DETECTOR_H */
