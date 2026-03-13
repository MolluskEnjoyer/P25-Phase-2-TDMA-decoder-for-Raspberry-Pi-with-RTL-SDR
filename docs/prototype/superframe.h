/**
 * P25 Phase 2 Superframe Fragment Detector — Header
 *
 * A superframe fragment = 720 dibits (1440 bits) containing:
 *   I-ISCH1 (20 dibits) + TS1 (160) + I-ISCH2 (20) + TS2 (160)
 *   + S-ISCH1/Sync1 (20) + TS3 (160) + S-ISCH2/Sync2 (20) + TS4 (160)
 *
 * The detector:
 *   1. Accumulates dibits in a circular buffer
 *   2. Detects dual sync patterns at offsets 360 and 540 (dibit units)
 *   3. Handles ±1 dibit stuffing/deletion for timing adjustments
 *   4. Broadcasts complete fragments for timeslot extraction
 *
 * Ported from DSheirer/sdrtrunk P25P2SuperFrameDetector.java.
 */
#ifndef P25P2_SUPERFRAME_H
#define P25P2_SUPERFRAME_H

#include "p25p2_types.h"
#include "sync_detector.h"
#include "timeslot.h"
#include "scrambling.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Superframe fragment size in dibits */
#define FRAGMENT_DIBITS     720
#define FRAGMENT_BITS       1440

/* Sync pattern positions within the fragment (in dibits) */
#define SYNC1_DIBIT_OFFSET  360
#define SYNC2_DIBIT_OFFSET  540

/* Number of timeslots per fragment */
#define TIMESLOTS_PER_FRAGMENT  4

/* Scrambling segment assignments per fragment:
 * Fragment N has segments: 4*N+0, 4*N+1, 4*N+2, 4*N+3
 * (for the 3-fragment superframe: fragment 0→seg 0-3, 1→seg 4-7, 2→seg 8-11)
 */
#define FRAGMENTS_PER_SUPERFRAME  3

/* Fragment callback type */
typedef void (*fragment_callback_t)(const binary_message_t *fragment,
                                     int fragment_index,
                                     void *user_data);

/* Timeslot callback type */
typedef void (*timeslot_callback_t)(const timeslot_result_t *timeslot,
                                     void *user_data);

typedef enum {
    SF_STATE_SEARCHING,     /* looking for initial sync */
    SF_STATE_SYNCED,        /* tracking sync */
    SF_STATE_LOST           /* lost sync, searching again */
} superframe_state_t;

typedef struct {
    /* Dibit accumulation buffer */
    uint8_t  dibit_buffer[FRAGMENT_DIBITS + 4];  /* +4 for stuffing */
    int      dibit_count;        /* current position in buffer */

    /* Sync tracking */
    sync_detector_t sync_det;
    superframe_state_t state;
    int      synced;             /* boolean */
    int      fragment_index;     /* 0, 1, 2 within superframe */
    int      sync_loss_count;    /* consecutive fragments without sync */

    /* Scrambling */
    scrambling_sequence_t scrambling;

    /* Callbacks */
    fragment_callback_t  fragment_cb;
    void                *fragment_user;
    timeslot_callback_t  timeslot_cb;
    void                *timeslot_user;
} superframe_detector_t;

/**
 * Initialize the superframe detector.
 */
void superframe_init(superframe_detector_t *sf);

/**
 * Feed a single dibit into the superframe detector.
 */
void superframe_push_dibit(superframe_detector_t *sf, dibit_t dibit);

/**
 * Set the scrambling key (WACN, System, NAC).
 */
void superframe_set_scramble_key(superframe_detector_t *sf,
                                  uint32_t wacn, uint32_t system, uint32_t nac);

/**
 * Register fragment callback.
 */
void superframe_set_fragment_callback(superframe_detector_t *sf,
                                       fragment_callback_t cb, void *user_data);

/**
 * Register timeslot callback.
 */
void superframe_set_timeslot_callback(superframe_detector_t *sf,
                                       timeslot_callback_t cb, void *user_data);

/**
 * Reset the superframe detector.
 */
void superframe_reset(superframe_detector_t *sf);

/**
 * Check if currently synced.
 */
int superframe_is_synced(const superframe_detector_t *sf);

#ifdef __cplusplus
}
#endif

#endif /* P25P2_SUPERFRAME_H */
