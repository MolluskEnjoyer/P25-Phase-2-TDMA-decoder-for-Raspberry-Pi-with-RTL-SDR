/*
 * p25p2_framer.h - P25 Phase 2 sync detection, superframe assembly, and scrambling
 *
 * Implements sync pattern detection, dibit buffering, superframe fragment
 * assembly, and LFSR-based descrambling per TIA-102.BBAC.
 */

#ifndef P25P2_FRAMER_H
#define P25P2_FRAMER_H

#include "p25p2_types.h"

/* ---- Dibit Delay Buffer ---- */

typedef struct {
    dibit_t *buffer;
    int size;
    int head;
    int count;
} dibit_delay_t;

void dibit_delay_init(dibit_delay_t *db, int size);
void dibit_delay_free(dibit_delay_t *db);
dibit_t dibit_delay_put(dibit_delay_t *db, dibit_t d);
dibit_t dibit_delay_get(dibit_delay_t *db, int offset);
void dibit_delay_get_range(dibit_delay_t *db, int start, int count, dibit_t *out);

/* ---- LFSR Scrambling Sequence Generator ---- */

typedef struct {
    uint64_t registers;
    int wacn;
    int system;
    int nac;
    bool initialized;
    uint8_t segments[12][320];  /* 12 timeslot scrambling segments, 320 bits each */
} lfsr_scramble_t;

void lfsr_init(lfsr_scramble_t *lfsr);
void lfsr_update(lfsr_scramble_t *lfsr, int wacn, int system, int nac);
bool lfsr_is_current(lfsr_scramble_t *lfsr, int wacn, int system, int nac);
const uint8_t *lfsr_get_segment(lfsr_scramble_t *lfsr, int timeslot_index);

/* ---- Sync Detector ---- */

typedef struct {
    uint64_t shift_reg;     /* 40-bit shift register for sync matching */
    int bit_count;
    bool synced;
    void (*sync_callback)(int bit_errors, void *user_data);
    void *callback_data;
} sync_detector_t;

void sync_init(sync_detector_t *sd);
void sync_feed_dibit(sync_detector_t *sd, dibit_t d);
int sync_check_pattern(const dibit_t *dibits, int count);

/* ---- Superframe Framer ---- */

#define FRAMER_BUF_OVERSIZE  2

typedef struct {
    /* Dibit buffers */
    dibit_delay_t fragment_buf;     /* 720 + 2*OVERSIZE dibits */
    dibit_delay_t sync_delay_buf;   /* 160 + OVERSIZE dibits */

    /* Scrambling */
    lfsr_scramble_t scramble;

    /* Sync detector */
    sync_detector_t sync_det;

    /* State */
    bool synchronized;
    int dibits_processed;
    int superframe_count;
    int timeslot_counter;   /* 0-11 across full superframe (3 fragments) */

    /* Callbacks */
    fragment_callback_t fragment_callback;
    void *callback_data;

    /* Sync detect notification */
    void (*sync_notify)(bool locked, void *user_data);
    void *sync_notify_data;
} p25p2_framer_t;

void framer_init(p25p2_framer_t *f);
void framer_free(p25p2_framer_t *f);
void framer_set_scramble(p25p2_framer_t *f, int wacn, int system, int nac);
void framer_set_fragment_callback(p25p2_framer_t *f, fragment_callback_t cb, void *user_data);
void framer_set_sync_notify(p25p2_framer_t *f, void (*cb)(bool, void*), void *user_data);
void framer_feed_dibit(p25p2_framer_t *f, dibit_t d);
void framer_reset(p25p2_framer_t *f);

#endif /* P25P2_FRAMER_H */
