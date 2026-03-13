/*
 * p25p2_framer.c - P25 Phase 2 sync detection and superframe assembly
 *
 * Implements the dibit-to-superframe pipeline:
 * 1. Dibit stream buffering in circular delay buffers
 * 2. 40-bit sync pattern detection (hamming distance matching)
 * 3. Superframe fragment assembly (720 dibits)
 * 4. LFSR scrambling sequence generation and descrambling
 */

#include "p25p2_framer.h"
#include <string.h>
#include <stdio.h>
#include <limits.h>

/* ===== Dibit Delay Buffer ===== */

void dibit_delay_init(dibit_delay_t *db, int size)
{
    db->buffer = (dibit_t *)calloc(size, sizeof(dibit_t));
    db->size = size;
    db->head = 0;
    db->count = 0;
}

void dibit_delay_free(dibit_delay_t *db)
{
    if (db->buffer) {
        free(db->buffer);
        db->buffer = NULL;
    }
}

/* Put a dibit, return the one that was displaced */
dibit_t dibit_delay_put(dibit_delay_t *db, dibit_t d)
{
    dibit_t old = db->buffer[db->head];
    db->buffer[db->head] = d;
    db->head = (db->head + 1) % db->size;
    if (db->count < db->size) db->count++;
    return old;
}

/* Get dibit at offset from oldest */
dibit_t dibit_delay_get(dibit_delay_t *db, int offset)
{
    int idx = (db->head + offset) % db->size;
    return db->buffer[idx];
}

/* Get a range of dibits starting at offset from oldest */
void dibit_delay_get_range(dibit_delay_t *db, int start, int count, dibit_t *out)
{
    for (int i = 0; i < count; i++) {
        int idx = (db->head + start + i) % db->size;
        out[i] = db->buffer[idx];
    }
}

/* ===== LFSR Scrambling Sequence Generator ===== */

void lfsr_init(lfsr_scramble_t *lfsr)
{
    memset(lfsr, 0, sizeof(lfsr_scramble_t));
}

static bool lfsr_get_tap(uint64_t reg, uint64_t tap)
{
    return (reg & tap) == tap;
}

static bool lfsr_next(lfsr_scramble_t *lfsr)
{
    bool output = lfsr_get_tap(lfsr->registers, LFSR_TAP_43);
    bool feedback = output;

    feedback ^= lfsr_get_tap(lfsr->registers, LFSR_TAP_33);
    feedback ^= lfsr_get_tap(lfsr->registers, LFSR_TAP_19);
    feedback ^= lfsr_get_tap(lfsr->registers, LFSR_TAP_14);
    feedback ^= lfsr_get_tap(lfsr->registers, LFSR_TAP_8);
    feedback ^= lfsr_get_tap(lfsr->registers, LFSR_TAP_3);

    lfsr->registers <<= 1;
    lfsr->registers &= LFSR_MASK;

    if (feedback)
        lfsr->registers |= 1;

    return output;
}

void lfsr_update(lfsr_scramble_t *lfsr, int wacn, int system, int nac)
{
    if (lfsr_is_current(lfsr, wacn, system, nac))
        return;

    lfsr->wacn = wacn;
    lfsr->system = system;
    lfsr->nac = nac;

    /* Compute seed from WACN, System, NAC */
    lfsr->registers = ((uint64_t)(wacn & 0xFFFFF)) << 24;
    lfsr->registers |= ((uint64_t)(system & 0xFFF)) << 12;
    lfsr->registers |= (uint64_t)(nac & 0xFFF);

    if (lfsr->registers == 0)
        lfsr->registers = LFSR_MASK;

    /* Generate full 4320-bit scrambling sequence */
    uint8_t full_seq[LFSR_SCRAMBLE_LEN];
    for (int i = 0; i < LFSR_SCRAMBLE_LEN; i++) {
        full_seq[i] = lfsr_next(lfsr) ? 1 : 0;
    }

    /* Chop into 12 segments of 320 bits each
     * The scrambling sequence starts at the midpoint of the first ISCH (bit 20)
     * and each segment spans 320 bits of a 360-bit interval */
    for (int seg = 0; seg < 12; seg++) {
        int offset = 20 + seg * 360;
        memcpy(lfsr->segments[seg], &full_seq[offset], 320);
    }

    lfsr->initialized = true;
}

bool lfsr_is_current(lfsr_scramble_t *lfsr, int wacn, int system, int nac)
{
    return lfsr->initialized &&
           lfsr->wacn == wacn &&
           lfsr->system == system &&
           lfsr->nac == nac;
}

const uint8_t *lfsr_get_segment(lfsr_scramble_t *lfsr, int timeslot_index)
{
    if (timeslot_index >= 0 && timeslot_index < 12)
        return lfsr->segments[timeslot_index];
    return lfsr->segments[0];
}

/* ===== Sync Pattern Matching ===== */

/* P25P2 sync pattern as array of dibits for comparison */
static const dibit_t SYNC_DIBITS[20] = {
    DIBIT_01, DIBIT_01, DIBIT_01, DIBIT_11,
    DIBIT_01, DIBIT_01, DIBIT_11, DIBIT_01,
    DIBIT_01, DIBIT_01, DIBIT_01, DIBIT_11,
    DIBIT_11, DIBIT_11, DIBIT_01, DIBIT_11,
    DIBIT_11, DIBIT_11, DIBIT_11, DIBIT_11
};

void sync_init(sync_detector_t *sd)
{
    memset(sd, 0, sizeof(sync_detector_t));
}

/* Feed a dibit and check for sync pattern in the shift register */
void sync_feed_dibit(sync_detector_t *sd, dibit_t d)
{
    /* Shift in 2 bits */
    sd->shift_reg = ((sd->shift_reg << 2) | (d & 0x03)) & 0xFFFFFFFFFFULL;
    sd->bit_count += 2;

    if (sd->bit_count >= P25P2_SYNC_BITS) {
        /* Check hamming distance to sync pattern */
        uint64_t diff = sd->shift_reg ^ P25P2_SYNC_PATTERN;
        int errors = 0;
        while (diff) {
            errors += diff & 1;
            diff >>= 1;
        }

        int threshold = sd->synced ? P25P2_SYNC_THRESH_LOCKED : P25P2_SYNC_THRESH_SEARCH;

        if (errors <= threshold) {
            if (sd->sync_callback)
                sd->sync_callback(errors, sd->callback_data);
        }
    }
}

/* Check sync pattern against an array of dibits, return bit error count */
int sync_check_pattern(const dibit_t *dibits, int count)
{
    if (count < 20) return 40;  /* max errors */

    int errors = 0;
    for (int i = 0; i < 20; i++) {
        if (SYNC_DIBITS[i] != dibits[i]) {
            int mask = SYNC_DIBITS[i] ^ dibits[i];
            errors += (mask == 3) ? 2 : 1;
        }
    }
    return errors;
}

/* ===== Superframe Framer ===== */

static void framer_check_sync(p25p2_framer_t *f, int sync_bit_errors);
static void framer_broadcast_fragment(p25p2_framer_t *f, int bit_errors, int dibit_offset);

/* Sync detector callback - wired to the framer */
static void sync_detected_cb(int bit_errors, void *user_data)
{
    p25p2_framer_t *f = (p25p2_framer_t *)user_data;
    framer_check_sync(f, bit_errors);
}

void framer_init(p25p2_framer_t *f)
{
    memset(f, 0, sizeof(p25p2_framer_t));

    dibit_delay_init(&f->fragment_buf, P25P2_FRAGMENT_DIBITS + 2 * FRAMER_BUF_OVERSIZE);
    dibit_delay_init(&f->sync_delay_buf, 160 + FRAMER_BUF_OVERSIZE);

    lfsr_init(&f->scramble);

    sync_init(&f->sync_det);
    f->sync_det.sync_callback = sync_detected_cb;
    f->sync_det.callback_data = f;

    f->synchronized = false;
    f->dibits_processed = 0;
    f->superframe_count = 0;
    f->timeslot_counter = 0;
}

void framer_free(p25p2_framer_t *f)
{
    dibit_delay_free(&f->fragment_buf);
    dibit_delay_free(&f->sync_delay_buf);
}

void framer_set_scramble(p25p2_framer_t *f, int wacn, int system, int nac)
{
    lfsr_update(&f->scramble, wacn, system, nac);
}

void framer_set_fragment_callback(p25p2_framer_t *f, fragment_callback_t cb, void *user_data)
{
    f->fragment_callback = cb;
    f->callback_data = user_data;
}

void framer_set_sync_notify(p25p2_framer_t *f, void (*cb)(bool, void*), void *user_data)
{
    f->sync_notify = cb;
    f->sync_notify_data = user_data;
}

/* Get sync bit error count at a specific offset in the fragment buffer */
static int framer_get_sync_errors(p25p2_framer_t *f, int offset)
{
    dibit_t dibits[20];
    dibit_delay_get_range(&f->fragment_buf, offset, 20, dibits);
    return sync_check_pattern(dibits, 20);
}

/* Try to find a small offset (-2 to +2) that gives a good sync match */
static int framer_find_sync_offset(p25p2_framer_t *f, int base_offset)
{
    for (int delta = -1; delta <= 1; delta += 2) {
        if (framer_get_sync_errors(f, base_offset + delta) <=
            P25P2_SYNC_THRESH_LOCKED - 1)
            return delta;
    }
    for (int delta = -2; delta <= 2; delta += 4) {
        if (framer_get_sync_errors(f, base_offset + delta) <=
            P25P2_SYNC_THRESH_LOCKED - 2)
            return delta;
    }
    return INT_MIN;  /* invalid */
}

/* Extract fragment from buffer and broadcast */
static void framer_broadcast_fragment(p25p2_framer_t *f, int bit_errors, int dibit_offset)
{
    superframe_fragment_t frag;
    memset(&frag, 0, sizeof(frag));
    frag.bit_errors = bit_errors;
    frag.timestamp = 0; /* TODO: compute from sample counter */

    /* Extract 720 dibits from fragment buffer */
    int start = FRAMER_BUF_OVERSIZE + dibit_offset;
    dibit_delay_get_range(&f->fragment_buf, start, P25P2_FRAGMENT_DIBITS, frag.dibits);

    /* Convert dibits to bits */
    for (int i = 0; i < P25P2_FRAGMENT_DIBITS; i++) {
        frag.bits[i * 2]     = (frag.dibits[i] >> 1) & 1;
        frag.bits[i * 2 + 1] = frag.dibits[i] & 1;
    }

    /* Extract ISCH segments */
    memcpy(frag.isch1, &frag.bits[P25P2_ISCH1_OFFSET * 2], P25P2_ISCH_BITS);
    memcpy(frag.isch2, &frag.bits[P25P2_ISCH2_OFFSET * 2], P25P2_ISCH_BITS);
    memcpy(frag.sisch1, &frag.bits[P25P2_SISCH1_OFFSET * 2], P25P2_ISCH_BITS);
    memcpy(frag.sisch2, &frag.bits[P25P2_SISCH2_OFFSET * 2], P25P2_ISCH_BITS);

    /* Extract and descramble timeslots */
    int ts_offsets[] = { P25P2_TS1_OFFSET, P25P2_TS2_OFFSET, P25P2_TS3_OFFSET, P25P2_TS4_OFFSET };

    for (int t = 0; t < 4; t++) {
        timeslot_t *ts = &frag.timeslots[t];
        int bit_off = ts_offsets[t] * 2;

        memcpy(ts->bits, &frag.bits[bit_off], P25P2_TIMESLOT_BITS);

        /* Descramble if LFSR is initialized */
        int seg_idx = f->timeslot_counter + t;
        if (seg_idx >= 12) seg_idx -= 12;

        memcpy(ts->descrambled, ts->bits, P25P2_TIMESLOT_BITS);
        if (f->scramble.initialized) {
            const uint8_t *seg = lfsr_get_segment(&f->scramble, seg_idx);
            bits_xor(ts->descrambled, seg, P25P2_TIMESLOT_BITS);
        }

        /* Parse DUID from first 8 bits of descrambled timeslot */
        uint32_t duid_val = bits_to_int(ts->descrambled, 0, 8);
        ts->duid = DUID_UNKNOWN;
        for (int d = 0; d < 16; d++) {
            if (DUID_ENCODED[d] == (uint8_t)duid_val) {
                ts->duid = (duid_t)d;
                break;
            }
        }
        /* If exact match failed, try closest with <=2 bit errors */
        if (ts->duid == DUID_UNKNOWN) {
            int best_errors = 8;
            for (int d = 0; d < 16; d++) {
                int errs = hamming_distance_8(DUID_ENCODED[d], (uint8_t)duid_val);
                if (errs < best_errors) {
                    best_errors = errs;
                    ts->duid = (duid_t)d;
                }
            }
            if (best_errors > 2)
                ts->duid = DUID_UNKNOWN;
        }

        ts->timeslot_num = (t % 2);  /* 0=TS1, 1=TS2 alternating */
        ts->timestamp = frag.timestamp;
        ts->valid = (ts->duid != DUID_UNKNOWN);
    }

    /* Update timeslot counter (wraps every 12 = 3 fragments × 4 timeslots) */
    f->timeslot_counter = (f->timeslot_counter + 4) % 12;
    f->superframe_count++;
    f->dibits_processed = 0;

    /* Broadcast fragment */
    if (f->fragment_callback)
        f->fragment_callback(&frag, f->callback_data);
}

/* Check for sync and process fragment */
static void framer_check_sync(p25p2_framer_t *f, int sync_detector_errors)
{
    if (f->dibits_processed <= 0) return;

    if (f->synchronized) {
        /* Check both sync positions in the fragment buffer */
        int sync1_off = P25P2_SISCH1_OFFSET + FRAMER_BUF_OVERSIZE;
        int sync2_off = P25P2_SISCH2_OFFSET + FRAMER_BUF_OVERSIZE;

        int s1_err = framer_get_sync_errors(f, sync1_off);
        int s2_err = framer_get_sync_errors(f, sync2_off);

        if (s1_err <= P25P2_SYNC_THRESH_LOCKED && s2_err <= P25P2_SYNC_THRESH_LOCKED) {
            framer_broadcast_fragment(f, s1_err + s2_err, 0);
            return;
        }

        /* Try small offsets to recover from dibit stuffing/deletion */
        if (s1_err <= P25P2_SYNC_THRESH_LOCKED) {
            int s2_delta = framer_find_sync_offset(f, sync2_off);
            if (s2_delta != INT_MIN) {
                framer_broadcast_fragment(f, s1_err + s2_err, 0);
                return;
            }
        }

        if (s2_err <= P25P2_SYNC_THRESH_LOCKED) {
            int s1_delta = framer_find_sync_offset(f, sync1_off);
            if (s1_delta != INT_MIN) {
                framer_broadcast_fragment(f, s1_err + s2_err, s1_delta);
                return;
            }
        }

        /* Lost sync */
        f->synchronized = false;
        if (f->sync_notify)
            f->sync_notify(false, f->sync_notify_data);
        return;
    }

    /* Not synchronized - the sync detector triggered */
    int sync1_off = P25P2_SISCH1_OFFSET + FRAMER_BUF_OVERSIZE;
    int s1_err = framer_get_sync_errors(f, sync1_off);

    if (s1_err <= P25P2_SYNC_THRESH_SEARCH) {
        f->synchronized = true;
        if (f->sync_notify)
            f->sync_notify(true, f->sync_notify_data);
        framer_broadcast_fragment(f, s1_err + sync_detector_errors, 0);
    } else {
        /* Misaligned: wait for next fragment */
        f->synchronized = true;
        f->dibits_processed = P25P2_FRAGMENT_DIBITS - 180;
    }
}

/* Main dibit input */
void framer_feed_dibit(p25p2_framer_t *f, dibit_t d)
{
    f->dibits_processed++;

    dibit_delay_put(&f->fragment_buf, d);

    if (f->synchronized) {
        dibit_delay_put(&f->sync_delay_buf, d);

        if (f->dibits_processed >= P25P2_FRAGMENT_DIBITS) {
            framer_check_sync(f, 0);
        }
    } else {
        /* Feed sync detector through delay buffer */
        dibit_t delayed = dibit_delay_put(&f->sync_delay_buf, d);
        sync_feed_dibit(&f->sync_det, delayed);
    }
}

void framer_reset(p25p2_framer_t *f)
{
    f->synchronized = false;
    f->dibits_processed = 0;
    f->timeslot_counter = 0;
}
