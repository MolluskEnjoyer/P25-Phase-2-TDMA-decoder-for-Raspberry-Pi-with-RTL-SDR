/**
 * P25 Phase 2 TDMA Decoder — Common Types and Constants
 *
 * Ported from DSheirer/sdrtrunk (Java, GPL-3.0)
 * Reference: TIA-102.BBAC (P25 Phase 2 TDMA)
 */
#ifndef P25P2_TYPES_H
#define P25P2_TYPES_H

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ═══════════════════════════════════════════════════════════
 * Fundamental Constants
 * ═══════════════════════════════════════════════════════════ */
#define P25P2_SYMBOL_RATE           6000.0      /* symbols/sec */
#define P25P2_DEFAULT_SAMPLE_RATE   25000.0     /* Hz */
#define P25P2_SAMPLES_PER_SYMBOL    (P25P2_DEFAULT_SAMPLE_RATE / P25P2_SYMBOL_RATE)
#define P25P2_TIMESLOT_COUNT        2
#define P25P2_TIMESLOT_BITS         320         /* bits per timeslot */
#define P25P2_TIMESLOT_DIBITS       160         /* dibits per timeslot */
#define P25P2_ISCH_DIBITS           20          /* dibits per ISCH */
#define P25P2_ISCH_BITS             40          /* bits per ISCH */
#define P25P2_FRAGMENT_DIBITS       720         /* dibits per superframe fragment */
#define P25P2_FRAGMENT_BITS         1440        /* bits per superframe fragment */
#define P25P2_SUPERFRAME_FRAGMENTS  3           /* fragments per superframe */
#define P25P2_SUPERFRAME_TIMESLOTS  12          /* timeslots per superframe */
#define P25P2_SCRAMBLE_SEQ_TOTAL    4320        /* total LFSR output bits */
#define P25P2_SCRAMBLE_SEG_BITS     320         /* bits per scrambling segment */
#define P25P2_SCRAMBLE_SEGMENTS     12          /* segments per superframe */
#define P25P2_SYNC_DIBITS           20          /* dibits in sync pattern */
#define P25P2_SYNC_BITS             40          /* bits in sync pattern */
#define P25P2_CHANNEL_BW_HZ        12500       /* channel bandwidth */
#define P25P2_FILTER_PASS_HZ       6500.0      /* passband edge */
#define P25P2_FILTER_STOP_HZ       7200.0      /* stopband edge */

/* Fragment buffer oversize (2 extra dibits on each side for offset detection) */
#define P25P2_FRAGMENT_BUFFER_OVERSIZE  2

/* Sync pattern positions within fragment (dibit indices) */
#define P25P2_SYNC1_DIBIT_OFFSET    (360 + P25P2_FRAGMENT_BUFFER_OVERSIZE)
#define P25P2_SYNC2_DIBIT_OFFSET    (540 + P25P2_FRAGMENT_BUFFER_OVERSIZE)

/* Sync detection thresholds (hamming distance in bits) */
#define P25P2_SYNC_THRESHOLD_SYNCED     7   /* when already synchronized */
#define P25P2_SYNC_THRESHOLD_UNSYNCED   4   /* when searching for sync */

/* Sync loss broadcast interval: 3720 dibits (~0.62 sec at 6000 sym/s) */
#define P25P2_SYNC_LOSS_DIBIT_COUNT     3720

/* Misaligned sync dibit count */
#define P25P2_MISALIGNED_SYNC_DIBITS    (P25P2_FRAGMENT_DIBITS - 180)

/* ═══════════════════════════════════════════════════════════
 * Dibit Type (2-bit symbol)
 * ═══════════════════════════════════════════════════════════ */
typedef enum {
    DIBIT_D00_PLUS_1  = 0,  /* +1, +45°  */
    DIBIT_D01_PLUS_3  = 1,  /* +3, +135° */
    DIBIT_D10_MINUS_1 = 2,  /* -1, -135° */
    DIBIT_D11_MINUS_3 = 3   /* -3, -45°  */
} dibit_t;

/* Ideal phase angles for dibits (radians) */
static const float DIBIT_IDEAL_PHASE[] = {
    (float)( M_PI / 4.0),      /* D00: +45°  */
    (float)( 3.0 * M_PI / 4.0),/* D01: +135° */
    (float)(-3.0 * M_PI / 4.0),/* D10: -135° */
    (float)(-M_PI / 4.0)       /* D11: -45°  */
};

/* ═══════════════════════════════════════════════════════════
 * Complex Number (single precision)
 * ═══════════════════════════════════════════════════════════ */
typedef struct {
    float i;  /* in-phase (real) */
    float q;  /* quadrature (imaginary) */
} complex_f;

static inline complex_f complex_multiply(complex_f a, complex_f b) {
    complex_f r;
    r.i = a.i * b.i - a.q * b.q;
    r.q = a.i * b.q + a.q * b.i;
    return r;
}

static inline complex_f complex_conj_multiply(complex_f a, complex_f b) {
    /* a × conj(b) */
    complex_f r;
    r.i = a.i * b.i + a.q * b.q;
    r.q = a.q * b.i - a.i * b.q;
    return r;
}

static inline float complex_magnitude(complex_f c) {
    return sqrtf(c.i * c.i + c.q * c.q);
}

static inline complex_f complex_normalize(complex_f c) {
    float mag = complex_magnitude(c);
    if (mag > 0.0f) {
        c.i /= mag;
        c.q /= mag;
    }
    return c;
}

static inline complex_f complex_from_angle(double angle) {
    complex_f r;
    r.i = (float)cos(angle);
    r.q = (float)sin(angle);
    return r;
}

/* ═══════════════════════════════════════════════════════════
 * Binary Message (arbitrary-length bit array)
 * ═══════════════════════════════════════════════════════════ */
#define BITMSG_MAX_BYTES    600  /* enough for 4320 bits */

typedef struct {
    uint8_t  data[BITMSG_MAX_BYTES];
    uint16_t bit_length;
    uint16_t pointer;      /* for sequential add() operations */
    int      corrected_bit_errors;
} binary_message_t;

static inline void bitmsg_init(binary_message_t *msg, uint16_t bit_length) {
    memset(msg->data, 0, sizeof(msg->data));
    msg->bit_length = bit_length;
    msg->pointer = 0;
    msg->corrected_bit_errors = 0;
}

static inline bool bitmsg_get(const binary_message_t *msg, uint16_t bit_index) {
    return (msg->data[bit_index >> 3] >> (7 - (bit_index & 7))) & 1;
}

static inline void bitmsg_set(binary_message_t *msg, uint16_t bit_index) {
    msg->data[bit_index >> 3] |= (1 << (7 - (bit_index & 7)));
}

static inline void bitmsg_clear(binary_message_t *msg, uint16_t bit_index) {
    msg->data[bit_index >> 3] &= ~(1 << (7 - (bit_index & 7)));
}

static inline void bitmsg_set_value(binary_message_t *msg, uint16_t bit_index, bool value) {
    if (value) bitmsg_set(msg, bit_index);
    else bitmsg_clear(msg, bit_index);
}

static inline bool bitmsg_add(binary_message_t *msg, bool value) {
    if (msg->pointer >= msg->bit_length) return false;
    bitmsg_set_value(msg, msg->pointer++, value);
    return true;
}

static inline void bitmsg_xor(binary_message_t *msg, const binary_message_t *mask) {
    uint16_t bytes = (msg->bit_length < mask->bit_length ? msg->bit_length : mask->bit_length) >> 3;
    for (uint16_t i = 0; i <= bytes; i++) {
        msg->data[i] ^= mask->data[i];
    }
}

/* Extract sub-message [start, end) */
static inline void bitmsg_get_sub(const binary_message_t *src, uint16_t start, uint16_t end,
                                   binary_message_t *dst) {
    bitmsg_init(dst, end - start);
    for (uint16_t i = start; i < end; i++) {
        bitmsg_add(dst, bitmsg_get(src, i));
    }
}

/* Extract an integer from specified bit positions */
static inline uint32_t bitmsg_get_int(const binary_message_t *msg, uint16_t start, uint16_t length) {
    uint32_t value = 0;
    for (uint16_t i = 0; i < length; i++) {
        value = (value << 1) | (bitmsg_get(msg, start + i) ? 1 : 0);
    }
    return value;
}

/* ═══════════════════════════════════════════════════════════
 * P25 Phase 2 Sync Patterns (from FrameSync.java)
 *
 * 40-bit patterns stored as uint64_t (only lower 40 bits used)
 * ═══════════════════════════════════════════════════════════ */
#define P25P2_SYNC_NORMAL        0x575D57F7FFULL
#define P25P2_SYNC_ERR_90_CCW    0xFEFBFEAEAAULL
#define P25P2_SYNC_ERR_90_CW     0x0104015155ULL
#define P25P2_SYNC_ERR_180       0xA8A2A80800ULL
#define P25P2_SYNC_MASK_40       0xFFFFFFFFFFULL

/* P25 Phase 2 sync pattern as dibit array (from P25P2SyncPattern.java) */
static const dibit_t P25P2_SYNC_PATTERN_DIBITS[20] = {
    DIBIT_D01_PLUS_3, DIBIT_D01_PLUS_3, DIBIT_D01_PLUS_3, DIBIT_D11_MINUS_3,
    DIBIT_D01_PLUS_3, DIBIT_D01_PLUS_3, DIBIT_D11_MINUS_3, DIBIT_D01_PLUS_3,
    DIBIT_D01_PLUS_3, DIBIT_D01_PLUS_3, DIBIT_D01_PLUS_3, DIBIT_D11_MINUS_3,
    DIBIT_D11_MINUS_3, DIBIT_D11_MINUS_3, DIBIT_D01_PLUS_3, DIBIT_D11_MINUS_3,
    DIBIT_D11_MINUS_3, DIBIT_D11_MINUS_3, DIBIT_D11_MINUS_3, DIBIT_D11_MINUS_3
};

/* ═══════════════════════════════════════════════════════════
 * Data Unit ID (DUID) — from DataUnitID.java
 * ═══════════════════════════════════════════════════════════ */
typedef enum {
    DUID_VOICE_4          = 0,
    DUID_RESERVED_1       = 1,
    DUID_RESERVED_2       = 2,
    DUID_SCRAMBLED_SACCH  = 3,
    DUID_RESERVED_4       = 4,
    DUID_RESERVED_5       = 5,
    DUID_VOICE_2          = 6,
    DUID_RESERVED_7       = 7,
    DUID_RESERVED_8       = 8,
    DUID_SCRAMBLED_FACCH  = 9,
    DUID_SCRAMBLED_DATCH  = 10,
    DUID_RESERVED_B       = 11,
    DUID_UNSCRAMBLED_SACCH = 12,
    DUID_UNSCRAMBLED_LCCH = 13,
    DUID_RESERVED_E       = 14,
    DUID_UNSCRAMBLED_FACCH = 15,
    DUID_UNKNOWN          = -1
} data_unit_id_t;

/* Encoded DUID values (4-bit value + 4-bit parity = 8-bit) */
static const uint8_t DUID_ENCODED_VALUES[] = {
    0x00, /* VOICE_4 */
    0x17, /* RESERVED_1 */
    0x2E, /* RESERVED_2 */
    0x39, /* SCRAMBLED_SACCH */
    0x4B, /* RESERVED_4 */
    0x5C, /* RESERVED_5 */
    0x65, /* VOICE_2 */
    0x72, /* RESERVED_7 */
    0x8D, /* RESERVED_8 */
    0x9A, /* SCRAMBLED_FACCH */
    0xA3, /* SCRAMBLED_DATCH */
    0xB4, /* RESERVED_B */
    0xC6, /* UNSCRAMBLED_SACCH */
    0xD1, /* UNSCRAMBLED_LCCH */
    0xE8, /* RESERVED_E */
    0xFF  /* UNSCRAMBLED_FACCH */
};

/* DUID bit positions within 320-bit timeslot (fragmented) */
static const uint16_t DUID_BIT_POSITIONS[8] = { 0, 1, 74, 75, 244, 245, 318, 319 };

/**
 * Extract DUID from a 320-bit timeslot message.
 * Returns the closest matching DataUnitID.
 */
static inline data_unit_id_t duid_from_message(const binary_message_t *msg) {
    uint8_t encoded = 0;
    for (int i = 0; i < 8; i++) {
        encoded = (encoded << 1) | (bitmsg_get(msg, DUID_BIT_POSITIONS[i]) ? 1 : 0);
    }

    /* Exact match first */
    for (int d = 0; d <= 15; d++) {
        if (DUID_ENCODED_VALUES[d] == encoded) {
            return (data_unit_id_t)d;
        }
    }

    /* Find closest by hamming distance */
    int best_dist = 9;
    data_unit_id_t best = DUID_UNKNOWN;
    for (int d = 0; d <= 15; d++) {
        int dist = __builtin_popcount(DUID_ENCODED_VALUES[d] ^ encoded);
        if (dist < best_dist) {
            best_dist = dist;
            best = (data_unit_id_t)d;
        }
    }
    return best;
}

static inline bool duid_is_facch(data_unit_id_t duid) {
    return duid == DUID_SCRAMBLED_FACCH || duid == DUID_UNSCRAMBLED_FACCH;
}

static inline bool duid_is_sacch(data_unit_id_t duid) {
    return duid == DUID_SCRAMBLED_SACCH || duid == DUID_UNSCRAMBLED_SACCH;
}

static inline bool duid_is_lcch(data_unit_id_t duid) {
    return duid == DUID_UNSCRAMBLED_LCCH;
}

static inline bool duid_is_voice(data_unit_id_t duid) {
    return duid == DUID_VOICE_2 || duid == DUID_VOICE_4;
}

static inline bool duid_is_scrambled(data_unit_id_t duid) {
    return duid == DUID_SCRAMBLED_SACCH || duid == DUID_SCRAMBLED_FACCH ||
           duid == DUID_SCRAMBLED_DATCH;
}

/* ═══════════════════════════════════════════════════════════
 * Callback types
 * ═══════════════════════════════════════════════════════════ */
typedef void (*dibit_callback_t)(dibit_t dibit, void *user_data);
typedef void (*sync_callback_t)(int bit_errors, void *user_data);
typedef void (*message_callback_t)(const binary_message_t *msg, int timeslot,
                                    data_unit_id_t duid, void *user_data);
typedef void (*sync_loss_callback_t)(int dibits_since_sync, void *user_data);

/* ═══════════════════════════════════════════════════════════
 * Utility: popcount for hamming distance
 * ═══════════════════════════════════════════════════════════ */
static inline int hamming_distance_64(uint64_t a, uint64_t b) {
    uint64_t diff = a ^ b;
    /* Use built-in popcount if available, otherwise fallback */
#if defined(__GNUC__) || defined(__clang__)
    return __builtin_popcountll(diff);
#else
    int count = 0;
    while (diff) { count += (diff & 1); diff >>= 1; }
    return count;
#endif
}

/* Clamp a float to [-limit, +limit] */
static inline float clampf(float val, float limit) {
    if (val > limit) return limit;
    if (val < -limit) return -limit;
    return val;
}

#ifdef __cplusplus
}
#endif

#endif /* P25P2_TYPES_H */
