/*
 * p25p2_types.h - Common types and constants for P25 Phase 2 TDMA decoder
 *
 * Implements APCO-25 Phase 2 (TIA-102.BBAC) protocol constants.
 * This is a clean-room implementation based on the public P25 standard.
 */

#ifndef P25P2_TYPES_H
#define P25P2_TYPES_H

#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>

/* ---- Protocol Constants ---- */

#define P25P2_SYMBOL_RATE       6000.0    /* symbols per second */
#define P25P2_DEFAULT_SRATE     25000.0   /* default IQ sample rate */
#define P25P2_CHANNEL_BW        12500     /* channel bandwidth Hz */
#define P25P2_DIBITS_PER_SEC    3000      /* dibits per second (half symbol rate for 2 timeslots) */

/* Superframe fragment structure (720 dibits = 1440 bits) */
#define P25P2_FRAGMENT_DIBITS   720
#define P25P2_FRAGMENT_BITS     1440
#define P25P2_TIMESLOT_DIBITS   160
#define P25P2_TIMESLOT_BITS     320
#define P25P2_ISCH_DIBITS       20
#define P25P2_ISCH_BITS         40
#define P25P2_SYNC_DIBITS       20
#define P25P2_SYNC_BITS         40

/* Fragment layout (dibit offsets):
 * I-ISCH1(0-19) + TS1(20-179) + I-ISCH2(180-199) + TS2(200-359) +
 * S-ISCH1(360-379) + TS3(380-539) + S-ISCH2(540-559) + TS4(560-719)
 */
#define P25P2_ISCH1_OFFSET      0
#define P25P2_TS1_OFFSET        20
#define P25P2_ISCH2_OFFSET      180
#define P25P2_TS2_OFFSET        200
#define P25P2_SISCH1_OFFSET     360   /* Sync ISCH 1 */
#define P25P2_TS3_OFFSET        380
#define P25P2_SISCH2_OFFSET     540   /* Sync ISCH 2 */
#define P25P2_TS4_OFFSET        560

/* Sync detection thresholds (hamming distance) */
#define P25P2_SYNC_THRESH_LOCKED    7
#define P25P2_SYNC_THRESH_SEARCH    4

/* Timeslot identifiers */
#define P25P2_TIMESLOT_1        0
#define P25P2_TIMESLOT_2        1

/* LFSR for scrambling: G(x) = x^44 + x^40 + x^35 + x^29 + x^24 + x^10 + x^0
 * Implemented with taps at bit positions 43, 33, 19, 14, 8, 3 */
#define LFSR_MASK               0xFFFFFFFFFFFULL
#define LFSR_TAP_43             (1ULL << 43)
#define LFSR_TAP_33             (1ULL << 33)
#define LFSR_TAP_19             (1ULL << 19)
#define LFSR_TAP_14             (1ULL << 14)
#define LFSR_TAP_8              (1ULL << 8)
#define LFSR_TAP_3              (1ULL << 3)
#define LFSR_SCRAMBLE_LEN       4320  /* bits per superframe scramble sequence */

/* 40-bit sync pattern (20 dibits):
 * 01 01 01 11 01 01 11 01 01 01 01 11 11 11 01 11 11 11 11 11
 * = 0x575D57F7FF */
#define P25P2_SYNC_PATTERN      0x575D57F7FFULL

/* ---- Dibit type ---- */

typedef enum {
    DIBIT_00 = 0,   /* +1 constellation point */
    DIBIT_01 = 1,   /* +3 constellation point */
    DIBIT_10 = 2,   /* -1 constellation point */
    DIBIT_11 = 3    /* -3 constellation point */
} dibit_t;

/* ---- Data Unit ID (DUID) ---- */

typedef enum {
    DUID_VOICE_4          = 0,   /* 4V voice frames, encoded 0x00 */
    DUID_RESERVED_1       = 1,   /* encoded 0x17 */
    DUID_RESERVED_2       = 2,   /* encoded 0x2E */
    DUID_SCRAMBLED_SACCH  = 3,   /* encoded 0x39 */
    DUID_RESERVED_4       = 4,   /* encoded 0x4B */
    DUID_RESERVED_5       = 5,   /* encoded 0x5C */
    DUID_VOICE_2          = 6,   /* 2V+ESS voice frames, encoded 0x65 */
    DUID_RESERVED_7       = 7,   /* encoded 0x72 */
    DUID_RESERVED_8       = 8,   /* encoded 0x8D */
    DUID_SCRAMBLED_FACCH  = 9,   /* encoded 0x9A */
    DUID_SCRAMBLED_DATCH  = 10,  /* encoded 0xA3 (Motorola data) */
    DUID_RESERVED_B       = 11,  /* encoded 0xB4 */
    DUID_UNSCRAMBLED_SACCH = 12, /* encoded 0xC6 */
    DUID_UNSCRAMBLED_LCCH = 13,  /* encoded 0xD1 */
    DUID_RESERVED_E       = 14,  /* encoded 0xE8 */
    DUID_UNSCRAMBLED_FACCH = 15, /* encoded 0xFF */
    DUID_UNKNOWN          = -1
} duid_t;

/* DUID encoded values (4-bit value + 4-bit parity) */
static const uint8_t DUID_ENCODED[] = {
    0x00, 0x17, 0x2E, 0x39, 0x4B, 0x5C, 0x65, 0x72,
    0x8D, 0x9A, 0xA3, 0xB4, 0xC6, 0xD1, 0xE8, 0xFF
};

/* ---- Complex sample type ---- */

typedef struct {
    float i;
    float q;
} complex_sample_t;

/* ---- Scramble parameters ---- */

typedef struct {
    int wacn;       /* Wide Area Communications Network ID (20 bits) */
    int system;     /* System ID (12 bits) */
    int nac;        /* Network Access Code (12 bits) */
} scramble_params_t;

/* ---- Binary message buffer ---- */

typedef struct {
    uint8_t *data;      /* bit array stored as bytes (1 bit per byte for simplicity) */
    int length;         /* number of bits */
    int corrected_bits; /* number of corrected bit errors */
} binary_msg_t;

/* ---- Timeslot data ---- */

typedef struct {
    duid_t duid;
    int timeslot_num;       /* 0-11 in superframe, 0-3 in fragment */
    uint8_t bits[320];      /* raw 320 bits (1 bit per byte) */
    uint8_t descrambled[320]; /* descrambled bits */
    int64_t timestamp;
    bool valid;
} timeslot_t;

/* ---- Superframe fragment ---- */

typedef struct {
    uint8_t bits[1440];     /* 1440 bits (1 bit per byte) */
    dibit_t dibits[720];    /* 720 dibits */
    int bit_errors;
    int64_t timestamp;
    timeslot_t timeslots[4];
    uint8_t isch1[40];      /* I-ISCH 1 bits */
    uint8_t isch2[40];      /* I-ISCH 2 bits */
    uint8_t sisch1[40];     /* S-ISCH 1 bits (sync) */
    uint8_t sisch2[40];     /* S-ISCH 2 bits (sync) */
} superframe_fragment_t;

/* ---- Callback types ---- */

typedef void (*dibit_callback_t)(dibit_t dibit, void *user_data);
typedef void (*message_callback_t)(const char *msg, int timeslot, void *user_data);
typedef void (*fragment_callback_t)(superframe_fragment_t *fragment, void *user_data);

/* ---- Utility functions ---- */

static inline int popcount8(uint8_t x) {
    x = x - ((x >> 1) & 0x55);
    x = (x & 0x33) + ((x >> 2) & 0x33);
    return (x + (x >> 4)) & 0x0F;
}

static inline int hamming_distance_8(uint8_t a, uint8_t b) {
    return popcount8(a ^ b);
}

/* Allocate a binary message */
static inline binary_msg_t *binary_msg_create(int length) {
    binary_msg_t *msg = (binary_msg_t *)calloc(1, sizeof(binary_msg_t));
    if (msg) {
        msg->data = (uint8_t *)calloc(length, sizeof(uint8_t));
        msg->length = length;
        msg->corrected_bits = 0;
    }
    return msg;
}

static inline void binary_msg_free(binary_msg_t *msg) {
    if (msg) {
        free(msg->data);
        free(msg);
    }
}

/* Get a bit from binary message */
static inline uint8_t binary_msg_get(const binary_msg_t *msg, int index) {
    if (index >= 0 && index < msg->length)
        return msg->data[index] & 1;
    return 0;
}

/* Set a bit in binary message */
static inline void binary_msg_set(binary_msg_t *msg, int index, uint8_t val) {
    if (index >= 0 && index < msg->length)
        msg->data[index] = val & 1;
}

/* Extract an integer from bit array (MSB first) */
static inline uint32_t bits_to_int(const uint8_t *bits, int offset, int len) {
    uint32_t val = 0;
    for (int i = 0; i < len; i++) {
        val = (val << 1) | (bits[offset + i] & 1);
    }
    return val;
}

/* XOR two bit arrays */
static inline void bits_xor(uint8_t *dst, const uint8_t *src, int len) {
    for (int i = 0; i < len; i++) {
        dst[i] ^= src[i];
    }
}

#endif /* P25P2_TYPES_H */
