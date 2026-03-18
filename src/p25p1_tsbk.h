/*
 * p25p1_tsbk.h - P25 Phase 1 Trunking Signaling Block (TSBK) decoder
 *
 * Parses P25 Phase 1 control channel messages including:
 * - NID (Network ID) header parsing
 * - TSBK message extraction from HDU/LDU/TSDU frames
 * - Channel grant decoding (GRP_V_CH_GRANT, GRP_V_CH_GRANT_UPD)
 * - Identifier Update (IDEN_UP) for frequency table
 * - Network/System status broadcasts
 *
 * Reference: TIA-102.AABF (TSBK formats)
 */

#ifndef P25P1_TSBK_H
#define P25P1_TSBK_H

#include "p25p2_types.h"
#include <stdint.h>
#include <stdbool.h>

/* P25 Phase 1 Data Unit IDs (from NID) */
typedef enum {
    P25P1_DUID_HDU   = 0x0,   /* Header Data Unit */
    P25P1_DUID_TDU   = 0x3,   /* Terminator Data Unit */
    P25P1_DUID_LDU1  = 0x5,   /* Logical Link Data Unit 1 */
    P25P1_DUID_TSDU  = 0x7,   /* Trunking Signaling Data Unit */
    P25P1_DUID_LDU2  = 0xA,   /* Logical Link Data Unit 2 */
    P25P1_DUID_PDU   = 0xC,   /* Packet Data Unit */
    P25P1_DUID_TDULC = 0xF    /* Terminator with Link Control */
} p25p1_duid_t;

/* P25 TSBK Opcodes we need for trunking */
typedef enum {
    TSBK_GRP_V_CH_GRANT        = 0x00,  /* Group Voice Channel Grant */
    TSBK_GRP_V_CH_GRANT_UPD    = 0x02,  /* Group Voice Channel Grant Update */
    TSBK_GRP_V_CH_GRANT_UPD_EX = 0x03,  /* Group Voice Channel Grant Update Explicit */
    TSBK_UU_V_CH_GRANT         = 0x04,  /* Unit-to-Unit Voice Channel Grant */
    TSBK_UU_V_CH_GRANT_UPD     = 0x05,  /* Unit-to-Unit Voice Channel Grant Update */
    TSBK_TEL_INT_CH_GRANT      = 0x08,  /* Telephone Interconnect Channel Grant */
    TSBK_TEL_INT_CH_GRANT_UPD  = 0x09,  /* Telephone Interconnect Channel Grant Update */
    TSBK_NET_STATUS             = 0x3B,  /* Network Status Broadcast */
    TSBK_RFSS_STATUS            = 0x3A,  /* RFSS Status Broadcast */
    TSBK_ADJ_STATUS             = 0x3C,  /* Adjacent Status Broadcast */
    TSBK_IDEN_UP_TDMA           = 0x33,  /* Identifier Update TDMA */
    TSBK_IDEN_UP_VU             = 0x34,  /* Identifier Update VHF/UHF */
    TSBK_IDEN_UP                = 0x3D,  /* Identifier Update */
    TSBK_SYS_SVC                = 0x38,  /* System Service Broadcast */
    TSBK_GRP_AFF_RSP           = 0x28,  /* Group Affiliation Response */
    TSBK_UNIT_REG_RSP          = 0x2C,  /* Unit Registration Response */
    TSBK_ACK_RSP               = 0x20,  /* Acknowledge Response */
    TSBK_DENY_RSP              = 0x27,  /* Deny Response */
    TSBK_QUE_RSP               = 0x29,  /* Queued Response */
} tsbk_opcode_t;

/* Frequency band/identifier entry (from IDEN_UP messages) */
typedef struct {
    int identifier;         /* 4-bit band ID */
    double base_freq;       /* base frequency in Hz */
    double channel_spacing; /* channel spacing in Hz */
    double transmit_offset; /* transmit offset in Hz */
    int bandwidth;          /* bandwidth in Hz */
    bool phase2_tdma;       /* true if TDMA channel (Phase 2) */
    int slots_per_carrier;  /* 1 for FDMA, 2 for TDMA */
    bool valid;
} freq_band_t;

#define MAX_FREQ_BANDS 16

/* Channel number decoded to frequency */
typedef struct {
    int channel_num;        /* raw 16-bit channel number */
    int band_id;            /* upper 4 bits */
    int channel_offset;     /* lower 12 bits */
    double frequency;       /* computed frequency in Hz (0 if unknown band) */
} channel_freq_t;

/* TSBK channel grant message */
typedef struct {
    tsbk_opcode_t opcode;
    uint16_t group_id;
    uint32_t source_id;
    uint16_t channel_num;       /* raw channel number */
    uint16_t channel_num_upd;   /* second channel (for update messages) */
    uint16_t group_id_upd;      /* second group (for update messages) */
    channel_freq_t freq;        /* decoded frequency */
    channel_freq_t freq_upd;    /* decoded frequency for update */
    bool emergency;
    bool encrypted;
    bool valid;
} tsbk_grant_t;

/* Network status info */
typedef struct {
    uint32_t wacn;          /* 20-bit WACN */
    uint16_t system_id;     /* 12-bit system ID */
    uint16_t nac;           /* 12-bit NAC */
    uint8_t lra;            /* Location Registration Area */
    uint16_t rfss_id;       /* RFSS ID */
    uint16_t site_id;       /* Site ID */
    uint16_t channel_num;   /* Control channel number */
    bool valid;
} tsbk_net_status_t;

/* P25P1 frame sync detector state */
typedef struct {
    uint64_t shift_reg;
    int bit_count;
} p25p1_sync_t;

/* TSBK decoder context */
typedef struct {
    /* Frequency table from IDEN_UP messages */
    freq_band_t freq_bands[MAX_FREQ_BANDS];

    /* Network info */
    tsbk_net_status_t net_status;

    /* NID parsing state */
    p25p1_sync_t sync;
    bool synced;
    bool polarity_inverted;   /* true if FM output is negated (Q,I swap or 180° rotation) */
    int dibit_count;
    uint8_t frame_dibits[1500];   /* max frame size in dibits */
    int frame_dibit_count;
    p25p1_duid_t current_duid;
    uint16_t current_nac;

    /* Soft sync detection: ring buffer of last 24 analog symbol values.
     * Used for correlation-based sync detection which is ~20 dB better
     * than hard-decision Hamming distance matching. */
    float soft_buf[24];
    int soft_idx;
    float pending_soft;          /* set by caller before tsbk_feed_dibit */

    /* NID soft values: analog symbol values for the 33 NID-region symbols
     * (32 data + 1 status). Used by the Chase decoder to identify the
     * least-reliable bits and try alternative hard decisions. */
    float nid_soft[33];

    /* Soft analog values for the full frame (all dibits).
     * Used by soft-decision Viterbi trellis decoder for ~3 dB coding gain. */
    float frame_soft[1500];

    /* Expected NAC from config for Chase decoder NAC-guided filtering.
     * 0xFFFF = wildcard (accept any NAC). Otherwise Chase only accepts
     * BCH solutions whose NAC matches this value. */
    uint16_t expected_nac;

    /* TSDU accumulation (TSBK blocks within TSDU) */
    uint8_t tsbk_bits[96];       /* 96 payload bits per TSBK */

    /* Callbacks */
    void (*grant_callback)(const tsbk_grant_t *grant, void *user_data);
    void (*status_callback)(const tsbk_net_status_t *status, void *user_data);
    void *callback_data;

    int verbosity;
    int tsbk_count;       /* total TSBKs successfully decoded (CRC pass) */
    int crc_fail_count;   /* total TSBK CRC failures (corrupted frames) */
} tsbk_decoder_t;

/* Initialize TSBK decoder */
void tsbk_init(tsbk_decoder_t *dec, int verbosity);

/* Set expected NAC for Chase decoder NAC-guided filtering */
void tsbk_set_expected_nac(tsbk_decoder_t *dec, uint16_t nac);

/* Feed a dibit from C4FM demodulator */
void tsbk_feed_dibit(tsbk_decoder_t *dec, dibit_t dibit);

/* Set callbacks */
void tsbk_set_grant_callback(tsbk_decoder_t *dec,
    void (*cb)(const tsbk_grant_t *, void *), void *user_data);
void tsbk_set_status_callback(tsbk_decoder_t *dec,
    void (*cb)(const tsbk_net_status_t *, void *), void *user_data);

/* Decode a channel number to frequency using stored freq band table */
channel_freq_t tsbk_decode_channel(const tsbk_decoder_t *dec, uint16_t channel_num);

/* Reset state */
void tsbk_reset(tsbk_decoder_t *dec);

#endif /* P25P1_TSBK_H */
