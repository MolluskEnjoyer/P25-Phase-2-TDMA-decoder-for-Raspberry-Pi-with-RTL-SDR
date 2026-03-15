/*
 * p25p2_decode.h - P25 Phase 2 message decoder
 *
 * Parses timeslots into MAC messages, voice frames, and control data.
 * Implements Network Status Broadcast parsing for auto-detecting scramble parameters.
 */

#ifndef P25P2_DECODE_H
#define P25P2_DECODE_H

#include "p25p2_types.h"
#include "p25p2_framer.h"

/* MAC PDU types */
typedef enum {
    MAC_PDU_1_PTT      = 0,    /* Push-to-talk */
    MAC_PDU_2_END_PTT  = 1,    /* End push-to-talk */
    MAC_PDU_3_IDLE     = 2,    /* Idle */
    MAC_PDU_4_ACTIVE   = 3,    /* Active */
    MAC_PDU_5_HANGTIME = 4,    /* Hangtime */
} mac_pdu_type_t;

/* Key MAC Opcodes we care about for control information */
typedef enum {
    MAC_OP_PUSH_TO_TALK             = 0x00,
    MAC_OP_END_PUSH_TO_TALK         = 0x01,
    MAC_OP_IDLE                     = 0x02,
    MAC_OP_UNIT_TO_UNIT_VOICE_GRANT = 0x04,
    MAC_OP_UNIT_TO_UNIT_ANS_REQ    = 0x05,
    MAC_OP_TELEPHONE_GRANT          = 0x08,
    MAC_OP_SNDCP_DATA_GRANT        = 0x0C,
    MAC_OP_GROUP_VOICE_GRANT_UPD    = 0x21,
    MAC_OP_STATUS_UPDATE            = 0x28,
    MAC_OP_STATUS_QUERY             = 0x2A,
    MAC_OP_MESSAGE_UPDATE           = 0x2C,
    MAC_OP_RADIO_UNIT_MONITOR       = 0x2D,
    MAC_OP_CALL_ALERT               = 0x3C,
    MAC_OP_ACK_RESPONSE             = 0x3E,
    MAC_OP_QUEUED_RESPONSE          = 0x3F,
    MAC_OP_EXTENDED_FUNCTION        = 0x24,
    MAC_OP_DENY_RESPONSE            = 0x40,
    MAC_OP_GROUP_AFFILIATION_RSP    = 0x42,
    MAC_OP_UNIT_REG_RSP             = 0x4C,
    MAC_OP_UNIT_REG_CMD             = 0x4D,
    MAC_OP_AUTH_CMD                 = 0x50,
    MAC_OP_ADJACENT_STATUS          = 0x72,
    MAC_OP_RFSS_STATUS              = 0x7A,
    MAC_OP_NET_STATUS_IMPLICIT      = 0x7B,
    MAC_OP_NET_STATUS_EXPLICIT      = 0xFB,
    MAC_OP_IDENTIFIER_UPDATE        = 0x7D,
    MAC_OP_SYSTEM_SERVICE           = 0x7F,
} mac_opcode_t;

/* Decoded MAC message */
typedef struct {
    mac_pdu_type_t pdu_type;
    uint8_t opcode;
    int timeslot;
    bool valid;

    /* Common fields */
    uint32_t source_id;
    uint32_t target_id;
    uint16_t group_id;

    /* Network status (for scramble auto-detect) */
    int wacn;
    int system_id;
    int nac;

    /* Raw message text representation */
    char text[256];
} mac_message_t;

/* Decoder state (per timeslot) */
typedef struct {
    int timeslot;
    bool active_call;
    uint32_t current_source;
    uint32_t current_group;
    int voice_frame_count;
} decoder_state_t;

/* Voice timeslot callback: called when a voice timeslot is decoded
 * ts_bits: descrambled timeslot bits (320 bits, 1 bit per byte)
 * duid: DUID_VOICE_4 (0) or DUID_VOICE_2 (6)
 * timeslot: 0 or 1
 * group_id: active talkgroup on this timeslot (0 if unknown)
 * source_id: active source radio on this timeslot (0 if unknown) */
typedef void (*voice_callback_t)(const uint8_t *ts_bits, int duid,
                                 int timeslot, uint16_t group_id,
                                 uint32_t source_id, void *user_data);

/* PTT state callback: called on Push-to-talk / End Push-to-talk MAC messages.
 * is_ptt: true for PTT, false for END_PTT
 * group_id: talkgroup (from PTT), source_id: source radio */
typedef void (*ptt_callback_t)(bool is_ptt, uint16_t group_id,
                               uint32_t source_id, void *user_data);

/* Main decoder context */
typedef struct {
    decoder_state_t ts_state[2];    /* State for timeslot 1 and 2 */

    /* Scramble auto-detection */
    bool auto_detect_scramble;
    scramble_params_t detected_scramble;
    bool scramble_detected;

    /* Output callbacks */
    message_callback_t message_callback;
    voice_callback_t voice_callback;
    ptt_callback_t ptt_callback;
    void *callback_data;
    void *voice_callback_data;
    void *ptt_callback_data;

    /* Back-reference to framer for scramble updates */
    p25p2_framer_t *framer;

    int verbosity;
} p25p2_decoder_t;

void decoder_init(p25p2_decoder_t *dec, p25p2_framer_t *framer, bool auto_scramble, int verbosity);
void decoder_process_fragment(p25p2_decoder_t *dec, superframe_fragment_t *fragment);
void decoder_set_message_callback(p25p2_decoder_t *dec, message_callback_t cb, void *user_data);
void decoder_set_voice_callback(p25p2_decoder_t *dec, voice_callback_t cb, void *user_data);
void decoder_set_ptt_callback(p25p2_decoder_t *dec, ptt_callback_t cb, void *user_data);
void decoder_reset(p25p2_decoder_t *dec);

/* DUID name lookup */
const char *duid_name(duid_t duid);

/* MAC opcode name lookup */
const char *mac_opcode_name(uint8_t opcode);

#endif /* P25P2_DECODE_H */
