/*
 * p25p2_decode.c - P25 Phase 2 message decoder implementation
 *
 * Parses superframe fragments into timeslots, extracts MAC messages from
 * SACCH/FACCH signaling timeslots, and voice frame indicators from voice timeslots.
 * Implements auto-detection of scramble parameters from Network Status Broadcast.
 */

#include "p25p2_decode.h"
#include "error_correct.h"
#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include <time.h>

/* ---- DUID Name Table ---- */

static const char *DUID_NAMES[] = {
    "VOICE-4", "RSVD-1", "RSVD-2", "SACCH-S", "RSVD-4", "RSVD-5",
    "VOICE-2", "RSVD-7", "RSVD-8", "FACCH-S", "DATCH-S", "RSVD-B",
    "SACCH-U", "LCCH-U", "RSVD-E", "FACCH-U"
};

const char *duid_name(duid_t duid)
{
    if (duid >= 0 && duid <= 15)
        return DUID_NAMES[duid];
    return "UNKNOWN";
}

/* ---- MAC Opcode Names ---- */

const char *mac_opcode_name(uint8_t opcode)
{
    switch (opcode) {
        case 0x00: return "PUSH_TO_TALK";
        case 0x01: return "END_PUSH_TO_TALK";
        case 0x02: return "IDLE";
        case 0x04: return "UNIT_TO_UNIT_VOICE_GRANT";
        case 0x05: return "UNIT_TO_UNIT_ANS_REQ";
        case 0x08: return "TELEPHONE_GRANT";
        case 0x0C: return "SNDCP_DATA_GRANT";
        case 0x21: return "GROUP_VOICE_CHANNEL_GRANT_UPDATE";
        case 0x24: return "EXTENDED_FUNCTION";
        case 0x28: return "STATUS_UPDATE";
        case 0x2A: return "STATUS_QUERY";
        case 0x2C: return "MESSAGE_UPDATE";
        case 0x3C: return "CALL_ALERT";
        case 0x3E: return "ACK_RESPONSE";
        case 0x3F: return "QUEUED_RESPONSE";
        case 0x40: return "DENY_RESPONSE";
        case 0x42: return "GROUP_AFFILIATION_RESPONSE";
        case 0x44: return "GROUP_AFFILIATION_QUERY";
        case 0x4C: return "UNIT_REGISTRATION_RESPONSE";
        case 0x4D: return "UNIT_REGISTRATION_CMD";
        case 0x50: return "AUTH_CMD";
        case 0x54: return "DEREGISTRATION_ACK";
        case 0x58: return "ROAMING_ADDRESS_CMD";
        case 0x6A: return "ROAMING_ADDRESS_UPDATE";
        case 0x72: return "ADJACENT_STATUS_BROADCAST";
        case 0x76: return "IDENTIFIER_UPDATE_VHF_UHF";
        case 0x7A: return "RFSS_STATUS_BROADCAST";
        case 0x7B: return "NETWORK_STATUS_BROADCAST_IMPLICIT";
        case 0x7C: return "NETWORK_STATUS_BROADCAST";
        case 0x7D: return "IDENTIFIER_UPDATE";
        case 0x7F: return "SYSTEM_SERVICE_BROADCAST";
        case 0xFB: return "NETWORK_STATUS_BROADCAST_EXPLICIT";
        case 0xFC: return "SECONDARY_CONTROL_CHANNEL";
        default: return "UNKNOWN";
    }
}

/* ---- Decoder Init ---- */

void decoder_init(p25p2_decoder_t *dec, p25p2_framer_t *framer, bool auto_scramble, int verbosity)
{
    memset(dec, 0, sizeof(p25p2_decoder_t));
    dec->framer = framer;
    dec->auto_detect_scramble = auto_scramble;
    dec->verbosity = verbosity;

    dec->ts_state[0].timeslot = P25P2_TIMESLOT_1;
    dec->ts_state[1].timeslot = P25P2_TIMESLOT_2;
}

void decoder_set_message_callback(p25p2_decoder_t *dec, message_callback_t cb, void *user_data)
{
    dec->message_callback = cb;
    dec->callback_data = user_data;
}

void decoder_set_voice_callback(p25p2_decoder_t *dec, voice_callback_t cb, void *user_data)
{
    dec->voice_callback = cb;
    dec->voice_callback_data = user_data;
}

void decoder_set_ptt_callback(p25p2_decoder_t *dec, ptt_callback_t cb, void *user_data)
{
    dec->ptt_callback = cb;
    dec->ptt_callback_data = user_data;
}

/* ---- Output Helper ---- */

static void decoder_output(p25p2_decoder_t *dec, int timeslot, const char *fmt, ...)
{
    char buf[512];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);

    if (dec->message_callback)
        dec->message_callback(buf, timeslot, dec->callback_data);
}

/* ---- Parse MAC message from signaling timeslot ---- */

static void parse_mac_message(p25p2_decoder_t *dec, const timeslot_t *ts,
                              const uint8_t *data, int bit_offset, int bit_length)
{
    if (bit_length < 16) return;

    /* MAC header: first 8 bits after DUID are MAC PDU type + opcode */
    int off = bit_offset;
    uint8_t pdu_byte = (uint8_t)bits_to_int(data, off, 8);
    off += 8;
    uint8_t opcode = (uint8_t)bits_to_int(data, off, 8);
    off += 8;

    int ts_num = ts->timeslot_num;

    if (dec->verbosity >= 2) {
        decoder_output(dec, ts_num, "  MAC PDU=0x%02X OP=0x%02X (%s)",
                       pdu_byte, opcode, mac_opcode_name(opcode));
    }

    /* Network Status Broadcast (Implicit) - 0x7B
     * Contains WACN(20), System(12), NAC(12) for scramble parameter auto-detection */
    if (opcode == MAC_OP_NET_STATUS_IMPLICIT && bit_length >= 88) {
        /* Extract WACN, System, NAC from known bit positions */
        int wacn   = (int)bits_to_int(data, off, 20); off += 20;
        int sys_id = (int)bits_to_int(data, off, 12); off += 12;
        /* Skip some fields to find NAC */
        off += 4;  /* LRA */
        int nac = (int)bits_to_int(data, off, 12);

        decoder_output(dec, ts_num, "  NET_STATUS: WACN=0x%05X SYS=0x%03X NAC=0x%03X",
                       wacn, sys_id, nac);

        if (dec->auto_detect_scramble) {
            if (dec->detected_scramble.wacn != wacn ||
                dec->detected_scramble.system != sys_id ||
                dec->detected_scramble.nac != nac) {
                dec->detected_scramble.wacn = wacn;
                dec->detected_scramble.system = sys_id;
                dec->detected_scramble.nac = nac;
                dec->scramble_detected = true;

                decoder_output(dec, -1, "*** SCRAMBLE DETECTED: WACN=0x%05X SYS=0x%03X NAC=0x%03X",
                               wacn, sys_id, nac);

                /* Update framer's scrambling sequence */
                if (dec->framer) {
                    framer_set_scramble(dec->framer, wacn, sys_id, nac);
                }
            }
        }
    }

    /* Network Status Broadcast (Explicit) - 0xFB */
    else if (opcode == MAC_OP_NET_STATUS_EXPLICIT && bit_length >= 128) {
        int wacn   = (int)bits_to_int(data, off, 20); off += 20;
        int sys_id = (int)bits_to_int(data, off, 12); off += 12;
        off += 16;  /* Skip channel info */
        int nac = (int)bits_to_int(data, off, 12);

        decoder_output(dec, ts_num, "  NET_STATUS_EX: WACN=0x%05X SYS=0x%03X NAC=0x%03X",
                       wacn, sys_id, nac);

        if (dec->auto_detect_scramble) {
            dec->detected_scramble.wacn = wacn;
            dec->detected_scramble.system = sys_id;
            dec->detected_scramble.nac = nac;
            dec->scramble_detected = true;

            if (dec->framer) {
                framer_set_scramble(dec->framer, wacn, sys_id, nac);
            }
        }
    }

    /* Group Voice Channel Grant Update - 0x21 */
    else if (opcode == 0x21 && bit_length >= 64) {
        uint32_t group = bits_to_int(data, off, 16); off += 16;
        decoder_output(dec, ts_num, "  GROUP_GRANT_UPD: GROUP=%u", group);
    }

    /* Push-to-talk - 0x00 */
    else if (opcode == 0x00 && bit_length >= 80) {
        off += 8;  /* Skip reserved */
        uint32_t src = bits_to_int(data, off, 24); off += 24;
        uint32_t grp = bits_to_int(data, off, 16); off += 16;

        decoder_output(dec, ts_num, "  PTT: SRC=%u GRP=%u", src, grp);

        dec->ts_state[ts_num].active_call = true;
        dec->ts_state[ts_num].current_source = src;
        dec->ts_state[ts_num].current_group = grp;
        if (dec->ptt_callback)
            dec->ptt_callback(true, (uint16_t)grp, src, dec->ptt_callback_data);
    }

    /* End Push-to-talk - 0x01 */
    else if (opcode == 0x01) {
        off += 8;
        uint32_t src = (bit_length >= 80) ? bits_to_int(data, off, 24) : 0;

        decoder_output(dec, ts_num, "  END_PTT: SRC=%u", src);

        /* Fire callback before clearing state so group_id is still available */
        if (dec->ptt_callback)
            dec->ptt_callback(false, (uint16_t)dec->ts_state[ts_num].current_group,
                              src, dec->ptt_callback_data);

        dec->ts_state[ts_num].active_call = false;
        dec->ts_state[ts_num].current_source = 0;
    }

    /* RFSS Status Broadcast - 0x7A */
    else if (opcode == 0x7A && bit_length >= 64) {
        off += 4;  /* LRA */
        int rfss = (int)bits_to_int(data, off, 8); off += 8;
        int site = (int)bits_to_int(data, off, 8); off += 8;

        decoder_output(dec, ts_num, "  RFSS_STATUS: RFSS=%d SITE=%d", rfss, site);
    }

    /* Adjacent Status - 0x72 */
    else if (opcode == 0x72 && bit_length >= 64) {
        off += 4;  /* LRA */
        int rfss = (int)bits_to_int(data, off, 8); off += 8;
        int site = (int)bits_to_int(data, off, 8); off += 8;

        decoder_output(dec, ts_num, "  ADJACENT: RFSS=%d SITE=%d", rfss, site);
    }

    /* Identifier Update - 0x7D */
    else if (opcode == 0x7D) {
        int iden = (int)bits_to_int(data, off, 4);
        decoder_output(dec, ts_num, "  IDENT_UPDATE: IDEN=%d", iden);
    }
}

/* ---- Process a signaling timeslot (SACCH/FACCH/LCCH) ---- */

static void process_signaling_timeslot(p25p2_decoder_t *dec, const timeslot_t *ts)
{
    /* SACCH/FACCH: DUID(8) + MAC messages fill remaining 312 bits */
    if (ts->duid == DUID_SCRAMBLED_SACCH || ts->duid == DUID_UNSCRAMBLED_SACCH ||
        ts->duid == DUID_SCRAMBLED_FACCH || ts->duid == DUID_UNSCRAMBLED_FACCH ||
        ts->duid == DUID_UNSCRAMBLED_LCCH) {

        /* Verify CRC-16 on the payload (data bits excluding DUID and CRC) */
        int data_bits = P25P2_TIMESLOT_BITS - 8 - 16;  /* minus DUID and CRC */
        if (data_bits > 0) {
            uint16_t computed_crc = crc16_ccitt(ts->descrambled + 8, data_bits);
            uint16_t received_crc = (uint16_t)bits_to_int(ts->descrambled,
                                    P25P2_TIMESLOT_BITS - 16, 16);
            bool crc_ok = (computed_crc == received_crc);

            if (dec->verbosity >= 2) {
                decoder_output(dec, ts->timeslot_num, "  CRC-16: %s (0x%04X)",
                               crc_ok ? "OK" : "FAIL", received_crc);
            }
        }

        /* Skip DUID byte (8 bits), parse MAC message from remaining bits */
        parse_mac_message(dec, ts, ts->descrambled, 8, P25P2_TIMESLOT_BITS - 8);
    }
}

/* ---- Process a voice timeslot ---- */

static void process_voice_timeslot(p25p2_decoder_t *dec, const timeslot_t *ts)
{
    int ts_num = ts->timeslot_num;

    if (ts->duid == DUID_VOICE_4) {
        /* 4 IMBE voice frames */
        dec->ts_state[ts_num].voice_frame_count += 4;
        if (dec->verbosity >= 3) {
            decoder_output(dec, ts_num, "  VOICE-4: 4 IMBE frames (total=%d)",
                           dec->ts_state[ts_num].voice_frame_count);
        }
    }
    else if (ts->duid == DUID_VOICE_2) {
        /* 2 IMBE voice frames + Encryption Sync Sequence */
        dec->ts_state[ts_num].voice_frame_count += 2;
        if (dec->verbosity >= 3) {
            decoder_output(dec, ts_num, "  VOICE-2: 2 IMBE frames + ESS (total=%d)",
                           dec->ts_state[ts_num].voice_frame_count);
        }
    }

    /* Fire voice callback with the descrambled timeslot bits */
    if (dec->voice_callback) {
        uint16_t group = (uint16_t)dec->ts_state[ts_num].current_group;
        uint32_t source = dec->ts_state[ts_num].current_source;
        dec->voice_callback(ts->descrambled, (int)ts->duid, ts_num,
                            group, source, dec->voice_callback_data);
    }
}

/* ---- Process a complete superframe fragment ---- */

void decoder_process_fragment(p25p2_decoder_t *dec, superframe_fragment_t *fragment)
{
    if (dec->verbosity >= 2) {
        decoder_output(dec, -1, "--- Fragment (errors=%d) ---", fragment->bit_errors);
    }

    /* Decode ISCH fields using Golay(24,12) - contains location info */
    for (int ich = 0; ich < 4; ich++) {
        const uint8_t *isch_bits = NULL;
        switch (ich) {
            case 0: isch_bits = fragment->isch1; break;
            case 1: isch_bits = fragment->isch2; break;
            case 2: isch_bits = fragment->sisch1; break;
            case 3: isch_bits = fragment->sisch2; break;
        }
        if (isch_bits) {
            /* ISCH: 40 bits = 24-bit Golay(24,12) codeword + 16 reserved */
            uint32_t golay_cw = (uint32_t)bits_to_int(isch_bits, 0, 24);
            int isch_data = golay_24_12_decode(golay_cw);
            if (isch_data >= 0 && dec->verbosity >= 3) {
                int location = (isch_data >> 4) & 0x1F;
                int interleave = (isch_data >> 1) & 0x07;
                decoder_output(dec, -1, "  ISCH%d: LOC=%d INTL=%d", ich + 1, location, interleave);
            }
        }
    }

    for (int t = 0; t < 4; t++) {
        timeslot_t *ts = &fragment->timeslots[t];

        if (!ts->valid) {
            if (dec->verbosity >= 2)
                decoder_output(dec, ts->timeslot_num, "TS%d/%d: %s (invalid)",
                               t + 1, ts->timeslot_num + 1, duid_name(ts->duid));
            continue;
        }

        if (dec->verbosity >= 1) {
            decoder_output(dec, ts->timeslot_num, "TS%d/%d: %s",
                           t + 1, ts->timeslot_num + 1, duid_name(ts->duid));
        }

        switch (ts->duid) {
            case DUID_VOICE_4:
            case DUID_VOICE_2:
                process_voice_timeslot(dec, ts);
                break;

            case DUID_SCRAMBLED_SACCH:
            case DUID_UNSCRAMBLED_SACCH:
            case DUID_SCRAMBLED_FACCH:
            case DUID_UNSCRAMBLED_FACCH:
            case DUID_UNSCRAMBLED_LCCH:
                process_signaling_timeslot(dec, ts);
                break;

            case DUID_SCRAMBLED_DATCH:
                if (dec->verbosity >= 2)
                    decoder_output(dec, ts->timeslot_num, "  DATCH (data channel)");
                break;

            default:
                if (dec->verbosity >= 2)
                    decoder_output(dec, ts->timeslot_num, "  Unhandled DUID: %s",
                                   duid_name(ts->duid));
                break;
        }
    }
}

void decoder_reset(p25p2_decoder_t *dec)
{
    for (int i = 0; i < 2; i++) {
        dec->ts_state[i].active_call = false;
        dec->ts_state[i].current_source = 0;
        dec->ts_state[i].current_group = 0;
        dec->ts_state[i].voice_frame_count = 0;
    }
}
