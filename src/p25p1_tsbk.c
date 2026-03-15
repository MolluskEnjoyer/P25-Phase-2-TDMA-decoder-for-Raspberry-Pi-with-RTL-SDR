/*
 * p25p1_tsbk.c - P25 Phase 1 TSBK control channel decoder
 *
 * Parses P25 Phase 1 TSDU frames to extract Trunking Signaling Blocks.
 * Decodes channel grants, identifier updates, and network status broadcasts
 * needed for trunked radio channel following.
 *
 * Reference: TIA-102.AABF, TIA-102.BABC
 */

#include "p25p1_tsbk.h"
#include "error_correct.h"
#include <string.h>
#include <stdio.h>

/* P25 Phase 1 frame sync pattern (48 bits) */
#define P25P1_FS        0x5575F5FF77FFULL
#define P25P1_FS_INV    (P25P1_FS ^ 0xAAAAAAAAAAAAULL)  /* inverted polarity (180° rotation) */
#define P25P1_FS_MASK   0xFFFFFFFFFFFFULL

/* NID structure: 64 bits = FS(48) + NAC(12) + DUID(4)
 * Actually NID = NAC(12) + DUID(4) with Golay/BCH encoding → 64 bits
 * But we detect FS first, then read the NID after it */

/* Sync threshold (hamming distance in bits) */
#define P25P1_SYNC_THRESH  6

/* TSDU structure: FS(48/24 dibits) + NID(64/32) + TSBK1(196/98) +
 *                 TSBK2(196/98) + TSBK3(196/98) = up to ~360 dibits
 * Each TSBK = 196 bits including FEC */

/* TSBK after deinterleave & trellis decode = 96 bits:
 * LB(1) + Protect(1) + Opcode(6) + Mfid(8) + Payload(80)
 * With CRC-16 over the 80-bit payload → 96 - 16 = 80 data bits */

#define TSBK_ENCODED_BITS  196
#define TSBK_DECODED_BITS  96
#define TSBK_PAYLOAD_BITS  80

/* TSDU: after NID, there are 1-3 TSBKs. Each TSBK is ~196 encoded bits (98 dibits).
 * Simplified: we accumulate raw dibits after sync and extract TSBK blocks. */

/* ---- Helpers ---- */

static int popcount64(uint64_t v)
{
    int c = 0;
    while (v) { c += (int)(v & 1); v >>= 1; }
    return c;
}

static uint32_t extract_bits(const uint8_t *dibits, int dibit_offset, int num_bits)
{
    uint32_t val = 0;
    int bit_pos = 0;
    for (int i = 0; i < num_bits; i++) {
        int didx = dibit_offset + (bit_pos / 2);
        int bpos = 1 - (bit_pos % 2);  /* MSB first within dibit */
        int bit = (dibits[didx] >> bpos) & 1;
        val = (val << 1) | bit;
        bit_pos++;
    }
    return val;
}

/* Extract bits from a dibit array into a bit array */
static void dibits_to_bits(const uint8_t *dibits, int num_dibits, uint8_t *bits)
{
    for (int i = 0; i < num_dibits; i++) {
        bits[i * 2]     = (dibits[i] >> 1) & 1;
        bits[i * 2 + 1] = dibits[i] & 1;
    }
}

/* CRC-16 CCITT on bit array (P25 standard: init=0xFFFF, final XOR=0xFFFF) */
static uint16_t tsbk_crc16(const uint8_t *bits, int num_bits)
{
    uint16_t crc = 0xFFFF;
    uint16_t poly = 0x1021;

    for (int i = 0; i < num_bits; i++) {
        bool bit = bits[i] & 1;
        bool xor_flag = ((crc >> 15) & 1) != (int)bit;
        crc <<= 1;
        if (xor_flag)
            crc ^= poly;
    }
    return (crc ^ 0xFFFF) & 0xFFFF;
}

/* Extract an integer from a bit array (MSB first) */
static uint32_t bits_extract(const uint8_t *bits, int offset, int len)
{
    uint32_t val = 0;
    for (int i = 0; i < len; i++)
        val = (val << 1) | (bits[offset + i] & 1);
    return val;
}

/* ---- Frequency band management ---- */

channel_freq_t tsbk_decode_channel(const tsbk_decoder_t *dec, uint16_t channel_num)
{
    channel_freq_t cf;
    memset(&cf, 0, sizeof(cf));
    cf.channel_num = channel_num;
    cf.band_id = (channel_num >> 12) & 0x0F;
    cf.channel_offset = channel_num & 0x0FFF;

    if (cf.band_id < MAX_FREQ_BANDS && dec->freq_bands[cf.band_id].valid) {
        const freq_band_t *band = &dec->freq_bands[cf.band_id];
        if (band->phase2_tdma && band->slots_per_carrier > 1) {
            /* TDMA: channel offset divided by slots_per_carrier for frequency */
            cf.frequency = band->base_freq +
                           (int)(cf.channel_offset / band->slots_per_carrier) *
                           band->channel_spacing;
        } else {
            cf.frequency = band->base_freq + cf.channel_offset * band->channel_spacing;
        }
    }

    return cf;
}

/* ---- TSBK message parsing ---- */

static void parse_tsbk(tsbk_decoder_t *dec, const uint8_t *bits, int num_bits)
{
    if (num_bits < TSBK_DECODED_BITS) return;

    /* TSBK structure (96 bits):
     * LB(1) | Protect(1) | Opcode(6) | Mfid(8) | Args(64) | CRC(16) */
    /* int lb      = bits[0]; */
    /* int protect = bits[1]; */
    uint8_t opcode = (uint8_t)bits_extract(bits, 2, 6);
    /* uint8_t mfid   = (uint8_t)bits_extract(bits, 8, 8); */

    /* Verify CRC-16 on first 80 bits (96 - 16) */
    uint16_t computed = tsbk_crc16(bits, 80);
    uint16_t received = (uint16_t)bits_extract(bits, 80, 16);
    if (computed != received) {
        if (dec->verbosity >= 3)
            fprintf(stderr, "  TSBK CRC fail: op=0x%02X computed=0x%04X received=0x%04X\n",
                    opcode, computed, received);
        /* Continue anyway for robustness - many systems still decode OK */
    }

    if (dec->verbosity >= 2)
        printf("  TSBK OP=0x%02X\n", opcode);

    switch (opcode) {
    case TSBK_GRP_V_CH_GRANT: {
        /* Group Voice Channel Grant
         * Args: ServiceOptions(8) | Channel(16) | GroupAddr(16) | SourceAddr(24) */
        uint8_t svc_opts = (uint8_t)bits_extract(bits, 16, 8);
        uint16_t channel  = (uint16_t)bits_extract(bits, 24, 16);
        uint16_t group    = (uint16_t)bits_extract(bits, 40, 16);
        uint32_t source   = bits_extract(bits, 56, 24);

        tsbk_grant_t grant;
        memset(&grant, 0, sizeof(grant));
        grant.opcode = TSBK_GRP_V_CH_GRANT;
        grant.channel_num = channel;
        grant.group_id = group;
        grant.source_id = source;
        grant.emergency = (svc_opts & 0x80) != 0;
        grant.encrypted = (svc_opts & 0x40) != 0;
        grant.freq = tsbk_decode_channel(dec, channel);
        grant.valid = true;

        if (dec->verbosity >= 1)
            printf("  GRP_V_CH_GRANT: CH=%04X GRP=%u SRC=%u FREQ=%.4f MHz%s%s\n",
                   channel, group, source, grant.freq.frequency / 1e6,
                   grant.encrypted ? " [ENC]" : "",
                   grant.emergency ? " [EMER]" : "");

        if (dec->grant_callback)
            dec->grant_callback(&grant, dec->callback_data);
        break;
    }

    case TSBK_GRP_V_CH_GRANT_UPD: {
        /* Group Voice Channel Grant Update
         * Args: Channel1(16) | Group1(16) | Channel2(16) | Group2(16) */
        uint16_t ch1  = (uint16_t)bits_extract(bits, 16, 16);
        uint16_t grp1 = (uint16_t)bits_extract(bits, 32, 16);
        uint16_t ch2  = (uint16_t)bits_extract(bits, 48, 16);
        uint16_t grp2 = (uint16_t)bits_extract(bits, 64, 16);

        tsbk_grant_t grant;
        memset(&grant, 0, sizeof(grant));
        grant.opcode = TSBK_GRP_V_CH_GRANT_UPD;
        grant.channel_num = ch1;
        grant.group_id = grp1;
        grant.channel_num_upd = ch2;
        grant.group_id_upd = grp2;
        grant.freq = tsbk_decode_channel(dec, ch1);
        grant.freq_upd = tsbk_decode_channel(dec, ch2);
        grant.valid = true;

        if (dec->verbosity >= 1)
            printf("  GRP_V_CH_GRANT_UPD: CH1=%04X GRP1=%u CH2=%04X GRP2=%u\n",
                   ch1, grp1, ch2, grp2);

        if (dec->grant_callback)
            dec->grant_callback(&grant, dec->callback_data);
        break;
    }

    case 0x03: {
        /* Group Voice Channel Grant Update - Explicit (0x03)
         * Args: ServiceOptions(8) | Channel_T(16) | Channel_R(16) | GroupAddr(16) */
        uint8_t svc_opts = (uint8_t)bits_extract(bits, 16, 8);
        uint16_t ch_t  = (uint16_t)bits_extract(bits, 24, 16);
        /* uint16_t ch_r  = (uint16_t)bits_extract(bits, 40, 16); */
        uint16_t grp   = (uint16_t)bits_extract(bits, 56, 16);

        tsbk_grant_t grant;
        memset(&grant, 0, sizeof(grant));
        grant.opcode = TSBK_GRP_V_CH_GRANT_UPD;
        grant.channel_num = ch_t;
        grant.group_id = grp;
        grant.emergency = (svc_opts & 0x80) != 0;
        grant.encrypted = (svc_opts & 0x40) != 0;
        grant.freq = tsbk_decode_channel(dec, ch_t);
        grant.valid = true;

        if (dec->verbosity >= 1)
            printf("  GRP_V_CH_GRANT_UPD_EX: CH=%04X GRP=%u FREQ=%.4f MHz\n",
                   ch_t, grp, grant.freq.frequency / 1e6);

        if (dec->grant_callback)
            dec->grant_callback(&grant, dec->callback_data);
        break;
    }

    case TSBK_IDEN_UP: {
        /* Identifier Update (0x3D) — TIA-102.AABF
         * Args: Identifier(4) | BW(9) | TxOffset(9) | Spacing(10) | BaseFreq(32) */
        int iden = (int)bits_extract(bits, 16, 4);
        int bw_raw = (int)bits_extract(bits, 20, 9);
        int toff_raw = (int)bits_extract(bits, 29, 9);
        int spacing_raw = (int)bits_extract(bits, 38, 10);
        uint32_t base_raw = bits_extract(bits, 48, 32);

        if (iden < MAX_FREQ_BANDS) {
            freq_band_t *band = &dec->freq_bands[iden];
            band->identifier = iden;
            band->bandwidth = bw_raw * 125;              /* in Hz (125 Hz steps) */
            band->channel_spacing = spacing_raw * 125.0;  /* in Hz */
            band->base_freq = base_raw * 5.0;            /* in Hz (5 Hz steps) */

            /* TX offset: 9 bits — MSB is sign (0=negative, 1=positive),
             * lower 8 bits are magnitude in 250 kHz steps */
            int toff_sign = (toff_raw >> 8) & 1;
            int toff_mag  = toff_raw & 0xFF;
            band->transmit_offset = (toff_sign ? 1.0 : -1.0) * toff_mag * 250000.0;

            band->phase2_tdma = false;
            band->slots_per_carrier = 1;
            band->valid = true;

            if (dec->verbosity >= 1)
                printf("  IDEN_UP: ID=%d BASE=%.4f MHz SPACE=%.3f kHz BW=%.2f kHz OFF=%.1f MHz\n",
                       iden, band->base_freq / 1e6,
                       band->channel_spacing / 1000.0, bw_raw * 0.125,
                       band->transmit_offset / 1e6);
        }
        break;
    }

    case 0x33: {
        /* Identifier Update TDMA (0x33) — TIA-102.AABF
         * Args: Identifier(4) | ChannelType(4) | TxOffset(9) | Spacing(10) | BaseFreq(32) | Rsvd(5) */
        uint8_t mfid = (uint8_t)bits_extract(bits, 8, 8);
        if (mfid != 0) break; /* only standard MFID */
        int iden = (int)bits_extract(bits, 16, 4);
        int chan_type = (int)bits_extract(bits, 20, 4);
        int toff_raw = (int)bits_extract(bits, 24, 14);
        int spacing_raw = (int)bits_extract(bits, 38, 10);
        uint32_t base_raw = bits_extract(bits, 48, 32);

        if (iden < MAX_FREQ_BANDS) {
            freq_band_t *band = &dec->freq_bands[iden];
            band->identifier = iden;
            band->channel_spacing = spacing_raw * 125.0;
            band->base_freq = base_raw * 5.0;

            int toff_sign = (toff_raw >> 13) & 1;
            int toff_mag  = toff_raw & 0x1FFF;
            band->transmit_offset = (toff_sign ? 1.0 : -1.0) * toff_mag * band->channel_spacing;

            /* Channel type determines TDMA slots: types 3,5 → 2 slots; type 4 → 4 slots */
            int spc_table[] = {1, 1, 1, 2, 4, 2};
            int spc = (chan_type < 6) ? spc_table[chan_type] : 1;
            band->phase2_tdma = (spc > 1);
            band->slots_per_carrier = spc;
            band->bandwidth = (int)(6.25 * 1000); /* 6.25 kHz typical for TDMA */
            band->valid = true;

            if (dec->verbosity >= 1)
                printf("  IDEN_UP_TDMA: ID=%d BASE=%.4f MHz SPACE=%.3f kHz TYPE=%d SLOTS=%d\n",
                       iden, band->base_freq / 1e6,
                       band->channel_spacing / 1000.0, chan_type, spc);
        }
        break;
    }

    case 0x34: {
        /* Identifier Update VHF/UHF (0x34) — TIA-102.AABF
         * Args: Identifier(4) | BWvu(4) | TxOffset(9) | Spacing(10) | BaseFreq(32) | Rsvd(5) */
        int iden = (int)bits_extract(bits, 16, 4);
        int bwvu = (int)bits_extract(bits, 20, 4);
        int toff_raw = (int)bits_extract(bits, 24, 14);
        int spacing_raw = (int)bits_extract(bits, 38, 10);
        uint32_t base_raw = bits_extract(bits, 48, 32);

        if (iden < MAX_FREQ_BANDS) {
            freq_band_t *band = &dec->freq_bands[iden];
            band->identifier = iden;
            band->channel_spacing = spacing_raw * 125.0;
            band->base_freq = base_raw * 5.0;

            int toff_sign = (toff_raw >> 13) & 1;
            int toff_mag  = toff_raw & 0x1FFF;
            band->transmit_offset = (toff_sign ? 1.0 : -1.0) * toff_mag * band->channel_spacing;

            /* BWvu: 4=6.25kHz, 5=12.5kHz */
            double bw_khz = (bwvu == 4) ? 6.25 : (bwvu == 5) ? 12.5 : 12.5;
            band->bandwidth = (int)(bw_khz * 1000);
            band->phase2_tdma = false;
            band->slots_per_carrier = 1;
            band->valid = true;

            if (dec->verbosity >= 1)
                printf("  IDEN_UP_VU: ID=%d BASE=%.4f MHz SPACE=%.3f kHz BW=%.2f kHz\n",
                       iden, band->base_freq / 1e6,
                       band->channel_spacing / 1000.0, bw_khz);
        }
        break;
    }

    case TSBK_NET_STATUS: {
        /* Network Status Broadcast
         * Args: LRA(8) | WACN(20) | SysID(12) | Channel(16) | SystemServices(8) */
        /* uint8_t lra = (uint8_t)bits_extract(bits, 16, 8); */
        uint32_t wacn = bits_extract(bits, 24, 20);
        uint16_t sys_id = (uint16_t)bits_extract(bits, 44, 12);
        uint16_t chan = (uint16_t)bits_extract(bits, 56, 16);

        dec->net_status.wacn = wacn;
        dec->net_status.system_id = sys_id;
        dec->net_status.nac = dec->current_nac;
        dec->net_status.channel_num = chan;
        dec->net_status.valid = true;

        if (dec->verbosity >= 1)
            printf("  NET_STATUS: WACN=0x%05X SYS=0x%03X NAC=0x%03X\n",
                   wacn, sys_id, dec->current_nac);

        if (dec->status_callback)
            dec->status_callback(&dec->net_status, dec->callback_data);
        break;
    }

    case TSBK_RFSS_STATUS: {
        /* RFSS Status Broadcast */
        /* uint8_t lra = (uint8_t)bits_extract(bits, 16, 8); */
        uint8_t rfss = (uint8_t)bits_extract(bits, 28, 8);
        uint8_t site = (uint8_t)bits_extract(bits, 36, 8);

        dec->net_status.rfss_id = rfss;
        dec->net_status.site_id = site;

        if (dec->verbosity >= 1)
            printf("  RFSS_STATUS: RFSS=%u SITE=%u\n", rfss, site);
        break;
    }

    default:
        if (dec->verbosity >= 3)
            printf("  TSBK: unhandled opcode 0x%02X\n", opcode);
        break;
    }
}

/* ---- Frame Sync Detection ---- */

static void check_sync(tsbk_decoder_t *dec, dibit_t d)
{
    /* Shift in 2 bits */
    dec->sync.shift_reg = ((dec->sync.shift_reg << 2) | (d & 0x03)) & P25P1_FS_MASK;
    dec->sync.bit_count += 2;

    if (dec->sync.bit_count >= 48) {
        /* Check normal sync pattern */
        uint64_t diff = dec->sync.shift_reg ^ P25P1_FS;
        int errors = popcount64(diff);

        if (errors <= P25P1_SYNC_THRESH) {
            dec->synced = true;
            dec->polarity_inverted = false;
            dec->frame_dibit_count = 0;

            if (dec->verbosity >= 2)
                printf("P25P1: SYNC found (errors=%d)\n", errors);
            return;
        }

        /* Check inverted sync pattern (180° rotation / polarity reversal).
         * This happens if the RTL-SDR dongle outputs Q,I instead of I,Q,
         * or if the signal path has an inverting element. op25 handles
         * this via P25_FRAME_SYNC_REV_P = magic ^ 0xAAAAAAAAAAAA. */
        diff = dec->sync.shift_reg ^ P25P1_FS_INV;
        errors = popcount64(diff);

        if (errors <= P25P1_SYNC_THRESH) {
            dec->synced = true;
            dec->polarity_inverted = true;
            dec->frame_dibit_count = 0;

            if (dec->verbosity >= 2)
                printf("P25P1: SYNC found INVERTED (errors=%d)\n", errors);
            return;
        }
    }
}

/* ---- Strip P25 Phase 1 status symbols ----
 * After the frame sync, status dibits are inserted every 36th position
 * (i.e., positions 35, 71, 107, 143, ... from start of NID).
 * These must be removed before TSBK extraction. */

static int strip_status_symbols(const uint8_t *in, int in_count, uint8_t *out)
{
    int j = 0;
    for (int i = 0; i < in_count; i++) {
        /* Status symbols at positions: 35, 71, 107, 143, ...
         * Formula: i >= 35 && (i - 35) % 36 == 0 */
        if (i >= 35 && (i - 35) % 36 == 0)
            continue;  /* skip status symbol */
        out[j++] = in[i];
    }
    return j;
}

/* ---- Process a complete frame ---- */

static void process_frame(tsbk_decoder_t *dec)
{
    int nd = dec->frame_dibit_count;
    if (nd < 32) return;  /* Need at least NID (32 dibits = 64 bits) */

    /* Strip status symbols from the frame (inserted every 36 dibits by P25 CAI) */
    uint8_t clean[1500];
    int clean_count = strip_status_symbols(dec->frame_dibits, nd, clean);

    if (clean_count < 32) return;

    /* Extract NID: first 32 dibits after sync = 64 bits
     * NID contains NAC(12) + DUID(4) with BCH(63,16) protection
     * Simplified: extract NAC and DUID directly from positions */
    uint8_t nid_bits[64];
    dibits_to_bits(clean, 32, nid_bits);

    /* NAC = bits 0-11, DUID = bits 12-15 (simplified, ignoring BCH for now) */
    dec->current_nac = (uint16_t)bits_extract(nid_bits, 0, 12);
    uint8_t duid_raw = (uint8_t)bits_extract(nid_bits, 12, 4);

    dec->current_duid = (p25p1_duid_t)duid_raw;

    if (dec->verbosity >= 2)
        printf("P25P1: NAC=0x%03X DUID=0x%X (%d dibits, %d clean)\n",
               dec->current_nac, duid_raw, nd, clean_count);

    /* We only care about TSDU for trunking */
    if (dec->current_duid == P25P1_DUID_TSDU) {
        /* TSDU contains 1-3 TSBKs after NID
         * Each TSBK = 98 dibits (196 bits) encoded with trellis 1/2 rate
         * After trellis decode = 96 bits */
        int tsbk_start = 32;  /* dibits after NID (in clean buffer) */
        int remaining = clean_count - tsbk_start;

        while (remaining >= 98) {
            uint8_t enc_bits[196];
            dibits_to_bits(&clean[tsbk_start], 98, enc_bits);

            /* Trellis 1/2 rate decode */
            uint8_t dec_bits[128];
            int dec_len = 0;
            int metric = trellis_half_decode(enc_bits, 196, dec_bits, &dec_len);

            if (metric >= 0 && dec_len >= TSBK_DECODED_BITS) {
                parse_tsbk(dec, dec_bits, dec_len);
            } else {
                if (dec->verbosity >= 2)
                    printf("  TSBK trellis decode failed (metric=%d len=%d)\n",
                           metric, dec_len);
            }

            tsbk_start += 98;
            remaining -= 98;
        }
    }
}

/* ---- Public API ---- */

void tsbk_init(tsbk_decoder_t *dec, int verbosity)
{
    memset(dec, 0, sizeof(tsbk_decoder_t));
    dec->verbosity = verbosity;
}

void tsbk_set_grant_callback(tsbk_decoder_t *dec,
    void (*cb)(const tsbk_grant_t *, void *), void *user_data)
{
    dec->grant_callback = cb;
    dec->callback_data = user_data;
}

void tsbk_set_status_callback(tsbk_decoder_t *dec,
    void (*cb)(const tsbk_net_status_t *, void *), void *user_data)
{
    dec->status_callback = cb;
    dec->callback_data = user_data;
}

void tsbk_feed_dibit(tsbk_decoder_t *dec, dibit_t dibit)
{
    if (!dec->synced) {
        check_sync(dec, dibit);
        return;
    }

    /* De-invert dibit if polarity is reversed.
     * XOR with binary 10 swaps +3↔-3 and +1↔-1:
     *   01(+3) → 11(-3), 00(+1) → 10(-1), 10(-1) → 00(+1), 11(-3) → 01(+3) */
    dibit_t d = dibit;
    if (dec->polarity_inverted)
        d = (dibit_t)(d ^ 2);

    /* Accumulate de-inverted dibits into frame buffer */
    if (dec->frame_dibit_count < 1500) {
        dec->frame_dibits[dec->frame_dibit_count++] = (uint8_t)d;
    }

    /* Check for embedded sync (next frame) using RAW dibit for pattern matching */
    dec->sync.shift_reg = ((dec->sync.shift_reg << 2) | (dibit & 0x03)) & P25P1_FS_MASK;

    /* Check for both normal and inverted sync at frame boundaries */
    uint64_t diff_normal = dec->sync.shift_reg ^ P25P1_FS;
    uint64_t diff_inv    = dec->sync.shift_reg ^ P25P1_FS_INV;
    int err_normal = popcount64(diff_normal);
    int err_inv    = popcount64(diff_inv);
    int errors = (err_normal < err_inv) ? err_normal : err_inv;

    if (errors <= P25P1_SYNC_THRESH && dec->frame_dibit_count > 40) {
        /* Found next sync - process accumulated frame */
        if (err_inv < err_normal)
            dec->polarity_inverted = true;
        else
            dec->polarity_inverted = false;

        dec->frame_dibit_count -= 24;  /* Remove the sync dibits we just consumed */
        process_frame(dec);
        dec->frame_dibit_count = 0;
        return;
    }

    /* Timeout: if we've accumulated too many dibits without sync, process anyway */
    if (dec->frame_dibit_count >= 400) {
        process_frame(dec);
        dec->synced = false;
        dec->frame_dibit_count = 0;
    }
}

void tsbk_reset(tsbk_decoder_t *dec)
{
    dec->synced = false;
    dec->polarity_inverted = false;
    dec->sync.shift_reg = 0;
    dec->sync.bit_count = 0;
    dec->frame_dibit_count = 0;
}
