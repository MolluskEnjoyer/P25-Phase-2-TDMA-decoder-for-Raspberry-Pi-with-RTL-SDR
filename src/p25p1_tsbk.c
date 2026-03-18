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
#include <math.h>

/* P25 Phase 1 frame sync pattern (48 bits) */
#define P25P1_FS        0x5575F5FF77FFULL
#define P25P1_FS_INV    (P25P1_FS ^ 0xAAAAAAAAAAAAULL)  /* inverted polarity (180° rotation) */
#define P25P1_FS_MASK   0xFFFFFFFFFFFFULL

/* NID structure: 64 bits = FS(48) + NAC(12) + DUID(4)
 * Actually NID = NAC(12) + DUID(4) with Golay/BCH encoding → 64 bits
 * But we detect FS first, then read the NID after it */

/* Sync threshold (hamming distance in bits) for hard-decision fallback.
 * OP25 p25_framer uses 3, older OP25 block uses 4.
 * We use 10 to handle noisy RTL-SDR signals; BCH decode of the
 * NID rejects false sync detections, so the relaxed threshold is safe. */
#define P25P1_SYNC_THRESH  10

/* Soft sync correlation (SDRTrunk P25P1SoftSyncDetector approach):
 * Multiply each of the last 24 analog symbol values by the ideal FS pattern
 * (±1) and sum.  Perfect match with signal levels ±3 yields |corr|=72.
 * Simulcast compression can reduce outer levels to ±2 → max corr ≈ 48.
 * Random data: corr ~ N(0, σ≈7).  Threshold 40 gives >99% detection
 * for compressed signals with negligible false alarm rate. */
#define SOFT_SYNC_THRESH  40.0f

/* P25 FS pattern in normalised ±1 form, symbol-by-symbol (oldest→newest).
 * Derived from 0x5575F5FF77FF:
 *   dibits 01 01 01 01 01 11 01 01 11 11 01 01 11 11 11 11 01 11 01 11 11 11 11 11
 *   C4FM   +3 +3 +3 +3 +3 -3 +3 +3 -3 -3 +3 +3 -3 -3 -3 -3 +3 -3 +3 -3 -3 -3 -3 -3
 * Normalised by /3 → ±1.  Inverted sync gives corr < 0. */
static const float fs_soft_pattern[24] = {
    +1, +1, +1, +1, +1, -1, +1, +1, -1, -1, +1, +1,
    -1, -1, -1, -1, +1, -1, +1, -1, -1, -1, -1, -1
};

/* Tuning error patterns: XOR masks applied to (sr ^ FS) to detect
 * frequency-shifted frame syncs.  Derived from C4FM level-shift mapping:
 *   ±1200 Hz = ±1 symbol level, ±2400 Hz = ±2 symbol levels.
 * Each mask encodes which bits flip when all FS symbols shift.
 * If popcount((sr ^ FS) ^ mask) ≤ 2, we have that frequency offset. */
#define P25P1_FS_MINUS1200  0x001050551155ULL  /* -1200 Hz: levels shift UP 1 */
#define P25P1_FS_PLUS1200   0x554505004400ULL  /* +1200 Hz: levels shift DOWN 1 */
#define P25P1_FS_PLUS2400   0xFFCF0F00CC00ULL  /* +2400 Hz: levels shift DOWN 2 */
#define P25P1_FS_MINUS2400  0x0030F0FF33FFULL  /* -2400 Hz: levels shift UP 2 */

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

/* CRC-16 CCITT on bit array (matches OP25 p25p1_fdma.cc crc16).
 * init=0, poly=0x1021, final XOR=0xFFFF.
 * Process ALL 96 bits (data + CRC); residual == 0 for valid TSBK. */
static uint16_t tsbk_crc16(const uint8_t *bits, int num_bits)
{
    uint32_t poly = (1 << 12) + (1 << 5) + (1 << 0);  /* 0x1021 */
    uint32_t crc = 0;

    for (int i = 0; i < num_bits; i++) {
        uint8_t bit = bits[i] & 1;
        crc = ((crc << 1) | bit) & 0x1ffff;
        if (crc & 0x10000)
            crc = (crc & 0xffff) ^ poly;
    }
    return (crc ^ 0xffff) & 0xffff;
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
     * LB(1) | Protect(1) | Opcode(6) | Mfid(8) | Args(64) | CRC(16)
     * CRC is already verified by caller */
    /* int lb      = bits[0]; */
    /* int protect = bits[1]; */
    uint8_t opcode = (uint8_t)bits_extract(bits, 2, 6);
    /* uint8_t mfid   = (uint8_t)bits_extract(bits, 8, 8); */

    dec->tsbk_count++;

    if (dec->verbosity >= 2)
        printf("  TSBK OP=0x%02X (CRC OK, #%d)\n", opcode, dec->tsbk_count);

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

/* Diagnostic tracking for sync detection (file-scope statics) */
static int sync_diag_min_normal = 48;
static int sync_diag_min_inv = 48;
static float sync_diag_max_corr = 0.0f;
static int sync_diag_count = 0;

/* Compute soft correlation of ring buffer with FS pattern.
 * soft_idx points to the NEXT write slot = oldest entry.
 * Returns positive for normal FS, negative for inverted. */
static float soft_sync_corr(const float soft_buf[24], int soft_idx)
{
    float corr = 0.0f;
    for (int i = 0; i < 24; i++) {
        int idx = (soft_idx + i) % 24;   /* oldest=i=0, newest=i=23 */
        corr += soft_buf[idx] * fs_soft_pattern[i];
    }
    return corr;
}

static void check_sync(tsbk_decoder_t *dec, dibit_t d)
{
    /* Store soft analog value into ring buffer */
    dec->soft_buf[dec->soft_idx] = dec->pending_soft;
    dec->soft_idx = (dec->soft_idx + 1) % 24;

    /* Shift in 2 hard bits for Hamming-distance fallback */
    dec->sync.shift_reg = ((dec->sync.shift_reg << 2) | (d & 0x03)) & P25P1_FS_MASK;
    dec->sync.bit_count += 2;

    if (dec->sync.bit_count < 48)
        return;

    /* ---- Soft correlation (primary detector) ---- */
    float corr = soft_sync_corr(dec->soft_buf, dec->soft_idx);
    float abs_corr = (corr >= 0) ? corr : -corr;

    /* ---- Hard Hamming (fallback / diagnostic) ---- */
    uint64_t diff = dec->sync.shift_reg ^ P25P1_FS;
    int errors = popcount64(diff);
    uint64_t diff_inv = dec->sync.shift_reg ^ P25P1_FS_INV;
    int errors_inv = popcount64(diff_inv);

    /* ---- OP25-style tuning error detection ---- */
    {
        int e_m1200 = popcount64(diff ^ P25P1_FS_MINUS1200);
        int e_p1200 = popcount64(diff ^ P25P1_FS_PLUS1200);
        int e_p2400 = popcount64(diff ^ P25P1_FS_PLUS2400);
        int e_m2400 = popcount64(diff ^ P25P1_FS_MINUS2400);
        if (e_m1200 <= 2)
            fprintf(stderr, "DIAG:TUNE tuning error -1200 Hz (hamm=%d)\n", e_m1200);
        if (e_p1200 <= 2)
            fprintf(stderr, "DIAG:TUNE tuning error +1200 Hz (hamm=%d)\n", e_p1200);
        if (e_p2400 <= 2)
            fprintf(stderr, "DIAG:TUNE tuning error +2400 Hz (hamm=%d)\n", e_p2400);
        if (e_m2400 <= 2)
            fprintf(stderr, "DIAG:TUNE tuning error -2400 Hz (hamm=%d)\n", e_m2400);
    }

    /* Diagnostics */
    if (errors < sync_diag_min_normal) sync_diag_min_normal = errors;
    if (errors_inv < sync_diag_min_inv) sync_diag_min_inv = errors_inv;
    if (abs_corr > sync_diag_max_corr) sync_diag_max_corr = abs_corr;
    sync_diag_count++;
    if (sync_diag_count >= 24000) {   /* ~5 seconds at 4800 sym/s */
        fprintf(stderr, "DIAG:SYNC min_norm=%d min_inv=%d max_corr=%.1f checks=%d\n",
                sync_diag_min_normal, sync_diag_min_inv,
                sync_diag_max_corr, sync_diag_count);
        sync_diag_min_normal = 48;
        sync_diag_min_inv = 48;
        sync_diag_max_corr = 0.0f;
        sync_diag_count = 0;
    }

    /* ---- Detect sync (soft first, then hard fallback) ---- */
    if (abs_corr > SOFT_SYNC_THRESH) {
        dec->synced = true;
        dec->polarity_inverted = (corr < 0);
        dec->frame_dibit_count = 0;

        /* Dump the 24 soft symbol values that formed this sync.
         * This shows the actual analog constellation of the FS. */
        fprintf(stderr, "P25P1: SYNC soft corr=%.1f %s syms=",
                corr, dec->polarity_inverted ? "INV" : "");
        for (int i = 0; i < 24; i++) {
            int idx = (dec->soft_idx + i) % 24;
            fprintf(stderr, "%.1f%s", dec->soft_buf[idx], i < 23 ? "," : "");
        }
        fprintf(stderr, " hamm=%d\n", (errors < errors_inv) ? errors : errors_inv);
        return;
    }

    if (errors <= P25P1_SYNC_THRESH) {
        dec->synced = true;
        dec->polarity_inverted = false;
        dec->frame_dibit_count = 0;
        fprintf(stderr, "P25P1: SYNC hard errors=%d\n", errors);
        return;
    }

    if (errors_inv <= P25P1_SYNC_THRESH) {
        dec->synced = true;
        dec->polarity_inverted = true;
        dec->frame_dibit_count = 0;
        fprintf(stderr, "P25P1: SYNC hard INV errors=%d\n", errors_inv);
        return;
    }
}

/* ---- Strip P25 Phase 1 status symbols ----
 * Status symbols are inserted every 36th symbol from the absolute frame start.
 * Positions in absolute frame: 35, 71, 107, 143, 179, ...
 * Our frame_dibits[] starts 24 symbols after frame start (after the FS),
 * so status positions in our array: 11, 47, 83, 119, 155, ...
 * Formula: (i + 25) % 36 == 0  [since absolute pos = i + 24,
 *          and status when (abs_pos + 1) % 36 == 0] */

static int strip_status_symbols(const uint8_t *in, int in_count, uint8_t *out)
{
    int j = 0;
    for (int i = 0; i < in_count; i++) {
        /* Status symbols at positions: 11, 47, 83, 119, 155, ...
         * (i + 25) % 36 == 0 maps to absolute frame position 35, 71, 107, ... */
        if ((i + 25) % 36 == 0)
            continue;  /* skip status symbol */
        out[j++] = in[i];
    }
    return j;
}

/* ---- OP25-compatible block deinterleave + trellis decode ----
 * Ported from op25/gr-op25_repeater/lib/p25p1_fdma.cc (Wireshark/OP25)
 * Input: 196 bits as individual bytes (0 or 1)
 * Output: 12 bytes (96 bits) packed MSB-first
 * Returns 0 on success, -1 on decode failure */

static int count_bits_u(unsigned int n)
{
    int i = 0;
    for (i = 0; n != 0; i++)
        n &= n - 1;
    return i;
}

/* ---- Hard-decision Viterbi decoder for P25 1/2-rate trellis coded modulation ----
 * Uses Hamming distance between received and expected 4-bit constellation
 * codewords.  This matches the approach used by all four working open-source
 * P25 decoders: OP25, trunk-recorder, SDRTrunk, and DSD-FME.
 *
 * The previous soft-decision Viterbi relied on accurate analog symbol values,
 * which were corrupted by the adaptive clip + normalize chain.  Hard-decision
 * is robust to amplitude distortion and works reliably even with a simple
 * threshold slicer.
 *
 * Input: 196 hard bits (0 or 1) as individual bytes
 * Output: 12 bytes (96 bits) packed MSB-first
 * Returns 0 on success, -1 on decode failure */

static int block_deinterleave(const uint8_t *bits, const float *soft_bits, uint8_t *buf)
{
    /* Deinterleave table from Wireshark/OP25 (read-index convention) */
    static const uint16_t deinterleave_tb[] = {
      0,  1,  2,  3,  52, 53, 54, 55, 100,101,102,103, 148,149,150,151,
      4,  5,  6,  7,  56, 57, 58, 59, 104,105,106,107, 152,153,154,155,
      8,  9, 10, 11,  60, 61, 62, 63, 108,109,110,111, 156,157,158,159,
     12, 13, 14, 15,  64, 65, 66, 67, 112,113,114,115, 160,161,162,163,
     16, 17, 18, 19,  68, 69, 70, 71, 116,117,118,119, 164,165,166,167,
     20, 21, 22, 23,  72, 73, 74, 75, 120,121,122,123, 168,169,170,171,
     24, 25, 26, 27,  76, 77, 78, 79, 124,125,126,127, 172,173,174,175,
     28, 29, 30, 31,  80, 81, 82, 83, 128,129,130,131, 176,177,178,179,
     32, 33, 34, 35,  84, 85, 86, 87, 132,133,134,135, 180,181,182,183,
     36, 37, 38, 39,  88, 89, 90, 91, 136,137,138,139, 184,185,186,187,
     40, 41, 42, 43,  92, 93, 94, 95, 140,141,142,143, 188,189,190,191,
     44, 45, 46, 47,  96, 97, 98, 99, 144,145,146,147, 192,193,194,195,
     48, 49, 50, 51
    };

    /* Transition matrix: next_words[current_state][input] = 4-bit constellation
     * From TIA-102 BAAA Table 7-2 (binary-translated values) */
    static const uint8_t next_words[4][4] = {
        {0x2, 0xC, 0x1, 0xF},
        {0xE, 0x0, 0xD, 0x3},
        {0x9, 0x7, 0xA, 0x4},
        {0x5, 0xB, 0x6, 0x8}
    };

    /* Hard-decision Viterbi: 4 states, 49 steps (48 data + 1 flush)
     * Uses Hamming distance on 4-bit constellation codewords.
     * Transition rule: from state s with input i → new state = i
     * Flush (step 48): only input 0 allowed, forces return to state 0 */
    (void)soft_bits;  /* not used by hard-decision Viterbi */
    int metric[4] = {0, 999, 999, 999};  /* start in state 0 */
    uint8_t trace[49][4];  /* trace[step][state] = previous state that led here */

    for (int step = 0; step < 49; step++) {
        int new_metric[4] = {999, 999, 999, 999};
        uint8_t new_trace[4] = {0, 0, 0, 0};
        int max_input = (step == 48) ? 1 : 4;  /* flush: input 0 only */

        /* Form 4-bit nibble from hard bits (after deinterleave) */
        int b = step * 4;
        uint8_t nibble = 0;
        for (int k = 0; k < 4; k++)
            nibble = (uint8_t)((nibble << 1) | (bits[deinterleave_tb[b + k]] & 1));

        for (int s = 0; s < 4; s++) {
            if (metric[s] >= 999) continue;
            for (int inp = 0; inp < max_input; inp++) {
                int ns = inp;  /* next state = input */
                uint8_t cw = next_words[s][inp];

                /* Hard branch metric: Hamming distance between received
                 * nibble and expected constellation codeword */
                int err = count_bits_u((unsigned int)(nibble ^ cw));

                int candidate = metric[s] + err;
                if (candidate < new_metric[ns]) {
                    new_metric[ns] = candidate;
                    new_trace[ns] = (uint8_t)s;
                }
            }
        }

        for (int ns = 0; ns < 4; ns++) {
            metric[ns] = new_metric[ns];
            trace[step][ns] = new_trace[ns];
        }
    }

    /* After flush, only state 0 has a valid path */
    if (metric[0] >= 999) return -1;

    /* Log final Viterbi metric (total Hamming distance; 0 = perfect) */
    fprintf(stderr, "  VITERBI: metric=%d\n", metric[0]);

    /* Backtrace: reconstruct decoded inputs from state 0 */
    uint8_t decoded[49];
    int cur = 0;  /* end state after flush */
    for (int step = 48; step >= 0; step--) {
        decoded[step] = (uint8_t)cur;
        cur = trace[step][cur];
    }
    /* decoded[0..47] = 48 data inputs (2 bits each = 96 bits)
     * decoded[48] = flush input (0, discarded) */

    /* Pack decoded[0..47] into 12 bytes (96 bits, MSB-first) */
    memset(buf, 0, 12);
    for (int i = 0; i < 48; i++)
        buf[i >> 2] |= (uint8_t)(decoded[i] << (6 - ((i % 4) * 2)));

    return 0;
}

/* OP25-compatible CRC-16 on byte array.
 * Processes all bytes bit-by-bit MSB first. Residual==0 means valid. */
static uint16_t crc16_bytes(const uint8_t buf[], int len)
{
    uint32_t poly = (1 << 12) + (1 << 5) + (1 << 0);
    uint32_t crc = 0;
    for (int i = 0; i < len; i++) {
        uint8_t byte_val = buf[i];
        for (int j = 0; j < 8; j++) {
            uint8_t bit = (byte_val >> (7 - j)) & 1;
            crc = ((crc << 1) | bit) & 0x1ffff;
            if (crc & 0x10000)
                crc = (crc & 0xffff) ^ poly;
        }
    }
    crc = crc ^ 0xffff;
    return (uint16_t)(crc & 0xffff);
}

/* ---- Chase decoder for NID BCH ----
 * When standard BCH(63,16,t=11) fails, try flipping the least-reliable
 * hard-decision bits and re-running BCH.  This is a simplified Chase-II
 * algorithm that effectively extends correction to t≈16.
 *
 * NAC-guided mode: when expected_nac != 0xFFFF, only accept BCH solutions
 * whose decoded NAC matches the expected value.  This replaces the weak
 * 1-bit parity check with a 12-bit filter (4096:1 rejection of miscorrections).
 * Also tries flipping the overall parity bit when BCH succeeds but
 * parity fails (covers cases where the parity bit itself was corrupted).
 *
 * Uses the analog soft symbol values stored in dec->nid_soft[] to compute
 * per-bit reliability.  The mapping from BCH codeword bits to NID soft
 * values accounts for the OP25 bit-reversal and status-symbol skip.
 *
 * Returns BCH error count (≥0) on success, -1 on failure.
 * On success, bch_cw[] is updated AND *nid_parity_out is set to the
 * (possibly flipped) parity bit value. */
#define CHASE_ORDER 6

static int chase_decode_nid(tsbk_decoder_t *dec, uint8_t bch_cw[64],
                            int nd, int *nid_parity_out, int orig_parity)
{
    if (nd < 33) return -1;

    /* Compute reliability for each of the 63 BCH codeword bits.
     *
     * bch_cw[j] = bit (j+1) of the 64-bit nid_word.
     * nid_word layout: bit 63 = MSB of data dibit 0, bit 0 = overall parity.
     * So bch_cw[j] corresponds to nid_word bit (j+1).
     *
     * Data dibit d (0..31) occupies nid_word bits (63-2d) and (63-2d-1).
     *   MSB of dibit d at bit (63-2d), LSB at bit (62-2d).
     *
     * For bch_cw[j], bit_in_nid = j+1:
     *   data_dibit = (62 - j) / 2   (integer division)
     *   is_msb     = (j % 2 == 0)
     *
     * Data dibit d maps to raw NID symbol index (0-32) with status skip at 11:
     *   raw_idx = d < 11 ? d : d + 1
     */
    float rel[63];
    for (int j = 0; j < 63; j++) {
        int data_dibit = (62 - j) / 2;
        int is_msb = (j % 2 == 0);
        int raw_idx = (data_dibit < 11) ? data_dibit : (data_dibit + 1);

        float sv = (raw_idx < 33 && raw_idx < nd) ? dec->nid_soft[raw_idx] : 0.0f;

        if (is_msb)
            rel[j] = fabsf(sv);                     /* sign confidence */
        else
            rel[j] = fabsf(fabsf(sv) - 1.5f);       /* inner/outer confidence */
    }

    /* Find CHASE_ORDER least-reliable bit positions */
    int pos[CHASE_ORDER];
    for (int k = 0; k < CHASE_ORDER; k++) {
        float min_r = 1e9f;
        int min_j = 0;
        for (int j = 0; j < 63; j++) {
            int skip = 0;
            for (int m = 0; m < k; m++)
                if (pos[m] == j) { skip = 1; break; }
            if (skip) continue;
            if (rel[j] < min_r) {
                min_r = rel[j];
                min_j = j;
            }
        }
        pos[k] = min_j;
    }

    int best_ec = -1;
    int best_pat = -1;
    int best_parity_flip = 0;
    uint8_t best_cw[64];

    /* Try all 2^CHASE_ORDER - 1 non-trivial flip patterns.
     * bch_64_16_decode only modifies cw[] on success, so bch_cw is
     * preserved across failed attempts — no backup needed. */
    int num_patterns = 1 << CHASE_ORDER;
    for (int pat = 1; pat < num_patterns; pat++) {
        uint8_t trial[64];
        memcpy(trial, bch_cw, 64);
        for (int b = 0; b < CHASE_ORDER; b++) {
            if (pat & (1 << b))
                trial[pos[b]] ^= 1;
        }
        int ec = bch_64_16_decode(trial);
        if (ec < 0) continue;

        /* Reconstruct nid_word from corrected trial to extract NAC */
        uint64_t acc = 0;
        for (int i = 63; i >= 0; i--) {
            acc |= trial[i];
            acc <<= 1;
        }

        /* Try both original and flipped parity */
        for (int pf = 0; pf <= 1; pf++) {
            int parity_bit = orig_parity ^ pf;
            uint64_t nw = acc | (uint64_t)parity_bit;

            /* Overall parity check */
            int parity = 0;
            for (int i = 0; i < 64; i++)
                parity ^= (int)((nw >> i) & 1);
            if (parity != 0) continue;

            /* Extract NAC from corrected NID */
            uint16_t nac = (uint16_t)((nw >> 52) & 0xFFF);

            /* NAC-guided filtering: if we know expected NAC, require match */
            if (dec->expected_nac != 0xFFFF && nac != dec->expected_nac)
                continue;

            /* Accept this solution (prefer lower error count) */
            if (best_ec < 0 || ec < best_ec) {
                best_ec = ec;
                best_pat = pat;
                best_parity_flip = pf;
                memcpy(best_cw, trial, 64);
            }

            /* In NAC-guided mode, first NAC match is good enough */
            if (dec->expected_nac != 0xFFFF)
                goto done;
        }
    }

done:
    if (best_ec >= 0) {
        memcpy(bch_cw, best_cw, 64);
        *nid_parity_out = orig_parity ^ best_parity_flip;
        fprintf(stderr, "P25P1: Chase success flipped=%d bch=%d parity_flip=%d least_reliable=[%d,%d,%d,%d,%d,%d]\n",
                popcount64((uint64_t)best_pat), best_ec, best_parity_flip,
                pos[0], pos[1], pos[2], pos[3], pos[4], pos[5]);
        return best_ec;
    }
    return -1;
}

/* ---- Process a complete frame ---- */

static void process_frame(tsbk_decoder_t *dec)
{
    int nd = dec->frame_dibit_count;
    if (nd < 33) return;  /* Need at least NID (33 raw symbols incl status) */

    /* ---- OP25-style direct NID accumulation ----
     * Matches p25_framer::rx_sym() exactly:
     * Accumulate 33 NID-region symbols into a uint64_t shift register,
     * skip the status symbol at position 12 (0-indexed: 11th dibit after FS).
     * This gives 32 data symbols = 64 bits. */
    uint64_t nid_accum = 0;
    int nid_syms = 0;     /* counts raw symbols in NID region */
    int nid_data = 0;     /* counts data symbols (excl status) */
    for (int i = 0; i < 33 && i < nd; i++) {
        nid_accum <<= 2;
        nid_accum |= (dec->frame_dibits[i] & 0x03);
        nid_syms++;
        if (nid_syms == 12) {
            /* This is the status symbol — undo the shift */
            nid_accum >>= 2;
        } else {
            nid_data++;
        }
    }

    if (nid_data < 32) return;  /* incomplete NID */

    /* nid_accum now has 64 bits (32 data dibits):
     * bit 63 = MSB of first data dibit, bit 0 = LSB of last data dibit.
     * This matches OP25's nid_accum exactly. */
    uint64_t nid_word = nid_accum;

    /* BCH decode (matches OP25 p25_framer::nid_codeword exactly) */
    int nid_parity = (int)(nid_word & 1);

    uint8_t bch_cw[64];
    {
        uint64_t acc = nid_word;
        for (int i = 0; i <= 63; i++) {
            acc >>= 1;
            bch_cw[i] = (uint8_t)(acc & 1);
        }
    }

    int bch_ec = bch_64_16_decode(bch_cw);

    /* Chase decoder: if standard BCH fails, try flipping least-reliable bits */
    if (bch_ec < 0) {
        bch_ec = chase_decode_nid(dec, bch_cw, nd, &nid_parity, nid_parity);
    }

    /* Reconstruct corrected NID word */
    {
        uint64_t acc = 0;
        for (int i = 63; i >= 0; i--) {
            acc |= bch_cw[i];
            acc <<= 1;
        }
        acc |= (uint64_t)nid_parity;
        nid_word = acc;
    }

    /* Overall parity check: XOR of all 64 NID bits should be 0.
     * This catches BCH miscorrections where the syndrome accidentally
     * zeroes but the actual error pattern is wrong (bch=10/11 cases).
     * If parity fails, try flipping nid_parity (handles the case where
     * the overall parity bit itself was corrupted — 1 in 64 chance). */
    if (bch_ec >= 0) {
        int parity = 0;
        for (int i = 0; i < 64; i++)
            parity ^= (int)((nid_word >> i) & 1);
        if (parity != 0) {
            /* Try flipping the parity bit */
            nid_parity ^= 1;
            nid_word ^= 1ULL;
            int parity2 = 0;
            for (int i = 0; i < 64; i++)
                parity2 ^= (int)((nid_word >> i) & 1);
            if (parity2 != 0) {
                fprintf(stderr, "P25P1: parity fail (bch=%d) — likely miscorrection\n", bch_ec);
                bch_ec = -3;
            }
        }
    }

    /* NAC filter for standard BCH (non-Chase) successes.
     * Chase decoder already does NAC filtering internally. */
    if (bch_ec >= 0 && dec->expected_nac != 0xFFFF) {
        uint16_t nac_check = (uint16_t)((nid_word >> 52) & 0xFFF);
        if (nac_check != dec->expected_nac) {
            fprintf(stderr, "P25P1: NAC mismatch 0x%03X != expected 0x%03X (bch=%d) — miscorrection\n",
                    nac_check, dec->expected_nac, bch_ec);
            bch_ec = -4;
        }
    }

    /* Extract NAC and DUID from corrected NID */
    dec->current_nac = (uint16_t)((nid_word >> 52) & 0xFFF);
    uint8_t duid_raw = (uint8_t)((nid_word >> 48) & 0x0F);
    dec->current_duid = (p25p1_duid_t)duid_raw;

    if (dec->verbosity >= 1)
        fprintf(stderr, "P25P1: NAC=0x%03X DUID=0x%X nd=%d nid=%016llX bch=%d\n",
               dec->current_nac, duid_raw, nd,
               (unsigned long long)nid_accum, bch_ec);

    /* Raw NAC match fallback: when BCH fails but hard-decision NAC
     * is within Hamming distance ≤2 of expected, accept the frame.
     * At ~25% BER the 12-bit NAC has ~3 expected bit errors, so exact
     * match is too strict (P≈7%).  HD≤2 accepts 79/4096 patterns (1.9%
     * false positive per frame), but downstream CRC-16 on each TSBK
     * reduces false decode rate to <0.003%.
     * DUID is only 4 bits and easily corrupted at high BER, so we
     * skip DUID validation and force TSDU (the dominant control-channel
     * frame type).  Non-TSDU data will fail trellis decode or CRC. */
    if (bch_ec < 0 && dec->expected_nac != 0xFFFF) {
        uint16_t raw_nac = (uint16_t)((nid_word >> 52) & 0xFFF);
        uint16_t nac_xor = raw_nac ^ dec->expected_nac;
        int nac_hamm = 0;
        for (int b = 0; b < 12; b++) nac_hamm += (nac_xor >> b) & 1;
        if (nac_hamm <= 2) {
            fprintf(stderr, "P25P1: raw NAC match 0x%03X (HD=%d) nd=%d (bypassing BCH, forcing TSDU)\n",
                    raw_nac, nac_hamm, nd);
            bch_ec = 99;  /* marker: accepted via raw NAC match */
            dec->current_duid = P25P1_DUID_TSDU;  /* force TSDU processing */
        }
    }

    /* Skip frames where BCH decode failed (likely false sync) */
    if (bch_ec < 0) return;

    /* ---- Build clean_bits + soft_clean_bits for TSBK data ----
     * Strip status symbols from the data after NID.
     * Prepend 24 dummy FS dibits so status positions align correctly.
     * Build parallel soft_clean_bits for soft-decision Viterbi. */
    uint8_t frame_bits[4096];
    float frame_soft_bits[4096];
    int total_dibits = 24 + nd;

    /* FS region (dummy) */
    for (int i = 0; i < 48; i++) {
        frame_bits[i] = 0;
        frame_soft_bits[i] = 0.0f;
    }

    /* NID + data from frame_dibits, with soft bit-level values.
     * For each dibit with analog value v:
     *   MSB soft = v  (positive → bit=0, negative → bit=1)
     *   LSB soft = 2.0 - |v|  (positive → bit=0/inner, negative → bit=1/outer)
     * This is the standard simplified LLR for Gray-coded 4-level C4FM. */
    for (int i = 0; i < nd; i++) {
        float v = (i < 1500) ? dec->frame_soft[i] : 0.0f;
        frame_bits[48 + i * 2]     = (dec->frame_dibits[i] >> 1) & 1;
        frame_bits[48 + i * 2 + 1] =  dec->frame_dibits[i] & 1;
        frame_soft_bits[48 + i * 2]     = v;           /* MSB: sign → bit value */
        frame_soft_bits[48 + i * 2 + 1] = 2.0f - fabsf(v);  /* LSB: amplitude → bit value */
    }

    /* Strip status symbols: skip when (d+1) % 36 == 0 */
    uint8_t clean_bits[4096];
    float soft_clean_bits[4096];
    int cb = 0;
    for (int d = 0; d < total_dibits; d++) {
        if ((d + 1) % 36 == 0)
            continue;
        clean_bits[cb]   = frame_bits[d * 2];
        soft_clean_bits[cb] = frame_soft_bits[d * 2];
        cb++;
        clean_bits[cb]   = frame_bits[d * 2 + 1];
        soft_clean_bits[cb] = frame_soft_bits[d * 2 + 1];
        cb++;
    }

    /* On a control channel, always attempt TSDU/TSBK extraction
     * regardless of detected DUID.  The 4-bit DUID is easily corrupted
     * at high BER, and on a control channel virtually all frames are
     * TSDUs.  The trellis decoder + CRC-16 will reject non-TSBK data. */
    {
        /* TSBK blocks start at bit offset 48+64=112 in clean_bits
         * (same as OP25's process_blocks offset) */
        int block_offset = 48 + 64;  /* bits */
        int blocks_available = (cb - block_offset) / 196;

        if (dec->verbosity >= 1)
            fprintf(stderr, "  TSDU: block_offset=%d cb=%d blocks_avail=%d\n",
                    block_offset, cb, blocks_available);

        for (int bl = 0; bl < blocks_available; bl++) {
            uint8_t decoded[12];
            int rc = block_deinterleave(
                &clean_bits[block_offset + bl * 196],
                &soft_clean_bits[block_offset + bl * 196],
                decoded);
            if (rc != 0) {
                if (dec->verbosity >= 1)
                    fprintf(stderr, "  TSBK block %d: trellis decode failed\n", bl);
                break;
            }

            /* CRC check on 12 bytes (OP25 convention: residual == 0) */
            uint16_t residual = crc16_bytes(decoded, 12);

            /* 1-bit CRC correction: if residual ≠ 0, try flipping each of the
             * 96 decoded bits.  CRC-16 CCITT (poly 0x11021) guarantees all
             * single-bit error syndromes are unique for blocks ≤ 32767 bits,
             * so this cannot miscorrect (a 2-bit error would never match a
             * 1-bit syndrome for our 96-bit block length).  Effectively
             * extends the trellis code's correction capability by 1 bit. */
            int crc_corrected_bit = -1;
            if (residual != 0) {
                for (int bit = 0; bit < 96; bit++) {
                    int byte_idx = bit / 8;
                    int bit_idx = 7 - (bit % 8);
                    decoded[byte_idx] ^= (1 << bit_idx);
                    uint16_t trial = crc16_bytes(decoded, 12);
                    if (trial == 0) {
                        crc_corrected_bit = bit;
                        residual = 0;
                        break;
                    }
                    decoded[byte_idx] ^= (1 << bit_idx);  /* undo flip */
                }
            }

            /* Always log first few blocks for debugging */
            if (dec->verbosity >= 1) {
                fprintf(stderr, "  TSBK[%d]:", bl);
                for (int k = 0; k < 12; k++)
                    fprintf(stderr, " %02x", decoded[k]);
                fprintf(stderr, " CRC=%04x", crc16_bytes(decoded, 12));
                if (crc_corrected_bit >= 0)
                    fprintf(stderr, " (corrected bit %d)", crc_corrected_bit);
                fprintf(stderr, "\n");
            }

            if (residual != 0) {
                dec->crc_fail_count++;
                continue;
            }

            /* CRC OK - convert bytes to bits for parse_tsbk */
            uint8_t dec_bits[96];
            for (int i = 0; i < 12; i++) {
                for (int j = 0; j < 8; j++)
                    dec_bits[i * 8 + j] = (decoded[i] >> (7 - j)) & 1;
            }
            parse_tsbk(dec, dec_bits, 96);

            /* Check last-block flag */
            if (decoded[0] & 0x80)
                break;  /* LB=1, no more TSBKs */
        }
    }
}

/* ---- Public API ---- */

void tsbk_init(tsbk_decoder_t *dec, int verbosity)
{
    memset(dec, 0, sizeof(tsbk_decoder_t));
    dec->verbosity = verbosity;
    dec->expected_nac = 0xFFFF;  /* wildcard by default */
}

void tsbk_set_expected_nac(tsbk_decoder_t *dec, uint16_t nac)
{
    dec->expected_nac = nac;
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

    /* Keep soft ring buffer running (for re-sync correlation) */
    dec->soft_buf[dec->soft_idx] = dec->pending_soft;
    dec->soft_idx = (dec->soft_idx + 1) % 24;

    /* De-invert dibit if polarity is reversed.
     * XOR with binary 10 swaps +3↔-3 and +1↔-1:
     *   01(+3) → 11(-3), 00(+1) → 10(-1), 10(-1) → 00(+1), 11(-3) → 01(+3) */
    dibit_t d = dibit;
    if (dec->polarity_inverted)
        d = (dibit_t)(d ^ 2);

    /* Save de-inverted analog value for soft-decision decoding.
     * Polarity inversion in analog domain = negation.
     * Used by Chase decoder (NID) and soft Viterbi (TSBK data). */
    {
        float sv = dec->pending_soft;
        if (dec->polarity_inverted) sv = -sv;
        if (dec->frame_dibit_count < 33)
            dec->nid_soft[dec->frame_dibit_count] = sv;
        if (dec->frame_dibit_count < 1500)
            dec->frame_soft[dec->frame_dibit_count] = sv;
    }

    /* Accumulate de-inverted dibits into frame buffer */
    if (dec->frame_dibit_count < 1500) {
        dec->frame_dibits[dec->frame_dibit_count++] = (uint8_t)d;
    }

    /* Check for embedded sync (next frame) using soft correlation + hard fallback */
    dec->sync.shift_reg = ((dec->sync.shift_reg << 2) | (dibit & 0x03)) & P25P1_FS_MASK;

    if (dec->frame_dibit_count > 300) {
        /* Guard interval: don't check for re-sync until ≥300 dibits.
         * A TSDU frame is FS(24) + NID(33) + 3×TSBK(98) = ~351 dibits.
         * Previous threshold of 40 caused epidemic false re-syncs that
         * truncated TSDU frames to 40-100 dibits — too short for any TSBK.
         * 300 protects the full TSBK data region while still catching
         * the true next-frame sync at ~351 dibits. */

        /* Soft correlation re-sync */
        float corr = soft_sync_corr(dec->soft_buf, dec->soft_idx);
        float abs_corr = (corr >= 0) ? corr : -corr;

        /* Hard Hamming re-sync (fallback) */
        uint64_t diff_normal = dec->sync.shift_reg ^ P25P1_FS;
        uint64_t diff_inv    = dec->sync.shift_reg ^ P25P1_FS_INV;
        int err_normal = popcount64(diff_normal);
        int err_inv    = popcount64(diff_inv);
        int errors = (err_normal < err_inv) ? err_normal : err_inv;

        bool resync = false;
        if (abs_corr > SOFT_SYNC_THRESH) {
            dec->polarity_inverted = (corr < 0);
            resync = true;
        } else if (errors <= P25P1_SYNC_THRESH) {
            dec->polarity_inverted = (err_inv < err_normal);
            resync = true;
        }

        if (resync) {
            dec->frame_dibit_count -= 24;  /* Remove the sync dibits we just consumed */
            process_frame(dec);
            dec->frame_dibit_count = 0;
            return;
        }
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
