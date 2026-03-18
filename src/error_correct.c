/*
 * error_correct.c - Error correction codes for P25 Phase 2
 *
 * Implements Golay (23,12), CRC-16/12/9, and basic Reed-Solomon support
 * as specified in TIA-102.BAAC for P25 signaling channels.
 */

#include "error_correct.h"
#include <string.h>

/* ===== Golay (23,12) ===== */

/* Generator matrix for Golay (23,12): each row is a 23-bit codeword for a single data bit */
static const uint32_t GOLAY_GEN[12] = {
    0xC75, 0x63B, 0xF68, 0x7B4, 0x3DA, 0xD99,
    0x6CD, 0xB2F, 0xA54, 0x532, 0x299, 0x14D
};

/* Parity check matrix (transposed), for syndrome calculation */
static const uint32_t GOLAY_PARITY[12] = {
    0x8ED, 0xC75, 0x63B, 0xB1E, 0x58F, 0xAC6,
    0xD61, 0xEB1, 0xF59, 0xFAD, 0xFD7, 0xFEA
};

uint32_t golay_23_12_encode(uint16_t data)
{
    uint32_t codeword = 0;
    uint16_t d = data & 0x0FFF;

    for (int i = 0; i < 12; i++) {
        if (d & (1 << (11 - i)))
            codeword ^= GOLAY_GEN[i];
    }

    return ((uint32_t)d << 11) | (codeword & 0x7FF);
}

static int count_bits(uint32_t v)
{
    int c = 0;
    while (v) { c += v & 1; v >>= 1; }
    return c;
}

static uint32_t golay_syndrome(uint32_t codeword)
{
    uint32_t syndrome = 0;
    for (int i = 0; i < 12; i++) {
        uint32_t bit = (codeword >> (22 - i)) & 1;
        if (bit)
            syndrome ^= GOLAY_PARITY[i];
    }
    /* Also check against the parity bits */
    uint32_t parity_part = codeword & 0x7FF;
    syndrome ^= parity_part;
    return syndrome & 0x7FF;
}

int golay_23_12_decode(uint32_t codeword)
{
    codeword &= 0x7FFFFF;

    uint32_t syn = golay_syndrome(codeword);
    if (syn == 0)
        return (int)(codeword >> 11);

    /* Weight of syndrome */
    int w = count_bits(syn);
    if (w <= 3) {
        /* Error is in the parity bits, data is OK */
        return (int)(codeword >> 11);
    }

    /* Try single-bit error in data portion */
    for (int i = 0; i < 12; i++) {
        uint32_t test_syn = syn ^ GOLAY_PARITY[i];
        if (count_bits(test_syn) <= 2) {
            uint32_t data = codeword >> 11;
            data ^= (1 << (11 - i));
            return (int)(data & 0xFFF);
        }
    }

    /* Try two-bit errors in data */
    for (int i = 0; i < 12; i++) {
        for (int j = i + 1; j < 12; j++) {
            uint32_t test_syn = syn ^ GOLAY_PARITY[i] ^ GOLAY_PARITY[j];
            if (count_bits(test_syn) <= 1) {
                uint32_t data = codeword >> 11;
                data ^= (1 << (11 - i));
                data ^= (1 << (11 - j));
                return (int)(data & 0xFFF);
            }
        }
    }

    return -1;  /* Uncorrectable */
}

uint32_t golay_24_12_encode(uint16_t data)
{
    uint32_t g23 = golay_23_12_encode(data);
    /* Add overall parity bit */
    int parity = count_bits(g23) & 1;
    return (g23 << 1) | parity;
}

int golay_24_12_decode(uint32_t codeword)
{
    /* Strip overall parity, decode the (23,12) part */
    return golay_23_12_decode((codeword >> 1) & 0x7FFFFF);
}

/* ===== CRC ===== */

uint16_t crc16_ccitt(const uint8_t *bits, int num_bits)
{
    uint16_t crc = 0xFFFF;
    uint16_t poly = 0x1021;

    for (int i = 0; i < num_bits; i++) {
        bool bit = bits[i] & 1;
        bool xor_flag = ((crc >> 15) & 1) != bit;
        crc <<= 1;
        if (xor_flag)
            crc ^= poly;
    }

    return crc & 0xFFFF;
}

uint16_t crc12(const uint8_t *bits, int num_bits)
{
    uint16_t crc = 0x000;
    uint16_t poly = 0x80F;

    for (int i = 0; i < num_bits; i++) {
        bool bit = bits[i] & 1;
        bool xor_flag = ((crc >> 11) & 1) != bit;
        crc = (crc << 1) & 0xFFF;
        if (xor_flag)
            crc ^= poly;
    }

    return crc & 0xFFF;
}

uint16_t crc9(const uint8_t *bits, int num_bits)
{
    uint16_t crc = 0x000;
    uint16_t poly = 0x059;  /* x^9 + x^6 + x^4 + x^3 + 1 */

    for (int i = 0; i < num_bits; i++) {
        bool bit = bits[i] & 1;
        bool xor_flag = ((crc >> 8) & 1) != bit;
        crc = (crc << 1) & 0x1FF;
        if (xor_flag)
            crc ^= poly;
    }

    return crc & 0x1FF;
}

bool crc16_check(const uint8_t *bits, int num_data_bits, uint16_t expected)
{
    return crc16_ccitt(bits, num_data_bits) == expected;
}

/* ===== Reed-Solomon RS(63,35,29) over GF(2^6) ===== */

/* GF(2^6) with primitive polynomial x^6 + x + 1 (0x43) */
#define GF_SIZE 63
#define GF_BITS 6

static uint8_t gf_exp[128];  /* exponential table */
static uint8_t gf_log[64];   /* log table */
static bool gf_initialized = false;

static void gf_init(void)
{
    if (gf_initialized) return;

    uint8_t x = 1;
    for (int i = 0; i < GF_SIZE; i++) {
        gf_exp[i] = x;
        gf_log[x] = i;
        x <<= 1;
        if (x & 0x40)  /* x^6 */
            x ^= 0x43; /* x^6 + x + 1 */
        x &= 0x3F;
    }
    /* Extend exp table for convenience */
    for (int i = GF_SIZE; i < 128; i++)
        gf_exp[i] = gf_exp[i - GF_SIZE];

    gf_initialized = true;
}

static uint8_t gf_mul(uint8_t a, uint8_t b)
{
    if (a == 0 || b == 0) return 0;
    return gf_exp[(gf_log[a] + gf_log[b]) % GF_SIZE];
}

static uint8_t gf_inv(uint8_t a)
{
    if (a == 0) return 0;  /* Error - no inverse of 0 */
    return gf_exp[GF_SIZE - gf_log[a]];
}

/* gf_inv is used by full Berlekamp-Massey RS decoder */
uint8_t rs_gf_inverse(uint8_t a) { return gf_inv(a); }

static uint8_t gf_add(uint8_t a, uint8_t b)
{
    return a ^ b;
}

/* Simplified RS decoder - syndrome-based */
int rs_63_35_decode(uint8_t *data, int *num_corrections)
{
    gf_init();

    /* RS(63,35,29) can correct up to t=14 symbol errors
     * For now, compute syndromes and report error count.
     * Full Berlekamp-Massey + Chien search is complex;
     * this provides basic validation. */

    uint8_t syndromes[28];
    bool has_errors = false;

    for (int i = 0; i < 28; i++) {
        uint8_t s = 0;
        for (int j = 0; j < 63; j++) {
            s = gf_add(s, gf_mul(data[j] & 0x3F, gf_exp[((i + 1) * j) % GF_SIZE]));
        }
        syndromes[i] = s;
        if (s != 0) has_errors = true;
    }
    (void)syndromes; /* Used when full BM decoder is added */

    if (!has_errors) {
        if (num_corrections) *num_corrections = 0;
        return 0;
    }

    /* Non-zero syndromes indicate errors.
     * A full RS decoder would use Berlekamp-Massey here.
     * For this lightweight implementation, we flag the data as potentially corrupt. */
    if (num_corrections) *num_corrections = -1;
    return -1;
}

/* ===== Hamming (15,11) ===== */

int hamming_15_11_decode(uint16_t codeword)
{
    /* H matrix for (15,11) Hamming code */
    static const uint16_t H[4] = {
        0x5B57,  /* Parity check row 1 */
        0x6D9B,  /* Parity check row 2 */
        0x76CD,  /* Parity check row 3 */
        0x7F01   /* Parity check row 4 */
    };

    uint8_t syndrome = 0;
    for (int i = 0; i < 4; i++) {
        uint16_t check = codeword & H[i];
        int parity = 0;
        while (check) { parity ^= check & 1; check >>= 1; }
        syndrome |= (parity << i);
    }

    if (syndrome == 0)
        return (codeword >> 4) & 0x7FF;

    /* Correct single-bit error */
    if (syndrome <= 15) {
        codeword ^= (1 << (15 - syndrome));
        return (codeword >> 4) & 0x7FF;
    }

    return -1;  /* Uncorrectable */
}

/* ===== Trellis 1/2 rate (P25 TCM) ===== */

/* P25 Trellis Coded Modulation Viterbi decoder (TIA-102.BAAA Table 7-2)
 * 4 states, 2-bit input, 4-bit output per symbol step.
 * Input: 196 deinterleaved bits = 49 four-bit symbols (48 data + 1 flush).
 * Output: 96 decoded bits (48 decoded dibits). */

#define TCM_STATES  4
#define TCM_INPUTS  4
#define TCM_MAX_SYM 49

/* Constellation output for [prev_state][input_value] */
static const uint8_t tcm_transition[TCM_STATES][TCM_INPUTS] = {
    { 2, 12,  1, 15},  /* state 0 */
    {14,  0, 13,  3},  /* state 1 */
    { 9,  7, 10,  4},  /* state 2 */
    { 5, 11,  6,  8}   /* state 3 */
};

static int hamming4(uint8_t a, uint8_t b)
{
    uint8_t x = (a ^ b) & 0x0F;
    int c = 0;
    while (x) { c += x & 1; x >>= 1; }
    return c;
}

int trellis_half_decode(const uint8_t *input, int input_bits,
                        uint8_t *output, int *output_bits)
{
    if (input_bits != 196) {
        *output_bits = 0;
        return -1;
    }

    int n_symbols = 49;           /* 196 / 4 */
    int n_data    = 48;           /* data symbols (last is flush) */
    *output_bits  = n_data * 2;   /* 96 decoded bits */

    /* Extract 4-bit received symbols from bit array */
    uint8_t rx[TCM_MAX_SYM];
    for (int i = 0; i < n_symbols; i++)
        rx[i] = ((input[i*4] & 1) << 3) | ((input[i*4+1] & 1) << 2) |
                ((input[i*4+2] & 1) << 1) |  (input[i*4+3] & 1);

    /* Viterbi path metrics and history */
    int pm[TCM_STATES], pm_new[TCM_STATES];
    uint8_t prev_state[TCM_MAX_SYM][TCM_STATES];
    uint8_t prev_input[TCM_MAX_SYM][TCM_STATES];

    for (int s = 0; s < TCM_STATES; s++)
        pm[s] = (s == 0) ? 0 : 1000000;

    for (int t = 0; t < n_symbols; t++) {
        for (int s = 0; s < TCM_STATES; s++)
            pm_new[s] = 1000000;

        /* Last symbol is flush: only input 0 is allowed */
        int max_inp = (t == n_symbols - 1) ? 1 : TCM_INPUTS;

        for (int s = 0; s < TCM_STATES; s++) {
            if (pm[s] >= 1000000) continue;
            for (int inp = 0; inp < max_inp; inp++) {
                int ns = inp;  /* next state = input value (TCM convention) */
                uint8_t expected = tcm_transition[s][inp];
                int bm = hamming4(expected, rx[t]);
                int total = pm[s] + bm;
                if (total < pm_new[ns]) {
                    pm_new[ns] = total;
                    prev_state[t][ns] = (uint8_t)s;
                    prev_input[t][ns] = (uint8_t)inp;
                }
            }
        }
        memcpy(pm, pm_new, sizeof(pm));
    }

    /* Traceback from state 0 (flush forces final state to 0) */
    int state = 0;
    uint8_t decoded_inp[TCM_MAX_SYM];
    for (int t = n_symbols - 1; t >= 0; t--) {
        decoded_inp[t] = prev_input[t][state];
        state = prev_state[t][state];
    }

    /* Convert decoded 2-bit inputs to output bit array (skip flush) */
    for (int t = 0; t < n_data; t++) {
        output[t * 2]     = (decoded_inp[t] >> 1) & 1;
        output[t * 2 + 1] =  decoded_inp[t] & 1;
    }

    return pm[0];  /* Total Hamming distance (0 = perfect) */
}

/* ---- BCH(63,16,23) for P25 NID ----
 * Ported from OP25 bch.cc (Copyright 2010, KA1RBI)
 * Decodes the 63-bit BCH codeword in-place. cw[] uses LSB-first convention
 * (cw[0] = last transmitted bit before parity, cw[62] = first transmitted bit).
 * Returns number of corrected errors, or negative on failure. */

static const int bchGFexp[64] = {
    1, 2, 4, 8, 16, 32, 3, 6, 12, 24, 48, 35, 5, 10, 20, 40,
    19, 38, 15, 30, 60, 59, 53, 41, 17, 34, 7, 14, 28, 56, 51, 37,
    9, 18, 36, 11, 22, 44, 27, 54, 47, 29, 58, 55, 45, 25, 50, 39,
    13, 26, 52, 43, 21, 42, 23, 46, 31, 62, 63, 61, 57, 49, 33, 0
};

static const int bchGFlog[64] = {
    -1, 0, 1, 6, 2, 12, 7, 26, 3, 32, 13, 35, 8, 48, 27, 18,
    4, 24, 33, 16, 14, 52, 36, 54, 9, 45, 49, 38, 28, 41, 19, 56,
    5, 62, 25, 11, 34, 31, 17, 47, 15, 23, 53, 51, 37, 44, 55, 40,
    10, 61, 46, 30, 50, 22, 39, 43, 29, 60, 42, 21, 20, 59, 57, 58
};

int bch_64_16_decode(uint8_t cw[64])
{
    int elp[24][22], S[23];
    int D[23], L[24], uLu[24];
    int root[11], locn[11], reg[12];
    int i, j, U, q, count;
    int SynError = 0, CantDecode = 0;

    for (i = 1; i <= 22; i++) {
        S[i] = 0;
        for (j = 0; j <= 62; j++) {
            if (cw[j])
                S[i] = S[i] ^ bchGFexp[(i * j) % 63];
        }
        if (S[i])
            SynError = 1;
        S[i] = bchGFlog[S[i]];
    }

    if (SynError) {
        L[0] = 0; uLu[0] = -1; D[0] = 0;    elp[0][0] = 0;
        L[1] = 0; uLu[1] = 0;  D[1] = S[1]; elp[1][0] = 1;
        for (i = 1; i <= 21; i++) {
            elp[0][i] = -1;
            elp[1][i] = 0;
        }
        U = 0;

        do {
            U = U + 1;
            if (D[U] == -1) {
                L[U + 1] = L[U];
                for (i = 0; i <= L[U]; i++) {
                    elp[U + 1][i] = elp[U][i];
                    elp[U][i] = bchGFlog[elp[U][i]];
                }
            } else {
                q = U - 1;
                while ((D[q] == -1) && (q > 0))
                    q = q - 1;
                if (q > 0) {
                    j = q;
                    do {
                        j = j - 1;
                        if ((D[j] != -1) && (uLu[q] < uLu[j]))
                            q = j;
                    } while (j > 0);
                }
                if (L[U] > L[q] + U - q)
                    L[U + 1] = L[U];
                else
                    L[U + 1] = L[q] + U - q;

                for (i = 0; i <= 21; i++)
                    elp[U + 1][i] = 0;
                for (i = 0; i <= L[q]; i++) {
                    if (elp[q][i] != -1)
                        elp[U + 1][i + U - q] = bchGFexp[(D[U] + 63 - D[q] + elp[q][i]) % 63];
                }
                for (i = 0; i <= L[U]; i++) {
                    elp[U + 1][i] = elp[U + 1][i] ^ elp[U][i];
                    elp[U][i] = bchGFlog[elp[U][i]];
                }
            }
            uLu[U + 1] = U - L[U + 1];

            if (U < 22) {
                if (S[U + 1] != -1)
                    D[U + 1] = bchGFexp[S[U + 1]];
                else
                    D[U + 1] = 0;
                for (i = 1; i <= L[U + 1]; i++) {
                    if ((S[U + 1 - i] != -1) && (elp[U + 1][i] != 0))
                        D[U + 1] = D[U + 1] ^ bchGFexp[(S[U + 1 - i] + bchGFlog[elp[U + 1][i]]) % 63];
                }
                D[U + 1] = bchGFlog[D[U + 1]];
            }
        } while ((U < 22) && (L[U + 1] <= 11));

        U = U + 1;
        if (L[U] <= 11) {
            for (i = 0; i <= L[U]; i++)
                elp[U][i] = bchGFlog[elp[U][i]];

            /* Chien search: find roots of error location polynomial */
            for (i = 1; i <= L[U]; i++)
                reg[i] = elp[U][i];
            count = 0;
            for (i = 1; i <= 63; i++) {
                q = 1;
                for (j = 1; j <= L[U]; j++) {
                    if (reg[j] != -1) {
                        reg[j] = (reg[j] + j) % 63;
                        q = q ^ bchGFexp[reg[j]];
                    }
                }
                if (q == 0) {
                    root[count] = i;
                    locn[count] = 63 - i;
                    count = count + 1;
                }
            }
            if (count == L[U]) {
                for (i = 0; i <= L[U] - 1; i++)
                    cw[locn[i]] = cw[locn[i]] ^ 1;
                CantDecode = count;
            } else {
                CantDecode = -1;
            }
        } else {
            CantDecode = -2;
        }
    }
    return CantDecode;
}
