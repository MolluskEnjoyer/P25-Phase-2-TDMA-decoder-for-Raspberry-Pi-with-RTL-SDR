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

/* ===== Trellis (1/2 rate) ===== */

/* Simplified Viterbi decoder for 1/2 rate convolutional code
 * Constraint length K=5, generators G0=0x19, G1=0x1B (P25 standard) */

#define TRELLIS_STATES  16
#define TRELLIS_MAX_LEN 256

int trellis_half_decode(const uint8_t *input, int input_bits,
                        uint8_t *output, int *output_bits)
{
    if (input_bits < 2 || input_bits > TRELLIS_MAX_LEN * 2) {
        *output_bits = 0;
        return -1;
    }

    int n_symbols = input_bits / 2;
    *output_bits = n_symbols;

    /* Path metrics */
    int pm[TRELLIS_STATES];
    int pm_new[TRELLIS_STATES];
    uint8_t path[TRELLIS_MAX_LEN][TRELLIS_STATES];

    for (int i = 0; i < TRELLIS_STATES; i++)
        pm[i] = (i == 0) ? 0 : 1000000;

    uint8_t G0 = 0x19;  /* Generator polynomial 1 */
    uint8_t G1 = 0x1B;  /* Generator polynomial 2 */

    for (int t = 0; t < n_symbols; t++) {
        uint8_t rx0 = input[t * 2] & 1;
        uint8_t rx1 = input[t * 2 + 1] & 1;

        for (int s = 0; s < TRELLIS_STATES; s++)
            pm_new[s] = 1000000;

        for (int s = 0; s < TRELLIS_STATES; s++) {
            for (int bit = 0; bit < 2; bit++) {
                int next_state = ((s << 1) | bit) & (TRELLIS_STATES - 1);
                uint8_t reg = ((s << 1) | bit) & 0x1F;

                /* Compute expected output */
                int out0 = 0, out1 = 0;
                uint8_t tmp;
                tmp = reg & G0; while (tmp) { out0 ^= tmp & 1; tmp >>= 1; }
                tmp = reg & G1; while (tmp) { out1 ^= tmp & 1; tmp >>= 1; }

                int branch_metric = (out0 ^ rx0) + (out1 ^ rx1);
                int total = pm[s] + branch_metric;

                if (total < pm_new[next_state]) {
                    pm_new[next_state] = total;
                    path[t][next_state] = s;
                }
            }
        }

        memcpy(pm, pm_new, sizeof(pm));
    }

    /* Traceback from best final state */
    int best_state = 0;
    for (int s = 1; s < TRELLIS_STATES; s++) {
        if (pm[s] < pm[best_state])
            best_state = s;
    }

    /* Traceback */
    uint8_t decoded[TRELLIS_MAX_LEN];
    int state = best_state;
    for (int t = n_symbols - 1; t >= 0; t--) {
        int prev_state = path[t][state];
        decoded[t] = state & 1;
        state = prev_state;
    }

    memcpy(output, decoded, n_symbols);
    return pm[best_state];  /* Return total metric (0 = no errors) */
}
