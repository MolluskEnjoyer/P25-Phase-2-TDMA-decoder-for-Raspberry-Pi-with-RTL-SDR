/**
 * P25 Phase 2 Reed-Solomon (63,35,29) — Implementation
 *
 * Berlekamp-Massey algorithm for RS decoding over GF(2^6).
 *
 * Primitive polynomial: p(x) = x^6 + x + 1  (binary: 1000011 = 0x43)
 * Generator polynomial first consecutive root: α^1 (FCR = 1)
 *
 * The algorithm steps:
 *   1. Compute 2t syndromes
 *   2. Berlekamp-Massey to find error-locator polynomial σ(x)
 *   3. Chien search to find error locations
 *   4. Forney algorithm to find error magnitudes
 *
 * Reference: Wicker & Bhargava, "Reed-Solomon Codes and Their
 * Applications" (IEEE Press, 1994).
 */
#include "reed_solomon.h"
#include <string.h>

/* GF(2^6) primitive polynomial: x^6 + x + 1 */
#define GF_PRIM_POLY 0x43
#define GF_MASK      0x3F    /* 6-bit mask */

/* ------------------------------------------------------------------ */
/*  GF(2^6) Arithmetic                                                  */
/* ------------------------------------------------------------------ */

void rs_init(rs_gf_tables_t *gf)
{
    if (gf->initialized) return;

    int sr = 1;  /* shift register */
    for (int i = 0; i < RS_GF_SIZE; i++) {
        gf->alpha_to[i] = sr;
        gf->index_of[sr] = i;
        sr <<= 1;
        if (sr & (1 << RS_GF_BITS)) {
            sr ^= GF_PRIM_POLY;
        }
        sr &= GF_MASK;
    }
    /* alpha_to[63] = 0, index_of[0] = -1 convention */
    gf->alpha_to[RS_GF_SIZE] = 0;
    gf->index_of[0] = -1;  /* special sentinel for zero */

    gf->initialized = 1;
}

/* GF multiply via log/antilog */
static inline int gf_mul(const rs_gf_tables_t *gf, int a, int b)
{
    if (a == 0 || b == 0) return 0;
    int log_a = gf->index_of[a];
    int log_b = gf->index_of[b];
    return gf->alpha_to[(log_a + log_b) % RS_GF_SIZE];
}

/* GF add = XOR */
static inline int gf_add(int a, int b)
{
    return a ^ b;
}

/* GF power: alpha^n */
static inline int gf_pow(const rs_gf_tables_t *gf, int n)
{
    return gf->alpha_to[n % RS_GF_SIZE];
}

/* GF inverse */
static inline int gf_inv(const rs_gf_tables_t *gf, int a)
{
    if (a == 0) return 0;  /* error */
    return gf->alpha_to[(RS_GF_SIZE - gf->index_of[a]) % RS_GF_SIZE];
}

/* ------------------------------------------------------------------ */
/*  RS Decode                                                           */
/* ------------------------------------------------------------------ */

int rs_decode(const rs_gf_tables_t *gf, int symbols[RS_N])
{
    int syndromes[RS_2T + 1];
    int sigma[RS_2T + 2];      /* error-locator polynomial */
    int omega[RS_2T + 2];      /* error-evaluator polynomial */
    int error_pos[RS_T];
    int num_errors = 0;

    /* Step 1: Compute syndromes S[1..2t] */
    int syn_error = 0;
    for (int i = 1; i <= RS_2T; i++) {
        syndromes[i] = 0;
        for (int j = 0; j < RS_N; j++) {
            if (symbols[j] != 0) {
                int power = (gf->index_of[symbols[j]] + i * j) % RS_GF_SIZE;
                syndromes[i] = gf_add(syndromes[i], gf->alpha_to[power]);
            }
        }
        if (syndromes[i] != 0) syn_error = 1;
    }

    if (!syn_error) return 0;  /* no errors */

    /* Step 2: Berlekamp-Massey algorithm */
    memset(sigma, 0, sizeof(sigma));
    sigma[0] = 1;

    int B[RS_2T + 2];
    memset(B, 0, sizeof(B));
    B[0] = 1;

    int L = 0;
    int m = 1;
    int b = 1;

    for (int n = 1; n <= RS_2T; n++) {
        /* Compute discrepancy */
        int d = syndromes[n];
        for (int i = 1; i <= L; i++) {
            if (sigma[i] != 0 && syndromes[n - i] != 0) {
                d = gf_add(d, gf_mul(gf, sigma[i], syndromes[n - i]));
            }
        }

        if (d == 0) {
            m++;
        } else if (2 * L <= n - 1) {
            /* Update sigma, save old sigma to B */
            int T[RS_2T + 2];
            memcpy(T, sigma, sizeof(T));

            int coeff = gf_mul(gf, d, gf_inv(gf, b));
            for (int i = m; i <= RS_2T; i++) {
                if (B[i - m] != 0) {
                    sigma[i] = gf_add(sigma[i], gf_mul(gf, coeff, B[i - m]));
                }
            }

            memcpy(B, T, sizeof(B));
            L = n - L;
            b = d;
            m = 1;
        } else {
            int coeff = gf_mul(gf, d, gf_inv(gf, b));
            for (int i = m; i <= RS_2T; i++) {
                if (B[i - m] != 0) {
                    sigma[i] = gf_add(sigma[i], gf_mul(gf, coeff, B[i - m]));
                }
            }
            m++;
        }
    }

    /* Step 3: Chien search — find roots of sigma(x) */
    num_errors = 0;
    for (int i = 0; i < RS_N; i++) {
        int sum = sigma[0];
        for (int j = 1; j <= L; j++) {
            if (sigma[j] != 0) {
                int power = (gf->index_of[sigma[j]] + j * i) % RS_GF_SIZE;
                sum = gf_add(sum, gf->alpha_to[power]);
            }
        }
        if (sum == 0) {
            /* Found a root at alpha^(-i) → error at position (N-1-i) mod N */
            error_pos[num_errors] = (RS_N - i) % RS_N;
            num_errors++;
            if (num_errors > RS_T) return -1;  /* too many errors */
        }
    }

    if (num_errors != L) return -1;  /* degree mismatch */

    /* Step 4: Compute error-evaluator polynomial omega(x) = S(x)·sigma(x) mod x^(2t) */
    memset(omega, 0, sizeof(omega));
    for (int i = 0; i < RS_2T; i++) {
        omega[i] = 0;
        for (int j = 0; j <= i; j++) {
            int s_idx = i - j + 1;
            if (s_idx <= RS_2T && sigma[j] != 0 && syndromes[s_idx] != 0) {
                omega[i] = gf_add(omega[i], gf_mul(gf, sigma[j], syndromes[s_idx]));
            }
        }
    }

    /* Step 5: Forney algorithm — compute error magnitudes */
    for (int i = 0; i < num_errors; i++) {
        int pos = error_pos[i];
        int Xi = gf_pow(gf, pos);  /* alpha^pos */
        int Xi_inv = gf_inv(gf, Xi);

        /* Evaluate omega(Xi_inv) */
        int omega_val = 0;
        for (int j = 0; j < RS_2T; j++) {
            if (omega[j] != 0) {
                int power = 1;
                for (int k = 0; k < j; k++) {
                    power = gf_mul(gf, power, Xi_inv);
                }
                omega_val = gf_add(omega_val, gf_mul(gf, omega[j], power));
            }
        }

        /* Evaluate sigma'(Xi_inv) — formal derivative */
        int sigma_deriv = 0;
        for (int j = 1; j <= L; j += 2) {  /* odd terms only */
            if (sigma[j] != 0) {
                int power = 1;
                for (int k = 0; k < j - 1; k++) {
                    power = gf_mul(gf, power, Xi_inv);
                }
                sigma_deriv = gf_add(sigma_deriv, gf_mul(gf, sigma[j], power));
            }
        }

        if (sigma_deriv == 0) return -1;  /* shouldn't happen */

        /* Error magnitude */
        int magnitude = gf_mul(gf, omega_val, gf_inv(gf, sigma_deriv));

        /* Correct the symbol */
        symbols[pos] = gf_add(symbols[pos], magnitude);
    }

    return num_errors;
}

/* ------------------------------------------------------------------ */
/*  Utility                                                             */
/* ------------------------------------------------------------------ */

void rs_extract_symbols(const binary_message_t *msg, int start,
                         int symbols[RS_N])
{
    for (int i = 0; i < RS_N; i++) {
        symbols[i] = bm_get_int(msg, start + i * RS_GF_BITS, RS_GF_BITS);
    }
}

void rs_write_symbols(binary_message_t *msg, int start,
                       const int symbols[RS_N])
{
    for (int i = 0; i < RS_N; i++) {
        for (int b = 0; b < RS_GF_BITS; b++) {
            int bit = (symbols[i] >> (RS_GF_BITS - 1 - b)) & 1;
            bm_set(msg, start + i * RS_GF_BITS + b, bit);
        }
    }
}
