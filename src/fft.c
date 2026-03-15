/*
 * fft.c - FFT utilities for spectrum trace and waterfall display
 *
 * Three FFT paths:
 * 1. fft_spectrum()          — 256-pt, Hamming window, 64 bins (0-99)  [narrow, post-decimation]
 * 2. fft_waterfall()         — 2048-pt, Blackman-Harris, 512 bins (0-255) [wideband waterfall]
 * 3. fft_wideband_spectrum() — 2048-pt, Blackman-Harris, 512 bins (0-99)  [wideband spectrum]
 *
 * All use radix-2 Cooley-Tukey decimation-in-time.
 */

#include "fft.h"
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ---- Generic in-place radix-2 Cooley-Tukey FFT ---- */
static void fft_radix2(float *re, float *im, int N)
{
    /* Bit-reversal permutation */
    for (int i = 1, j = 0; i < N; i++) {
        int bit = N >> 1;
        for (; j & bit; bit >>= 1)
            j ^= bit;
        j ^= bit;
        if (i < j) {
            float t;
            t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
    }

    /* Butterfly stages */
    for (int len = 2; len <= N; len <<= 1) {
        float ang = -2.0f * (float)M_PI / len;
        float wre = cosf(ang), wim = sinf(ang);
        for (int i = 0; i < N; i += len) {
            float cur_re = 1.0f, cur_im = 0.0f;
            int half = len >> 1;
            for (int j = 0; j < half; j++) {
                int a = i + j, b = a + half;
                float tre = cur_re * re[b] - cur_im * im[b];
                float tim = cur_re * im[b] + cur_im * re[b];
                re[b] = re[a] - tre;
                im[b] = im[a] - tim;
                re[a] += tre;
                im[a] += tim;
                float new_re = cur_re * wre - cur_im * wim;
                cur_im = cur_re * wim + cur_im * wre;
                cur_re = new_re;
            }
        }
    }
}

/* ---- 256-pt spectrum (64 bins, 0-99 scaled) ---- */

void fft_spectrum(const float *i_buf, const float *q_buf, int n_samples,
                  int *bins_out)
{
    float re[FFT_SIZE], im[FFT_SIZE];

    memset(re, 0, sizeof(re));
    memset(im, 0, sizeof(im));

    int offset = (n_samples > FFT_SIZE) ? n_samples - FFT_SIZE : 0;
    int count  = (n_samples > FFT_SIZE) ? FFT_SIZE : n_samples;
    float inv = (count > 1) ? 1.0f / (count - 1) : 1.0f;

    for (int i = 0; i < count; i++) {
        float w = 0.54f - 0.46f * cosf(2.0f * (float)M_PI * i * inv);
        re[i] = i_buf[offset + i] * w;
        im[i] = q_buf[offset + i] * w;
    }

    fft_radix2(re, im, FFT_SIZE);

    int per_bin = FFT_SIZE / FFT_BINS;
    float min_db = -80.0f, max_db = 0.0f;
    float db[FFT_BINS];

    for (int b = 0; b < FFT_BINS; b++) {
        float sum = 0.0f;
        for (int j = 0; j < per_bin; j++) {
            int idx = ((b * per_bin + j) + FFT_SIZE / 2) % FFT_SIZE;
            sum += re[idx] * re[idx] + im[idx] * im[idx];
        }
        sum /= per_bin;
        db[b] = (sum > 1e-20f) ? 10.0f * log10f(sum) : min_db;
        if (db[b] < min_db) db[b] = min_db;
        if (db[b] > max_db) max_db = db[b];
    }

    float lo = min_db, hi = max_db;
    if (hi - lo < 10.0f) hi = lo + 10.0f;

    float inv_range = 99.0f / (hi - lo);
    for (int b = 0; b < FFT_BINS; b++) {
        int v = (int)((db[b] - lo) * inv_range + 0.5f);
        if (v < 0)  v = 0;
        if (v > 99) v = 99;
        bins_out[b] = v;
    }
}

/* ---- 2048-pt waterfall (512 bins, 0-255 scaled) ---- */

void fft_waterfall(const float *i_buf, const float *q_buf, int n_samples,
                   uint8_t *row_out)
{
    float re[WF_FFT_SIZE], im_arr[WF_FFT_SIZE];

    memset(re, 0, sizeof(re));
    memset(im_arr, 0, sizeof(im_arr));

    int count = (n_samples > WF_FFT_SIZE) ? WF_FFT_SIZE : n_samples;
    float inv = (count > 1) ? 1.0f / (count - 1) : 1.0f;

    /* Blackman-Harris window for better sidelobe suppression */
    for (int i = 0; i < count; i++) {
        float x = 2.0f * (float)M_PI * i * inv;
        float w = 0.35875f - 0.48829f * cosf(x)
                 + 0.14128f * cosf(2.0f * x)
                 - 0.01168f * cosf(3.0f * x);
        re[i]     = i_buf[i] * w;
        im_arr[i] = q_buf[i] * w;
    }

    fft_radix2(re, im_arr, WF_FFT_SIZE);

    /* Compute magnitude in dB, FFT-shifted (DC at center).
     * Map each of the 2048 FFT bins → 512 output bins (4:1 average). */
    float db[WF_FFT_BINS];
    float min_db = -90.0f, max_db = -200.0f;
    int per_bin = WF_FFT_SIZE / WF_FFT_BINS;   /* 4 */

    for (int b = 0; b < WF_FFT_BINS; b++) {
        float sum = 0.0f;
        for (int j = 0; j < per_bin; j++) {
            int idx = ((b * per_bin + j) + WF_FFT_SIZE / 2) % WF_FFT_SIZE;
            sum += re[idx] * re[idx] + im_arr[idx] * im_arr[idx];
        }
        sum /= per_bin;
        db[b] = (sum > 1e-20f) ? 10.0f * log10f(sum) : min_db;
        if (db[b] < min_db) db[b] = min_db;
        if (db[b] > max_db) max_db = db[b];
    }

    /* Dynamic range scaling: use a fixed reference floor for consistent color.
     * Typical RTL-SDR noise floor ~-60 dB, signals up to ~0 dB. */
    float lo = min_db;
    float hi = max_db;
    if (hi - lo < 20.0f) hi = lo + 20.0f;  /* minimum 20 dB dynamic range */

    float inv_range = 255.0f / (hi - lo);
    for (int b = 0; b < WF_FFT_BINS; b++) {
        int v = (int)((db[b] - lo) * inv_range + 0.5f);
        if (v < 0)   v = 0;
        if (v > 255) v = 255;
        row_out[b] = (uint8_t)v;
    }
}

/* ---- Wideband spectrum trace (512 bins, 0-99 scaled) ---- */

void fft_wideband_spectrum(const float *i_buf, const float *q_buf, int n_samples,
                           int *bins_out)
{
    float re[WF_FFT_SIZE], im_arr[WF_FFT_SIZE];

    memset(re, 0, sizeof(re));
    memset(im_arr, 0, sizeof(im_arr));

    int count = (n_samples > WF_FFT_SIZE) ? WF_FFT_SIZE : n_samples;
    float inv = (count > 1) ? 1.0f / (count - 1) : 1.0f;

    /* Blackman-Harris window */
    for (int i = 0; i < count; i++) {
        float x = 2.0f * (float)M_PI * i * inv;
        float w = 0.35875f - 0.48829f * cosf(x)
                 + 0.14128f * cosf(2.0f * x)
                 - 0.01168f * cosf(3.0f * x);
        re[i]     = i_buf[i] * w;
        im_arr[i] = q_buf[i] * w;
    }

    fft_radix2(re, im_arr, WF_FFT_SIZE);

    /* Magnitude in dB, FFT-shifted, 2:1 bin average */
    float db[WF_FFT_BINS];
    float min_db = -90.0f, max_db = -200.0f;
    int per_bin = WF_FFT_SIZE / WF_FFT_BINS;

    for (int b = 0; b < WF_FFT_BINS; b++) {
        float sum = 0.0f;
        for (int j = 0; j < per_bin; j++) {
            int idx = ((b * per_bin + j) + WF_FFT_SIZE / 2) % WF_FFT_SIZE;
            sum += re[idx] * re[idx] + im_arr[idx] * im_arr[idx];
        }
        sum /= per_bin;
        db[b] = (sum > 1e-20f) ? 10.0f * log10f(sum) : min_db;
        if (db[b] < min_db) db[b] = min_db;
        if (db[b] > max_db) max_db = db[b];
    }

    float lo = min_db;
    float hi = max_db;
    if (hi - lo < 20.0f) hi = lo + 20.0f;

    float inv_range = 99.0f / (hi - lo);
    for (int b = 0; b < WF_FFT_BINS; b++) {
        int v = (int)((db[b] - lo) * inv_range + 0.5f);
        if (v < 0)  v = 0;
        if (v > 99) v = 99;
        bins_out[b] = v;
    }
}
