/*
 * c4fm_demod.c - P25 Phase 1 C4FM demodulator implementation
 *
 * Demodulates 4-level FSK used by P25 Phase 1 control channels.
 * Pipeline: IQ → FM discriminator → LPF → symbol timing → 4-level slicer → dibit
 */

#include "c4fm_demod.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ---- FIR lowpass for C4FM baseband ---- */

static void c4fm_design_filter(c4fm_demod_t *d)
{
    /* Root-raised-cosine-like lowpass, cutoff ~2400 Hz (Nyquist of 4800 sym/s) */
    double cutoff = P25P1_SYMBOL_RATE * 0.55;  /* ~2640 Hz */
    int ntaps = C4FM_FIR_TAPS;
    int M = ntaps - 1;
    double fc = cutoff / d->sample_rate;
    double sum = 0.0;

    for (int n = 0; n < ntaps; n++) {
        double x = n - M / 2.0;
        double h;
        if (fabs(x) < 1e-10)
            h = 2.0 * fc;
        else
            h = sin(2.0 * M_PI * fc * x) / (M_PI * x);

        /* Blackman-Harris window */
        double w = 0.35875
                 - 0.48829 * cos(2.0 * M_PI * n / M)
                 + 0.14128 * cos(4.0 * M_PI * n / M)
                 - 0.01168 * cos(6.0 * M_PI * n / M);

        d->fir_taps[n] = (float)(h * w);
        sum += d->fir_taps[n];
    }

    /* Normalize */
    if (fabs(sum) > 1e-10) {
        for (int n = 0; n < ntaps; n++)
            d->fir_taps[n] /= (float)sum;
    }

    d->fir_ntaps = ntaps;
}

static float c4fm_fir_process(c4fm_demod_t *d, float sample)
{
    d->fir_hist[d->fir_head] = sample;
    float out = 0.0f;
    int idx = d->fir_head;

    for (int i = 0; i < d->fir_ntaps; i++) {
        out += d->fir_taps[i] * d->fir_hist[idx];
        idx--;
        if (idx < 0) idx = d->fir_ntaps - 1;
    }

    d->fir_head++;
    if (d->fir_head >= d->fir_ntaps) d->fir_head = 0;

    return out;
}

/* ---- FM discriminator (atan2-based) ---- */

static float fm_discriminate(c4fm_demod_t *d, float si, float sq)
{
    /* Complex conjugate multiply: (I + jQ) × conj(prev_I + j·prev_Q)
     * then take atan2 of result */
    float di = si * d->prev_i + sq * d->prev_q;
    float dq = sq * d->prev_i - si * d->prev_q;

    d->prev_i = si;
    d->prev_q = sq;

    return atan2f(dq, di);
}

/* ---- 4-level slicer ---- */

static dibit_t c4fm_slice(float sample)
{
    /* C4FM levels: +3, +1, -1, -3 (normalized)
     * Decision boundaries at +2, 0, -2 */
    if (sample > 2.0f)       return DIBIT_01;   /* +3 → 01 */
    else if (sample > 0.0f)  return DIBIT_00;   /* +1 → 00 */
    else if (sample > -2.0f) return DIBIT_10;   /* -1 → 10 */
    else                     return DIBIT_11;   /* -3 → 11 */
}

/* ---- Public API ---- */

void c4fm_init(c4fm_demod_t *d, double sample_rate)
{
    memset(d, 0, sizeof(c4fm_demod_t));
    d->sample_rate = sample_rate;
    d->samples_per_symbol = (float)(sample_rate / P25P1_SYMBOL_RATE);
    d->counter = d->samples_per_symbol;
    d->mu = 0.0f;
    d->timing_gain = 0.1f;
    d->gain = 1.0f;
    d->agc_target = 3.0f;  /* Target peak level for 4-level signal */
    d->running = false;

    c4fm_design_filter(d);
}

void c4fm_set_callback(c4fm_demod_t *d, dibit_callback_t cb, void *user_data)
{
    d->callback = cb;
    d->callback_data = user_data;
}

void c4fm_start(c4fm_demod_t *d)
{
    d->running = true;
}

void c4fm_stop(c4fm_demod_t *d)
{
    d->running = false;
}

void c4fm_process(c4fm_demod_t *d, const float *i_samples, const float *q_samples, int count)
{
    if (!d->running) return;

    for (int n = 0; n < count; n++) {
        /* FM discriminator */
        float fm_out = fm_discriminate(d, i_samples[n], q_samples[n]);

        /* Scale FM output to approximate symbol levels
         * P25 C4FM deviation = ±1800 Hz, symbol rate = 4800
         * Max phase change per sample = 2π × 1800 / sample_rate */
        float scale = (float)(d->sample_rate / (2.0 * M_PI * 600.0));
        fm_out *= scale;

        /* Lowpass filter */
        float filtered = c4fm_fir_process(d, fm_out);

        /* AGC */
        float mag = fabsf(filtered);
        if (mag > 0.1f) {
            float err = d->agc_target - mag;
            d->gain += err * 0.001f;
            if (d->gain > 50.0f) d->gain = 50.0f;
            if (d->gain < 0.01f) d->gain = 0.01f;
        }
        filtered *= d->gain;

        /* Symbol timing recovery */
        d->counter -= 1.0f;

        /* Store sample in ring buffer for timing */
        d->sym_head = (d->sym_head + 1) & 15;
        d->sym_buf[d->sym_head] = filtered;

        if (d->counter <= 0.0f) {
            /* Symbol strobe point */
            float current = filtered;

            /* Mid-point sample (half a symbol period back) */
            int half_sps = (int)(d->samples_per_symbol / 2.0f);
            int mid_idx = (d->sym_head - half_sps + 16) & 15;
            float mid = d->sym_buf[mid_idx];

            /* Gardner TED */
            float ted_err = mid * (current - d->prev_sample);
            d->counter = d->samples_per_symbol + ted_err * d->timing_gain;
            if (d->counter < 1.0f) d->counter = 1.0f;

            d->prev_mid = mid;
            d->prev_sample = current;

            /* 4-level slice to dibit */
            dibit_t sym = c4fm_slice(current);

            if (d->callback)
                d->callback(sym, d->callback_data);
        }
    }
}

void c4fm_reset(c4fm_demod_t *d)
{
    d->prev_i = d->prev_q = 0.0f;
    d->prev_sample = d->prev_mid = 0.0f;
    d->counter = d->samples_per_symbol;
    d->gain = 1.0f;
    memset(d->fir_hist, 0, sizeof(d->fir_hist));
    d->fir_head = 0;
}
