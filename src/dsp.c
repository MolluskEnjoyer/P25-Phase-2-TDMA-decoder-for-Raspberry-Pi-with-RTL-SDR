/*
 * dsp.c - DSP implementation for P25 Phase 2 HDQPSK demodulation
 *
 * Implements Costas Loop PLL, Gardner symbol timing, interpolating sample
 * buffer, FIR filtering, and AGC - the complete chain from IQ samples to dibits.
 */

#include "dsp.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define TWO_PI (2.0 * M_PI)

/* ===== FIR Filter ===== */

void fir_init(fir_filter_t *f, const float *taps, int num_taps)
{
    if (num_taps > FIR_MAX_TAPS) num_taps = FIR_MAX_TAPS;
    f->num_taps = num_taps;
    f->head = 0;
    memcpy(f->taps, taps, num_taps * sizeof(float));
    memset(f->history, 0, sizeof(f->history));
}

void fir_design_lowpass(fir_filter_t *f, double sample_rate, double cutoff_hz, int num_taps)
{
    if (num_taps > FIR_MAX_TAPS) num_taps = FIR_MAX_TAPS;
    if (num_taps < 3) num_taps = 3;
    if (num_taps % 2 == 0) num_taps++;  /* Ensure odd for symmetry */

    f->num_taps = num_taps;
    f->head = 0;
    memset(f->history, 0, sizeof(f->history));

    double fc = cutoff_hz / sample_rate;  /* Normalized cutoff */
    int M = num_taps - 1;
    double sum = 0.0;

    for (int n = 0; n < num_taps; n++) {
        double x = n - M / 2.0;

        /* Sinc function */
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

        f->taps[n] = (float)(h * w);
        sum += f->taps[n];
    }

    /* Normalize for unity DC gain */
    if (fabs(sum) > 1e-10) {
        for (int n = 0; n < num_taps; n++)
            f->taps[n] /= (float)sum;
    }
}

float fir_process(fir_filter_t *f, float sample)
{
    f->history[f->head] = sample;
    float out = 0.0f;
    int idx = f->head;

    for (int i = 0; i < f->num_taps; i++) {
        out += f->taps[i] * f->history[idx];
        idx--;
        if (idx < 0) idx = f->num_taps - 1;
    }

    f->head++;
    if (f->head >= f->num_taps) f->head = 0;

    return out;
}

void fir_process_block(fir_filter_t *f, float *samples, int count)
{
    for (int i = 0; i < count; i++)
        samples[i] = fir_process(f, samples[i]);
}

void fir_reset(fir_filter_t *f)
{
    f->head = 0;
    memset(f->history, 0, sizeof(f->history));
}

/* ===== AGC ===== */

void agc_init(agc_t *a, float target)
{
    a->gain = 1.0f;
    a->target = target;
    a->max_gain = 100.0f;
    a->attack = 0.9f;
    a->decay = 0.999f;
}

void agc_process_sample(agc_t *a, float *i, float *q)
{
    *i *= a->gain;
    *q *= a->gain;

    float mag = sqrtf((*i) * (*i) + (*q) * (*q));

    if (mag > 0.0f) {
        float err = a->target - mag;
        if (err > 0)
            a->gain += err * (1.0f - a->decay);
        else
            a->gain += err * (1.0f - a->attack);

        if (a->gain > a->max_gain) a->gain = a->max_gain;
        if (a->gain < 0.001f) a->gain = 0.001f;
    }
}

void agc_process(agc_t *a, float *i_buf, float *q_buf, int count)
{
    for (int n = 0; n < count; n++)
        agc_process_sample(a, &i_buf[n], &q_buf[n]);
}

/* ===== Costas Loop PLL ===== */

/* PLL bandwidth settings (loop bandwidth as fraction of symbol rate) */
static const double PLL_BW_TABLE[] = {
    0.0,    /* unused index 0 */
    200.0,  /* 1: narrow */
    300.0,  /* 2: medium-narrow */
    400.0,  /* 3: medium (default) */
    600.0,  /* 4: medium-wide */
    800.0   /* 5: wide */
};

void costas_init(costas_loop_t *pll, double sample_rate, double symbol_rate)
{
    memset(pll, 0, sizeof(costas_loop_t));
    pll->symbol_rate = symbol_rate;
    pll->sample_rate = sample_rate;
    pll->damping = sqrt(2.0) / 2.0;
    pll->max_freq = TWO_PI * (symbol_rate / 2.0) / sample_rate;
    costas_set_bandwidth(pll, 3);
}

void costas_set_bandwidth(costas_loop_t *pll, int bw_setting)
{
    if (bw_setting < 1) bw_setting = 1;
    if (bw_setting > 5) bw_setting = 5;

    double bw = TWO_PI / PLL_BW_TABLE[bw_setting];
    double d = pll->damping;

    pll->alpha = (4.0 * d * bw) / (1.0 + 2.0 * d * bw + bw * bw);
    pll->beta  = (4.0 * bw * bw) / (1.0 + 2.0 * d * bw + bw * bw);
}

void costas_increment(costas_loop_t *pll)
{
    pll->loop_phase += pll->loop_freq;

    if (pll->loop_phase > TWO_PI)
        pll->loop_phase -= TWO_PI;
    if (pll->loop_phase < -TWO_PI)
        pll->loop_phase += TWO_PI;
}

void costas_get_vector(costas_loop_t *pll, float *vi, float *vq)
{
    *vi = (float)cos(pll->loop_phase);
    *vq = (float)sin(pll->loop_phase);
}

void costas_adjust(costas_loop_t *pll, double phase_error)
{
    pll->loop_freq += pll->beta * phase_error;
    pll->loop_phase += pll->loop_freq + pll->alpha * phase_error;

    if (pll->loop_phase > TWO_PI)   pll->loop_phase -= TWO_PI;
    if (pll->loop_phase < -TWO_PI)  pll->loop_phase += TWO_PI;
    if (pll->loop_freq > pll->max_freq)   pll->loop_freq = pll->max_freq;
    if (pll->loop_freq < -pll->max_freq)  pll->loop_freq = -pll->max_freq;

    /* Track frequency error (report once per second) */
    pll->baud_counter++;
    if (pll->baud_counter > (int)pll->symbol_rate) {
        pll->baud_counter = 0;
        pll->freq_error_hz = (int64_t)(pll->sample_rate / TWO_PI * pll->loop_freq);
    }
}

void costas_correct_inversion(costas_loop_t *pll, double correction)
{
    pll->loop_freq += correction;
    while (pll->loop_freq > pll->max_freq)
        pll->loop_freq -= 2.0 * pll->max_freq;
    while (pll->loop_freq < -pll->max_freq)
        pll->loop_freq += 2.0 * pll->max_freq;
}

void costas_reset(costas_loop_t *pll)
{
    pll->loop_phase = 0.0;
    pll->loop_freq = 0.0;
}

/* ===== Interpolating Sample Buffer ===== */

void interp_init(interp_buffer_t *ib, float samples_per_symbol, float timing_gain)
{
    memset(ib, 0, sizeof(interp_buffer_t));
    ib->samples_per_symbol = samples_per_symbol;
    ib->timing_gain = timing_gain;
    ib->buf_len = INTERP_TAPS * 2;
    ib->counter = samples_per_symbol;
    ib->mu = 0.0f;
}

/* 8-tap cubic interpolation */
static float interpolate(const float *buf, int len, int base, float mu)
{
    /* Simple 4-point cubic (Catmull-Rom style) interpolation */
    int i0 = (base - 1 + len) % len;
    int i1 = base % len;
    int i2 = (base + 1) % len;
    int i3 = (base + 2) % len;

    float y0 = buf[i0], y1 = buf[i1], y2 = buf[i2], y3 = buf[i3];

    float a = -0.5f * y0 + 1.5f * y1 - 1.5f * y2 + 0.5f * y3;
    float b = y0 - 2.5f * y1 + 2.0f * y2 - 0.5f * y3;
    float c = -0.5f * y0 + 0.5f * y2;
    float d = y1;

    return ((a * mu + b) * mu + c) * mu + d;
}

void interp_reset_adjust(interp_buffer_t *ib, float timing_error)
{
    float adjust = timing_error * ib->timing_gain;
    ib->counter = ib->samples_per_symbol + adjust;
    if (ib->counter < 1.0f) ib->counter = 1.0f;
}

bool interp_put_sample(interp_buffer_t *ib, float si, float sq)
{
    /* Shift buffer and add new sample */
    int len = ib->buf_len;
    for (int i = len - 1; i > 0; i--) {
        ib->i_buf[i] = ib->i_buf[i - 1];
        ib->q_buf[i] = ib->q_buf[i - 1];
    }
    ib->i_buf[0] = si;
    ib->q_buf[0] = sq;

    ib->counter -= 1.0f;

    if (ib->counter <= 0.0f) {
        ib->mu = ib->counter + 1.0f;
        ib->symbol_ready = true;
        ib->counter += ib->samples_per_symbol;
        return true;
    }

    return false;
}

void interp_get_current(interp_buffer_t *ib, float *oi, float *oq)
{
    int half = ib->buf_len / 2;
    *oi = interpolate(ib->i_buf, ib->buf_len, half, ib->mu);
    *oq = interpolate(ib->q_buf, ib->buf_len, half, ib->mu);
}

void interp_get_middle(interp_buffer_t *ib, float *oi, float *oq)
{
    int quarter = ib->buf_len / 4;
    *oi = interpolate(ib->i_buf, ib->buf_len, quarter, ib->mu);
    *oq = interpolate(ib->q_buf, ib->buf_len, quarter, ib->mu);
}

/* ===== DQPSK Gardner Demodulator ===== */

/* Complex multiply: (a+jb)(c+jd) = (ac-bd) + j(ad+bc) */
static inline float cmul_i(float ai, float aq, float bi, float bq) {
    return ai * bi - aq * bq;
}
static inline float cmul_q(float ai, float aq, float bi, float bq) {
    return ai * bq + aq * bi;
}

/* Normalize complex to unit magnitude */
static inline void normalize(float *i, float *q) {
    float mag = sqrtf((*i) * (*i) + (*q) * (*q));
    if (mag > 0.0001f) {
        *i /= mag;
        *q /= mag;
    }
}

/* DQPSK symbol decision: map differentially-decoded complex point to dibit */
static dibit_t dqpsk_decide(float si, float sq)
{
    if (si >= 0.0f) {
        return (sq >= 0.0f) ? DIBIT_01 : DIBIT_10;   /* Q1: +3, Q4: -1 */
    } else {
        return (sq >= 0.0f) ? DIBIT_00 : DIBIT_11;   /* Q2: +1, Q3: -3 */
    }
}

/* Compute DQPSK phase error for Costas loop */
static double dqpsk_phase_error(float si, float sq)
{
    /* Decision-directed phase error using constellation */
    if (si >= 0.0f && sq >= 0.0f)       return (double)( si * sq);  /* Q1 */
    else if (si < 0.0f && sq >= 0.0f)   return (double)(-si * sq);  /* Q2 */
    else if (si < 0.0f && sq < 0.0f)    return (double)( si * sq);  /* Q3 */
    else                                 return (double)(-si * sq);  /* Q4 */
}

/* Gardner timing error detector */
static float gardner_ted(float mid_i, float mid_q,
                         float curr_i, float curr_q,
                         float prev_i, float prev_q)
{
    float err_i = mid_i * (curr_i - prev_i);
    float err_q = mid_q * (curr_q - prev_q);
    return err_i + err_q;
}

void demod_init(dqpsk_demod_t *d, double sample_rate, double symbol_rate,
                float timing_gain, int pll_bw)
{
    memset(d, 0, sizeof(dqpsk_demod_t));
    d->sample_rate = sample_rate;
    d->symbol_rate = symbol_rate;

    float sps = (float)(sample_rate / symbol_rate);

    /* Design baseband lowpass filter */
    double cutoff = symbol_rate * 1.083;  /* ~6500 Hz for 6000 sym/s */
    int ntaps = (int)(sample_rate / (symbol_rate * 0.5));
    if (ntaps < 15) ntaps = 15;
    if (ntaps > 63) ntaps = 63;
    if (ntaps % 2 == 0) ntaps++;

    fir_design_lowpass(&d->fir_i, sample_rate, cutoff, ntaps);
    fir_design_lowpass(&d->fir_q, sample_rate, cutoff, ntaps);

    /* AGC */
    agc_init(&d->agc, 1.0f);

    /* PLL */
    costas_init(&d->pll, sample_rate, symbol_rate);
    costas_set_bandwidth(&d->pll, pll_bw);

    /* Interpolating sample buffer */
    interp_init(&d->interp, sps, timing_gain);

    d->running = false;
}

void demod_set_callback(dqpsk_demod_t *d, dibit_callback_t cb, void *user_data)
{
    d->callback = cb;
    d->callback_data = user_data;
}

void demod_start(dqpsk_demod_t *d)
{
    d->running = true;
}

void demod_stop(dqpsk_demod_t *d)
{
    d->running = false;
}

void demod_process(dqpsk_demod_t *d, const float *i_samples, const float *q_samples, int count)
{
    if (!d->running) return;

    for (int n = 0; n < count; n++) {
        /* Apply baseband filter */
        float si = fir_process(&d->fir_i, i_samples[n]);
        float sq = fir_process(&d->fir_q, q_samples[n]);

        /* AGC */
        agc_process_sample(&d->agc, &si, &sq);

        /* Carrier recovery: mix with PLL */
        costas_increment(&d->pll);
        float pll_i, pll_q;
        costas_get_vector(&d->pll, &pll_i, &pll_q);

        /* Mix (complex multiply with conjugate of PLL vector) */
        float mixed_i = cmul_i(si, sq, pll_i, -pll_q);
        float mixed_q = cmul_q(si, sq, pll_i, -pll_q);

        /* Feed to interpolating buffer; check if symbol is ready */
        if (interp_put_sample(&d->interp, mixed_i, mixed_q)) {
            /* Get interpolated current-symbol and mid-symbol samples */
            float cur_i, cur_q, mid_i, mid_q;
            interp_get_current(&d->interp, &cur_i, &cur_q);
            interp_get_middle(&d->interp, &mid_i, &mid_q);

            /* Gardner timing error (on raw interpolated samples) */
            float timing_err = gardner_ted(mid_i, mid_q,
                                           cur_i, cur_q,
                                           d->prev_current_i, d->prev_current_q);
            interp_reset_adjust(&d->interp, timing_err);

            /* Differential decode: current × conj(previous) */
            float diff_cur_i = cmul_i(cur_i, cur_q, d->prev_current_i, -d->prev_current_q);
            float diff_cur_q = cmul_q(cur_i, cur_q, d->prev_current_i, -d->prev_current_q);
            normalize(&diff_cur_i, &diff_cur_q);

            /* Phase error for PLL */
            double phase_err = dqpsk_phase_error(diff_cur_i, diff_cur_q);
            costas_adjust(&d->pll, phase_err);

            /* Symbol decision */
            dibit_t sym = dqpsk_decide(diff_cur_i, diff_cur_q);

            /* Store for next iteration */
            d->prev_middle_i = mid_i;
            d->prev_middle_q = mid_q;
            d->prev_current_i = cur_i;
            d->prev_current_q = cur_q;

            /* Output dibit */
            if (d->callback)
                d->callback(sym, d->callback_data);
        }
    }
}

void demod_reset(dqpsk_demod_t *d)
{
    costas_reset(&d->pll);
    fir_reset(&d->fir_i);
    fir_reset(&d->fir_q);
    d->prev_current_i = d->prev_current_q = 0.0f;
    d->prev_middle_i = d->prev_middle_q = 0.0f;
}
