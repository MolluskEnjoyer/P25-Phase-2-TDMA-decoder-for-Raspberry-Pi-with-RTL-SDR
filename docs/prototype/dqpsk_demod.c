/**
 * P25 Phase 2 DQPSK Demodulator — Implementation
 *
 * DQPSK demodulation pipeline:
 *
 *   IQ sample → PLL correction → interpolating buffer → Gardner TED
 *   → symbol decision → differential decode → dibit output
 *
 * The Gardner timing error detector (TED) uses the mid-point / strobe-point
 * method:
 *   e(n) = Re{(x[n] − x[n−2]) · conj(x[n−1])}
 * Where x[n] = current symbol, x[n-2] = previous symbol, x[n-1] = midpoint.
 *
 * Differential QPSK decoding:
 *   Multiply current symbol by conjugate of previous to get differential
 *   phase, then map the quadrant to a dibit.
 *
 * Ported from DSheirer/sdrtrunk DQPSKGardnerDemodulator.java.
 */
#include "dqpsk_demod.h"
#include <math.h>
#include <string.h>

/* ------------------------------------------------------------------ */
/*  Interpolating buffer                                                */
/* ------------------------------------------------------------------ */
static void isb_init(interpolating_buffer_t *isb, double sps)
{
    memset(isb->buffer, 0, sizeof(isb->buffer));
    isb->head = 0;
    isb->size = 0;
    isb->samples_per_symbol = sps;
    isb->counter = sps;     /* count down from SPS */
    isb->gain    = 2.0 * M_PI / sps;
    isb->mu      = 0.5;
}

/**
 * Get the sample at offset from head (0 = most recent).
 */
static complex_f isb_get(const interpolating_buffer_t *isb, int offset)
{
    int idx = (isb->head - offset + ISB_MAX_SAMPLES) % ISB_MAX_SAMPLES;
    return isb->buffer[idx];
}

/**
 * Push a sample into the ring buffer.
 */
static void isb_push(interpolating_buffer_t *isb, complex_f sample)
{
    isb->head = (isb->head + 1) % ISB_MAX_SAMPLES;
    isb->buffer[isb->head] = sample;
    if (isb->size < ISB_MAX_SAMPLES)
        isb->size++;
}

/**
 * Linear interpolation between two samples.
 */
static complex_f interpolate(complex_f a, complex_f b, double mu)
{
    complex_f result;
    result.re = a.re + mu * (b.re - a.re);
    result.im = a.im + mu * (b.im - a.im);
    return result;
}

/**
 * Get interpolated sample at fractional position mu between
 * the sample at offset+1 and sample at offset.
 */
static complex_f isb_interpolate(const interpolating_buffer_t *isb,
                                  int offset, double mu)
{
    complex_f s0 = isb_get(isb, offset + 1);  /* older */
    complex_f s1 = isb_get(isb, offset);       /* newer */
    return interpolate(s0, s1, mu);
}

/* ------------------------------------------------------------------ */
/*  Symbol decision                                                     */
/* ------------------------------------------------------------------ */

/**
 * Map a differential DQPSK phase to a dibit.
 *
 * DQPSK constellation mapping (Gray-coded):
 *   Quadrant I   (+I, +Q) → DIBIT_01 (1)
 *   Quadrant II  (−I, +Q) → DIBIT_00 (0)
 *   Quadrant III (−I, −Q) → DIBIT_10 (2)
 *   Quadrant IV  (+I, −Q) → DIBIT_11 (3)
 */
static dibit_t decide_dibit(complex_f diff)
{
    if (diff.re >= 0.0f) {
        return (diff.im >= 0.0f) ? DIBIT_01 : DIBIT_11;
    } else {
        return (diff.im >= 0.0f) ? DIBIT_00 : DIBIT_10;
    }
}

/* ------------------------------------------------------------------ */
/*  Gardner timing error detector                                       */
/* ------------------------------------------------------------------ */

/**
 * Compute Gardner TED error.
 * Uses three interpolated points: current strobe, midpoint, previous strobe.
 *
 * e = Re{(strobe − prev_strobe) · conj(midpoint)}
 * for both I and Q, then sum.
 */
static double gardner_error(complex_f current, complex_f midpoint,
                             complex_f previous)
{
    double err_i = (current.re - previous.re) * midpoint.re;
    double err_q = (current.im - previous.im) * midpoint.im;
    return err_i + err_q;
}

/* ------------------------------------------------------------------ */
/*  Public API                                                          */
/* ------------------------------------------------------------------ */

void dqpsk_init(dqpsk_demod_t *demod, double sample_rate, double symbol_rate)
{
    memset(demod, 0, sizeof(*demod));
    demod->sample_rate  = sample_rate;
    demod->symbol_rate  = symbol_rate;
    demod->samples_per_symbol_int = (int)(sample_rate / symbol_rate + 0.5);

    costas_init(&demod->pll, sample_rate, symbol_rate);

    double sps = sample_rate / symbol_rate;
    isb_init(&demod->isb, sps);

    demod->prev_symbol.re = 1.0f;
    demod->prev_symbol.im = 0.0f;
}

void dqpsk_set_callback(dqpsk_demod_t *demod,
                         void (*cb)(dibit_t, void *), void *user_data)
{
    demod->dibit_callback = cb;
    demod->user_data      = user_data;
}

void dqpsk_process_sample(dqpsk_demod_t *demod, complex_f sample)
{
    /* Apply PLL correction */
    complex_f pll_vec = costas_increment_and_get(&demod->pll);
    complex_f corrected = complex_multiply(sample, pll_vec);

    /* Push into interpolating buffer */
    isb_push(&demod->isb, corrected);

    /* Decrement sample counter */
    demod->isb.counter -= 1.0;

    if (demod->isb.counter <= 0.0 && demod->isb.size >= 4) {
        /* We hit a symbol strobe point */
        double mu = demod->isb.mu;

        /* Get current symbol (interpolated at mu) */
        complex_f current_sym = isb_interpolate(&demod->isb, 0, mu);

        /* Get midpoint (half a symbol period back) */
        int half_sps = demod->samples_per_symbol_int / 2;
        complex_f mid_sym = isb_interpolate(&demod->isb, half_sps, mu);

        /* Get previous symbol (one full symbol period back) */
        complex_f prev_sym = isb_interpolate(&demod->isb,
                                              demod->samples_per_symbol_int, mu);

        /* Gardner timing error */
        double ted_error = gardner_error(current_sym, mid_sym, prev_sym);

        /* Update fractional timing */
        demod->isb.mu += demod->isb.gain * ted_error;
        if (demod->isb.mu > 1.0) demod->isb.mu = 1.0;
        if (demod->isb.mu < 0.0) demod->isb.mu = 0.0;

        /* Normalize the current symbol for PLL phase error */
        complex_f norm_sym = complex_normalize(current_sym);

        /* Phase error for QPSK Costas loop:
         * For QPSK, the phase error is:
         *   e = sgn(Re) · Im − sgn(Im) · Re
         */
        double sgn_re = (norm_sym.re >= 0.0) ? 1.0 : -1.0;
        double sgn_im = (norm_sym.im >= 0.0) ? 1.0 : -1.0;
        double phase_error = sgn_re * norm_sym.im - sgn_im * norm_sym.re;
        costas_adjust(&demod->pll, phase_error);

        /* Differential decode: multiply current by conj(previous) */
        complex_f conj_prev;
        conj_prev.re =  demod->prev_symbol.re;
        conj_prev.im = -demod->prev_symbol.im;
        complex_f diff = complex_multiply(norm_sym, conj_prev);

        /* Map to dibit */
        dibit_t dibit = decide_dibit(diff);

        /* Save current for next differential decode */
        demod->prev_symbol = norm_sym;

        /* Output */
        if (demod->dibit_callback) {
            demod->dibit_callback(dibit, demod->user_data);
        }

        /* Reset counter for next symbol */
        demod->isb.counter += demod->isb.samples_per_symbol;
    }
}

void dqpsk_process_samples(dqpsk_demod_t *demod,
                            const complex_f *samples, int count)
{
    for (int i = 0; i < count; i++) {
        dqpsk_process_sample(demod, samples[i]);
    }
}

void dqpsk_reset(dqpsk_demod_t *demod)
{
    double sr = demod->sample_rate;
    double sym = demod->symbol_rate;
    void (*cb)(dibit_t, void *) = demod->dibit_callback;
    void *ud = demod->user_data;

    dqpsk_init(demod, sr, sym);
    demod->dibit_callback = cb;
    demod->user_data      = ud;
}

costas_loop_t *dqpsk_get_pll(dqpsk_demod_t *demod)
{
    return &demod->pll;
}
