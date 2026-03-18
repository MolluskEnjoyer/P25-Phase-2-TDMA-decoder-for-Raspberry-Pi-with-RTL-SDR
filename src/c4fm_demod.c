/*
 * c4fm_demod.c - P25 Phase 1 C4FM demodulator implementation
 *
 * Demodulates 4-level FSK used by P25 Phase 1 control channels.
 * Pipeline: IQ → channel filter (7kHz) → FM discriminator → scale → coarse clip (±16) → RRC matched filter (α=0.2) → DC removal → Gardner TED → adaptive slicer → dibit
 *
 * Key design notes (learned from op25 reference):
 *  - FM discriminator (atan2) output is already amplitude-independent,
 *    so no AGC is needed — scaling by sample_rate/(2π×600) gives ±3,±1.
 *  - DC removal must be VERY slow (cutoff ~5 Hz) to track RTL-SDR crystal
 *    offset without distorting the 4800-baud symbol content.
 *  - LPF cutoff at symbol_rate (4800 Hz) removes out-of-band noise.
 */

#include "c4fm_demod.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ---- FIR filters for C4FM baseband ---- */

/* Design a lowpass FIR with Blackman-Harris window (used for IQ channel filter) */
static void design_lowpass(float *taps, int ntaps, double cutoff, double sample_rate)
{
    int M = ntaps - 1;
    double fc = cutoff / sample_rate;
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

        taps[n] = (float)(h * w);
        sum += taps[n];
    }

    /* Normalize */
    if (fabs(sum) > 1e-10) {
        for (int n = 0; n < ntaps; n++)
            taps[n] /= (float)sum;
    }
}

/* Design a Root Raised Cosine (RRC) matched filter.
 * P25 C4FM transmitters use raised-cosine pulse shaping with α=0.2.
 * The optimal receiver uses an RRC filter — the cascade of
 * transmit RRC × receive RRC = raised cosine = zero ISI at
 * the symbol sampling points.
 *
 * SDRTrunk uses this exact approach: RRC α=0.2, 16-symbol span.
 * We were previously using a Blackman-Harris lowpass which does NOT
 * provide matched filtering, leaving significant ISI that caused
 * ~33% inner dibit rate instead of the expected 50%. */
static void design_rrc(float *taps, int ntaps, double alpha, double sps)
{
    int M = ntaps - 1;
    double sum = 0.0;

    for (int n = 0; n < ntaps; n++) {
        double t = (n - M / 2.0) / sps;  /* time in symbol periods */
        double h;

        if (fabs(t) < 1e-10) {
            /* t = 0: h(0) = (1 - alpha + 4*alpha/pi) */
            h = (1.0 - alpha + 4.0 * alpha / M_PI);
        } else if (fabs(fabs(t) - 1.0 / (4.0 * alpha)) < 1e-10) {
            /* t = ±1/(4α): special case to avoid division by zero */
            h = (alpha / sqrt(2.0)) * (
                (1.0 + 2.0 / M_PI) * sin(M_PI / (4.0 * alpha)) +
                (1.0 - 2.0 / M_PI) * cos(M_PI / (4.0 * alpha))
            );
        } else {
            /* General case */
            double pit = M_PI * t;
            double num = sin(pit * (1.0 - alpha)) +
                         4.0 * alpha * t * cos(pit * (1.0 + alpha));
            double den = pit * (1.0 - (4.0 * alpha * t) * (4.0 * alpha * t));
            h = num / den;
        }

        taps[n] = (float)h;
        sum += h;
    }

    /* Normalize to unit DC gain (sum of taps = 1).
     * This preserves the signal amplitude the downstream pipeline expects
     * (±1/±3 after FM demod scaling) and keeps the DC removal filter
     * working at normal levels.  Unit-energy normalization would give
     * DC gain = 3.17×, amplifying a ~1.5 frequency offset to ~5.0
     * and overwhelming the slow DC removal (α=0.001).
     * The matched-filter shape (zero ISI) is preserved regardless
     * of the normalization constant. */
    if (fabs(sum) > 1e-10) {
        for (int n = 0; n < ntaps; n++)
            taps[n] /= (float)sum;
    }
}

static void c4fm_design_filter(c4fm_demod_t *d)
{
    /* Post-FM-demod Root Raised Cosine matched filter.
     * P25 C4FM uses raised-cosine pulse shaping with α=0.2.
     * The RRC matched filter maximizes SNR at the symbol decision
     * point and provides zero ISI (when cascaded with the transmit
     * RRC).  This replaces the previous Blackman-Harris lowpass
     * which caused ~33% inner dibit rate due to ISI. */
    double sps = d->sample_rate / P25P1_SYMBOL_RATE;  /* 10.0 at 48 kHz */
    design_rrc(d->fir_taps, C4FM_FIR_TAPS, 0.2, sps);
    d->fir_ntaps = C4FM_FIR_TAPS;

    /* Pre-FM-demod IQ channel filter: cutoff at 7000 Hz.
     * P25 C4FM occupies ~5760 Hz (4800 × 1.2 with pulse shaping).
     * This narrows the noise bandwidth from 48 kHz → 7 kHz before
     * the nonlinear FM discriminator. Without this, the FM demod
     * is overwhelmed by wideband noise and falls below FM threshold.
     * op25 uses a polyphase FIR at 7 kHz cutoff for the same purpose. */
    design_lowpass(d->chan_taps, C4FM_CHAN_FIR_TAPS,
                   7000.0, d->sample_rate);
    d->chan_ntaps = C4FM_CHAN_FIR_TAPS;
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

/* Apply the IQ channel filter to one sample pair.
 * Same real-coefficient FIR applied independently to I and Q.
 * This narrows the noise bandwidth before the nonlinear FM discriminator,
 * preventing noise capture and lowering the FM threshold. */
static void c4fm_chan_filter(c4fm_demod_t *d, float si, float sq,
                            float *fi, float *fq)
{
    /* Insert sample into circular buffer */
    d->chan_hist_i[d->chan_head] = si;
    d->chan_hist_q[d->chan_head] = sq;

    float sum_i = 0.0f, sum_q = 0.0f;
    int idx = d->chan_head;
    for (int k = 0; k < d->chan_ntaps; k++) {
        sum_i += d->chan_taps[k] * d->chan_hist_i[idx];
        sum_q += d->chan_taps[k] * d->chan_hist_q[idx];
        if (--idx < 0) idx = d->chan_ntaps - 1;
    }

    d->chan_head = (d->chan_head + 1) % d->chan_ntaps;
    *fi = sum_i;
    *fq = sum_q;
}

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

/* (Fixed c4fm_slice removed — replaced by adaptive slicer in c4fm_process) */

/* ---- Public API ---- */

void c4fm_init(c4fm_demod_t *d, double sample_rate)
{
    memset(d, 0, sizeof(c4fm_demod_t));
    d->sample_rate = sample_rate;
    d->samples_per_symbol = (float)(sample_rate / P25P1_SYMBOL_RATE);
    d->counter = d->samples_per_symbol;
    d->mu = 0.0f;
    d->timing_gain = 0.025f;
    d->running = false;

    /* DC removal filter: single-pole IIR high-pass.
     * CRITICAL: alpha must be very small so it tracks only the slow
     * RTL-SDR crystal frequency offset (~Hz/s drift), NOT the C4FM
     * modulation at 4800 baud.
     *
     * -3dB cutoff = alpha × fs / (2π) ≈ 0.001 × 48000 / 6.28 ≈ 7.6 Hz.
     * This converges in ~50 ms for a 5 kHz offset — fast enough for
     * startup, but slow enough to never distort symbol levels.
     *
     * Previous value (0.025 → 190 Hz cutoff) tracked the modulation,
     * shifting +3 symbols down to ~0.8 after 5 consecutive symbols,
     * completely breaking the 4-level slicer. */
    d->dc_alpha = 0.001f;
    d->dc_est = 0.0f;

    /* Diagnostic output every ~5 seconds */
    d->diag_interval = (int)(5.0 * P25P1_SYMBOL_RATE);
    d->diag_counter = 0;

    /* Adaptive slicer: track E[x|x>0] and E[x|x<0] separately.
     * For C4FM ±1,±3 at nominal amplitude (A=1):
     *   E[x|x>0] = (3+1)/2 = 2.0,  E[x|x<0] = (-3-1)/2 = -2.0
     * These serve as the decision boundaries between inner/outer
     * symbols and also provide a robust amplitude estimate for
     * normalization: amplitude A = (upper - lower) / 4.
     * Unlike the previous E[|x|] tracker, this has NO positive
     * feedback loop — the criteria (x>0 / x<0) are fixed, not
     * dependent on the tracked values. */
    d->upper_level = 2.0f;
    d->lower_level = -2.0f;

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

    float scale = (float)(d->sample_rate / (2.0 * M_PI * 600.0));

    for (int n = 0; n < count; n++) {
        /* IQ channel filter: narrow 48 kHz bandwidth → 7 kHz before
         * the nonlinear FM discriminator.  Without this, wideband noise
         * overwhelms the P25 signal and FM demod outputs near-zero. */
        float fi, fq;
        c4fm_chan_filter(d, i_samples[n], q_samples[n], &fi, &fq);

        /* FM discriminator: output is instantaneous phase change per sample.
         * For +1800 Hz at 48 kHz: atan2 = 2π×1800/48000 = 0.236 rad.
         * After scaling by 48000/(2π×600) = 12.73: output = +3.0.
         * Similarly -1800→-3, +600→+1, -600→-1. */
        float fm_out = fm_discriminate(d, fi, fq);
        fm_out *= scale;

        /* Coarse limiter: cap extreme phase-wrap clicks (±π → ±40 after
         * scale) to prevent the RRC filter from ringing on impulse noise.
         * Must be well above the maximum legitimate outer symbol level:
         * for C4FM at 2× simulcast multipath, outer = 3A where A can
         * reach ~4× nominal → outer peaks up to ~12.  ±16 gives 33%
         * margin above that while still catching phase wraps at ±40.
         *
         * Log34 had ±8 which clipped outer symbols when thresh>5.33
         * (outer = 1.5×thresh = 8.0).  This compressed the constellation,
         * degrading inner% from 53% (low amplitude) to 31% (high amplitude)
         * and causing ALL 389 TSBK CRC failures despite 6 HD=0 NAC matches. */
        if (fm_out > 16.0f) fm_out = 16.0f;
        else if (fm_out < -16.0f) fm_out = -16.0f;

        /* Root Raised Cosine matched filter (161-tap, α=0.2).
         * Maximizes SNR at symbol decision points and provides zero ISI
         * when cascaded with the transmit RRC pulse shape. */
        float filtered = c4fm_fir_process(d, fm_out);

        /* DC removal: remove frequency offset so the 4-level constellation
         * is centered at zero.  This is essential for the slicer and soft
         * metrics which assume symmetric ±1/±3 levels.
         * Alpha=0.001 → 7.6 Hz cutoff → never distorts 4800 baud content. */
        d->dc_est += d->dc_alpha * (filtered - d->dc_est);
        filtered -= d->dc_est;

        /* NOTE: Adaptive clip REMOVED (iteration 38).
         * No other working P25 decoder (OP25, trunk-recorder, SDRTrunk,
         * DSD-FME) clips the signal between RRC filter and slicer.
         * The adaptive clip at 3×thresh was destroying signal dynamics
         * and biasing the E[|x|] tracker.  The coarse ±16 limiter
         * before the RRC filter is sufficient to catch phase-wrap
         * impulses.  The outlier filter on the thresh tracker (below)
         * prevents noise spikes from biasing the amplitude estimate. */

        /* Symbol timing recovery (Gardner TED) */
        d->counter -= 1.0f;

        /* Store sample in ring buffer for timing */
        d->sym_head = (d->sym_head + 1) & 15;
        d->sym_buf[d->sym_head] = filtered;

        if (d->counter <= 0.0f) {
            /* Symbol strobe point — sample the signal here */
            float current = filtered;

            /* Mid-point sample (half a symbol period back) */
            int half_sps = (int)(d->samples_per_symbol / 2.0f);
            int mid_idx = (d->sym_head - half_sps + 16) & 15;
            float mid = d->sym_buf[mid_idx];

            /* Gardner TED: timing error from mid × (current - previous) */
            float ted_err = mid * (current - d->prev_sample);
            d->counter = d->samples_per_symbol + ted_err * d->timing_gain;
            if (d->counter < 1.0f) d->counter = 1.0f;

            d->prev_mid = mid;
            d->prev_sample = current;

            /* Adaptive level tracking: E[x|x>0] and E[x|x<0].
             * These converge to ±2A for C4FM with levels ±A,±3A.
             * Fixed outlier filter at |x|<10 prevents phase-wrap
             * artifacts (RRC ringing from coarse-clipped impulses)
             * from corrupting the estimates.  No feedback loop:
             * the x>0/x<0 criteria are fixed, independent of the
             * tracked values. Alpha=0.01 → ~100 symbol time constant
             * (~21 ms at 4800 baud). */
            if (fabsf(current) < 10.0f) {
                if (current > 0.0f)
                    d->upper_level += 0.01f * (current - d->upper_level);
                else
                    d->lower_level += 0.01f * (current - d->lower_level);
            }
            if (d->upper_level < 0.5f) d->upper_level = 0.5f;
            if (d->lower_level > -0.5f) d->lower_level = -0.5f;

            /* Adaptive 4-level slicer.
             * Boundaries: upper_level (≈+2A), center (0), lower_level (≈-2A).
             * Replaces the fixed ±1.5 slicer which required accurate
             * normalization.  This works at any signal amplitude because
             * the boundaries track the actual signal levels. */
            dibit_t sym;
            if (current > d->upper_level)       sym = DIBIT_01;   /* +3 */
            else if (current > 0.0f)            sym = DIBIT_00;   /* +1 */
            else if (current > d->lower_level)  sym = DIBIT_10;   /* -1 */
            else                                sym = DIBIT_11;   /* -3 */

            /* Normalize for downstream soft-decision metrics.
             * amplitude = (upper - lower) / 4 = A for levels ±A,±3A.
             * Dividing by A maps the constellation to ±1,±3 regardless
             * of signal strength, making the soft sync correlation
             * threshold and soft bit formula (2.0-|v|) work correctly. */
            float amplitude = (d->upper_level - d->lower_level) * 0.25f;
            if (amplitude < 0.25f) amplitude = 0.25f;
            d->last_sym_value = current / amplitude;

            /* Track diagnostic statistics */
            d->diag_sym_count++;
            d->diag_fm_sum += current;
            d->diag_fm_sum_sq += current * current;
            if (current > d->diag_fm_max) d->diag_fm_max = current;
            if (current < d->diag_fm_min) d->diag_fm_min = current;
            d->diag_dibit_hist[sym & 3]++;

            /* Periodic diagnostic: show demod health */
            d->diag_counter++;
            if (d->diag_counter >= d->diag_interval) {
                float mean = d->diag_fm_sum / d->diag_sym_count;
                float var = d->diag_fm_sum_sq / d->diag_sym_count - mean * mean;
                float stddev = var > 0 ? sqrtf(var) : 0.0f;
                printf("DIAG:C4FM dc=%.2f mean=%.2f std=%.2f min=%.2f max=%.2f upper=%.2f lower=%.2f dibits=[%d,%d,%d,%d]\n",
                       d->dc_est, mean, stddev, d->diag_fm_min, d->diag_fm_max,
                       d->upper_level, d->lower_level,
                       d->diag_dibit_hist[0], d->diag_dibit_hist[1],
                       d->diag_dibit_hist[2], d->diag_dibit_hist[3]);
                fflush(stdout);
                /* Reset stats for next interval */
                d->diag_counter = 0;
                d->diag_sym_count = 0;
                d->diag_fm_sum = 0.0f;
                d->diag_fm_sum_sq = 0.0f;
                d->diag_fm_max = -100.0f;
                d->diag_fm_min = 100.0f;
                d->diag_dibit_hist[0] = d->diag_dibit_hist[1] = 0;
                d->diag_dibit_hist[2] = d->diag_dibit_hist[3] = 0;
            }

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
    d->dc_est = 0.0f;
    d->upper_level = 2.0f;
    d->lower_level = -2.0f;
    d->diag_counter = 0;
    d->diag_sym_count = 0;
    d->diag_fm_sum = 0.0f;
    d->diag_fm_sum_sq = 0.0f;
    d->diag_fm_max = -100.0f;
    d->diag_fm_min = 100.0f;
    d->diag_dibit_hist[0] = d->diag_dibit_hist[1] = 0;
    d->diag_dibit_hist[2] = d->diag_dibit_hist[3] = 0;
    memset(d->fir_hist, 0, sizeof(d->fir_hist));
    d->fir_head = 0;
    memset(d->chan_hist_i, 0, sizeof(d->chan_hist_i));
    memset(d->chan_hist_q, 0, sizeof(d->chan_hist_q));
    d->chan_head = 0;
}
