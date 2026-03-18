/*
 * c4fm_demod.h - P25 Phase 1 C4FM/CQPSK demodulator
 *
 * 4-level FSK (C4FM) demodulation for P25 Phase 1 control channel.
 * Symbol rate: 4800 sym/s, channel BW: 12.5 kHz
 * Symbol levels: +1800 Hz, +600 Hz, -600 Hz, -1800 Hz → dibits 01, 00, 10, 11
 */

#ifndef C4FM_DEMOD_H
#define C4FM_DEMOD_H

#include "p25p2_types.h"

/* P25 Phase 1 constants */
#define P25P1_SYMBOL_RATE       4800.0
#define P25P1_CHANNEL_BW        12500
#define P25P1_SYNC_BITS         48
#define P25P1_SYNC_DIBITS       24

/* P25P1 frame sync (48-bit NID preamble FS) */
#define P25P1_FRAME_SYNC        0x5575F5FF77FFULL

/* C4FM symbol levels (normalized) */
#define C4FM_LEVEL_P3   ( 3.0f)   /* +1800 Hz → dibit 01 */
#define C4FM_LEVEL_P1   ( 1.0f)   /* +600 Hz  → dibit 00 */
#define C4FM_LEVEL_M1   (-1.0f)   /* -600 Hz  → dibit 10 */
#define C4FM_LEVEL_M3   (-3.0f)   /* -1800 Hz → dibit 11 */

/* FIR filter for C4FM (Root Raised Cosine matched filter)
 * 16-symbol span × 10 samples/symbol + 1 = 161 taps.
 * This is the RRC matched filter for P25 C4FM pulse shaping (α=0.2). */
#define C4FM_FIR_TAPS   161

/* Pre-FM-demod IQ channel filter.
 * Narrows the 48 kHz IF bandwidth to ~7 kHz BEFORE the FM discriminator.
 * This prevents wideband noise from overwhelming the signal in the
 * nonlinear FM demod (FM capture/threshold effect). ~8 dB SNR gain.
 * op25 uses freq_xlating_fir_filter_ccf at 7 kHz cutoff for the same purpose. */
#define C4FM_CHAN_FIR_TAPS  31

typedef struct {
    /* IQ channel filter (pre-FM-demod lowpass to narrow noise bandwidth) */
    float chan_taps[C4FM_CHAN_FIR_TAPS];
    float chan_hist_i[C4FM_CHAN_FIR_TAPS];
    float chan_hist_q[C4FM_CHAN_FIR_TAPS];
    int chan_head;
    int chan_ntaps;

    /* Post-FM-demod RRC matched filter state */
    float fir_taps[C4FM_FIR_TAPS];
    float fir_hist[C4FM_FIR_TAPS];
    int fir_head;
    int fir_ntaps;

    /* FM discriminator */
    float prev_i, prev_q;

    /* Symbol timing recovery (Gardner-style) */
    float samples_per_symbol;
    float counter;
    float mu;
    float timing_gain;

    /* Symbol buffer for timing recovery */
    float sym_buf[16];
    int sym_head;

    /* Previous symbols for Gardner TED */
    float prev_sample;
    float prev_mid;

    /* DC removal (IIR high-pass to remove frequency offset).
     * Alpha must be very small (~0.001 → 7.6 Hz cutoff) to avoid
     * tracking the C4FM modulation at 4800 baud. */
    float dc_est;
    float dc_alpha;

    /* Adaptive slicer: tracks E[x|x>0] and E[x|x<0] (conditional means)
     * to set slicer boundaries at the midpoint between inner and outer
     * symbol levels.  For C4FM {-3,-1,+1,+3} at amplitude A:
     * upper_level → +2A, lower_level → -2A. */
    float upper_level;
    float lower_level;

    /* Last symbol analog value — used by soft sync detector downstream */
    float last_sym_value;

    /* Diagnostic statistics (reset every diag_interval symbols) */
    int diag_counter;
    int diag_interval;
    int diag_sym_count;
    float diag_fm_sum;
    float diag_fm_sum_sq;
    float diag_fm_max;
    float diag_fm_min;
    int diag_dibit_hist[4];

    /* Output callback */
    dibit_callback_t callback;
    void *callback_data;

    /* State */
    double sample_rate;
    bool running;
} c4fm_demod_t;

/* Initialize C4FM demodulator */
void c4fm_init(c4fm_demod_t *d, double sample_rate);

/* Set dibit output callback */
void c4fm_set_callback(c4fm_demod_t *d, dibit_callback_t cb, void *user_data);

/* Process a block of IQ samples */
void c4fm_process(c4fm_demod_t *d, const float *i_samples, const float *q_samples, int count);

/* Start/stop */
void c4fm_start(c4fm_demod_t *d);
void c4fm_stop(c4fm_demod_t *d);

/* Reset state */
void c4fm_reset(c4fm_demod_t *d);

#endif /* C4FM_DEMOD_H */
