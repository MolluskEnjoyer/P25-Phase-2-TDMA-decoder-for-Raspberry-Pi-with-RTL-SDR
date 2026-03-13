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

/* FIR filter for C4FM */
#define C4FM_FIR_TAPS   51

typedef struct {
    /* Filter state */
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

    /* AGC */
    float gain;
    float agc_target;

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
