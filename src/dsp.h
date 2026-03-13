/*
 * dsp.h - DSP components for P25 Phase 2 HDQPSK demodulation
 *
 * Implements: FIR filter, AGC, Costas Loop PLL, interpolating sample buffer,
 * and Gardner timing error detector for DQPSK demodulation.
 */

#ifndef DSP_H
#define DSP_H

#include "p25p2_types.h"

/* ---- FIR Filter ---- */

#define FIR_MAX_TAPS 128

typedef struct {
    float taps[FIR_MAX_TAPS];
    float history[FIR_MAX_TAPS];
    int num_taps;
    int head;
} fir_filter_t;

void fir_init(fir_filter_t *f, const float *taps, int num_taps);
void fir_design_lowpass(fir_filter_t *f, double sample_rate, double cutoff_hz, int num_taps);
float fir_process(fir_filter_t *f, float sample);
void fir_process_block(fir_filter_t *f, float *samples, int count);
void fir_reset(fir_filter_t *f);

/* ---- AGC (Automatic Gain Control) ---- */

typedef struct {
    float gain;
    float target;
    float max_gain;
    float attack;       /* attack rate (fast, for amplitude increase) */
    float decay;        /* decay rate (slow, for amplitude decrease) */
} agc_t;

void agc_init(agc_t *a, float target);
void agc_process(agc_t *a, float *i_buf, float *q_buf, int count);
void agc_process_sample(agc_t *a, float *i, float *q);

/* ---- Costas Loop PLL ---- */

typedef struct {
    double loop_phase;
    double loop_freq;
    double max_freq;
    double alpha;       /* proportional gain */
    double beta;        /* integrator gain */
    double damping;
    double symbol_rate;
    double sample_rate;
    int baud_counter;
    int64_t freq_error_hz; /* measured frequency error */
} costas_loop_t;

void costas_init(costas_loop_t *pll, double sample_rate, double symbol_rate);
void costas_set_bandwidth(costas_loop_t *pll, int bw_setting);
void costas_increment(costas_loop_t *pll);
void costas_get_vector(costas_loop_t *pll, float *vi, float *vq);
void costas_adjust(costas_loop_t *pll, double phase_error);
void costas_correct_inversion(costas_loop_t *pll, double correction);
void costas_reset(costas_loop_t *pll);

/* ---- Interpolating Sample Buffer ---- */

#define INTERP_TAPS 8

typedef struct {
    float i_buf[INTERP_TAPS * 2];
    float q_buf[INTERP_TAPS * 2];
    int buf_len;
    float samples_per_symbol;
    float timing_gain;
    float counter;          /* fractional sample counter */
    float mu;               /* interpolation fractional offset */
    bool symbol_ready;
    bool middle_ready;
} interp_buffer_t;

void interp_init(interp_buffer_t *ib, float samples_per_symbol, float timing_gain);
void interp_reset_adjust(interp_buffer_t *ib, float timing_error);
bool interp_put_sample(interp_buffer_t *ib, float si, float sq);
void interp_get_current(interp_buffer_t *ib, float *oi, float *oq);
void interp_get_middle(interp_buffer_t *ib, float *oi, float *oq);

/* ---- DQPSK Gardner Demodulator ---- */

typedef struct {
    costas_loop_t pll;
    interp_buffer_t interp;
    fir_filter_t fir_i;
    fir_filter_t fir_q;
    agc_t agc;

    /* Previous samples for differential decode */
    float prev_current_i, prev_current_q;
    float prev_middle_i, prev_middle_q;

    /* Demodulated symbol output */
    dibit_callback_t callback;
    void *callback_data;

    /* State */
    bool running;
    double sample_rate;
    double symbol_rate;
} dqpsk_demod_t;

void demod_init(dqpsk_demod_t *d, double sample_rate, double symbol_rate,
                float timing_gain, int pll_bw);
void demod_set_callback(dqpsk_demod_t *d, dibit_callback_t cb, void *user_data);
void demod_process(dqpsk_demod_t *d, const float *i_samples, const float *q_samples, int count);
void demod_reset(dqpsk_demod_t *d);
void demod_start(dqpsk_demod_t *d);
void demod_stop(dqpsk_demod_t *d);

#endif /* DSP_H */
