/**
 * P25 Phase 2 DQPSK Demodulator — Header
 *
 * Contains:
 *   1. Interpolating sample buffer for Gardner TED
 *   2. Differential QPSK symbol evaluation
 *   3. Gardner timing-error detector
 *
 * Ported from DSheirer/sdrtrunk DQPSKGardnerDemodulator.java and
 * InterpolatingSampleBuffer.java.
 */
#ifndef P25P2_DQPSK_DEMOD_H
#define P25P2_DQPSK_DEMOD_H

#include "p25p2_types.h"
#include "costas_loop.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Interpolating sample buffer parameters */
#define ISB_MAX_SAMPLES 64   /* power of 2 ring buffer for interpolation */

typedef struct {
    complex_f buffer[ISB_MAX_SAMPLES];
    int       head;
    int       size;
    double    samples_per_symbol;     /* sample_rate / symbol_rate */
    double    counter;                /* fractional sample counter */
    double    gain;                   /* gain for mu adjustment */
    double    mu;                     /* fractional timing offset 0..1 */
} interpolating_buffer_t;

/* DQPSK demodulator state */
typedef struct {
    costas_loop_t         pll;
    interpolating_buffer_t isb;
    complex_f             prev_symbol;     /* previous symbol for diff decode */
    double                sample_rate;
    double                symbol_rate;
    int                   samples_per_symbol_int;

    /* Callback for decoded dibit output */
    void (*dibit_callback)(dibit_t dibit, void *user_data);
    void *user_data;
} dqpsk_demod_t;

/**
 * Initialize the DQPSK demodulator.
 */
void dqpsk_init(dqpsk_demod_t *demod, double sample_rate, double symbol_rate);

/**
 * Set the callback for decoded dibits.
 */
void dqpsk_set_callback(dqpsk_demod_t *demod,
                         void (*cb)(dibit_t, void *), void *user_data);

/**
 * Feed one complex IQ sample into the demodulator.
 */
void dqpsk_process_sample(dqpsk_demod_t *demod, complex_f sample);

/**
 * Feed a buffer of IQ samples.
 */
void dqpsk_process_samples(dqpsk_demod_t *demod,
                            const complex_f *samples, int count);

/**
 * Reset the demodulator state.
 */
void dqpsk_reset(dqpsk_demod_t *demod);

/**
 * Get a reference to the internal PLL (e.g. for frequency correction).
 */
costas_loop_t *dqpsk_get_pll(dqpsk_demod_t *demod);

#ifdef __cplusplus
}
#endif

#endif /* P25P2_DQPSK_DEMOD_H */
