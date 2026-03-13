/**
 * P25 Phase 2 Costas Loop (PLL) — Header
 *
 * Carrier frequency offset recovery for DQPSK.
 * Modeled from KA1RBI's OP25/cqpsk.py, with gain formulas from trondeau.com.
 *
 * Ported from DSheirer/sdrtrunk CostasLoop.java
 */
#ifndef P25P2_COSTAS_LOOP_H
#define P25P2_COSTAS_LOOP_H

#include "p25p2_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* PLL bandwidth presets */
typedef enum {
    PLL_BW_400 = 400,
    PLL_BW_300 = 300,  /* default for P25P2 */
    PLL_BW_250 = 250,
    PLL_BW_200 = 200
} pll_bandwidth_t;

typedef struct {
    double loop_phase;          /* current phase angle (radians) */
    double loop_frequency;      /* current frequency offset */
    double max_loop_frequency;  /* maximum allowed loop frequency */
    double damping;             /* damping factor = sqrt(2)/2 */
    double alpha_gain;          /* proportional gain */
    double beta_gain;           /* integral gain */
    double symbol_rate;
    double sample_rate;
    pll_bandwidth_t bandwidth;
} costas_loop_t;

/**
 * Initialize the Costas Loop.
 */
void costas_init(costas_loop_t *pll, double sample_rate, double symbol_rate);

/**
 * Update the loop bandwidth and recalculate gains.
 */
void costas_set_bandwidth(costas_loop_t *pll, pll_bandwidth_t bw);

/**
 * Increment the phase by the current frequency.
 */
void costas_increment(costas_loop_t *pll);

/**
 * Apply a phase error correction.
 */
void costas_adjust(costas_loop_t *pll, double phase_error);

/**
 * Apply a frequency correction for phase inversion (±90° or 180°).
 */
void costas_correct_inversion(costas_loop_t *pll, double correction);

/**
 * Get the current phase correction vector.
 */
complex_f costas_get_vector(const costas_loop_t *pll);

/**
 * Increment and return the current vector (combined operation).
 */
complex_f costas_increment_and_get(costas_loop_t *pll);

/**
 * Reset the PLL to zero phase and frequency.
 */
void costas_reset(costas_loop_t *pll);

#ifdef __cplusplus
}
#endif

#endif /* P25P2_COSTAS_LOOP_H */
