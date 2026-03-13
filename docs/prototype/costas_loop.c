/**
 * P25 Phase 2 Costas Loop (PLL) — Implementation
 *
 * This implements a second-order type-2 PLL based on the formulas in
 * "Digital Receivers and Transmitters using Polyphase Filter Banks for
 * Wireless Communications" (Fred Harris) and trondeau.com blog post.
 *
 * Loop gain formula (from trondeau, same as sdrtrunk):
 *   denom = 1 + 2·ζ·bw + bw²
 *   α = 4·ζ·bw / denom
 *   β = 4·bw² / denom
 *
 * Where ζ (damping) = √2 / 2 ≈ 0.70710678
 *
 * Max loop frequency = 2π · (symbolRate / 2) / sampleRate
 *
 * Ported from DSheirer/sdrtrunk CostasLoop.java
 */
#include "costas_loop.h"
#include <math.h>

/* ------------------------------------------------------------------ */
/*  Internal helpers                                                    */
/* ------------------------------------------------------------------ */
static void recalculate_gains(costas_loop_t *pll, double bw_norm)
{
    double denom = 1.0 + 2.0 * pll->damping * bw_norm + bw_norm * bw_norm;
    pll->alpha_gain = 4.0 * pll->damping * bw_norm / denom;
    pll->beta_gain  = 4.0 * bw_norm * bw_norm / denom;
}

static void wrap_phase(costas_loop_t *pll)
{
    while (pll->loop_phase > M_PI)
        pll->loop_phase -= TWO_PI;
    while (pll->loop_phase < -M_PI)
        pll->loop_phase += TWO_PI;
}

static void clamp_frequency(costas_loop_t *pll)
{
    if (pll->loop_frequency > pll->max_loop_frequency)
        pll->loop_frequency = pll->max_loop_frequency;
    else if (pll->loop_frequency < -pll->max_loop_frequency)
        pll->loop_frequency = -pll->max_loop_frequency;
}

/* ------------------------------------------------------------------ */
/*  Public API                                                          */
/* ------------------------------------------------------------------ */
void costas_init(costas_loop_t *pll, double sample_rate, double symbol_rate)
{
    pll->loop_phase      = 0.0;
    pll->loop_frequency  = 0.0;
    pll->damping         = M_SQRT2 / 2.0;   /* √2 / 2 */
    pll->symbol_rate     = symbol_rate;
    pll->sample_rate     = sample_rate;
    pll->bandwidth       = PLL_BW_300;

    /* max_loop_frequency = 2π · (symbolRate / 2) / sampleRate */
    pll->max_loop_frequency = TWO_PI * (symbol_rate / 2.0) / sample_rate;

    /* calculate gains for default bandwidth */
    double bw_norm = TWO_PI * (double)pll->bandwidth / sample_rate;
    recalculate_gains(pll, bw_norm);
}

void costas_set_bandwidth(costas_loop_t *pll, pll_bandwidth_t bw)
{
    pll->bandwidth = bw;
    double bw_norm = TWO_PI * (double)bw / pll->sample_rate;
    recalculate_gains(pll, bw_norm);
}

void costas_increment(costas_loop_t *pll)
{
    pll->loop_phase += pll->loop_frequency;
    wrap_phase(pll);
}

void costas_adjust(costas_loop_t *pll, double phase_error)
{
    pll->loop_frequency += pll->beta_gain * phase_error;
    clamp_frequency(pll);
    pll->loop_phase += pll->alpha_gain * phase_error + pll->loop_frequency;
    wrap_phase(pll);
}

void costas_correct_inversion(costas_loop_t *pll, double correction)
{
    pll->loop_phase += correction;
    wrap_phase(pll);
}

complex_f costas_get_vector(const costas_loop_t *pll)
{
    return complex_from_angle(pll->loop_phase);
}

complex_f costas_increment_and_get(costas_loop_t *pll)
{
    costas_increment(pll);
    return costas_get_vector(pll);
}

void costas_reset(costas_loop_t *pll)
{
    pll->loop_phase     = 0.0;
    pll->loop_frequency = 0.0;
}
