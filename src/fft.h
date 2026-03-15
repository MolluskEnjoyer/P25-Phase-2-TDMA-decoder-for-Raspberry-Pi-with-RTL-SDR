/*
 * fft.h - FFT utilities for spectrum and waterfall display
 */

#ifndef FFT_H
#define FFT_H

#include <stdint.h>

/* Narrow-band spectrum (post-decimation, 64 bins for trace display) */
#define FFT_SIZE   256
#define FFT_BINS   64   /* output bins (FFT_SIZE / 4) */

void fft_spectrum(const float *i_buf, const float *q_buf, int n_samples,
                  int *bins_out);

/* Wideband waterfall (pre-decimation, 512 bins for 2.4 MHz display) */
#define WF_FFT_SIZE  2048
#define WF_FFT_BINS  512   /* WF_FFT_SIZE / 4 — averaged output bins */

/*
 * Compute one waterfall row from pre-decimation IQ samples.
 * Takes up to WF_FFT_SIZE samples, applies Blackman-Harris window,
 * computes 2048-pt FFT, FFT-shifts DC to center, outputs WF_FFT_BINS
 * magnitude values scaled 0-255.
 */
void fft_waterfall(const float *i_buf, const float *q_buf, int n_samples,
                   uint8_t *row_out);

/*
 * Wideband spectrum trace from pre-decimation IQ samples.
 * Same FFT as waterfall (2048-pt, Blackman-Harris) but outputs
 * WF_FFT_BINS values scaled 0-99 for the spectrum trace overlay.
 */
void fft_wideband_spectrum(const float *i_buf, const float *q_buf, int n_samples,
                           int *bins_out);

#endif /* FFT_H */
