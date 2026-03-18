/*
 * source.h - IQ sample source interface (file and RTL-SDR)
 */

#ifndef SOURCE_H
#define SOURCE_H

#include "p25p2_types.h"
#include "config.h"

/* Maximum buffer size for sample blocks (raw pre-decimation samples per read) */
#define SOURCE_BLOCK_SIZE 16384

/* Waterfall raw-sample buffer (pre-decimation IQ for wideband FFT) */
#define WF_RAW_MAX   4096   /* IQ pairs stored per capture */

/* Source context */
typedef struct {
    source_type_t type;
    void *handle;           /* FILE* or rtlsdr_dev_t* */
    double sample_rate;
    double frequency;
    bool is_open;
    bool eof;

    /* Decimation state (CIC-3 filter for proper anti-alias filtering).
     * A 3rd-order CIC gives ~40 dB stopband rejection vs ~13 dB for
     * the simple boxcar average, preventing wideband noise aliasing
     * that overwhelms the P25 signal. */
    int decimation;
    int decim_counter;
    /* CIC-3 integrator accumulators (I and Q channels) */
    double cic_int_i[3];
    double cic_int_q[3];
    /* CIC-3 comb previous values (I and Q channels) */
    double cic_comb_prev_i[3];
    double cic_comb_prev_q[3];

    /* NCO for frequency offset correction */
    double nco_phase;
    double nco_freq;        /* radians per sample */

    /* Raw pre-decimation IQ for waterfall display */
    float wf_i[WF_RAW_MAX];
    float wf_q[WF_RAW_MAX];
    int   wf_len;           /* number of valid IQ pairs */
    bool  wf_capture;       /* set true to enable capture */
} iq_source_t;

/* Open source based on config */
int source_open(iq_source_t *src, const p25p2_config_t *cfg);

/* Read a block of IQ samples (returns count of samples read, -1 on error) */
int source_read(iq_source_t *src, float *i_buf, float *q_buf, int max_samples);

/* Close source */
void source_close(iq_source_t *src);

/* Check if source has more data */
bool source_has_data(iq_source_t *src);

/* Retune RTL-SDR to a new center frequency (no-op for file sources) */
int source_retune(iq_source_t *src, double freq_hz);

#endif /* SOURCE_H */
