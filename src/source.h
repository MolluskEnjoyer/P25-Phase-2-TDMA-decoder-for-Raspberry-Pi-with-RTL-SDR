/*
 * source.h - IQ sample source interface (file and RTL-SDR)
 */

#ifndef SOURCE_H
#define SOURCE_H

#include "p25p2_types.h"
#include "config.h"

/* Maximum buffer size for sample blocks */
#define SOURCE_BLOCK_SIZE 4096

/* Source context */
typedef struct {
    source_type_t type;
    void *handle;           /* FILE* or rtlsdr_dev_t* */
    double sample_rate;
    double frequency;
    bool is_open;
    bool eof;

    /* Decimation state */
    int decimation;
    int decim_counter;
    float decim_i_accum;
    float decim_q_accum;

    /* NCO for frequency offset correction */
    double nco_phase;
    double nco_freq;        /* radians per sample */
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
