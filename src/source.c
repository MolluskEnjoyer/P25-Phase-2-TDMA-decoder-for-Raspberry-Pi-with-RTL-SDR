/*
 * source.c - IQ sample source implementation
 *
 * Supports reading IQ data from:
 * - Raw unsigned 8-bit files (rtl_sdr format)
 * - Signed 16-bit IQ files (SDR baseband recordings)
 * - 32-bit float IQ files
 * - RTL-SDR hardware (when compiled with -DUSE_RTLSDR and linked with -lrtlsdr)
 *
 * Includes NCO for frequency offset correction and configurable decimation.
 */

#include "source.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <stdarg.h>
#include <unistd.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#ifdef USE_RTLSDR
#include <rtl-sdr.h>

/* Diagnostic log helper — timestamped lines prefixed with DIAG:
 * Writes only to stdout (not stderr) because the webserver subprocess
 * redirects both stdout and stderr to the same pipe — writing to both
 * causes every DIAG line to appear twice in the log. */
static void diag_log(const char *subsys, const char *fmt, ...)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    struct tm tm;
    localtime_r(&ts.tv_sec, &tm);
    printf("DIAG:%s [%02d:%02d:%02d.%03ld] ",
           subsys, tm.tm_hour, tm.tm_min, tm.tm_sec, ts.tv_nsec / 1000000);
    va_list ap;
    va_start(ap, fmt);
    vprintf(fmt, ap);
    va_end(ap);
    printf("\n");
    fflush(stdout);
}
#endif

/* ---- File Source ---- */

static int source_open_file(iq_source_t *src, const p25p2_config_t *cfg)
{
    FILE *fp = fopen(cfg->source_file, "rb");
    if (!fp) {
        fprintf(stderr, "Error: Cannot open IQ file: %s\n", cfg->source_file);
        return -1;
    }

    /* Skip WAV header if present (check for RIFF signature) */
    if (cfg->source_type == SOURCE_FILE_S16) {
        uint8_t header[4];
        size_t n = fread(header, 1, 4, fp);
        if (n == 4 && header[0] == 'R' && header[1] == 'I' &&
            header[2] == 'F' && header[3] == 'F') {
            /* WAV file - skip 44-byte header */
            fseek(fp, 44, SEEK_SET);
        } else {
            /* Not a WAV file, rewind */
            fseek(fp, 0, SEEK_SET);
        }
    }

    src->handle = fp;
    src->type = cfg->source_type;
    src->sample_rate = cfg->sample_rate;
    src->frequency = cfg->frequency;
    src->is_open = true;
    src->eof = false;

    return 0;
}

static int source_read_file_u8(iq_source_t *src, float *i_buf, float *q_buf, int max_samples)
{
    FILE *fp = (FILE *)src->handle;
    int to_read = max_samples;
    if (to_read > 4096) to_read = 4096;
    uint8_t raw[4096 * 2];

    size_t n = fread(raw, 2, to_read, fp);
    if (n == 0) {
        src->eof = true;
        return 0;
    }

    for (size_t i = 0; i < n; i++) {
        i_buf[i] = (raw[i * 2]     - 127.5f) / 127.5f;
        q_buf[i] = (raw[i * 2 + 1] - 127.5f) / 127.5f;
    }

    return (int)n;
}

static int source_read_file_s16(iq_source_t *src, float *i_buf, float *q_buf, int max_samples)
{
    FILE *fp = (FILE *)src->handle;
    int to_read = max_samples;
    if (to_read > 4096) to_read = 4096;
    int16_t raw[4096 * 2];

    size_t n = fread(raw, 4, to_read, fp);  /* 4 bytes per IQ pair (2x int16) */
    if (n == 0) {
        src->eof = true;
        return 0;
    }

    for (size_t i = 0; i < n; i++) {
        i_buf[i] = raw[i * 2]     / 32768.0f;
        q_buf[i] = raw[i * 2 + 1] / 32768.0f;
    }

    return (int)n;
}

static int source_read_file_f32(iq_source_t *src, float *i_buf, float *q_buf, int max_samples)
{
    FILE *fp = (FILE *)src->handle;
    int to_read = max_samples;
    if (to_read > SOURCE_BLOCK_SIZE) to_read = SOURCE_BLOCK_SIZE;

    /* Stack buffer sized to actual read, not SOURCE_BLOCK_SIZE (which is large
     * for RTL-SDR wideband capture but wastes stack for file reads) */
    float raw[4096 * 2];  /* enough for any reasonable max_samples */
    if (to_read > 4096) to_read = 4096;

    size_t n = fread(raw, 8, to_read, fp);
    if (n == 0) {
        src->eof = true;
        return 0;
    }

    for (size_t i = 0; i < n; i++) {
        i_buf[i] = raw[i * 2];
        q_buf[i] = raw[i * 2 + 1];
    }

    return (int)n;
}

/* ---- RTL-SDR Source ---- */

#ifdef USE_RTLSDR
static int source_open_rtlsdr(iq_source_t *src, const p25p2_config_t *cfg)
{
    rtlsdr_dev_t *dev = NULL;
    int r;

    diag_log("SDR", "Opening RTL-SDR device index=%d", cfg->rtlsdr_device_index);
    r = rtlsdr_open(&dev, cfg->rtlsdr_device_index);
    if (r < 0) {
        diag_log("SDR", "FAIL: rtlsdr_open() returned %d for device %d", r, cfg->rtlsdr_device_index);
        return -1;
    }
    diag_log("SDR", "OK: device %d opened successfully", cfg->rtlsdr_device_index);

    /* Set sample rate */
    uint32_t srate = (uint32_t)(cfg->sample_rate * cfg->decimation);
    if (srate < 225001) srate = 225001;  /* RTL-SDR minimum */
    r = rtlsdr_set_sample_rate(dev, srate);
    if (r < 0) diag_log("SDR", "WARN: rtlsdr_set_sample_rate(%u) returned %d", srate, r);
    else        diag_log("SDR", "OK: sample_rate=%u Hz", srate);
    usleep(100000);  /* 100ms settle after sample rate change */

    /* Set gain BEFORE frequency — helps PLL lock on R820T.
     * For P25 at 850 MHz, manual gain at 40-50 dB is essential.
     * Auto gain (R820T AGC) is designed for 8 MHz DVB-T signals
     * and dramatically undercuts gain for narrowband 12.5 kHz P25
     * within a 2.4 MHz capture bandwidth. */
    if (cfg->rtlsdr_gain == 0) {
        rtlsdr_set_tuner_gain_mode(dev, 0);  /* Auto gain */
        diag_log("SDR", "WARN: auto gain is unreliable for P25. "
                 "Use --rtl-gain 496 (49.6 dB) for best results.");
    } else {
        rtlsdr_set_tuner_gain_mode(dev, 1);
        rtlsdr_set_tuner_gain(dev, cfg->rtlsdr_gain);
        int actual_gain = rtlsdr_get_tuner_gain(dev);
        diag_log("SDR", "OK: manual gain requested=%d actual=%d (tenths dB)",
                 cfg->rtlsdr_gain, actual_gain);
    }

    /* PPM correction BEFORE frequency — the correction adjusts PLL dividers
     * so must be applied before set_center_freq for accurate tuning. */
    if (cfg->rtlsdr_ppm != 0) {
        rtlsdr_set_freq_correction(dev, cfg->rtlsdr_ppm);
        diag_log("SDR", "OK: PPM correction=%d", cfg->rtlsdr_ppm);
    }

    /* Set frequency — retry if PLL doesn't lock (common on R820T cold start) */
    for (int freq_try = 0; freq_try < 5; freq_try++) {
        r = rtlsdr_set_center_freq(dev, (uint32_t)cfg->frequency);
        if (r == 0) {
            diag_log("SDR", "OK: center_freq=%u Hz (attempt %d)", (uint32_t)cfg->frequency, freq_try + 1);
            break;
        }
        diag_log("SDR", "WARN: rtlsdr_set_center_freq(%u) attempt %d failed (rc=%d), retrying...",
                 (uint32_t)cfg->frequency, freq_try + 1, r);
        if (freq_try < 4) {
            /* Jiggle VCO to help PLL lock */
            rtlsdr_set_center_freq(dev, (uint32_t)cfg->frequency + 100000);
            usleep(100000);
        }
        usleep(200000);  /* 200ms between retries */
    }

    /* Reset buffer and let the PLL settle */
    rtlsdr_reset_buffer(dev);
    usleep(500000);  /* 500ms settle time for tuner PLL */

    /* Verify actual frequency */
    uint32_t actual_freq = rtlsdr_get_center_freq(dev);
    if (actual_freq == 0) {
        diag_log("SDR", "WARN: rtlsdr_get_center_freq() returned 0, PLL may not be locked");
    } else if (abs((int)actual_freq - (int)(uint32_t)cfg->frequency) > 1000) {
        diag_log("SDR", "WARN: requested %u Hz but tuned to %u Hz",
                 (uint32_t)cfg->frequency, actual_freq);
    }

    src->handle = dev;
    src->type = SOURCE_RTLSDR;
    src->sample_rate = (double)srate;
    src->frequency = cfg->frequency;
    src->is_open = true;
    src->eof = false;
    src->decimation = cfg->decimation;

    printf("RTL-SDR: freq=%.6f MHz, rate=%u Hz, gain=%s\n",
           cfg->frequency / 1e6, srate,
           cfg->rtlsdr_gain == 0 ? "auto" : "manual");

    return 0;
}

static int source_read_rtlsdr(iq_source_t *src, float *i_buf, float *q_buf, int max_samples)
{
    rtlsdr_dev_t *dev = (rtlsdr_dev_t *)src->handle;
    int to_read = max_samples * src->decimation;
    if (to_read > SOURCE_BLOCK_SIZE) to_read = SOURCE_BLOCK_SIZE;

    /* RTL-SDR reads must be multiples of 512 */
    int buf_size = ((to_read * 2 + 511) / 512) * 512;
    uint8_t raw[SOURCE_BLOCK_SIZE * 2];
    int n_read = 0;

    int r = rtlsdr_read_sync(dev, raw, buf_size, &n_read);
    if (r < 0) {
        /* Retry up to 3 times — USB glitches are common on Raspberry Pi */
        for (int retry = 1; retry <= 3 && r < 0; retry++) {
            diag_log("SDR", "WARN: rtlsdr_read_sync() returned %d, retry %d/3...", r, retry);
            usleep(50000);  /* 50ms backoff */
            rtlsdr_reset_buffer(dev);
            r = rtlsdr_read_sync(dev, raw, buf_size, &n_read);
        }
        if (r < 0) {
            diag_log("SDR", "ERROR: rtlsdr_read_sync() failed after retries (rc=%d) — USB disconnect?", r);
            src->eof = true;
            return -1;
        }
    }
    if (n_read == 0) {
        diag_log("SDR", "WARN: rtlsdr_read_sync() returned 0 bytes (requested %d)", buf_size);
    }

    int n_samples = n_read / 2;
    int out_idx = 0;

    /* Capture raw pre-decimation IQ for waterfall FFT */
    if (src->wf_capture) {
        int wf_n = n_samples;
        if (wf_n > WF_RAW_MAX) wf_n = WF_RAW_MAX;
        for (int i = 0; i < wf_n; i++) {
            src->wf_i[i] = (raw[i * 2]     - 127.5f) / 127.5f;
            src->wf_q[i] = (raw[i * 2 + 1] - 127.5f) / 127.5f;
        }
        src->wf_len = wf_n;
    }

    for (int i = 0; i < n_samples; i++) {
        float si = (raw[i * 2]     - 127.5f) / 127.5f;
        float sq = (raw[i * 2 + 1] - 127.5f) / 127.5f;

        /* Apply NCO for frequency offset */
        if (src->nco_freq != 0.0) {
            float nco_i = (float)cos(src->nco_phase);
            float nco_q = (float)sin(src->nco_phase);
            float ni = si * nco_i - sq * nco_q;
            float nq = si * nco_q + sq * nco_i;
            si = ni;
            sq = nq;
            src->nco_phase += src->nco_freq;
            if (src->nco_phase > M_PI) src->nco_phase -= 2.0 * M_PI;
            if (src->nco_phase < -M_PI) src->nco_phase += 2.0 * M_PI;
        }

        /* Decimation with CIC-3 anti-alias filter.
         * 3 cascaded integrators run at the input rate (additions only),
         * then 3 cascaded comb stages run at the output rate.
         * Gives ~40 dB stopband rejection vs ~13 dB for simple averaging.
         * No multiplications in the fast path — just additions. */
        if (src->decimation > 1) {
            /* Integrator stages (run at input rate) */
            src->cic_int_i[0] += (double)si;
            src->cic_int_q[0] += (double)sq;
            src->cic_int_i[1] += src->cic_int_i[0];
            src->cic_int_q[1] += src->cic_int_q[0];
            src->cic_int_i[2] += src->cic_int_i[1];
            src->cic_int_q[2] += src->cic_int_q[1];
            src->decim_counter++;

            if (src->decim_counter >= src->decimation) {
                if (out_idx < max_samples) {
                    /* Comb stages (run at output rate) */
                    double ci, cq, tmp;
                    ci = src->cic_int_i[2];
                    cq = src->cic_int_q[2];

                    tmp = ci;
                    ci = ci - src->cic_comb_prev_i[0];
                    src->cic_comb_prev_i[0] = tmp;
                    tmp = cq;
                    cq = cq - src->cic_comb_prev_q[0];
                    src->cic_comb_prev_q[0] = tmp;

                    tmp = ci;
                    ci = ci - src->cic_comb_prev_i[1];
                    src->cic_comb_prev_i[1] = tmp;
                    tmp = cq;
                    cq = cq - src->cic_comb_prev_q[1];
                    src->cic_comb_prev_q[1] = tmp;

                    tmp = ci;
                    ci = ci - src->cic_comb_prev_i[2];
                    src->cic_comb_prev_i[2] = tmp;
                    tmp = cq;
                    cq = cq - src->cic_comb_prev_q[2];
                    src->cic_comb_prev_q[2] = tmp;

                    /* Normalize by D^3 (decimation factor cubed) */
                    double gain = (double)src->decimation * (double)src->decimation * (double)src->decimation;
                    i_buf[out_idx] = (float)(ci / gain);
                    q_buf[out_idx] = (float)(cq / gain);
                    out_idx++;
                }
                src->decim_counter = 0;
            }
        } else {
            if (out_idx < max_samples) {
                i_buf[out_idx] = si;
                q_buf[out_idx] = sq;
                out_idx++;
            }
        }
    }

    return out_idx;
}
#endif /* USE_RTLSDR */

/* ---- Public API ---- */

int source_open(iq_source_t *src, const p25p2_config_t *cfg)
{
    memset(src, 0, sizeof(iq_source_t));
    src->decimation = (cfg->decimation > 0) ? cfg->decimation : 1;

    /* Setup NCO for channel offset */
    if (cfg->channel_freq != 0.0) {
        src->nco_freq = -2.0 * M_PI * cfg->channel_freq / cfg->sample_rate;
    }

    switch (cfg->source_type) {
        case SOURCE_FILE_U8:
        case SOURCE_FILE_S16:
        case SOURCE_FILE_F32:
            return source_open_file(src, cfg);

        case SOURCE_RTLSDR:
#ifdef USE_RTLSDR
            return source_open_rtlsdr(src, cfg);
#else
            fprintf(stderr, "Error: RTL-SDR support not compiled in. Rebuild with -DUSE_RTLSDR\n");
            return -1;
#endif
    }

    return -1;
}

int source_read(iq_source_t *src, float *i_buf, float *q_buf, int max_samples)
{
    if (!src->is_open || src->eof) return 0;

    switch (src->type) {
        case SOURCE_FILE_U8:  return source_read_file_u8(src, i_buf, q_buf, max_samples);
        case SOURCE_FILE_S16: return source_read_file_s16(src, i_buf, q_buf, max_samples);
        case SOURCE_FILE_F32: return source_read_file_f32(src, i_buf, q_buf, max_samples);
        case SOURCE_RTLSDR:
#ifdef USE_RTLSDR
            return source_read_rtlsdr(src, i_buf, q_buf, max_samples);
#else
            return -1;
#endif
    }

    return -1;
}

void source_close(iq_source_t *src)
{
    if (!src->is_open) return;

    switch (src->type) {
        case SOURCE_FILE_U8:
        case SOURCE_FILE_S16:
        case SOURCE_FILE_F32:
            if (src->handle) fclose((FILE *)src->handle);
            break;

        case SOURCE_RTLSDR:
#ifdef USE_RTLSDR
            diag_log("SDR", "Closing RTL-SDR device");
            if (src->handle) rtlsdr_close((rtlsdr_dev_t *)src->handle);
#endif
            break;
    }

    src->handle = NULL;
    src->is_open = false;
}

bool source_has_data(iq_source_t *src)
{
    return src->is_open && !src->eof;
}

int source_retune(iq_source_t *src, double freq_hz)
{
    if (!src->is_open) return -1;

#ifdef USE_RTLSDR
    if (src->type == SOURCE_RTLSDR && src->handle) {
        rtlsdr_dev_t *dev = (rtlsdr_dev_t *)src->handle;
        int r = -1;
        for (int try = 0; try < 3; try++) {
            r = rtlsdr_set_center_freq(dev, (uint32_t)freq_hz);
            if (r == 0) break;
            diag_log("SDR", "WARN: retune attempt %d to %.6f MHz failed (rc=%d)",
                     try + 1, freq_hz / 1e6, r);
            usleep(100000);  /* 100ms between retries */
        }
        if (r == 0) {
            src->frequency = freq_hz;
            rtlsdr_reset_buffer(dev);
            diag_log("SDR", "Retuned to %.6f MHz", freq_hz / 1e6);
        } else {
            diag_log("SDR", "ERROR: retune to %.6f MHz failed after retries (rc=%d)", freq_hz / 1e6, r);
        }
        return r;
    }
#endif

    (void)freq_hz;
    return -1;  /* Can't retune file sources */
}
