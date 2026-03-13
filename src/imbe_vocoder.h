/*
 * imbe_vocoder.h - IMBE/AMBE+2 Voice Codec
 *
 * Extracts IMBE voice codewords from P25 Phase 2 VOICE-4 and VOICE-2
 * timeslots and synthesizes PCM audio using Multi-Band Excitation (MBE).
 *
 * IMBE codeword: 88 bits (144 encoded bits in the timeslot)
 * Each VOICE-4 timeslot contains 4 × 88-bit IMBE frames
 * Each VOICE-2 timeslot contains 2 × 88-bit IMBE frames + ESS
 *
 * MBE synthesis:
 * - Fundamental frequency (pitch) from bits b0-b6
 * - Voiced/unvoiced decisions for each harmonic band
 * - Spectral amplitudes for harmonics
 * - Synthesis via IFFT + overlap-add
 *
 * Output: 8000 Hz, 16-bit mono PCM (160 samples per 20ms frame)
 */

#ifndef IMBE_VOCODER_H
#define IMBE_VOCODER_H

#include <stdint.h>
#include <stdbool.h>

/* IMBE frame constants */
#define IMBE_CODEWORD_BITS  88
#define IMBE_FRAME_SAMPLES  160     /* 20ms at 8000 Hz */
#define IMBE_SAMPLE_RATE    8000
#define IMBE_FRAME_MS       20

/* Maximum harmonics */
#define IMBE_MAX_HARMONICS  56

/* Number of voice frames per timeslot type */
#define VOICE4_FRAMES       4
#define VOICE2_FRAMES       2

/* IMBE decoded parameters */
typedef struct {
    float fundamental;              /* Fundamental frequency (ω₀) in radians */
    int num_harmonics;              /* L: number of harmonics */
    bool voiced[IMBE_MAX_HARMONICS]; /* Voiced/unvoiced decision per band */
    float amplitude[IMBE_MAX_HARMONICS]; /* Spectral amplitudes (Mₗ) */
    float phase[IMBE_MAX_HARMONICS];     /* Phase angles (θₗ) */
    bool valid;
} imbe_params_t;

/* Vocoder state */
typedef struct {
    /* Previous frame parameters for interpolation */
    imbe_params_t prev_params;

    /* Synthesis state */
    float prev_phase[IMBE_MAX_HARMONICS];
    float synthesis_buf[IMBE_FRAME_SAMPLES * 2];  /* overlap-add buffer */
    int overlap_samples;

    /* Unvoiced excitation state */
    uint32_t noise_seed;

    /* Gain control */
    float output_gain;

    /* Statistics */
    int64_t total_frames;
    int64_t error_frames;

    bool initialized;
} imbe_vocoder_t;

/* Audio output callback: called with 160 PCM samples per frame */
typedef void (*audio_callback_t)(const int16_t *samples, int count, void *user_data);

/* Initialize vocoder */
void vocoder_init(imbe_vocoder_t *voc);

/* Decode IMBE codeword to parameters */
void vocoder_decode_params(const uint8_t *codeword_bits, imbe_params_t *params);

/* Synthesize one frame of audio from IMBE parameters */
void vocoder_synthesize(imbe_vocoder_t *voc, const imbe_params_t *params,
                        int16_t *pcm_out);

/* Full pipeline: codeword bits → PCM audio */
void vocoder_process_codeword(imbe_vocoder_t *voc, const uint8_t *codeword_bits,
                              int16_t *pcm_out);

/* Generate silence frame (for lost/invalid frames) */
void vocoder_silence(int16_t *pcm_out);

/* Extract IMBE codewords from a VOICE-4 timeslot (4 frames) */
int vocoder_extract_voice4(const uint8_t *ts_bits, uint8_t codewords[4][IMBE_CODEWORD_BITS]);

/* Extract IMBE codewords from a VOICE-2 timeslot (2 frames) */
int vocoder_extract_voice2(const uint8_t *ts_bits, uint8_t codewords[2][IMBE_CODEWORD_BITS]);

/* Process a complete voice timeslot, output PCM via callback */
void vocoder_process_timeslot(imbe_vocoder_t *voc, const uint8_t *ts_bits,
                              int duid, audio_callback_t cb, void *user_data);

/* Reset vocoder state */
void vocoder_reset(imbe_vocoder_t *voc);

#endif /* IMBE_VOCODER_H */
