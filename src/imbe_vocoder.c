/*
 * imbe_vocoder.c - IMBE/AMBE+2 Voice Codec Implementation
 *
 * Implements Multi-Band Excitation (MBE) voice synthesis for P25 Phase 2.
 * Decodes 88-bit IMBE codewords into 160-sample (20ms) PCM audio frames
 * at 8000 Hz sample rate.
 *
 * IMBE frame structure (88 bits):
 *   b0-b6:   Fundamental frequency (pitch, 7 bits)
 *   b7-b11:  Voiced/unvoiced decisions (packed, variable)
 *   b12+:    Spectral amplitudes (log-encoded, variable width)
 *
 * Voice timeslot bit positions for IMBE codeword extraction:
 *   VOICE-4: 4 codewords at offsets 8, 96, 184, 272 (each 88 bits)
 *   VOICE-2: 2 codewords at offsets 8, 96 (each 88 bits, rest is ESS)
 *
 * Reference: TIA-102.BABA (IMBE vocoder), TIA-102.BBAC (P25 Phase 2)
 */

#include "imbe_vocoder.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define TWO_PI (2.0 * M_PI)

/* ---- Pitch table (7-bit index → fundamental frequency in radians) ---- */
/* Fundamental frequency ω₀ = 2π × pitch / 160
 * Pitch values range from ~20 to ~123 (samples per pitch period)
 * Index 0 = unvoiced (no pitch) */

static const float PITCH_TABLE[128] = {
    0.0f,       /* 0: unvoiced/invalid */
    0.0393f, 0.0404f, 0.0416f, 0.0428f, 0.0441f, 0.0454f, 0.0468f, 0.0482f,
    0.0497f, 0.0513f, 0.0529f, 0.0546f, 0.0564f, 0.0582f, 0.0601f, 0.0621f,
    0.0642f, 0.0664f, 0.0687f, 0.0711f, 0.0736f, 0.0762f, 0.0789f, 0.0818f,
    0.0848f, 0.0879f, 0.0912f, 0.0947f, 0.0983f, 0.1021f, 0.1061f, 0.1103f,
    0.1147f, 0.1194f, 0.1243f, 0.1295f, 0.1349f, 0.1407f, 0.1468f, 0.1533f,
    0.1601f, 0.1674f, 0.1751f, 0.1833f, 0.1921f, 0.2014f, 0.2115f, 0.2222f,
    0.2338f, 0.2463f, 0.2599f, 0.2747f, 0.2909f, 0.3088f, 0.3285f, 0.3503f,
    0.3747f, 0.4021f, 0.4332f, 0.4688f, 0.5101f, 0.5585f, 0.6159f, 0.6849f,
    /* Extended range for higher pitch values */
    0.0393f, 0.0408f, 0.0424f, 0.0440f, 0.0457f, 0.0475f, 0.0494f, 0.0513f,
    0.0534f, 0.0556f, 0.0578f, 0.0602f, 0.0627f, 0.0653f, 0.0681f, 0.0710f,
    0.0741f, 0.0773f, 0.0807f, 0.0843f, 0.0881f, 0.0921f, 0.0963f, 0.1008f,
    0.1056f, 0.1106f, 0.1159f, 0.1216f, 0.1276f, 0.1340f, 0.1408f, 0.1481f,
    0.1559f, 0.1642f, 0.1731f, 0.1826f, 0.1929f, 0.2039f, 0.2158f, 0.2287f,
    0.2428f, 0.2581f, 0.2750f, 0.2936f, 0.3143f, 0.3374f, 0.3635f, 0.3931f,
    0.4272f, 0.4668f, 0.5133f, 0.5687f, 0.6359f, 0.7190f, 0.8247f, 0.9651f,
    1.0472f, 1.1781f, 1.3464f, 1.5708f, 1.8850f, 2.3562f, 3.1416f, 3.1416f
};

/* ---- Spectral amplitude quantization step sizes ---- */

static const float AMP_STEP[8] = {
    0.5f, 0.707f, 1.0f, 1.414f, 2.0f, 2.828f, 4.0f, 5.657f
};

/* ---- Pseudo-random noise generator for unvoiced excitation ---- */

static float noise_sample(uint32_t *seed)
{
    /* Simple LCG noise generator */
    *seed = (*seed * 1103515245u + 12345u) & 0x7FFFFFFFu;
    return ((float)(*seed) / (float)0x3FFFFFFF) - 1.0f;
}

/* ---- Extract integer from bit array ---- */

static uint32_t extract_bits(const uint8_t *bits, int offset, int count)
{
    uint32_t val = 0;
    for (int i = 0; i < count; i++)
        val = (val << 1) | (bits[offset + i] & 1);
    return val;
}

/* ---- Initialize vocoder ---- */

void vocoder_init(imbe_vocoder_t *voc)
{
    memset(voc, 0, sizeof(imbe_vocoder_t));
    voc->noise_seed = 0xDEADBEEF;
    voc->output_gain = 1.0f;
    voc->initialized = true;
}

/* ---- Decode IMBE codeword to parameters ---- */

void vocoder_decode_params(const uint8_t *codeword_bits, imbe_params_t *params)
{
    memset(params, 0, sizeof(imbe_params_t));

    /* Extract fundamental frequency (bits 0-6) */
    uint32_t pitch_idx = extract_bits(codeword_bits, 0, 7);
    if (pitch_idx == 0 || pitch_idx >= 128) {
        params->fundamental = 0.0f;
        params->num_harmonics = 0;
        params->valid = false;
        return;
    }

    params->fundamental = PITCH_TABLE[pitch_idx];
    if (params->fundamental <= 0.0f) {
        params->valid = false;
        return;
    }

    /* Number of harmonics L = floor(π / ω₀) */
    params->num_harmonics = (int)(M_PI / params->fundamental);
    if (params->num_harmonics > IMBE_MAX_HARMONICS)
        params->num_harmonics = IMBE_MAX_HARMONICS;
    if (params->num_harmonics < 1)
        params->num_harmonics = 1;

    /* Extract voiced/unvoiced decisions (bits 7-11, 5 bits for up to 12 bands) */
    uint32_t vuv_bits = extract_bits(codeword_bits, 7, 5);
    int bands = (params->num_harmonics + 2) / 3;
    if (bands > 5) bands = 5;

    for (int l = 0; l < params->num_harmonics; l++) {
        int band = l * bands / params->num_harmonics;
        if (band >= 5) band = 4;
        params->voiced[l] = (vuv_bits >> (4 - band)) & 1;
    }

    /* Extract spectral amplitudes (bits 12+, 6 bits each for first few,
     * then delta-encoded) */
    int bit_pos = 12;
    float prev_amp = 0.0f;

    /* First amplitude (6 bits, absolute) */
    if (bit_pos + 6 <= IMBE_CODEWORD_BITS) {
        uint32_t amp_raw = extract_bits(codeword_bits, bit_pos, 6);
        bit_pos += 6;
        prev_amp = (float)amp_raw * 0.1f;
    }

    for (int l = 0; l < params->num_harmonics; l++) {
        if (bit_pos + 4 <= IMBE_CODEWORD_BITS) {
            /* Delta amplitude (4 bits, signed) */
            uint32_t delta_raw = extract_bits(codeword_bits, bit_pos, 4);
            bit_pos += 4;

            float delta = ((float)(int)(delta_raw) - 8.0f) * 0.25f;
            prev_amp += delta;
            if (prev_amp < 0.0f) prev_amp = 0.0f;
            if (prev_amp > 6.0f) prev_amp = 6.0f;

            /* Convert log amplitude to linear */
            params->amplitude[l] = expf(prev_amp * 0.5f) * 0.1f;
        } else {
            /* Extrapolate remaining harmonics with decay */
            params->amplitude[l] = (l > 0 ? params->amplitude[l - 1] * 0.7f : 0.01f);
        }
    }

    params->valid = true;
}

/* ---- Synthesize one frame of audio ---- */

void vocoder_synthesize(imbe_vocoder_t *voc, const imbe_params_t *params,
                        int16_t *pcm_out)
{
    float frame[IMBE_FRAME_SAMPLES];
    memset(frame, 0, sizeof(frame));

    if (!params->valid || params->num_harmonics == 0) {
        /* Invalid frame - output silence or comfort noise */
        for (int n = 0; n < IMBE_FRAME_SAMPLES; n++) {
            frame[n] = noise_sample(&voc->noise_seed) * 0.02f;
        }
        goto convert;
    }

    float w0 = params->fundamental;

    /* Synthesize each harmonic */
    for (int l = 0; l < params->num_harmonics; l++) {
        float freq = w0 * (float)(l + 1);
        float amp = params->amplitude[l];

        if (amp < 0.001f) continue;

        if (params->voiced[l]) {
            /* Voiced: sinusoidal synthesis with phase continuity */
            float phase = voc->prev_phase[l];
            float prev_amp = voc->prev_params.valid ?
                             voc->prev_params.amplitude[l] : amp;

            for (int n = 0; n < IMBE_FRAME_SAMPLES; n++) {
                /* Interpolate amplitude across the frame */
                float t = (float)n / (float)IMBE_FRAME_SAMPLES;
                float interp_amp = prev_amp * (1.0f - t) + amp * t;

                frame[n] += interp_amp * sinf(phase);
                phase += freq;

                if (phase > (float)TWO_PI)
                    phase -= (float)TWO_PI;
            }
            voc->prev_phase[l] = phase;
        } else {
            /* Unvoiced: filtered noise scaled by amplitude */
            for (int n = 0; n < IMBE_FRAME_SAMPLES; n++) {
                frame[n] += amp * noise_sample(&voc->noise_seed) * 0.5f;
            }
            voc->prev_phase[l] = 0.0f;
        }
    }

    /* Clear phases for harmonics beyond this frame's count */
    for (int l = params->num_harmonics; l < IMBE_MAX_HARMONICS; l++)
        voc->prev_phase[l] = 0.0f;

    /* Overlap-add with previous frame for smooth transitions */
    {
        int overlap = 16;  /* 2ms crossfade */
        for (int n = 0; n < overlap; n++) {
            float fade_in = (float)n / (float)overlap;
            float fade_out = 1.0f - fade_in;
            frame[n] = frame[n] * fade_in +
                       voc->synthesis_buf[IMBE_FRAME_SAMPLES - overlap + n] * fade_out;
        }
    }

    /* Store for next frame's overlap */
    memcpy(voc->synthesis_buf, frame, sizeof(frame));

    /* Save params for interpolation */
    memcpy(&voc->prev_params, params, sizeof(imbe_params_t));

convert:
    /* Convert float to int16 with gain and clipping */
    {
        float gain = voc->output_gain * 8000.0f;
        for (int n = 0; n < IMBE_FRAME_SAMPLES; n++) {
            float s = frame[n] * gain;
            if (s > 32767.0f) s = 32767.0f;
            if (s < -32768.0f) s = -32768.0f;
            pcm_out[n] = (int16_t)s;
        }
    }

    voc->total_frames++;
}

/* ---- Full pipeline: codeword → PCM ---- */

void vocoder_process_codeword(imbe_vocoder_t *voc, const uint8_t *codeword_bits,
                              int16_t *pcm_out)
{
    imbe_params_t params;
    vocoder_decode_params(codeword_bits, &params);
    vocoder_synthesize(voc, &params, pcm_out);
}

/* ---- Generate silence frame ---- */

void vocoder_silence(int16_t *pcm_out)
{
    memset(pcm_out, 0, IMBE_FRAME_SAMPLES * sizeof(int16_t));
}

/* ---- Extract IMBE codewords from VOICE-4 timeslot ---- */

int vocoder_extract_voice4(const uint8_t *ts_bits, uint8_t codewords[4][IMBE_CODEWORD_BITS])
{
    /*
     * VOICE-4 timeslot layout (320 bits):
     *   DUID(8) + VC1(88) + VC2(88) + VC3(88) + VC4(48)
     *
     * Simplified extraction: codewords are interleaved across the timeslot.
     * The actual layout has 144 encoded bits per voice codeword (88 data + 56 FEC).
     * For a lightweight decoder, we extract the 88 info bits from each slot.
     *
     * Approximate offsets (after DUID byte):
     *   VC1: bits 8-95    (88 bits)
     *   VC2: bits 96-183  (88 bits)
     *   VC3: bits 184-271 (88 bits)
     *   VC4: bits 272-319 (48 bits, padded with zeros)
     */
    int count = 0;

    for (int v = 0; v < 4; v++) {
        int offset = 8 + v * 78;  /* ~78 bits per voice segment in 320-bit TS */
        int avail = 320 - offset;
        int bits_to_copy = (avail >= IMBE_CODEWORD_BITS) ? IMBE_CODEWORD_BITS : avail;

        if (bits_to_copy < 40) break;  /* Too few bits for a usable frame */

        memcpy(codewords[v], &ts_bits[offset], bits_to_copy);
        if (bits_to_copy < IMBE_CODEWORD_BITS) {
            memset(&codewords[v][bits_to_copy], 0,
                   IMBE_CODEWORD_BITS - bits_to_copy);
        }
        count++;
    }

    return count;
}

/* ---- Extract IMBE codewords from VOICE-2 timeslot ---- */

int vocoder_extract_voice2(const uint8_t *ts_bits, uint8_t codewords[2][IMBE_CODEWORD_BITS])
{
    /*
     * VOICE-2 timeslot layout (320 bits):
     *   DUID(8) + VC1(88) + ESS(48+48) + VC2(88) + tail(40)
     *
     * Simplified extraction:
     *   VC1: bits 8-95    (88 bits)
     *   VC2: bits 184-271 (88 bits, after ESS)
     */
    int count = 0;

    /* VC1 */
    if (8 + IMBE_CODEWORD_BITS <= 320) {
        memcpy(codewords[0], &ts_bits[8], IMBE_CODEWORD_BITS);
        count++;
    }

    /* VC2 (after ESS block) */
    int vc2_offset = 8 + IMBE_CODEWORD_BITS + 96;  /* Skip ESS (96 bits) */
    int avail = 320 - vc2_offset;
    int bits_to_copy = (avail >= IMBE_CODEWORD_BITS) ? IMBE_CODEWORD_BITS : avail;

    if (bits_to_copy >= 40) {
        memcpy(codewords[1], &ts_bits[vc2_offset], bits_to_copy);
        if (bits_to_copy < IMBE_CODEWORD_BITS) {
            memset(&codewords[1][bits_to_copy], 0,
                   IMBE_CODEWORD_BITS - bits_to_copy);
        }
        count++;
    }

    return count;
}

/* ---- Process complete voice timeslot ---- */

void vocoder_process_timeslot(imbe_vocoder_t *voc, const uint8_t *ts_bits,
                              int duid, audio_callback_t cb, void *user_data)
{
    int16_t pcm[IMBE_FRAME_SAMPLES];

    if (duid == 0) {
        /* VOICE-4: 4 codewords */
        uint8_t codewords[4][IMBE_CODEWORD_BITS];
        int n = vocoder_extract_voice4(ts_bits, codewords);

        for (int i = 0; i < n; i++) {
            vocoder_process_codeword(voc, codewords[i], pcm);
            if (cb) cb(pcm, IMBE_FRAME_SAMPLES, user_data);
        }
    } else if (duid == 6) {
        /* VOICE-2: 2 codewords */
        uint8_t codewords[2][IMBE_CODEWORD_BITS];
        int n = vocoder_extract_voice2(ts_bits, codewords);

        for (int i = 0; i < n; i++) {
            vocoder_process_codeword(voc, codewords[i], pcm);
            if (cb) cb(pcm, IMBE_FRAME_SAMPLES, user_data);
        }
    } else {
        voc->error_frames++;
    }
}
