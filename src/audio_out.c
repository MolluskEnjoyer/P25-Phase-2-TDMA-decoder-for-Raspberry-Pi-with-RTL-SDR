/*
 * audio_out.c - ALSA audio output for P25 voice playback
 *
 * Writes decoded PCM audio from the IMBE vocoder to the ALSA sound system.
 * Designed for Raspberry Pi CM4 with audio output via 3.5mm aux jack.
 *
 * Compile with -DUSE_ALSA and link with -lasound for ALSA support.
 * Without USE_ALSA, audio output is stubbed (frames are discarded).
 */

#include "audio_out.h"
#include <stdio.h>
#include <string.h>

#ifdef USE_ALSA
#include <alloca.h>
#include <alsa/asoundlib.h>
#endif

int audio_init(audio_out_t *ao, const char *device)
{
    memset(ao, 0, sizeof(audio_out_t));
    ao->volume = 1.0f;

    if (device && device[0] != '\0')
        strncpy(ao->device_name, device, sizeof(ao->device_name) - 1);
    else
        strncpy(ao->device_name, "default", sizeof(ao->device_name) - 1);

#ifdef USE_ALSA
    snd_pcm_t *pcm = NULL;
    int err;

    err = snd_pcm_open(&pcm, ao->device_name, SND_PCM_STREAM_PLAYBACK, 0);
    if (err < 0) {
        fprintf(stderr, "AUDIO: Cannot open ALSA device '%s': %s\n",
                ao->device_name, snd_strerror(err));
        return -1;
    }

    /* Configure hardware parameters */
    snd_pcm_hw_params_t *params;
    snd_pcm_hw_params_alloca(&params);
    snd_pcm_hw_params_any(pcm, params);

    err = snd_pcm_hw_params_set_access(pcm, params, SND_PCM_ACCESS_RW_INTERLEAVED);
    if (err < 0) {
        fprintf(stderr, "AUDIO: Cannot set access: %s\n", snd_strerror(err));
        snd_pcm_close(pcm);
        return -1;
    }

    err = snd_pcm_hw_params_set_format(pcm, params, SND_PCM_FORMAT_S16_LE);
    if (err < 0) {
        fprintf(stderr, "AUDIO: Cannot set format S16_LE: %s\n", snd_strerror(err));
        snd_pcm_close(pcm);
        return -1;
    }

    err = snd_pcm_hw_params_set_channels(pcm, params, AUDIO_CHANNELS);
    if (err < 0) {
        fprintf(stderr, "AUDIO: Cannot set channels: %s\n", snd_strerror(err));
        snd_pcm_close(pcm);
        return -1;
    }

    unsigned int rate = AUDIO_SAMPLE_RATE;
    err = snd_pcm_hw_params_set_rate_near(pcm, params, &rate, 0);
    if (err < 0) {
        fprintf(stderr, "AUDIO: Cannot set rate: %s\n", snd_strerror(err));
        snd_pcm_close(pcm);
        return -1;
    }

    /* Buffer: 4 frames worth (80ms) for low latency */
    snd_pcm_uframes_t buffer_size = AUDIO_FRAME_SAMPLES * 4;
    snd_pcm_uframes_t period_size = AUDIO_FRAME_SAMPLES;

    snd_pcm_hw_params_set_buffer_size_near(pcm, params, &buffer_size);
    snd_pcm_hw_params_set_period_size_near(pcm, params, &period_size, 0);

    err = snd_pcm_hw_params(pcm, params);
    if (err < 0) {
        fprintf(stderr, "AUDIO: Cannot set hw params: %s\n", snd_strerror(err));
        snd_pcm_close(pcm);
        return -1;
    }

    /* Software params for auto-start */
    snd_pcm_sw_params_t *sw_params;
    snd_pcm_sw_params_alloca(&sw_params);
    snd_pcm_sw_params_current(pcm, sw_params);
    snd_pcm_sw_params_set_start_threshold(pcm, sw_params, period_size * 2);
    snd_pcm_sw_params_set_avail_min(pcm, sw_params, period_size);
    snd_pcm_sw_params(pcm, sw_params);

    ao->pcm_handle = pcm;
    ao->initialized = true;
    ao->running = true;

    printf("AUDIO: Opened '%s' at %u Hz, %d-bit mono (buffer=%lu, period=%lu)\n",
           ao->device_name, rate, 16,
           (unsigned long)buffer_size, (unsigned long)period_size);

    return 0;

#else
    /* No ALSA - stub mode */
    fprintf(stderr, "AUDIO: ALSA not compiled in. Audio output disabled.\n");
    fprintf(stderr, "AUDIO: Rebuild with make RTLSDR=1 ALSA=1\n");
    ao->initialized = false;
    ao->running = false;
    return -1;
#endif
}

int audio_write_frame(audio_out_t *ao, const int16_t *samples, int count)
{
    if (!ao || !ao->initialized || !ao->running)
        return -1;

#ifdef USE_ALSA
    snd_pcm_t *pcm = (snd_pcm_t *)ao->pcm_handle;

    /* Apply volume */
    int16_t buf[AUDIO_FRAME_SAMPLES];
    int n = (count > AUDIO_FRAME_SAMPLES) ? AUDIO_FRAME_SAMPLES : count;

    if (ao->volume < 0.999f) {
        for (int i = 0; i < n; i++) {
            float s = samples[i] * ao->volume;
            if (s > 32767.0f) s = 32767.0f;
            if (s < -32768.0f) s = -32768.0f;
            buf[i] = (int16_t)s;
        }
        samples = buf;
    }

    snd_pcm_sframes_t frames = snd_pcm_writei(pcm, samples, n);

    if (frames < 0) {
        /* Handle underrun */
        if (frames == -EPIPE) {
            ao->underrun_count++;
            snd_pcm_prepare(pcm);
            frames = snd_pcm_writei(pcm, samples, n);
        } else {
            frames = snd_pcm_recover(pcm, (int)frames, 1);
            if (frames < 0) {
                fprintf(stderr, "AUDIO: Write error: %s\n", snd_strerror((int)frames));
                return -1;
            }
        }
    }

    ao->total_frames++;
    return (int)frames;
#else
    (void)samples;
    (void)count;
    return -1;
#endif
}

void audio_write_silence(audio_out_t *ao)
{
    int16_t silence[AUDIO_FRAME_SAMPLES];
    memset(silence, 0, sizeof(silence));
    audio_write_frame(ao, silence, AUDIO_FRAME_SAMPLES);
}

void audio_set_volume(audio_out_t *ao, float volume)
{
    if (volume < 0.0f) volume = 0.0f;
    if (volume > 1.0f) volume = 1.0f;
    ao->volume = volume;
}

void audio_flush(audio_out_t *ao)
{
#ifdef USE_ALSA
    if (ao->initialized && ao->pcm_handle) {
        snd_pcm_drain((snd_pcm_t *)ao->pcm_handle);
    }
#else
    (void)ao;
#endif
}

void audio_close(audio_out_t *ao)
{
#ifdef USE_ALSA
    if (ao->pcm_handle) {
        snd_pcm_drain((snd_pcm_t *)ao->pcm_handle);
        snd_pcm_close((snd_pcm_t *)ao->pcm_handle);
        ao->pcm_handle = NULL;
    }
#endif
    ao->initialized = false;
    ao->running = false;
}

bool audio_is_running(audio_out_t *ao)
{
    return ao && ao->initialized && ao->running;
}
