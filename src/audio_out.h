/*
 * audio_out.h - Real-time audio output via ALSA (Linux/Raspberry Pi)
 *
 * Provides low-latency PCM audio playback for decoded P25 voice.
 * Output: 8000 Hz, 16-bit signed mono PCM via ALSA default device.
 *
 * On Raspberry Pi CM4, audio goes through the 3.5mm aux jack or
 * HDMI audio depending on ALSA configuration.
 */

#ifndef AUDIO_OUT_H
#define AUDIO_OUT_H

#include <stdint.h>
#include <stdbool.h>

/* Audio parameters matching IMBE vocoder output */
#define AUDIO_SAMPLE_RATE   8000
#define AUDIO_CHANNELS      1
#define AUDIO_FRAME_SAMPLES 160     /* 20ms per IMBE frame */

/* Ring buffer size (frames) */
#define AUDIO_RING_FRAMES   64      /* ~1.28 seconds of buffered audio */
#define AUDIO_RING_SAMPLES  (AUDIO_RING_FRAMES * AUDIO_FRAME_SAMPLES)

/* Audio output context */
typedef struct {
    void *pcm_handle;               /* snd_pcm_t* (opaque for non-ALSA builds) */
    char device_name[128];          /* ALSA device (e.g., "default", "hw:0,0") */

    /* Ring buffer for async write */
    int16_t ring_buf[AUDIO_RING_SAMPLES];
    int ring_write;
    int ring_read;
    int ring_count;

    /* State */
    bool initialized;
    bool running;
    float volume;                   /* 0.0 to 1.0 */

    /* Statistics */
    int64_t total_frames;
    int64_t underrun_count;
} audio_out_t;

/* Initialize audio output (opens ALSA device)
 * device: ALSA device name, or NULL for "default" */
int audio_init(audio_out_t *ao, const char *device);

/* Write a frame of PCM audio (160 samples at 8000 Hz = 20ms)
 * This is called from the vocoder for each decoded IMBE frame */
int audio_write_frame(audio_out_t *ao, const int16_t *samples, int count);

/* Write silence (for lost/invalid frames) */
void audio_write_silence(audio_out_t *ao);

/* Set output volume (0.0 to 1.0) */
void audio_set_volume(audio_out_t *ao, float volume);

/* Flush any buffered audio */
void audio_flush(audio_out_t *ao);

/* Close audio output */
void audio_close(audio_out_t *ao);

/* Check if audio output is available and running */
bool audio_is_running(audio_out_t *ao);

#endif /* AUDIO_OUT_H */
