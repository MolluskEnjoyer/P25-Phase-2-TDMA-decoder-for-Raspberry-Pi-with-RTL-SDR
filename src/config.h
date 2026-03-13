/*
 * config.h - Configuration file parser for P25 Phase 2 decoder
 */

#ifndef CONFIG_H
#define CONFIG_H

#include "p25p2_types.h"

/* Source type */
typedef enum {
    SOURCE_FILE_U8,     /* Raw unsigned 8-bit IQ (rtl_sdr format) */
    SOURCE_FILE_S16,    /* Signed 16-bit IQ (WAV baseband) */
    SOURCE_FILE_F32,    /* 32-bit float IQ */
    SOURCE_RTLSDR       /* Live RTL-SDR device */
} source_type_t;

/* Output mode */
typedef enum {
    OUTPUT_CONSOLE,     /* stdout */
    OUTPUT_FILE,        /* log file */
    OUTPUT_BOTH         /* both */
} output_mode_t;

/* Decoder operating mode */
typedef enum {
    MODE_DECODE,        /* Direct traffic channel decode (default, existing behavior) */
    MODE_TRUNK          /* Trunking: monitor control ch → follow grants → decode voice */
} decoder_mode_t;

/* Maximum talkgroups in config */
#define CONFIG_MAX_TALKGROUPS 64

/* Decoder configuration */
typedef struct {
    /* Source settings */
    source_type_t source_type;
    char source_file[512];
    int rtlsdr_device_index;
    double frequency;           /* center frequency in Hz */
    double sample_rate;         /* IQ sample rate */
    int rtlsdr_gain;           /* gain in tenths of dB, 0=auto */
    int rtlsdr_ppm;            /* frequency correction PPM */

    /* Channel settings */
    double channel_freq;        /* channel frequency offset from center */

    /* Scramble parameters */
    scramble_params_t scramble;
    bool auto_detect_scramble;

    /* DSP settings */
    double symbol_rate;
    float agc_target;           /* AGC target amplitude */
    float symbol_timing_gain;
    int pll_bandwidth;          /* PLL bandwidth setting (1-5, higher=wider) */

    /* Decimation */
    int decimation;             /* decimation factor from capture rate to processing rate */

    /* Output settings */
    output_mode_t output_mode;
    char output_file[512];
    bool output_raw_dibits;
    bool output_voice_frames;
    bool output_mac_messages;
    bool output_timestamps;
    int verbosity;              /* 0=minimal, 1=normal, 2=verbose, 3=debug */

    /* Trunking settings */
    decoder_mode_t mode;            /* decode or trunk */
    double control_freq;            /* control channel frequency in Hz */
    uint16_t talkgroups[CONFIG_MAX_TALKGROUPS];
    int num_talkgroups;
    bool follow_all_talkgroups;     /* follow all talkgroups (scanner mode) */

    /* Audio output settings */
    bool audio_enabled;             /* enable live audio output */
    char audio_device[128];         /* ALSA device name (e.g., "default", "hw:0,0") */
    float audio_volume;             /* 0.0 to 1.0 */

    /* RadioReference API settings */
    char rr_username[128];          /* RadioReference.com username */
    char rr_password[128];          /* RadioReference.com password */
    int rr_system_id;               /* RR system ID for talkgroup lookup */
    int rr_zipcode;                 /* Zip code for system discovery */
} p25p2_config_t;

/* Initialize config with defaults */
void config_init(p25p2_config_t *cfg);

/* Load config from INI-style file */
int config_load(p25p2_config_t *cfg, const char *filename);

/* Print current config to stdout */
void config_print(const p25p2_config_t *cfg);

#endif /* CONFIG_H */
