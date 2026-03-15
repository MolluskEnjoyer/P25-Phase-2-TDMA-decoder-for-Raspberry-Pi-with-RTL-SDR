/*
 * config.c - INI-style configuration file parser
 */

#include "config.h"
#include <stdio.h>
#include <string.h>
#include <ctype.h>

void config_init(p25p2_config_t *cfg)
{
    memset(cfg, 0, sizeof(p25p2_config_t));

    /* Defaults */
    cfg->source_type = SOURCE_FILE_S16;
    cfg->source_file[0] = '\0';
    cfg->rtlsdr_device_index = 0;
    cfg->frequency = 851000000.0;
    cfg->sample_rate = P25P2_DEFAULT_SRATE;
    cfg->rtlsdr_gain = 496;    /* 49.6 dB manual — R820T max.
                                  * Auto gain (0) is unreliable for narrowband
                                  * P25 within a wideband 2.4 MHz capture. */
    cfg->rtlsdr_ppm = 0;
    cfg->channel_freq = 0.0;

    cfg->scramble.wacn = 0;
    cfg->scramble.system = 0;
    cfg->scramble.nac = 0;
    cfg->auto_detect_scramble = true;

    cfg->symbol_rate = P25P2_SYMBOL_RATE;
    cfg->agc_target = 1.0f;
    cfg->symbol_timing_gain = 0.1f;
    cfg->pll_bandwidth = 3;
    cfg->decimation = 1;

    cfg->output_mode = OUTPUT_CONSOLE;
    cfg->output_file[0] = '\0';
    cfg->output_raw_dibits = false;
    cfg->output_voice_frames = true;
    cfg->output_mac_messages = true;
    cfg->output_timestamps = true;
    cfg->verbosity = 1;

    /* Trunking defaults */
    cfg->mode = MODE_DECODE;
    cfg->control_freq = 0.0;
    cfg->num_talkgroups = 0;
    cfg->follow_all_talkgroups = false;

    /* Audio defaults */
    cfg->audio_enabled = false;
    cfg->audio_device[0] = '\0';
    cfg->audio_volume = 0.8f;

    /* RadioReference defaults */
    cfg->rr_username[0] = '\0';
    cfg->rr_password[0] = '\0';
    cfg->rr_system_id = 0;
    cfg->rr_zipcode = 0;
}

static char *trim(char *str)
{
    while (isspace((unsigned char)*str)) str++;
    if (*str == '\0') return str;

    char *end = str + strlen(str) - 1;
    while (end > str && isspace((unsigned char)*end)) end--;
    *(end + 1) = '\0';
    return str;
}

static long parse_hex_or_dec(const char *s)
{
    if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X'))
        return strtol(s, NULL, 16);
    return strtol(s, NULL, 10);
}

int config_load(p25p2_config_t *cfg, const char *filename)
{
    FILE *fp = fopen(filename, "r");
    if (!fp) {
        fprintf(stderr, "Error: Cannot open config file: %s\n", filename);
        return -1;
    }

    char line[1024];
    char section[64] = "";

    while (fgets(line, sizeof(line), fp)) {
        char *s = trim(line);

        /* Skip empty lines and comments */
        if (*s == '\0' || *s == '#' || *s == ';')
            continue;

        /* Section header */
        if (*s == '[') {
            char *end = strchr(s, ']');
            if (end) {
                *end = '\0';
                strncpy(section, s + 1, sizeof(section) - 1);
                section[sizeof(section) - 1] = '\0';
            }
            continue;
        }

        /* Key=Value pair */
        char *eq = strchr(s, '=');
        if (!eq) continue;

        *eq = '\0';
        char *key = trim(s);
        char *val = trim(eq + 1);

        /* Source section */
        if (strcmp(section, "source") == 0) {
            if (strcmp(key, "type") == 0) {
                if (strcmp(val, "file_u8") == 0) cfg->source_type = SOURCE_FILE_U8;
                else if (strcmp(val, "file_s16") == 0) cfg->source_type = SOURCE_FILE_S16;
                else if (strcmp(val, "file_f32") == 0) cfg->source_type = SOURCE_FILE_F32;
                else if (strcmp(val, "rtlsdr") == 0) cfg->source_type = SOURCE_RTLSDR;
            }
            else if (strcmp(key, "file") == 0)
                strncpy(cfg->source_file, val, sizeof(cfg->source_file) - 1);
            else if (strcmp(key, "device") == 0)
                cfg->rtlsdr_device_index = atoi(val);
            else if (strcmp(key, "frequency") == 0)
                cfg->frequency = atof(val);
            else if (strcmp(key, "sample_rate") == 0)
                cfg->sample_rate = atof(val);
            else if (strcmp(key, "gain") == 0)
                cfg->rtlsdr_gain = atoi(val);
            else if (strcmp(key, "ppm") == 0)
                cfg->rtlsdr_ppm = atoi(val);
            else if (strcmp(key, "channel_offset") == 0)
                cfg->channel_freq = atof(val);
            else if (strcmp(key, "decimation") == 0)
                cfg->decimation = atoi(val);
        }
        /* Scramble section */
        else if (strcmp(section, "scramble") == 0) {
            if (strcmp(key, "auto_detect") == 0)
                cfg->auto_detect_scramble = (strcmp(val, "true") == 0 || strcmp(val, "1") == 0);
            else if (strcmp(key, "wacn") == 0)
                cfg->scramble.wacn = (int)parse_hex_or_dec(val);
            else if (strcmp(key, "system") == 0)
                cfg->scramble.system = (int)parse_hex_or_dec(val);
            else if (strcmp(key, "nac") == 0)
                cfg->scramble.nac = (int)parse_hex_or_dec(val);
        }
        /* DSP section */
        else if (strcmp(section, "dsp") == 0) {
            if (strcmp(key, "symbol_rate") == 0)
                cfg->symbol_rate = atof(val);
            else if (strcmp(key, "agc_target") == 0)
                cfg->agc_target = (float)atof(val);
            else if (strcmp(key, "symbol_timing_gain") == 0)
                cfg->symbol_timing_gain = (float)atof(val);
            else if (strcmp(key, "pll_bandwidth") == 0)
                cfg->pll_bandwidth = atoi(val);
        }
        /* Output section */
        else if (strcmp(section, "output") == 0) {
            if (strcmp(key, "mode") == 0) {
                if (strcmp(val, "console") == 0) cfg->output_mode = OUTPUT_CONSOLE;
                else if (strcmp(val, "file") == 0) cfg->output_mode = OUTPUT_FILE;
                else if (strcmp(val, "both") == 0) cfg->output_mode = OUTPUT_BOTH;
            }
            else if (strcmp(key, "file") == 0)
                strncpy(cfg->output_file, val, sizeof(cfg->output_file) - 1);
            else if (strcmp(key, "raw_dibits") == 0)
                cfg->output_raw_dibits = (strcmp(val, "true") == 0 || strcmp(val, "1") == 0);
            else if (strcmp(key, "voice_frames") == 0)
                cfg->output_voice_frames = (strcmp(val, "true") == 0 || strcmp(val, "1") == 0);
            else if (strcmp(key, "mac_messages") == 0)
                cfg->output_mac_messages = (strcmp(val, "true") == 0 || strcmp(val, "1") == 0);
            else if (strcmp(key, "timestamps") == 0)
                cfg->output_timestamps = (strcmp(val, "true") == 0 || strcmp(val, "1") == 0);
            else if (strcmp(key, "verbosity") == 0)
                cfg->verbosity = atoi(val);
        }
        /* Trunking section */
        else if (strcmp(section, "trunking") == 0) {
            if (strcmp(key, "mode") == 0) {
                if (strcmp(val, "trunk") == 0 || strcmp(val, "trunking") == 0)
                    cfg->mode = MODE_TRUNK;
                else
                    cfg->mode = MODE_DECODE;
            }
            else if (strcmp(key, "control_freq") == 0 || strcmp(key, "control_frequency") == 0)
                cfg->control_freq = atof(val);
            else if (strcmp(key, "talkgroup") == 0 || strcmp(key, "tg") == 0) {
                /* Single talkgroup */
                if (cfg->num_talkgroups < CONFIG_MAX_TALKGROUPS) {
                    cfg->talkgroups[cfg->num_talkgroups++] =
                        (uint16_t)strtol(val, NULL, 0);
                }
            }
            else if (strcmp(key, "talkgroups") == 0) {
                /* Comma-separated list of talkgroups */
                char buf[1024];
                strncpy(buf, val, sizeof(buf) - 1);
                buf[sizeof(buf) - 1] = '\0';
                char *tok = strtok(buf, ",; ");
                while (tok && cfg->num_talkgroups < CONFIG_MAX_TALKGROUPS) {
                    char *trimmed = trim(tok);
                    if (*trimmed != '\0') {
                        cfg->talkgroups[cfg->num_talkgroups++] =
                            (uint16_t)strtol(trimmed, NULL, 0);
                    }
                    tok = strtok(NULL, ",; ");
                }
            }
            else if (strcmp(key, "follow_all") == 0)
                cfg->follow_all_talkgroups = (strcmp(val, "true") == 0 || strcmp(val, "1") == 0);
        }
        /* Audio section */
        else if (strcmp(section, "audio") == 0) {
            if (strcmp(key, "enabled") == 0)
                cfg->audio_enabled = (strcmp(val, "true") == 0 || strcmp(val, "1") == 0);
            else if (strcmp(key, "device") == 0)
                strncpy(cfg->audio_device, val, sizeof(cfg->audio_device) - 1);
            else if (strcmp(key, "volume") == 0) {
                cfg->audio_volume = (float)atof(val);
                if (cfg->audio_volume < 0.0f) cfg->audio_volume = 0.0f;
                if (cfg->audio_volume > 1.0f) cfg->audio_volume = 1.0f;
            }
        }
        /* RadioReference section */
        else if (strcmp(section, "radioreference") == 0) {
            if (strcmp(key, "username") == 0)
                strncpy(cfg->rr_username, val, sizeof(cfg->rr_username) - 1);
            else if (strcmp(key, "password") == 0)
                strncpy(cfg->rr_password, val, sizeof(cfg->rr_password) - 1);
            else if (strcmp(key, "system_id") == 0)
                cfg->rr_system_id = atoi(val);
            else if (strcmp(key, "zipcode") == 0)
                cfg->rr_zipcode = atoi(val);
        }
    }

    fclose(fp);
    return 0;
}

void config_print(const p25p2_config_t *cfg)
{
    const char *src_names[] = {"file_u8", "file_s16", "file_f32", "rtlsdr"};
    const char *out_names[] = {"console", "file", "both"};

    printf("=== P25 Phase 2 Decoder Configuration ===\n");
    printf("[source]\n");
    printf("  type          = %s\n", src_names[cfg->source_type]);
    if (cfg->source_type != SOURCE_RTLSDR)
        printf("  file          = %s\n", cfg->source_file);
    else {
        printf("  device        = %d\n", cfg->rtlsdr_device_index);
        printf("  frequency     = %.0f Hz\n", cfg->frequency);
        printf("  gain          = %d (tenths dB, 0=auto)\n", cfg->rtlsdr_gain);
        printf("  ppm           = %d\n", cfg->rtlsdr_ppm);
    }
    printf("  sample_rate   = %.0f Hz\n", cfg->sample_rate);
    printf("  decimation    = %d\n", cfg->decimation);

    printf("[scramble]\n");
    printf("  auto_detect   = %s\n", cfg->auto_detect_scramble ? "true" : "false");
    printf("  wacn          = 0x%05X\n", cfg->scramble.wacn);
    printf("  system        = 0x%03X\n", cfg->scramble.system);
    printf("  nac           = 0x%03X\n", cfg->scramble.nac);

    printf("[dsp]\n");
    printf("  symbol_rate   = %.0f sym/s\n", cfg->symbol_rate);
    printf("  pll_bandwidth = %d\n", cfg->pll_bandwidth);

    printf("[output]\n");
    printf("  mode          = %s\n", out_names[cfg->output_mode]);
    printf("  verbosity     = %d\n", cfg->verbosity);

    if (cfg->mode == MODE_TRUNK) {
        printf("[trunking]\n");
        printf("  mode          = trunk\n");
        printf("  control_freq  = %.0f Hz (%.4f MHz)\n",
               cfg->control_freq, cfg->control_freq / 1e6);
        if (cfg->follow_all_talkgroups) {
            printf("  follow_all    = true (scanner mode)\n");
        } else {
            printf("  talkgroups    =");
            for (int i = 0; i < cfg->num_talkgroups; i++)
                printf(" %u", cfg->talkgroups[i]);
            if (cfg->num_talkgroups == 0) printf(" (none)");
            printf("\n");
        }
    }

    if (cfg->audio_enabled) {
        printf("[audio]\n");
        printf("  enabled       = true\n");
        printf("  device        = %s\n",
               cfg->audio_device[0] ? cfg->audio_device : "default");
        printf("  volume        = %.0f%%\n", cfg->audio_volume * 100.0f);
    }

    printf("==========================================\n");
}
